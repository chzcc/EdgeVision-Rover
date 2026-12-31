"""Synthetic registered depth, visibility, reconstruction and CLI checks."""

import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from random import Random
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]

from rover_memory.fusion import DetectionObservation
from rover_memory.reranker import estimate_dominant_color_hsv
from rover_memory.types import Pose3D
from rover_perception import visual_sim
from rover_perception.depth_estimator import estimate_object_depth_3d, extract_box_rgb
from rover_perception.geometry import CameraIntrinsics
from rover_perception.visual_sim import (
    SceneBox, build_scene_boxes, render_rgbd_frame, run_visual_ablation_suite,
)


class DepthTests(unittest.TestCase):
    def setUp(self):
        self.camera = CameraIntrinsics(100, 100, 5, 5, 11, 11, 0.001, 0.2, 5, "depth-test")
        self.box = (0, 0, 11, 11)
        self.mask = [[3 <= u <= 7 and 3 <= v <= 7 for u in range(11)] for v in range(11)]
        self.depth = [[2000 if selected else 4000 for selected in row] for row in self.mask]
        self.depth[5][5] = 4000  # Center ray leaked through to the wall.
        self.rgb = [[(220, 20, 20) if z == 2000 else (160, 160, 160) for z in row]
                    for row in self.depth]

    def estimate(self, **kwargs):
        args = dict(depth_map=self.depth, rgb_map=self.rgb, intrinsics=self.camera,
                    bbox_xyxy=self.box, aligned=True)
        return estimate_object_depth_3d(**{**args, **kwargs})

    def test_registration_shape_and_thresholds(self):
        for aligned in (False, 1, None):
            with self.assertRaisesRegex(ValueError, "^depth must be registered to RGB$"):
                self.estimate(aligned=aligned)
        for options in (dict(depth_map=self.depth[:-1]), dict(rgb_map=[[]] * 11),
                        dict(mask=self.mask + [[]]), dict(method="unknown"),
                        dict(inner_crop_ratio=0), dict(inner_crop_ratio=1.01),
                        dict(foreground_band_m=-1), dict(max_depth_std_m=-1),
                        dict(min_valid_pixels=0), dict(method="mask_median")):
            with self.subTest(options=list(options)), self.assertRaises(ValueError):
                self.estimate(**options)

    def test_wall_bleed_and_foreground_color(self):
        truth = (0, 0, 2)
        center = self.estimate(method="center")
        self.assertTrue(center.sufficient)
        self.assertEqual(center.valid_pixel_count, 1)
        self.assertEqual(center.camera_xyz_m, (0, 0, 4))
        full = extract_box_rgb(self.rgb, (-2, -3, 15, 12))
        self.assertEqual(len(full), 121)
        self.assertEqual(estimate_dominant_color_hsv(full), "灰色")
        for estimate, total in ((self.estimate(), 49),
                                (self.estimate(method="mask_median", mask=self.mask), 25)):
            self.assertTrue(estimate.sufficient)
            self.assertIsNone(estimate.reject_reason)
            self.assertLess(math.dist(estimate.camera_xyz_m, truth),
                            0.1 * math.dist(center.camera_xyz_m, truth))
            self.assertEqual(estimate.extent_m, (0.08, 0.08, 0))
            self.assertEqual(estimate.total_pixel_count, total)
            self.assertEqual(estimate.valid_pixel_count, 24)
            self.assertAlmostEqual(estimate.valid_ratio, 24 / total)
            self.assertAlmostEqual(estimate.background_rejected_ratio, (total - 24) / total)
            self.assertEqual(estimate.depth_std_m, 0)
            self.assertEqual(estimate.foreground_rgb, [(220, 20, 20)] * 24)
            self.assertEqual(estimate_dominant_color_hsv(estimate.foreground_rgb), "红色")

    def test_empty_holes_and_dispersion(self):
        for estimate in (self.estimate(bbox_xyxy=(-5, 0, -1, 6)),
                         self.estimate(method="mask_median", mask=[[False] * 11 for _ in range(11)])):
            self.assertFalse(estimate.sufficient)
            self.assertEqual(estimate.reject_reason, "EMPTY_ROI")
            self.assertEqual(estimate.total_pixel_count, 0)
        holes = [[0] * 11 for _ in range(11)]
        holes[5][5] = 2000
        sparse = self.estimate(depth_map=holes)
        self.assertFalse(sparse.sufficient)
        self.assertEqual(sparse.reject_reason, "INSUFFICIENT_VALID_DEPTH")
        self.assertEqual(sparse.background_rejected_ratio, 0.0)
        self.assertEqual(sparse.valid_pixel_count, 1)
        tiny = self.estimate(depth_map=holes, rgb_map=None, inner_crop_ratio=0.001,
                             min_valid_pixels=1, foreground_band_m=0, max_depth_std_m=0)
        self.assertTrue(tiny.sufficient)
        self.assertEqual(tiny.total_pixel_count, 1)
        self.assertEqual(tiny.foreground_rgb, [])
        spread = self.estimate(foreground_band_m=2.1)
        self.assertFalse(spread.sufficient)
        self.assertGreater(spread.depth_std_m, 0.2)
        self.assertEqual(spread.reject_reason, "HIGH_DEPTH_DISPERSION")


class VisualSimulationTests(unittest.TestCase):
    def test_surface_distance_inside_and_outside_box(self):
        boxes = [SceneBox("block", None, None, "灰色", (150, 150, 150), (0, 0, 0), (2, 2, 2))]
        self.assertEqual(visual_sim._surface_distance((1, 1, 0.25), boxes), 0.25)
        self.assertEqual(visual_sim._surface_distance((1, 2, 1), boxes), 0)
        self.assertEqual(visual_sim._surface_distance((1, 5, -4), boxes), 5)

    def test_nearest_face_optical_z_and_edge_bleed(self):
        camera = CameraIntrinsics(2, 2, 2, 1, 5, 3, 0.001, 0.1, 5, "ray-test")
        pose = Pose3D((0, 0, 0), (0, 0, 0, 1))
        wall = SceneBox("wall", None, None, "灰色", (150, 150, 150), (-5, -5, 3), (5, 5, 3.1))
        bag = SceneBox("bag", "target", "背包", "红色", (200, 0, 0),
                       (-0.2, -0.2, 1), (0.2, 0.2, 1.1))

        def render(dropout=0, bleed=0):
            return render_rgbd_frame([wall, bag], pose, camera, rng=Random(7),
                                     depth_noise_base_m=0, depth_noise_k=0, rgb_noise_std=0,
                                     dropout_prob=dropout, edge_bleed_prob=bleed)

        clean = render()
        self.assertEqual(clean.depth_mm_map[1], [3000, 3000, 1000, 3000, 3000])
        self.assertEqual(clean.detections[0].visible_pixels, 1)
        self.assertEqual(clean.instance_id_map[1][2], "target")
        self.assertEqual(clean.rgb_map[1][2], (130, 0, 0))
        leaked = render(bleed=1)
        self.assertEqual(leaked.depth_mm_map[1][2], 3000)
        self.assertEqual(leaked.rgb_map, clean.rgb_map)
        missing = render(dropout=1)
        self.assertEqual(missing.depth_mm_map, [[0] * 5 for _ in range(3)])
        self.assertEqual(missing.detections, clean.detections)

    def test_left_view_partial_occlusion_and_chair_gaps(self):
        boxes = build_scene_boxes()
        camera = CameraIntrinsics(54.4, 54.4, 39.5, 29.5, 80, 60, 0.001, 0.15, 6, "room")
        pose = visual_sim._camera_pose(0.14, 0.94, -0.45)
        frame = render_rgbd_frame(boxes, pose, camera, rng=Random(4))
        clear = render_rgbd_frame([b for b in boxes if b.box_id != "occluder"],
                                  pose, camera, rng=Random(4))
        detections = {d.instance_key: d for d in frame.detections}
        target = detections["target"]
        self.assertGreater(target.visible_pixels, 0)
        self.assertLess(target.visible_pixels,
                        next(d.visible_pixels for d in clear.detections if d.instance_key == "target"))
        self.assertEqual(target.visible_pixels, sum(map(sum, target.mask)))
        x0, y0, x1, y1 = detections["chair"].bbox_xyxy
        self.assertEqual(frame.instance_id_map[(y0+y1)//2][(x0+x1)//2], "wall")

    def test_four_view_ablation_and_reprojection(self):
        with patch.object(visual_sim, "DetectionObservation", wraps=DetectionObservation) as make_obs:
            report = run_visual_ablation_suite()
        self.assertEqual(report, run_visual_ablation_suite(seed=42))
        self.assertEqual(report["view_count"], 4)
        self.assertEqual(len(report["scene_boxes"]), len(build_scene_boxes()))
        depth = report["depth_ablation"]
        self.assertEqual(make_obs.call_count, depth["bbox_trimmed_median"]["sufficient_count"])
        for call in make_obs.call_args_list:
            self.assertFalse(call.args)
            self.assertNotIn("truth_id", call.kwargs)
        for method in ("bbox_trimmed_median", "mask_median"):
            self.assertEqual(depth[method]["count"], 20)
            self.assertLess(depth[method]["mean_error_m"], depth["center"]["mean_error_m"])
        hsv = report["color_ablation"]
        for method in ("bbox_trimmed_foreground_rgb", "mask_foreground_rgb"):
            self.assertGreater(hsv[method]["accuracy"], hsv["full_bbox_rgb"]["accuracy"])
        cloud = report["point_cloud"]
        self.assertLess(cloud["surface_error_after_m"], cloud["surface_error_before_m"])
        for rev, phase in enumerate(("before", "after"), 1):
            count = cloud[phase + "_count"]
            self.assertGreaterEqual(count, 150)
            points = cloud[phase + "_points"]
            self.assertEqual(len(points), min(1800, count))
            self.assertEqual(len({p["keyframe_id"] for p in points}), 4)
            self.assertTrue(all(len(p["xyz_m"]) == len(p["rgb"]) == 3 for p in points))
            stats = report["fusion_" + phase]
            self.assertEqual(stats["revision"], rev)
            self.assertEqual(stats["instance_count"], 5)
            self.assertEqual(stats["matched_truth_count"], 5)
            self.assertEqual(stats["duplicate_count"], 0)
            self.assertEqual(stats["wrong_merge_count"], 0)
            objects = report["fusion_" + phase + "_objects"]
            self.assertEqual(sum(obj["observation_count"] for obj in objects), make_obs.call_count)
        self.assertLess(report["fusion_after"]["mean_position_error_m"],
                        report["fusion_before"]["mean_position_error_m"])


class VisualCliTests(unittest.TestCase):
    def run_cli(self, *args):
        return subprocess.run([sys.executable, "tools/run_visual_sim.py", *args], cwd=ROOT,
                              capture_output=True, encoding="utf-8")

    def test_json_and_full_external_ascii_cloud(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory).resolve() / "visual.ply"
            self.assertFalse(path.is_relative_to(ROOT))
            proc = self.run_cli("--width", "40", "--height", "30", "--seed", "7",
                                "--json", "--out-ply", str(path))
            self.assertEqual(proc.returncode, 0, proc.stderr)
            data = json.loads(proc.stdout)
            self.assertIn("[SYNTHETIC VISUAL SIM", data["label"])
            self.assertEqual((data["width"], data["height"], data["seed"]), (40, 30, 7))
            lines = path.read_text(encoding="ascii").splitlines()
            count = data["point_cloud"]["after_count"]
            self.assertEqual(lines[:3], ["ply", "format ascii 1.0", f"element vertex {count}"])
            vertices = lines[lines.index("end_header") + 1:]
            self.assertEqual(len(vertices), count)
            self.assertGreater(count, len(data["point_cloud"]["after_points"]))
            for vertex in vertices:
                x, y, z, r, g, b = vertex.split()
                self.assertTrue(all(math.isfinite(float(n)) for n in (x, y, z)))
                self.assertTrue(all(0 <= int(n) <= 255 for n in (r, g, b)))

    def test_reject_repository_export(self):
        proc = self.run_cli("--out-ply", "tests/../forbidden-visual.ply")
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("outside the repository", proc.stderr)
        self.assertEqual(list(ROOT.rglob("*.ply")), [])
