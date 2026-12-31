"""Synthetic colored point clouds and S01 calibration summaries."""

import json
import subprocess
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]

from rover_memory.store import SemanticMapStore
from rover_memory.types import KeyframePose, Pose3D
from rover_perception.geometry import CameraIntrinsics
from rover_perception.pointcloud import ColoredPoint3D, KeyframePointCloudStore, write_ascii_ply
from tools.check_hp60c_calibration import evaluate_hp60c_capture


class PointCloudTests(unittest.TestCase):
    def setUp(self):
        self.store = SemanticMapStore("map-a")
        self.cloud = KeyframePointCloudStore()
        self.pose = Pose3D((0, 0, 0), (0, 0, 0, 1))
        self.intrinsics = CameraIntrinsics(10, 10, 10, 10, 20, 20, 0.001, 0.2, 5, "calib")
        self.frame = KeyframePose("map-a", 0, "frame-z", 100_000_000, self.pose, "calib")
        self.store.ingest_keyframe_pose(self.frame)

    def add(self, samples, *, keyframe_id="frame-z", aligned=True):
        return self.cloud.add_registered_rgbd_samples(
            self.store, keyframe_id, samples, self.intrinsics, self.frame.stamp_ns, self.frame.stamp_ns,
            aligned=aligned,
        )

    def test_registration_and_capture_gates(self):
        for unregistered in (False, 1):
            with self.subTest(aligned=unregistered), self.assertRaisesRegex(ValueError, "registered"):
                self.add([], aligned=unregistered)

        def add_for_capture(store, keyframe_id, intrinsics, rgb_stamp, depth_stamp):
            self.cloud.add_registered_rgbd_samples(
                store, keyframe_id, [], intrinsics, rgb_stamp, depth_stamp, aligned=True,
            )

        stamp = self.frame.stamp_ns
        for store, key, camera, rgb, depth, message in (
            (self.store, "frame-z", self.intrinsics, stamp, stamp + 33_000_001, "out of sync"),
            (SemanticMapStore(), "frame-z", self.intrinsics, stamp, stamp, "no map session"),
            (self.store, "missing", self.intrinsics, stamp, stamp, "capture time"),
            (self.store, "frame-z", self.intrinsics, stamp + 1, stamp, "capture time"),
            (self.store, "frame-z", replace(self.intrinsics, calibration_id="other"), stamp, stamp, "calibration"),
        ):
            with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                add_for_capture(store, key, camera, rgb, depth)

    def test_invalid_depths_filtered_and_bad_rgb_rejects_whole_batch(self):
        good = (10, 10, 1000, (20, 30, 40))
        for rgb in ((-1, 0, 0), (0, 0, 256), (True, 0, 0), (0, 0), (1.0, 2, 3)):
            with self.subTest(rgb=rgb), self.assertRaisesRegex(ValueError, "RGB"):
                self.add([good, (10, 10, 0, rgb)])
        self.assertEqual(self.cloud.build_map_cloud(self.store), [])
        invalid = [(10, 10, raw, (0, 0, 0)) for raw in (0, -1, 5001, float("nan"), float("inf"))]
        self.assertEqual(self.add([*invalid, good]), 1)
        self.assertEqual(self.cloud.build_map_cloud(self.store), [ColoredPoint3D((0, 0, 1), (20, 30, 40), "frame-z")])

    def test_voxels_sort_negative_indices_and_average_with_stable_source(self):
        self.store.ingest_keyframe_pose(replace(self.frame, keyframe_id="frame-a"))
        self.add([(11, 10, 1000, (11, 21, 31)), (9, 10, 1000, (9, 8, 7))])
        self.add([(12, 10, 1000, (10, 20, 30))], keyframe_id="frame-a")
        points = self.cloud.build_map_cloud(self.store, voxel_size_m=0.25)
        self.assertEqual(points[0], ColoredPoint3D((-0.1, 0, 1), (9, 8, 7), "frame-z"))
        self.assertEqual(len(points), 2)
        self.assertAlmostEqual(points[1].xyz_m[0], 0.15)
        self.assertEqual(points[1].xyz_m[1:], (0, 1))
        self.assertEqual(points[1].rgb, (11, 21, 31))
        self.assertEqual(points[1].keyframe_id, "frame-a")
        for size in (0, -1, float("inf"), float("nan")):
            with self.subTest(size=size), self.assertRaisesRegex(ValueError, "voxel_size_m"):
                self.cloud.build_map_cloud(self.store, voxel_size_m=size)

    def test_latest_pose_projects_local_points_and_reset_discards_old_cloud(self):
        self.add([(15, 10, 1000, (1, 2, 3))])
        self.assertEqual(self.cloud.build_map_cloud(self.store)[0].xyz_m, (0.5, 0, 1))
        self.store.ingest_keyframe_pose(replace(
            self.frame, revision=1, camera_to_map=Pose3D((1, 2, 3), (0, 0, 1, 0)),
        ))
        self.assertEqual(self.cloud.build_map_cloud(self.store)[0].xyz_m, (0.5, 2, 4))

        self.store.reset_map("map-b")
        with self.assertRaisesRegex(ValueError, "^STALE_MAP$"):
            self.cloud.build_map_cloud(self.store)
        self.store.ingest_keyframe_pose(replace(self.frame, map_id="map-b", keyframe_id="frame-new"))
        self.add([(10, 10, 2000, (5, 6, 7))], keyframe_id="frame-new")
        self.assertEqual(set(self.cloud.local_points_by_keyframe), {"frame-new"})
        self.assertEqual(self.cloud.build_map_cloud(self.store), [ColoredPoint3D((0, 0, 2), (5, 6, 7), "frame-new")])
        self.store.keyframes.clear()
        with self.assertRaisesRegex(ValueError, "missing keyframe"):
            self.cloud.build_map_cloud(self.store)

    def test_ascii_ply_header_and_vertices(self):
        points = [ColoredPoint3D((-0.125, 0, 1.25), (11, 22, 33), "frame-a"),
                  ColoredPoint3D((0.5, 2, 3), (255, 0, 100), "frame-z")]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "cloud.ply"
            self.assertEqual(write_ascii_ply(points, path), 2)
            lines = path.read_text(encoding="ascii").splitlines()
        self.assertEqual(lines, [
            "ply", "format ascii 1.0", "element vertex 2", "property float x", "property float y",
            "property float z", "property uchar red", "property uchar green", "property uchar blue",
            "end_header", "-0.125 0 1.25 11 22 33", "0.5 2 3 255 0 100",
        ])


def s01_capture():
    return {
        "calibration_id": "synthetic-s01", "depth_scale_m_per_unit": 0.001,
        "min_depth_m": 0.2, "max_depth_m": 5.0,
        "plane_trials": [{"true_distance_m": mm / 1000, "raw_depth_samples": [mm - 10, mm + 20, 0]}
                         for mm in (800, 1500, 2500)],
        "edge_alignment_pairs": [{"rgb_uv": [20, 20], "depth_uv": [20, 21]},
                                 {"rgb_uv": [40, 40], "depth_uv": [42, 40]}],
        "frame_pair_stamps_ns": [[100_000_000, 100_000_000], [200_000_000, 220_000_000],
                                 [400_000_000, 367_000_000]],
    }


class CalibrationTests(unittest.TestCase):
    def test_s01_metrics_and_inclusive_limits(self):
        report = evaluate_hp60c_capture(s01_capture())
        self.assertIs(report["recommended_depth_registered"], True)
        self.assertIs(report["depth_unit_mismatch_suspected"], False)
        self.assertEqual([t["true_distance_m"] for t in report["plane_trials"]], [0.8, 1.5, 2.5])
        for trial in report["plane_trials"]:
            self.assertEqual((trial["sample_count"], trial["valid_count"]), (3, 2))
            self.assertAlmostEqual(trial["invalid_ratio"], 1 / 3)
            self.assertAlmostEqual(trial["mean_error_m"], 0.015)
            self.assertAlmostEqual(trial["signed_bias_m"], 0.005)
            self.assertAlmostEqual(trial["max_error_m"], 0.02)
        self.assertEqual(report["edge_alignment"], {"mean_offset_px": 1.5, "max_offset_px": 2})
        sync = report["frame_sync"]
        self.assertAlmostEqual(sync["mean_skew_ms"], 53 / 3)
        self.assertAlmostEqual(sync["p95_skew_ms"], 31.7)
        self.assertEqual((sync["max_skew_ms"], sync["out_of_sync_count"]), (33, 0))

    def test_thousandfold_unit_mismatch_in_both_directions(self):
        for scale in (1, 0.000001):
            data = s01_capture()
            data["depth_scale_m_per_unit"] = scale
            with self.subTest(scale=scale):
                report = evaluate_hp60c_capture(data)
                self.assertIs(report["depth_unit_mismatch_suspected"], True)
                self.assertIs(report["recommended_depth_registered"], False)
                self.assertEqual([t["valid_count"] for t in report["plane_trials"]], [0, 0, 0])

    def test_missing_inputs_and_failed_measurements_block_registration(self):
        for field in ("plane_trials", "edge_alignment_pairs", "frame_pair_stamps_ns"):
            data = s01_capture()
            data[field] = []
            with self.subTest(field=field):
                self.assertIs(evaluate_hp60c_capture(data)["recommended_depth_registered"], False)

        data = s01_capture()
        data["plane_trials"][0]["raw_depth_samples"] = [0]
        self.assertIs(evaluate_hp60c_capture(data)["recommended_depth_registered"], False)
        data = s01_capture()
        data["plane_trials"][0]["raw_depth_samples"] = [900]
        self.assertIs(evaluate_hp60c_capture(data)["recommended_depth_registered"], False)
        data = s01_capture()
        data["edge_alignment_pairs"][0]["depth_uv"] = [22, 22]
        self.assertIs(evaluate_hp60c_capture(data)["recommended_depth_registered"], False)
        data = s01_capture()
        data["frame_pair_stamps_ns"][0][1] += 34_000_000
        report = evaluate_hp60c_capture(data)
        self.assertEqual(report["frame_sync"]["out_of_sync_count"], 1)
        self.assertIs(report["recommended_depth_registered"], False)

    def test_privacy_rejects_nested_paths_and_sensitive_suffixes(self):
        for text in ("/".join(("", "home", "sample")), "/".join(("", "Users", "sample")),
                     "\\".join(("C:", "Users", "sample")), "fixture.PEM", "fixture.key"):
            data = s01_capture()
            data["metadata"] = [{text: "sanitized"}]
            with self.subTest(text=text), self.assertRaisesRegex(ValueError, "private path or sensitive"):
                evaluate_hp60c_capture(data)

    def test_cli_exit_codes_and_json(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture.json"

            def run_capture(data):
                path.write_text(json.dumps(data), encoding="utf-8")
                return subprocess.run(
                    [sys.executable, "tools/check_hp60c_calibration.py", str(path), "--json"],
                    cwd=ROOT, capture_output=True, encoding="utf-8", check=False,
                )

            data = s01_capture()
            success = run_capture(data)
            self.assertEqual(success.returncode, 0, success.stderr)
            self.assertIn("[SYNTHETIC", success.stdout)
            self.assertIs(json.loads(success.stdout)["recommended_depth_registered"], True)
            data["depth_scale_m_per_unit"] = 1
            blocked = run_capture(data)
            self.assertEqual(blocked.returncode, 1, blocked.stderr)
            self.assertIs(json.loads(blocked.stdout)["depth_unit_mismatch_suspected"], True)
            data["metadata"] = "fixture.key"
            rejected = run_capture(data)
            self.assertEqual(rejected.returncode, 1)
            self.assertIn("private path or sensitive", rejected.stderr)
            self.assertNotIn("fixture.key", rejected.stderr)
