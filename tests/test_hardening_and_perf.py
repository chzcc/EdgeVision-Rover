"""Synthetic regression tests for A5 geometry, association and hot paths."""

import json
import math
import subprocess
import sys
import unittest
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from rover_memory.chinese_parser import ParsedInstruction, parse_instruction
from rover_memory.fusion import DetectionObservation, FusionConfig, MultiViewInstanceFusion
from rover_memory.store import SemanticMapStore
from rover_memory.types import KeyframePose, ObjectInstance, Pose3D, QueryRequest, QueryStatus
from rover_perception.geometry import (
    CameraIntrinsics, interpolate_pose, lookup_keyframe_pose_at_stamp, normalize_quaternion,
    optical_to_base_link_pose, pose_to_matrix, transform_point, transform_points_batch,
)
from rover_perception.pointcloud import ColoredPoint3D, KeyframePointCloudStore

IDENTITY = Pose3D((0, 0, 0), (0, 0, 0, 1))


class InstructionTests(unittest.TestCase):
    def test_round_b_synonyms(self):
        expected = ParsedInstruction("背包", "红色", "椅子", ("capture", "return_home"))
        for text in (
            "帮我找一下在椅子边上的红书包，拍张照然后回到起点",
            "麻烦帮忙去找一个座椅附近的红色背包，拍个照接着回起点",
            "请找那个靠近椅子的红色双肩包，靠近拍照并且返回起点",
            "搜索一只椅子旁红背包，拍照再回去。",
            "帮忙寻找这个在椅子旁边的红书包，capture并return_home",
        ):
            with self.subTest(text=text):
                self.assertEqual(parse_instruction(text), expected)

    def test_no_partial_parse(self):
        for text in ("找很大的背包", "麻烦找一下手机", "找在椅子后面的红书包", "背包，打开门",
                     "背包拍张照接着拿起来", "背包，拍照然后", "背包返回起点以后"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                parse_instruction(text)


class PoseTests(unittest.TestCase):
    def test_matrix_and_batch(self):
        points = [(1.1, -2, 0.3), (-3, 4.5, -1), (0, 0, 0)]
        pose = Pose3D((2, -3, 5), normalize_quaternion((2, 3, -4, 1)))
        *rows, translation = pose_to_matrix(pose)
        self.assertEqual(translation, pose.xyz_m)
        batch = transform_points_batch(points, pose)
        self.assertEqual(len(batch), len(points))
        for point, actual in zip(points, batch):
            expected = transform_point(point, pose)
            matrix = tuple(sum(x * y for x, y in zip(row, point)) + offset
                           for row, offset in zip(rows, translation))
            self.assertLess(math.dist(matrix, expected), 1e-12)
            self.assertLess(math.dist(actual, expected), 1e-12)

    def test_slerp_short_arc_and_nlerp(self):
        for sign in (-1, 1):
            end = Pose3D((2, 4, 6), (0, 0, sign * math.sin(1), sign * math.cos(1)))
            mid = interpolate_pose(IDENTITY, 0, end, 4, 2)
            self.assertEqual(mid.xyz_m, (1, 2, 3))
            self.assertLess(math.dist(mid.xyzw, (0, 0, math.sin(0.5), math.cos(0.5))), 1e-12)
            quarter = interpolate_pose(IDENTITY, 0, end, 4, 1)
            self.assertAlmostEqual(quarter.xyzw[2], math.sin(0.25), places=12)
        close = Pose3D((0, 0, 0), (math.sin(0.01), 0, 0, math.cos(0.01)))
        expected = normalize_quaternion((math.sin(0.01), 0, 0, 3 + math.cos(0.01)))
        self.assertLess(math.dist(interpolate_pose(IDENTITY, 0, close, 4, 1).xyzw, expected), 1e-12)
        almost_unit = Pose3D((0, 0, 0), (0, 0, 0, 1.0000001))
        self.assertEqual(interpolate_pose(almost_unit, 3, close, 3, 3), IDENTITY)

    def test_invalid_stamps_and_windows(self):
        for a, b, t in ((1, 3, 0), (1, 3, 4), (3, 1, 2), (False, 3, 1), (0, 3.0, 1), (0, 3, 1.5)):
            with self.assertRaises(ValueError):
                interpolate_pose(IDENTITY, a, IDENTITY, b, t)
        for window in (-1, math.inf, math.nan):
            with self.assertRaises(ValueError):
                lookup_keyframe_pose_at_stamp({}, 0, max_dt_ms=window)
        with self.assertRaises(ValueError):
            lookup_keyframe_pose_at_stamp({}, True)

    def test_keyframe_lookup(self):
        left = KeyframePose("m", 3, "a", 0, IDENTITY, "cal")
        right = KeyframePose("m", 2, "b", 40_000_000, replace(IDENTITY, xyz_m=(2, 0, 0)), "cal")
        frames = {"z": replace(left, keyframe_id="z"), "b": right, "a": left}
        self.assertIs(lookup_keyframe_pose_at_stamp(frames, 0, max_dt_ms=0), left)
        self.assertEqual(lookup_keyframe_pose_at_stamp(frames, 20_000_000), KeyframePose(
            "m", 3, "interp-20000000", 20_000_000, replace(IDENTITY, xyz_m=(1, 0, 0)), "cal"))
        for stamp in (-1, 19_999_999, 20_000_001, 40_000_001):
            self.assertIsNone(lookup_keyframe_pose_at_stamp(frames, stamp))
        for other in (replace(right, map_id="n"), replace(right, calibration_id="other")):
            self.assertIsNone(lookup_keyframe_pose_at_stamp({"a": left, "b": other}, 20_000_000))


class FusionHardeningTests(unittest.TestCase):
    def setUp(self):
        self.store = SemanticMapStore("m")
        self.store.ingest_keyframe_pose(KeyframePose("m", 0, "k", 1, IDENTITY, "cal"))
        self.fusion = MultiViewInstanceFusion()

    def add(self, z, vector=None, confidence=1):
        point = (0, 0, z)
        obs = DetectionObservation(f"obs-{z}", "k", 1, "背包", None, point, point, confidence, vector)
        return self.fusion.ingest_observation(self.store, obs)

    def test_spike_and_reprojection(self):
        for z in (0.99, 1, 1.01, 1.45):
            key, _ = self.add(z)
        self.assertEqual(len(self.fusion.observations_by_instance[key]), 4)
        self.assertLess(math.dist(self.store.objects[key].xyz_m, (0, 0, 1)), 0.05)
        self.store.ingest_keyframe_pose(KeyframePose(
            "m", 1, "k", 1, replace(IDENTITY, xyz_m=(0, 0, 1)), "cal"))
        self.fusion.reproject_instances(self.store)
        self.assertAlmostEqual(self.store.objects[key].xyz_m[2], 2)

    def test_outlier_config_and_empty_inlier_fallback(self):
        for invalid in (-0.1, math.nan, math.inf, True):
            with self.assertRaises(ValueError):
                FusionConfig(outlier_distance_m=invalid)
        for limit in (None, 0):
            self.store = SemanticMapStore("m")
            self.fusion = MultiViewInstanceFusion(FusionConfig(outlier_distance_m=limit))
            for z in (1, 1.1, 1.2, 1.4):
                key, _ = self.add(z, confidence=0.5 if z == 1 else 1)
            self.assertAlmostEqual(self.store.objects[key].xyz_m[2], 4.2 / 3.5)

    def test_large_finite_descriptors_preserve_the_mean_direction(self):
        key, _ = self.add(1, (1e308, 0))
        self.assertEqual(self.add(1.01, (1e308, 0)), (key, False))
        self.assertEqual(self.add(1.02, (5e307, 5e307)), (key, False))
        expected = (5 / math.sqrt(26), 1 / math.sqrt(26))
        self.assertLess(math.dist(self.fusion.prototype_embeddings[key], expected), 1e-12)

    def test_prototype_resists_noise_and_resets(self):
        key, _ = self.add(1, (1, 0))
        # The last vector scores 0.352 against the noisy view and >0.8 against the mean.
        for z, vector in ((1.01, (1, 0)), (1.02, (0.6, 0.8)), (1.03, (0.96, -0.28))):
            self.assertEqual(self.add(z, vector), (key, False))
        expected = (3.56, 0.52)
        prototype = tuple(v / math.hypot(*expected) for v in expected)
        self.fusion.reproject_instances(self.store)
        self.assertLess(math.dist(self.fusion.prototype_embeddings[key], prototype), 1e-12)
        self.assertTrue(self.add(1, (1, 0, 0))[1])
        self.store.reset_map("n")
        self.add(1)
        self.assertEqual(self.fusion.prototype_embeddings, {})


def reference_cloud(cloud, store, size):
    groups = {}
    for key, samples in cloud.local_points_by_keyframe.items():
        for point, rgb in samples:
            xyz = transform_point(point, store.keyframes[key].camera_to_map)
            index = tuple(math.floor(value / size) for value in xyz)
            groups.setdefault(index, []).append(ColoredPoint3D(xyz, rgb, key))
    result = []
    for index in sorted(groups):
        group = groups[index]
        xyz = tuple(math.fsum(axis) / len(group) for axis in zip(*(p.xyz_m for p in group)))
        rgb = tuple(math.floor(sum(ch) / len(group) + 0.5) for ch in zip(*(p.rgb for p in group)))
        result.append(ColoredPoint3D(xyz, rgb, min(p.keyframe_id for p in group)))
    return result


class PointCloudTests(unittest.TestCase):
    def setUp(self):
        self.store = SemanticMapStore("m")
        self.cloud = KeyframePointCloudStore()
        self.camera = CameraIntrinsics(10, 10, 10, 10, 20, 20, 0.001, 0.2, 5, "cal")
        self.store.ingest_keyframe_pose(KeyframePose("m", 0, "z", 0, IDENTITY, "cal"))

    def add(self, samples, key="z"):
        return self.cloud.add_registered_rgbd_samples(
            self.store, key, samples, self.camera, 0, 0, aligned=True)

    def test_voxel_equivalence_including_rotated_faces(self):
        for key, pose, channel in (
            ("z", IDENTITY, 10), ("a", IDENTITY, 11),
            ("c", optical_to_base_link_pose(), 20),
            ("b", Pose3D((-1, 2, 0), normalize_quaternion((1, 2, 3, 4))), 30),
        ):
            self.store.ingest_keyframe_pose(KeyframePose("m", 0, key, 0, pose, "cal"))
            self.add([(u, v, 1000, (channel, u, v)) for u in range(20) for v in range(20)], key)
        for size in (0.05, 0.32):
            expected = reference_cloud(self.cloud, self.store, size)
            actual = self.cloud.build_map_cloud(self.store, voxel_size_m=size)
            self.assertEqual(len(actual), len(expected))
            for point, ref in zip(actual, expected):
                self.assertEqual((point.rgb, point.keyframe_id), (ref.rgb, ref.keyframe_id))
                self.assertLess(math.dist(point.xyz_m, ref.xyz_m), 1e-12)

    def test_dense_voxel_precision(self):
        self.add([(10, 10, 4100, (1, 2, 3))] * 50_000)
        point, = self.cloud.build_map_cloud(self.store)
        self.assertLess(math.dist(point.xyz_m, (0, 0, 4.1)), 1e-12)

    def test_rgb_pixel_and_unit_gates(self):
        good = (0, 0, 200, [0, 255, 1])
        for rgb in ((True, 0, 1), (0, -1, 2), (0, 0, 256), (1, 2), (1.0, 2, 3)):
            with self.assertRaisesRegex(ValueError, "RGB"):
                self.add([good, (0, 0, 0, rgb)])
        for u, v in ((-1, 0), (0, 20), (20, 0), (0, math.nan)):
            with self.assertRaisesRegex(ValueError, "pixel"):
                self.add([good, (u, v, 200, good[3])])
        self.assertFalse(self.cloud.local_points_by_keyframe)
        self.assertEqual(self.add([(20, 0, raw, good[3]) for raw in (1.5, 199, 5001, math.nan)]), 0)
        self.assertEqual(self.add([good, (19, 19, 5000, good[3])]), 2)
        self.assertEqual([p[0][2] for p in self.cloud.local_points_by_keyframe["z"]], [0.2, 5])
        self.camera = replace(self.camera, depth_scale_m_per_unit=1)
        self.assertEqual(self.add([(10, 10, 1000, good[3])]), 0)


class QueryTests(unittest.TestCase):
    def test_rounded_radius_is_inclusive(self):
        store = SemanticMapStore("m")
        store.upsert_object(ObjectInstance("a", "背包", None, (0, 0, 0)))
        store.upsert_object(ObjectInstance("b", "椅子", None, (5, 1, 0)))
        req = QueryRequest("m", 0, "背包", near="椅子", near_m=math.hypot(5, 1))
        self.assertEqual(store.query_objects(req).status, QueryStatus.CANDIDATE)
        smaller = replace(req, near_m=math.nextafter(req.near_m, 0))
        self.assertEqual(store.query_objects(smaller).status, QueryStatus.UNKNOWN)

    def test_same_category_zero_radius_and_order(self):
        store = SemanticMapStore("m")
        for key, x in (("z", 0), ("b", 0), ("a", 0), ("c", 1)):
            store.upsert_object(ObjectInstance(key, "椅子", None, (x, 0, ord(key))))
        req = QueryRequest("m", 0, "椅子", near="椅子", near_m=0)
        response = store.query_objects(req)
        self.assertEqual(response.candidate_ids, ["a", "b", "z"])
        self.assertEqual(response.candidates["b"].reference_ids, ("a", "z"))
        self.assertEqual(store.query_objects(replace(req, near="背包")).status, QueryStatus.UNKNOWN)
        boundary = store.query_objects(replace(req, near_m=1))
        self.assertEqual(boundary.candidates["c"].reference_ids, ("a", "b", "z"))


class BenchmarkTests(unittest.TestCase):
    def test_quick_json(self):
        result = subprocess.run(
            [sys.executable, "tools/bench_a_side_hotpath.py", "--quick", "--json"],
            cwd=ROOT, capture_output=True, encoding="utf-8", check=False,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        report = json.loads(result.stdout)
        self.assertEqual(report["label"], "[SYNTHETIC BENCHMARK / 单进程离线性能基准，非 Jetson 实测]")
        self.assertEqual(report["query_objects"], 30)
        metrics = report["metrics"]
        self.assertEqual({key: row["count"] for key, row in metrics.items()}, {
            "pc_ingest": 2000, "pc_build": 2000, "fusion": 120, "fusion_reproject": 40, "query": 60,
        })
        self.assertEqual(metrics["fusion"]["result_count"], 12)
        self.assertEqual(metrics["fusion_reproject"]["result_count"], 40)
        for row in metrics.values():
            for field in ("elapsed_ms", "throughput_per_s", "peak_mib", "result_count"):
                self.assertTrue(math.isfinite(row[field]))
                self.assertGreater(row[field], 0)


if __name__ == "__main__":
    unittest.main()
