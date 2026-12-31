"""Synthetic entry-point checks for the combined perception pipeline."""

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from rover_memory.types import KeyframePose, Pose3D, QueryStatus, VerifyRequest, VerifyStatus
from rover_perception.geometry import CameraIntrinsics
from rover_perception.pipeline import RoverPerceptionPipeline


class PipelineTests(unittest.TestCase):
    def setUp(self):
        self.pipeline = RoverPerceptionPipeline()
        self.pipeline.reset_map("synthetic")
        self.intrinsics = CameraIntrinsics(8, 8, 10, 10, 20, 20, 0.001, 0.2, 5, "calib")
        self.stamp = 100_000_000
        self.pipeline.ingest_keyframe_pose(KeyframePose(
            "synthetic", 0, "rtabmap-1", self.stamp, Pose3D((0, 0, 0), (0, 0, 0, 1)), "calib",
        ))
        self.center_sample = (10, 10, 1000, (200, 0, 0))
        self.bag = {"id": "bag", "class_name": "backpack", "score": 0.9, "bbox2d": {"center": [10, 10]}}

    def test_default_config_blocks_both_unregistered_inputs(self):
        self.assertIs(self.pipeline.config.depth_registered, False)
        with self.assertRaisesRegex(ValueError, "registered"):
            self.pipeline.ingest_yolo_detections(
                [self.bag], "rtabmap-1", self.intrinsics, self.stamp, self.stamp, raw_depths=[1000],
            )
        with self.assertRaisesRegex(ValueError, "registered"):
            self.pipeline.ingest_rgbd_cloud_samples(
                "rtabmap-1", [self.center_sample], self.intrinsics, self.stamp, self.stamp,
            )
        self.assertEqual(self.pipeline.build_snapshot()["objects"], [])
        self.assertEqual(self.pipeline.build_snapshot()["point_count"], 0)

    def test_loop_closure_query_rerank_and_fresh_frame_verification(self):
        p = self.pipeline
        chair = {"id": "chair", "class_name": "chair", "score": 0.9, "bbox3d": {"center": [0.5, 0, 1]}}
        other = {"id": "other", "class_name": "backpack", "score": 0.9, "bbox3d": {"center": [2, 0, 1]}}
        ingested = p.ingest_yolo_detections(
            [self.bag, chair, other], "rtabmap-1", self.intrinsics, self.stamp, self.stamp,
            raw_depths=[1000, None, None], colors=["红色", None, "红色"],
            embeddings=[(1, 0), None, (0, 1)], evidence_id="synthetic-detection", aligned=True,
        )
        bag_id, chair_id, other_id = [instance_id for instance_id, _ in ingested]
        self.assertTrue(all(created for _, created in ingested))
        self.assertEqual(p.ingest_rgbd_cloud_samples(
            "rtabmap-1", [self.center_sample], self.intrinsics, self.stamp, self.stamp, aligned=True,
        ), 1)

        stamp2 = self.stamp + 50_000_000
        p.ingest_keyframe_pose(KeyframePose(
            "synthetic", 0, "rtabmap-2", stamp2, Pose3D((0.25, 0, 0), (0, 0, 0, 1)), "calib",
        ))
        self.assertEqual(p.ingest_yolo_detections(
            [self.bag], "rtabmap-2", self.intrinsics, stamp2, stamp2, raw_depths=[1000], aligned=True,
        ), [(bag_id, False)])
        p.ingest_rgbd_cloud_samples("rtabmap-2", [self.center_sample], self.intrinsics, stamp2, stamp2, aligned=True)
        before = p.build_snapshot()
        self.assertEqual(before["objects"][0]["xyz_m"], (0.125, 0, 1))
        self.assertEqual([point.xyz_m for point in before["points"]], [(0, 0, 1), (0.25, 0, 1)])

        graph = {"poses_id": [1], "stamps_ns": [self.stamp],
                 "poses": [{"position": [0.5, 0, 0], "orientation": [0, 0, 0, 1]}]}
        self.assertEqual(p.ingest_rtabmap_graph(graph, 1, "calib"), 3)
        after = p.build_snapshot()
        self.assertEqual((after["map_id"], after["revision"], after["point_count"]), ("synthetic", 1, 2))
        self.assertAlmostEqual(after["objects"][0]["xyz_m"][0], 0.375)
        self.assertEqual([point.xyz_m for point in after["points"]], [(0.25, 0, 1), (0.5, 0, 1)])
        with self.assertRaisesRegex(ValueError, "STALE_MAP"):
            p.ingest_rtabmap_graph(graph, 0, "calib")
        self.assertEqual(p.build_snapshot(), after)

        query_args = {"text_embedding": (1, 0), "instance_embeddings": {bag_id: (1, 0), other_id: (0, 1)}}
        command = "找到椅子旁边的红色背包，靠近拍照后返回"
        result = p.query_chinese(command, **query_args)
        self.assertEqual(result["parsed"].actions, ("capture", "return_home"))
        self.assertEqual(result["query"].status, QueryStatus.CANDIDATE)
        self.assertEqual(result["query"].candidates[bag_id].reference_ids, (chair_id,))
        self.assertEqual(result["rerank"].scores, {bag_id: 1})
        ambiguous = p.query_chinese("找红色背包", **query_args)
        self.assertEqual(ambiguous["query"].status, QueryStatus.AMBIGUOUS)
        self.assertEqual(ambiguous["rerank"].status, QueryStatus.AMBIGUOUS)
        self.assertEqual(ambiguous["rerank"].ranked_ids, [bag_id, other_id])
        unknown = p.query_chinese("找蓝色背包", **query_args)
        self.assertEqual((unknown["query"].status, unknown["rerank"].status), (QueryStatus.UNKNOWN,) * 2)
        stale = p.query_chinese(command, revision=0, **query_args)
        self.assertEqual((stale["query"].status, stale["rerank"].status), (QueryStatus.STALE_MAP,) * 2)

        settled = 200_000_000
        stale_req = VerifyRequest("synthetic", 0, bag_id, settled)
        self.assertEqual(p.verify(stale_req, settled + 1, True, True, "stale").status, VerifyStatus.STALE_MAP)
        req = VerifyRequest("synthetic", 1, bag_id, settled)
        at_boundary = p.verify(req, settled, True, True, "old")
        self.assertEqual((at_boundary.status, at_boundary.reason), (VerifyStatus.INSUFFICIENT, "STALE_FRAME_BEFORE_SETTLED"))
        self.assertEqual(p.build_snapshot()["objects"][0]["last_evidence_id"], "synthetic-detection")
        self.assertEqual(p.verify(req, settled + 1, True, True, "fresh").status, VerifyStatus.CONFIRMED)
        self.assertEqual(p.build_snapshot()["objects"][0]["last_evidence_id"], "fresh")

        p.reset_map("synthetic-next")
        self.assertEqual(p.build_snapshot()["point_count"], 0)
        self.assertEqual(p.build_snapshot()["objects"], [])
        self.assertEqual(p.query_chinese(command, map_id="synthetic")["query"].status, QueryStatus.STALE_MAP)


class PipelineCLITests(unittest.TestCase):
    def run_cli(self, *args):
        return subprocess.run([sys.executable, "tools/run_offline_pipeline.py", *args], cwd=ROOT,
                              capture_output=True, encoding="utf-8", check=False)

    def test_demo_ply_and_json_leave_no_repository_artifacts(self):
        before = set(ROOT.rglob("*.ply"))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "demo.ply"
            text_result = self.run_cli("--demo", "--out-ply", str(path))
            self.assertEqual(text_result.returncode, 0, text_result.stderr)
            self.assertIn("[SYNTHETIC / 离线合成输入，非实车结果]", text_result.stdout)
            self.assertIn("loop_closure=0->1", text_result.stdout)
            self.assertIn("verify=CONFIRMED", text_result.stdout)
            header, vertices = path.read_text(encoding="ascii").split("end_header\n")
            self.assertTrue(header.startswith("ply\nformat ascii 1.0\n"))
            self.assertIn("element vertex 2\n", header)
            self.assertEqual(len(vertices.splitlines()), 2)
            self.assertTrue(all(len(line.split()) == 6 for line in vertices.splitlines()))

        json_result = self.run_cli("--demo", "--json")
        self.assertEqual(json_result.returncode, 0, json_result.stderr)
        result = json.loads(json_result.stdout)
        self.assertIn("[SYNTHETIC", result["label"])
        self.assertEqual(result["revision"], 1)
        self.assertEqual(result["point_count"], 2)
        self.assertEqual(result["query"]["status"], "CANDIDATE")
        self.assertEqual(result["rerank"]["ranked_ids"], result["query"]["candidate_ids"])
        self.assertEqual(result["verify"]["status"], "CONFIRMED")
        self.assertEqual(set(ROOT.rglob("*.ply")), before)

    def test_input_bundle_and_recursive_privacy_guard(self):
        bundle = {
            "map_id": "synthetic-input",
            "intrinsics": {"fx": 10, "fy": 10, "cx": 10, "cy": 10, "width": 20, "height": 20,
                           "depth_scale_m_per_unit": 0.001, "min_depth_m": 0.2, "max_depth_m": 5,
                           "calibration_id": "synthetic"},
            "keyframes": [{"keyframe_id": "rtabmap-1", "stamp_ns": 100_000_000, "depth_stamp_ns": 100_000_000,
                           "camera_to_map": {"xyz_m": [0, 0, 0], "xyzw": [0, 0, 0, 1]},
                           "samples": [[10, 10, 1000, [1, 2, 3]]], "aligned": True}],
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bundle.json"
            path.write_text(json.dumps(bundle), encoding="utf-8")
            success = self.run_cli("--input", str(path), "--json")
            self.assertEqual(success.returncode, 0, success.stderr)
            self.assertEqual(json.loads(success.stdout)["points"],
                             [{"xyz_m": [0, 0, 1], "rgb": [1, 2, 3], "keyframe_id": "rtabmap-1"}])
            for value in ("embedded " + "/".join(("", "Users", "sample")), "fixture.pem"):
                bundle["extra"] = [{"nested": value}]
                path.write_text(json.dumps(bundle), encoding="utf-8")
                with self.subTest(value=value):
                    rejected = self.run_cli("--input", str(path))
                    self.assertEqual(rejected.returncode, 1)
                    self.assertIn("private path or sensitive", rejected.stderr)
                    self.assertNotIn(value, rejected.stderr)

    def test_cli_rejects_ply_inside_repository(self):
        result = self.run_cli("--demo", "--out-ply", "a4-should-not-exist.ply")
        self.assertEqual(result.returncode, 1)
        self.assertIn("--out-ply must be outside the repository", result.stderr)
        self.assertFalse((ROOT / "a4-should-not-exist.ply").exists())
