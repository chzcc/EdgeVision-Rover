"""Synthetic geometry, search, inference comparison and CLI round trips."""

import csv
import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src"))

from rover_memory.fusion import MultiViewInstanceFusion
from rover_memory.types import Pose3D
from rover_perception.adapters import yolo_detection_to_observation
from rover_perception.geometry import CameraIntrinsics, pixel_to_camera_optical, transform_point
from rover_perception.sim_rgbd import (
    DriftProfile, NoiseProfile, evaluate_distance_tiers, project_world_to_pixel,
    run_loop_closure_drift_experiment, run_multilayout_simulation,
)
from tools.compare_inference_baseline import compare_runs
from tools.score_trials import score_rows

CAMERA = CameraIntrinsics(400, 410, 320, 240, 640, 480, 0.001, 0.2, 6, "sim-test")
CLEAN = NoiseProfile(0, 0, 0, 0, 0)
LABEL = "[SYNTHETIC SIMULATION / 合成仿真验证，非实车结果]"


def _cli(script, *args):
    result = subprocess.run([sys.executable, f"tools/{script}.py", *args], cwd=ROOT,
                            capture_output=True, text=True, encoding="utf-8")
    if result.returncode:
        raise AssertionError(f"exit {result.returncode}: {result.stderr}")
    return result.stdout


class SimulationTests(unittest.TestCase):
    def test_projection_round_trip_and_bounds(self):
        pose = Pose3D((2.5, -1.3, 0.4), tuple(n / math.sqrt(30) for n in (1, 2, -3, 4)))
        world = transform_point((0.25, -0.4, 2.1), pose)
        pixel = project_world_to_pixel(world, pose, CAMERA)
        optical = pixel_to_camera_optical(*pixel, CAMERA)
        self.assertLess(math.dist(world, transform_point(optical, pose)), 1e-9)
        identity = Pose3D((0, 0, 0), (0, 0, 0, 1))
        for point in ((0, 0, -1), (0, 0, 0.19), (0, 0, 6.01), (0.8, 0, 1),
                      (-0.81, 0, 1), (0, 1, 1), (0, -1, 1)):
            self.assertIsNone(project_world_to_pixel(point, identity, CAMERA))
        for z in (0.2, 6):
            self.assertEqual(project_world_to_pixel((0, 0, z), identity, CAMERA), (320, 240, z))

    def test_distance_tiers_and_invalid_depth(self):
        tiers = list(evaluate_distance_tiers(CAMERA).values())
        self.assertEqual([t["distance_m"] for t in tiers], [0.8, 1.5, 2.5])
        for tier in tiers:
            self.assertEqual((tier["sample_count"], tier["valid_count"]), (40, 40))
            self.assertLessEqual(tier["mean_error_m"], tier["max_error_m"])
        a, b, c = [t["mean_error_m"] for t in tiers]
        self.assertTrue(0 < a < b < c)
        quantized = evaluate_distance_tiers(CAMERA, (1.0004,), 1, noise=CLEAN)
        self.assertAlmostEqual(quantized["1.0004"]["mean_error_m"], 0.0004)
        for noise in (NoiseProfile(depth_dropout_prob=1), NoiseProfile(stamp_skew_ms_std=1e9)):
            for tier in evaluate_distance_tiers(CAMERA, noise=noise).values():
                self.assertEqual((tier["valid_count"], tier["invalid_ratio"]), (0, 1))
                self.assertIsNone(tier["mean_error_m"])
                self.assertIsNone(tier["max_error_m"])

    def test_loop_reprojects_unlabelled_observations(self):
        ingest = MultiViewInstanceFusion.ingest_observation
        with patch.object(MultiViewInstanceFusion, "ingest_observation",
                          autospec=True, side_effect=ingest) as calls:
            result = run_loop_closure_drift_experiment()
        self.assertEqual(calls.call_count, 4)
        self.assertTrue(all(call.args[2].truth_id is None for call in calls.call_args_list))
        before, after = result["before_loop"], result["after_loop"]
        self.assertGreater(after["revision"], before["revision"])
        self.assertEqual(before["single_frame"]["duplicate_count"], 2)
        fused = after["fusion"]
        self.assertEqual((fused["matched_truth_count"], fused["instance_count"]), (2, 2))
        self.assertEqual((fused["duplicate_count"], fused["wrong_merge_count"]), (0, 0))
        self.assertLess(fused["mean_position_error_m"], before["fusion"]["mean_position_error_m"])
        clean = run_loop_closure_drift_experiment(noise=CLEAN, drift=DriftProfile((0, 0, 0), 0))
        for phase in clean.values():
            self.assertLess(phase["fusion"]["mean_position_error_m"], 1e-9)

    def test_layouts_and_fresh_evidence(self):
        suite = run_multilayout_simulation()
        self.assertEqual(suite, run_multilayout_simulation(seed=42))
        self.assertEqual(len(suite.rows), 20)
        self.assertEqual(len({row["map_id"] for row in suite.rows}), 5)
        self.assertEqual(suite.scores, score_rows(suite.rows))
        self.assertEqual(suite.scores["target_present"]["correct"], 15)
        self.assertEqual(suite.scores["false_confirmations_d"], 0)
        header = (ROOT / "examples/trials.csv").read_text(encoding="utf-8").strip().split(",")
        for row in suite.rows:
            self.assertEqual(list(row), header)
            self.assertEqual(row["path_m"], "")
        for offset in range(0, 20, 4):
            group = suite.rows[offset:offset + 4]
            self.assertEqual([row["round"] for row in group], list("ABCD"))
            a, b, c, d = group
            self.assertIn("UNKNOWN -> CANDIDATE", a["notes"])
            self.assertNotIn("UNKNOWN", b["notes"])
            self.assertIn("STALE_FRAME_BEFORE_SETTLED -> INSUFFICIENT -> ACTIVE -> REJECTED"
                          " -> PENDING_RECHECK -> UNKNOWN -> CANDIDATE -> CONFIRMED", c["notes"])
            self.assertEqual(len({row["evidence_id"] for row in (a, b, c)} - {""}), 3)
            self.assertEqual(d["search_status"], "NOT_FOUND_IN_BUDGET")
            for key in ("confirmed_id", "truth_id", "time_to_confirm_s", "evidence_id"):
                self.assertEqual(d[key], "")
        dropped = run_multilayout_simulation(1, noise=NoiseProfile(depth_dropout_prob=1))
        self.assertEqual(dropped.scores["target_present"]["correct"], 0)

    def test_registered_detections_share_frame_stamps(self):
        with patch("rover_perception.sim_rgbd.yolo_detection_to_observation",
                   wraps=yolo_detection_to_observation) as detect:
            run_multilayout_simulation(1)
        stamps = {}
        for call in detect.call_args_list:
            _, frame, _, rgb, depth = call.args
            self.assertTrue(call.kwargs["aligned"])
            self.assertEqual(frame.stamp_ns, rgb)
            self.assertEqual(stamps.setdefault(frame, depth), depth)
        self.assertGreater(detect.call_count, len(stamps))

    def test_sim_cli_and_score_csv(self):
        self.assertIn(LABEL, _cli("run_sim_stress"))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trials.csv"
            report = json.loads(_cli("run_sim_stress", "--layouts", "2", "--seed", "9",
                                     "--out-csv", path, "--json"))
            self.assertEqual((report["label"], report["layout_count"], report["seed"]), (LABEL, 2, 9))
            self.assertEqual(len(report["rows"]), 8)
            with path.open(encoding="utf-8", newline="") as stream:
                self.assertEqual(list(csv.DictReader(stream)), report["rows"])
            scores = json.loads(_cli("score_trials", path, "--json"))
            scores.pop("label")
            self.assertEqual(scores, report["scores"])


def _box(x=0, category="bag"):
    return {"category": category, "bbox": [x, 0, x + 10, 10], "score": 0.9}


def _frame(i, *boxes, infer=8, age=15):
    consumed = (i + 1) * 100_000_000
    return {
        "frame_id": str(i), "consume_stamp_ns": consumed,
        "capture_stamp_ns": consumed - age * 1_000_000,
        "stage_ms": {"preprocess": 2, "infer": infer}, "detections": list(boxes),
    }


class BenchmarkTests(unittest.TestCase):
    def test_greedy_per_class_alignment_and_missing_frames(self):
        ref = [_frame(1, _box(), _box(2)), _frame(2, _box()), _frame(3), _frame(4, _box())]
        cand = [_frame(4, _box(2)), _frame(5), _frame(2, _box(category="chair")), _frame(1, _box(2))]
        report = compare_runs(ref, cand)
        self.assertEqual(report["mismatched_frame_ids"], ["1", "2", "3", "5"])
        self.assertEqual(report["matched_detections"], 2)
        self.assertEqual((report["reference_detections"], report["candidate_detections"]), (4, 3))
        self.assertAlmostEqual(report["mean_iou"], (1 + 8 / 12) / 2)
        self.assertEqual((report["agreement_rate"], report["agreement_delta"]), (0.5, -0.5))
        self.assertTrue(report["is_negative_result"])
        self.assertFalse(compare_runs(ref, cand, min_agreement=0.5)["is_negative_result"])
        self.assertEqual(compare_runs(ref, cand, iou_threshold=0.7)["matched_detections"], 1)
        extra = compare_runs([_frame(1, _box())], [_frame(1, _box(), _box())])
        self.assertEqual(extra["agreement_rate"], 0.5)
        self.assertIsNone(extra["memory_delta_mib"])

    def test_stages_age_fps_and_negative_slowdown(self):
        ref = [dict(_frame(0, _box()), peak_rss_mib=80, dropped_frames=1),
               dict(_frame(1, _box(), infer=28, age=45), peak_rss_mib=90, dropped_frames=2)]
        cand = [dict(_frame(i, _box(), age=12), peak_rss_mib=70) for i in (1, 0)]
        result = compare_runs(ref, cand)
        stats = result["reference"]
        self.assertEqual(stats["stages"]["infer"], {"p50_ms": 18, "p95_ms": 27})
        self.assertEqual(stats["end_to_end"], {"p50_ms": 20, "p95_ms": 29})
        self.assertEqual(stats["frame_age_p95_ms"], 43.5)
        self.assertEqual((stats["effective_fps"], stats["dropped_frames"]), (10, 3))
        self.assertEqual((result["speedup_ratio"], result["memory_delta_mib"]), (2.9, -20))
        self.assertEqual(result["frame_age_delta_ms"], -31.5)
        self.assertFalse(result["is_negative_result"])
        self.assertTrue(compare_runs(cand, ref)["is_negative_result"])

    def test_recursive_privacy_and_invalid_inputs(self):
        frame = _frame(0)
        for private in (r"C:\Users\sample", "/Users/sample", "/home/sample", "A.PEM", "a.key"):
            with self.assertRaisesRegex(ValueError, "private"):
                compare_runs([frame], [dict(frame, nested=[{"meta": private}])])
            with self.assertRaisesRegex(ValueError, "private"):
                compare_runs({"frames": [frame], private: []}, [frame])
        for invalid in ([frame, frame], [dict(frame, consume_stamp_ns=0)],
                        [dict(frame, stage_ms={"infer": math.nan})],
                        [_frame(0, dict(_box(), bbox=[1, 2, 0, 1]))]):
            with self.assertRaises(ValueError):
                compare_runs([frame], invalid)

    def test_compare_cli(self):
        with tempfile.TemporaryDirectory() as directory:
            ref, cand = (Path(directory) / name for name in ("ref.json", "cand.json"))
            a, b = [_frame(0, _box())], [_frame(0, infer=12)]
            ref.write_text(json.dumps(a), encoding="utf-8")
            cand.write_text(json.dumps({"frames": b}), encoding="utf-8")
            report = json.loads(_cli("compare_inference_baseline", ref, cand, "--json"))
            self.assertEqual(report, compare_runs(a, b))
            self.assertIn("is_negative_result: True", _cli("compare_inference_baseline", ref, cand))
