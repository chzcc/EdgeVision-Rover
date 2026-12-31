"""Synthetic A7 depth, association, verification and CLI regressions."""

import json
import math
import subprocess
import sys
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import PropertyMock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from rover_memory.fusion import DetectionObservation, MultiViewInstanceFusion
from rover_memory.store import SemanticMapStore
from rover_memory.types import KeyframePose, ObjectInstance, ObjectState, VerifyRequest, VerifyStatus
from rover_perception.depth_estimator import cluster_depth_layers, estimate_object_depth_3d
from rover_perception.geometry import CameraIntrinsics, optical_to_base_link_pose
from rover_perception.visual_verifier import (
    VisualCandidateDetection, VisualVerifyConfig, verify_instance_from_rgbd,
)

RED, BLUE, GRAY, WHITE = (230, 20, 20), (20, 20, 230), (120, 120, 120), (240, 240, 240)
CAMERA = CameraIntrinsics(50, 50, 4.5, 4.5, 10, 10, 0.001, 0.1, 5, "cal")
BOX = (0, 0, 10, 10)
INVALID = (True, -1, math.inf, math.nan, "1")


def image(value):
    return [[value] * 10 for _ in range(10)]


class LayerTests(unittest.TestCase):
    def estimate(self, depth, rgb=None, **kwargs):
        return estimate_object_depth_3d(
            depth, rgb, CAMERA, bbox_xyxy=BOX, aligned=True, method="multilayer_median",
            inner_crop_ratio=1, **kwargs,
        )

    def test_gap_and_pixel_order(self):
        self.assertEqual(cluster_depth_layers([]), [])
        a, b, c = (1, 0, 1), (2, 0, 1), (0, 1, 1)
        points = [c, b, a, (0, 2, 1.25), (0, 3, 1.5)]
        self.assertEqual(cluster_depth_layers(points, gap_m=0.25), [[a, b, c, *points[3:]]])
        self.assertEqual(cluster_depth_layers(points), [[a, b, c], [points[3]], [points[4]]])
        for value in (*INVALID, 0, None):
            with self.subTest(gap=value), self.assertRaises(ValueError):
                cluster_depth_layers([], gap_m=value)
            with self.assertRaises(ValueError):
                self.estimate(image(0), cluster_gap_m=value)
        for value in INVALID:
            with self.assertRaises(ValueError):
                self.estimate(image(2000), surface_offset_m=value)

    def test_color_and_geometric_fallbacks(self):
        depth = [[1000] * 2 + [2000] * 3 + [4000] * 5 for _ in range(10)]
        rgb = [[GRAY] * 2 + [RED] * 3 + [WHITE] * 5 for _ in range(10)]
        for pixels, expected in ((rgb, "红色"), (rgb, None), (None, "红色")):
            est = self.estimate(depth, pixels, expected_color=expected)
            self.assertTrue(est.sufficient)
            self.assertEqual((est.depth_cluster_count, est.valid_pixel_count), (3, 30))
            self.assertEqual(est.camera_xyz_m[2], 2)
        self.assertEqual(self.estimate(depth, rgb, expected_color="蓝色").camera_xyz_m[2], 1)
        # Only the color cue can pick a smaller middle layer behind a large occluder.
        depth = [[1000] * 4 + [2000] * 2 + [4000] * 4 for _ in range(10)]
        rgb = [[GRAY] * 4 + [RED] * 2 + [WHITE] * 4 for _ in range(10)]
        self.assertEqual(self.estimate(depth).camera_xyz_m[2], 1)
        est = self.estimate(depth, rgb, expected_color="红色", foreground_band_m=3)
        self.assertEqual(est.foreground_rgb, [RED] * 20)
        tied = self.estimate(depth, image(RED), expected_color="红色")
        self.assertEqual(tied.camera_xyz_m[2], 1)
        sparse = self.estimate(depth, rgb, expected_color="蓝色", min_valid_pixels=41)
        self.assertEqual(sparse.camera_xyz_m[2], 1)
        self.assertFalse(sparse.sufficient)

    def test_uncertainty_and_quality(self):
        flat = self.estimate(image(2000))
        self.assertEqual(flat.depth_cluster_count, 1)
        self.assertAlmostEqual(flat.position_uncertainty_m, 0.028)
        noisy = [[1950, 2050] * 5 for _ in range(10)]
        holes = [[0, 2000] * 5 for _ in range(10)]
        for depth in (noisy, holes, image(3000)):
            est = self.estimate(depth)
            self.assertTrue(est.sufficient)
            self.assertGreater(est.position_uncertainty_m, flat.position_uncertainty_m)
        failed = self.estimate(noisy, max_depth_std_m=0.01)
        self.assertEqual(failed.reject_reason, "HIGH_DEPTH_DISPERSION")
        empty = self.estimate(image(0))
        self.assertEqual(empty.depth_cluster_count, 0)
        self.assertIsNone(empty.position_uncertainty_m)

    def test_offset_along_off_axis_ray(self):
        depth = image(0)
        depth[0][9] = 2000

        def offset(**kwargs):
            return self.estimate(depth, category="背包", min_valid_pixels=1, **kwargs)

        raw = offset(surface_offset_m=0.5)
        self.assertEqual(raw.camera_xyz_m, (0.18, -0.18, 2))
        for explicit, distance in ((None, 0.13), (0.4, 0.4), (0, 0)):
            est = offset(apply_surface_offset=True, surface_offset_m=explicit)
            factor = 1 + distance / math.hypot(*raw.camera_xyz_m)
            for value, surface in zip(est.camera_xyz_m, raw.camera_xyz_m):
                self.assertAlmostEqual(value, factor * surface)
            self.assertEqual(est.position_uncertainty_m, raw.position_uncertainty_m)


def observation(x, stamp=1, **kwargs):
    return DetectionObservation(f"{stamp}-{x}", f"k{stamp}", stamp, "背包", "红色",
                                (-x, 0, 2), (2, x, 0), 1, (1, 0), **kwargs)


class FrameFusionTests(unittest.TestCase):
    def setUp(self):
        self.store = SemanticMapStore("room")
        self.fusion = MultiViewInstanceFusion()

    def ingest(self, *batch):
        return self.fusion.ingest_frame_observations(self.store, list(batch))

    def test_uncertainty_weighting_and_reprojection(self):
        for value in INVALID:
            with self.assertRaises(ValueError):
                observation(0, uncertainty_m=value)
        for u, expected in ((None, 0.25), (0, 0.25), (2, 0.5 / 6)):
            self.store.reset_map(f"map-{u}")
            for stamp in (1, 2):
                self.store.ingest_keyframe_pose(KeyframePose(
                    self.store.map_id, 0, f"k{stamp}", stamp, optical_to_base_link_pose(), "cal"))
            key, _ = self.ingest(observation(0))[0]
            self.ingest(observation(0.5, 2, uncertainty_m=u))
            self.assertAlmostEqual(self.store.objects[key].xyz_m[1], expected)
            self.fusion.reproject_instances(self.store)
            self.assertAlmostEqual(self.store.objects[key].xyz_m[1], expected)

    def test_exclusive_and_global_distance_first_without_labels(self):
        first = [observation(0), observation(0.45)]
        # Both prefer the first archive. The second observation is closer.
        second = [observation(0.18, 2), observation(0.01, 2)]
        with patch.object(DetectionObservation, "truth_id", new_callable=PropertyMock,
                          side_effect=AssertionError("read label")):
            created = self.ingest(*first)
            self.assertEqual(created, [("inst-001", True), ("inst-002", True)])
            matched = self.ingest(*second)
            self.assertEqual(matched, [("inst-002", False), ("inst-001", False)])
        self.assertEqual([len(h) for h in self.fusion.observations_by_instance.values()], [2, 2])

    def test_ties_and_mixed_new_and_pending(self):
        obj = ObjectInstance("old", "背包", None, (2, 0, 0),
                             state=ObjectState.PENDING_RECHECK, failed_verify_count=1)
        self.store.upsert_object(obj)
        result = self.ingest(observation(0.1, evidence_id="new"), observation(-0.1),
                             observation(-0.11))
        self.assertEqual(result, [("old", False), ("inst-001", True), ("inst-002", True)])
        self.assertEqual((obj.state, obj.failed_verify_count), (ObjectState.ACTIVE, 0))
        self.assertEqual((obj.color, obj.last_evidence_id, obj.keyframe_id), ("红色", "new", "k1"))
        self.assertEqual(self.fusion.prototype_embeddings["old"], (1, 0))

    def test_frame_validation_and_reset(self):
        with self.assertRaisesRegex(ValueError, "no map session"):
            self.fusion.ingest_frame_observations(SemanticMapStore(), [])
        self.assertEqual(self.ingest(), [])
        first = observation(0)
        for change in (dict(stamp_ns=2), dict(keyframe_id="other")):
            with self.assertRaises(ValueError):
                self.ingest(first, replace(first, **change))
        self.store.ingest_keyframe_pose(KeyframePose("room", 0, "k1", 9,
                                                     optical_to_base_link_pose(), "cal"))
        with self.assertRaisesRegex(ValueError, "missing pose at capture time"):
            self.ingest(first)
        self.assertEqual(self.store.objects, {})
        self.ingest(observation(0, 2), observation(0.4, 2))
        self.store.reset_map("next")
        self.assertEqual(self.ingest(replace(first, appearance_embedding=None)), [("inst-001", True)])
        self.assertEqual(self.fusion.prototype_embeddings, {})
        self.assertEqual(list(self.fusion.observations_by_instance), ["inst-001"])


class VisualVerificationTests(unittest.TestCase):
    def setUp(self):
        self.store = SemanticMapStore("room", 1)
        self.obj = ObjectInstance("bag", "背包", "红色", (2.13, 0, 0))
        self.store.upsert_object(self.obj)
        self.req = VerifyRequest("room", 1, "bag", 10)
        self.pose = KeyframePose("room", 1, "k", 11, optical_to_base_link_pose(), "cal")
        self.det = VisualCandidateDetection("背包", BOX, appearance_embedding=(1, 0))

    def verify(self, **changes):
        args = dict(req=self.req, frame_stamp_ns=11, depth_stamp_ns=11, depth_map=image(2000),
                    rgb_map=image(RED), intrinsics=CAMERA, keyframe_pose=self.pose,
                    detections=[self.det], evidence_id="new", aligned=True)
        return verify_instance_from_rgbd(self.store, **{**args, **changes})

    def test_config_thresholds(self):
        for name in ("near_m", "max_position_error_m", "foreground_band_m", "max_depth_std_m",
                     "min_detection_confidence", "min_valid_pixels", "min_appearance_cosine"):
            lower = -2 if name == "min_appearance_cosine" else -1
            for value in (lower, True, math.nan, math.inf, "1"):
                with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                    VisualVerifyConfig(**{name: value})
        for change in (dict(min_valid_pixels=0), dict(min_valid_pixels=1.5),
                       dict(min_detection_confidence=1.1), dict(min_appearance_cosine=1.1)):
            with self.assertRaises(ValueError):
                VisualVerifyConfig(**change)

    def test_gates_before_pixel_access(self):
        for aligned in (False, 1):
            with self.assertRaisesRegex(ValueError, "depth must be registered to RGB"):
                self.verify(aligned=aligned, frame_stamp_ns=9)
        cases = [
            (dict(req=replace(self.req, revision=0)), "STALE_MAP"),
            (dict(req=replace(self.req, map_id="other")), "STALE_MAP"),
            (dict(req=replace(self.req, instance_id="other")), "UNKNOWN_INSTANCE"),
            (dict(frame_stamp_ns=10), "STALE_FRAME_BEFORE_SETTLED"),
            (dict(depth_stamp_ns=34_000_011), "RGB_DEPTH_OUT_OF_SYNC"),
            (dict(keyframe_pose=replace(self.pose, map_id="old")), "POSE_MAP_MISMATCH"),
            (dict(keyframe_pose=replace(self.pose, stamp_ns=10)), "POSE_STAMP_MISMATCH"),
            (dict(keyframe_pose=replace(self.pose, calibration_id="old")), "CALIBRATION_MISMATCH"),
        ]
        initial = replace(self.obj)
        for changes, reason in cases:
            with self.subTest(reason=reason):
                result = self.verify(depth_map=None, **changes)
                status = VerifyStatus.STALE_MAP if reason == "STALE_MAP" else VerifyStatus.INSUFFICIENT
                self.assertEqual((result.response.status, result.detail_reason), (status, reason))
                self.assertEqual(result.checked_detection_count, 0)
                self.assertEqual(self.obj, initial)

    def test_insufficient_does_not_count_as_negative(self):
        result = self.verify(depth_map=image(0), detections=[
            replace(self.det, mask=image(False)), self.det])
        self.assertEqual(result.response.status, VerifyStatus.INSUFFICIENT)
        self.assertEqual(result.detail_reason, "EMPTY_ROI")
        self.assertEqual((result.checked_detection_count, result.sufficient_detection_count), (2, 0))
        self.assertEqual((self.obj.state, self.obj.failed_verify_count), (ObjectState.ACTIVE, 0))

    def test_rejections_and_recovery(self):
        wrong = self.verify(rgb_map=image(BLUE))
        self.assertEqual(wrong.response.status, VerifyStatus.REJECTED)
        self.assertEqual((wrong.detail_reason, wrong.observed_color), ("COLOR_MISMATCH", "蓝色"))
        self.assertEqual(self.obj.state, ObjectState.PENDING_RECHECK)
        missing = self.verify(detections=[replace(self.det, category="椅子"),
                                          replace(self.det, confidence=0.49)],
                              config=VisualVerifyConfig(min_detection_confidence=0.5))
        self.assertEqual(missing.detail_reason, "NO_CATEGORY_DETECTION")
        self.assertEqual(missing.checked_detection_count, 0)
        self.assertEqual(self.obj.state, ObjectState.ABSENT)
        success = self.verify(config=VisualVerifyConfig(expected_color="蓝色"), rgb_map=image(BLUE))
        self.assertEqual(success.response.status, VerifyStatus.CONFIRMED)
        self.assertEqual((self.obj.state, self.obj.failed_verify_count), (ObjectState.ACTIVE, 0))
        self.assertEqual((self.obj.last_evidence_id, self.obj.last_confirmed_ns), ("new", 11))

    def test_constraints_and_reference_sources(self):
        seat = ObjectInstance("seat", "椅子", None, (2.13, 0.25, 3))
        self.store.upsert_object(seat)
        cfg = VisualVerifyConfig(near_category="椅子", near_m=0.25, target_embedding=(1, 0))
        self.assertEqual(self.verify(config=cfg).response.status, VerifyStatus.CONFIRMED)
        seat.state = ObjectState.PENDING_RECHECK
        for changes, reason in (
            ({}, "NEAR_CONSTRAINT_FAILED"),
            (dict(config=replace(cfg, near_category="背包")), "NEAR_CONSTRAINT_FAILED"),
            (dict(depth_map=image(3000)), "POSITION_ERROR_EXCEEDED"),
            (dict(detections=[replace(self.det, appearance_embedding=None)]), "APPEARANCE_MISMATCH"),
            (dict(config=replace(cfg, target_embedding=(0, 1))), "APPEARANCE_MISMATCH"),
        ):
            with self.subTest(reason=reason):
                self.verify()
                result = self.verify(**{"config": cfg, **changes})
                self.assertEqual(result.detail_reason, reason)
                self.assertEqual(result.response.status, VerifyStatus.REJECTED)
                self.assertEqual(self.obj.state, ObjectState.PENDING_RECHECK)
        result = self.verify(config=cfg, reference_category_points={"椅子": [seat.xyz_m]})
        self.assertEqual(result.response.status, VerifyStatus.CONFIRMED)
        self.assertEqual(result.matched_map_xyz_m, (2.13, 0, 0))
        self.assertEqual(result.appearance_cosine, 1.0)

    def test_best_passing_detection_and_mask_path(self):
        depth = image(2000)
        depth[0] = [2300] * 10
        far = replace(self.det, mask=[[v == 0] * 10 for v in range(10)])
        near = replace(self.det, confidence=0.8, mask=[[0 < v < 9] * 10 for v in range(10)])
        detections = [far, replace(self.det, confidence=0.6), replace(near, mask=image(False)),
                      near, replace(self.det, appearance_embedding=(0, 1))]
        result = self.verify(depth_map=depth, rgb_map=image(BLUE), detections=detections,
                             config=VisualVerifyConfig(check_object_color=False,
                                                       target_embedding=(1, 0)))
        self.assertEqual(result.response.status, VerifyStatus.CONFIRMED)
        self.assertEqual(result.position_error_m, 0)
        self.assertEqual(result.depth_estimate.method, "mask_median")
        self.assertEqual((result.checked_detection_count, result.sufficient_detection_count), (5, 4))


class StressCliTests(unittest.TestCase):
    def test_metrics(self):
        proc = subprocess.run([sys.executable, "tools/run_vision_stress_a7.py", "--json"],
                              cwd=ROOT, capture_output=True, encoding="utf-8")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        data = json.loads(proc.stdout)
        self.assertIn("[SYNTHETIC VISION STRESS", data["label"])
        bias = data["surface_bias"]
        self.assertLess(bias["after_mean_error_mm"], 0.5 * bias["before_mean_error_mm"])
        before = data["occlusion"]["bbox_trimmed_median"]
        after = data["occlusion"]["multilayer_median"]
        self.assertLess(after["mean_depth_error_mm"], before["mean_depth_error_mm"])
        self.assertGreater(after["color_accuracy"], before["color_accuracy"])
        self.assertEqual(after["depth_cluster_count"], 3)
        association = data["association"]
        self.assertGreater(association["frame_count"], 1)
        self.assertGreater(association["sequential"]["wrong_merge_count"], 0)
        self.assertEqual(association["frame"], dict(instance_count=2, wrong_merge_count=0,
                                                    duplicate_count=0))
        checks = data["verification"]
        self.assertEqual(checks["stale"]["detail_reason"], "STALE_FRAME_BEFORE_SETTLED")
        self.assertEqual(checks["present"]["status"], "CONFIRMED")
        self.assertEqual(checks["empty_depth"]["status"], "INSUFFICIENT")
        for case in ("stale", "empty_depth"):
            self.assertEqual((checks[case]["state"], checks[case]["failures"]), ("ACTIVE", 0))
        self.assertEqual(checks["wrong_color"]["status"], "REJECTED")
        self.assertEqual(checks["wrong_color"]["state"], "PENDING_RECHECK")
