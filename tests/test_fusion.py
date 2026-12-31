"""Synthetic multi-view association, truth metrics and pose corrections."""

import sys
import unittest
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from rover_memory.fusion import (
    DetectionObservation, FusionConfig, MultiViewInstanceFusion,
    build_single_frame_baseline, evaluate_fusion_against_truth,
)
from rover_memory.store import SemanticMapStore
from rover_memory.types import KeyframePose, ObjectInstance, ObjectState, Pose3D


def observation(n, x, **changes):
    obs = DetectionObservation(f"o{n}", f"k{n}", n, "背包", "红色", (0, 0, 1),
                               (x, 0, 1), 0.5, (1, 0), truth_id="a")
    return replace(obs, **changes)


class FusionTests(unittest.TestCase):
    def setUp(self):
        self.store = SemanticMapStore("map")
        self.fusion = MultiViewInstanceFusion()
        self.views = [observation(1, -0.1), observation(2, 0), observation(3, 0.1),
                      observation(4, 0.4, appearance_embedding=(0, 1), truth_id="b")]
        self.truth = {"a": ("背包", (0, 0, 1)), "b": ("背包", (0.4, 0, 1))}

    def test_three_views_and_nearby_red_bag(self):
        single = evaluate_fusion_against_truth(build_single_frame_baseline(self.views), self.truth)
        self.assertEqual((single["instance_count"], single["duplicate_count"]), (4, 2))
        for obs in self.views:
            self.fusion.ingest_observation(self.store, obs)
        instances = [(key, obj.category, obj.xyz_m, self.fusion.observations_by_instance[key])
                     for key, obj in self.store.objects.items()]
        metrics = evaluate_fusion_against_truth(instances, self.truth)
        self.assertEqual(metrics, {
            "instance_count": 2, "duplicate_count": 0, "wrong_merge_count": 0,
            "matched_truth_count": 2, "total_truth_count": 2,
            "mean_position_error_m": 0, "max_position_error_m": 0,
        })

    def test_truth_only_affects_evaluation(self):
        def associate(views):
            fusion = MultiViewInstanceFusion()
            store = SemanticMapStore("map")
            return [fusion.ingest_observation(store, o) for o in views]

        expected = associate(self.views)
        for labels in ((None,) * 4, ("b", "a", "b", "a")):
            self.assertEqual(associate([replace(o, truth_id=t)
                                        for o, t in zip(self.views, labels)]), expected)
        mixed = [("i", "背包", (0.1, 0, 1), self.views)]
        metrics = evaluate_fusion_against_truth(mixed, self.truth)
        self.assertEqual(metrics["wrong_merge_count"], 1)
        self.assertEqual(metrics["matched_truth_count"], 1)
        self.assertAlmostEqual(metrics["mean_position_error_m"], 0.1)
        miss = evaluate_fusion_against_truth(mixed, self.truth, 0.05)
        self.assertIsNone(miss["max_position_error_m"])
        self.assertIsNone(miss["mean_position_error_m"])

    def test_category_color_distance_and_cosine_gates(self):
        for change in ({"category": "箱子"}, {"color": "蓝色"}, {"map_xyz_m": (0, 0, 1.61)},
                       {"appearance_embedding": (0, 1)}):
            with self.subTest(change=change):
                store = SemanticMapStore("map")
                fusion = MultiViewInstanceFusion()
                fusion.ingest_observation(store, observation(1, 0))
                self.assertTrue(fusion.ingest_observation(store, observation(2, 0, **change))[1])
        self.fusion.ingest_observation(self.store, observation(1, 0))
        boundary = observation(2, 0.6, color=None, appearance_embedding=(3, 4))
        self.assertFalse(self.fusion.ingest_observation(self.store, boundary)[1])

    def test_nearest_then_lexical_tie_break(self):
        for key, x in (("z", 0.25), ("b", -0.25), ("a", 0.5)):
            self.store.upsert_object(ObjectInstance(key, "背包", "红色", (x, 0, 1)))
        self.assertEqual(self.fusion.ingest_observation(self.store, observation(1, 0)), ("b", False))

    def test_optional_gates_disabled(self):
        config = FusionConfig(require_same_category=False, require_same_color=False,
                              min_appearance_cosine=None)
        fusion = MultiViewInstanceFusion(config)
        key, _ = fusion.ingest_observation(self.store, observation(1, 0))
        other = observation(2, 0.2, category="箱子", color="蓝色", appearance_embedding=(-1, 0))
        self.assertEqual(fusion.ingest_observation(self.store, other), (key, False))

    def test_pending_recheck_and_absent(self):
        key, _ = self.fusion.ingest_observation(self.store, observation(1, 0))
        obj = self.store.objects[key]
        obj.state, obj.failed_verify_count = ObjectState.PENDING_RECHECK, 1
        disabled = MultiViewInstanceFusion(FusionConfig(reassociate_pending_recheck=False))
        self.assertTrue(disabled.ingest_observation(self.store, observation(2, 0.3))[1])
        self.assertEqual(self.fusion.ingest_observation(self.store, observation(3, 0)), (key, False))
        self.assertEqual((obj.state, obj.failed_verify_count), (ObjectState.ACTIVE, 0))
        for item in self.store.objects.values():
            item.state = ObjectState.ABSENT
        fresh, created = self.fusion.ingest_observation(self.store, observation(4, 0))
        self.assertTrue(created)
        self.assertNotEqual(fresh, key)
        self.assertEqual(obj.state, ObjectState.ABSENT)

    def test_weighted_reprojection_and_out_of_order_stamps(self):
        def pose(n, revision, x):
            return KeyframePose("map", revision, f"k{n}", n,
                                Pose3D((x, 0, 0), (0, 0, 0, 1)), "cal")

        for n, x in ((2, 0.4), (1, 0)):
            self.store.ingest_keyframe_pose(pose(n, 0, x))
            obs = observation(n, x, confidence=0.75 if n == 2 else 0.25, evidence_id=f"e{n}")
            key, _ = self.fusion.ingest_observation(self.store, obs)
        obj = self.store.objects[key]
        self.assertAlmostEqual(obj.xyz_m[0], 0.3)
        self.assertEqual((obj.last_observed_ns, obj.last_evidence_id), (2, "e1"))
        for n, x in ((1, 2), (2, 2.2)):
            self.store.ingest_keyframe_pose(pose(n, 1, x))
        self.assertEqual(self.fusion.reproject_instances(self.store), 1)
        self.assertAlmostEqual(obj.xyz_m[0], 2.15)
        self.assertEqual([o.map_xyz_m[0] for o in self.fusion.observations_by_instance[key]], [2.2, 2])
        self.fusion.reproject_instances(self.store)
        self.assertAlmostEqual(obj.xyz_m[0], 2.15)
        self.assertEqual(len(self.store.objects), 1)

    def test_map_reset_drops_history(self):
        self.fusion.ingest_observation(self.store, observation(1, 0))
        self.store.reset_map("next")
        with self.assertRaisesRegex(ValueError, "STALE_MAP"):
            self.fusion.reproject_instances(self.store)
        key, created = self.fusion.ingest_observation(self.store, observation(2, 4))
        self.assertTrue(created)
        self.assertEqual(self.store.objects[key].xyz_m, (4, 0, 1))

    def test_invalid_observation(self):
        for value in (0, -1, 1.01, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                observation(1, 0, confidence=value)
        with self.assertRaises(ValueError):
            observation(1, 0, stamp_ns=1.25)
