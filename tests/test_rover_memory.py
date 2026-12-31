import json
import sys
import unittest
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from rover_memory.chinese_parser import parse_instruction
from rover_memory.store import SemanticMapStore
from rover_memory.types import (
    KeyframePose, ObjectInstance, ObjectState, Pose3D, QueryRequest, QueryStatus,
    VerifyRequest, VerifyStatus,
)


class ParserTests(unittest.TestCase):
    def test_round_b_and_actions(self):
        for text in (
            "找到椅子旁边的红色背包，靠近拍照后返回",
            "靠近座椅的红书包，拍照并返回",
            "寻找椅子旁的红色的双肩包，capture, return_home。",
        ):
            with self.subTest(text=text):
                parsed = parse_instruction(text)
                self.assertEqual(parsed.category, "背包")
                self.assertEqual(parsed.color, "红色")
                self.assertEqual(parsed.near_category, "椅子")
                self.assertEqual(parsed.actions, ("capture", "return_home"))
        simple = parse_instruction("找座椅")
        self.assertEqual(simple.category, "椅子")
        self.assertIsNone(simple.near_category)
        self.assertIsNone(simple.color)
        self.assertEqual(simple.actions, ())

    def test_reject_unknown_constraints_and_actions(self):
        for text in ("", "找手机", "椅子左边的背包", "紫色书包", "背包，拍照后开门",
                     "桌子旁边的红色背包和雨伞", "背包，靠近", "背包，capture,upload"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                parse_instruction(text)


class StoreTests(unittest.TestCase):
    def setUp(self):
        self.store = SemanticMapStore("demo", 2)
        self.bag = ObjectInstance("b", "背包", "红色", (0, 0, 1), last_observed_ns=10)
        self.store.upsert_object(self.bag)
        self.query = QueryRequest("demo", 2, "背包", "红色")
        self.verify = VerifyRequest("demo", 2, "b", settled_stamp_ns=100)

    def test_all_six_search_cases(self):
        snapshot = json.loads((ROOT / "examples/search_cases.json").read_text(encoding="utf-8"))
        self.store.load_snapshot(snapshot)
        self.assertEqual(len(snapshot["cases"]), 6)
        for case in snapshot["cases"]:
            with self.subTest(name=case["name"]):
                req = QueryRequest(case["map_id"], case["revision"], **case["query"])
                response = self.store.query_objects(req)
                self.assertEqual(response.status.value, case["status"])
                self.assertEqual(response.candidate_ids, sorted(case["ids"]))

    def test_near_excludes_self_and_uses_xy_inclusive(self):
        req = replace(self.query, near="背包", near_m=0.5)
        self.assertEqual(self.store.query_objects(req).status, QueryStatus.UNKNOWN)
        other = ObjectInstance("a", "背包", "红色", (0.3, 0.4, 5))
        self.store.upsert_object(other)
        result = self.store.query_objects(req)
        self.assertEqual(result.candidate_ids, ["a", "b"])
        match = result.candidates["b"]
        self.assertEqual(match.reference_ids, ("a",))
        self.assertIn("near=背包", match.reason)
        self.assertEqual(match.evidence_stamp_ns, 10)
        other.state = ObjectState.PENDING_RECHECK
        self.assertEqual(self.store.query_objects(req).status, QueryStatus.UNKNOWN)
        with self.assertRaises(ValueError):
            self.store.query_objects(replace(req, near_m=None))

    def test_stale_map_before_any_other_checks(self):
        before = replace(self.bag)
        for changes in ({"map_id": "old"}, {"revision": 1}, {"revision": 3}):
            query = replace(self.query, near="椅子", **changes)
            result = self.store.query_objects(query)
            self.assertEqual(result.status, QueryStatus.STALE_MAP)
            self.assertEqual(result.candidate_ids, [])
            verify = replace(self.verify, **changes)
            for stamp in (99, 101):
                res = self.store.verify_observation(verify, stamp, True, True, "ignored")
                self.assertEqual(res.status, VerifyStatus.STALE_MAP)
                self.assertEqual(self.store.objects["b"], before)

    def test_unknown_instance_and_fresh_frame_gate(self):
        before = replace(self.bag)
        missing = replace(self.verify, instance_id="other")
        response = self.store.verify_observation(missing, 101, True, True, "ignored")
        self.assertEqual(response.status, VerifyStatus.INSUFFICIENT)
        self.assertIn("UNKNOWN_INSTANCE", response.reason)
        for stamp in (99, 100):
            response = self.store.verify_observation(self.verify, stamp, True, True, "old")
            self.assertEqual(response.status, VerifyStatus.INSUFFICIENT)
            self.assertIn("STALE_FRAME_BEFORE_SETTLED", response.reason)
            self.assertEqual(self.store.objects["b"], before)
        with self.assertRaises(ValueError):
            self.store.verify_observation(self.verify, 101.5, True, True, "invalid")

    def test_round_c_move_and_reconfirm(self):
        for stamp, state in ((101, ObjectState.PENDING_RECHECK), (103, ObjectState.ABSENT)):
            before = replace(self.bag)
            result = self.store.verify_observation(self.verify, stamp, False, False, "occluded")
            self.assertEqual(result.status, VerifyStatus.INSUFFICIENT)
            self.assertEqual(self.bag, before)
            result = self.store.verify_observation(self.verify, stamp + 1, False, True, "empty")
            self.assertEqual(result.status, VerifyStatus.REJECTED)
            self.assertEqual(self.bag.state, state)
            self.assertEqual(self.store.query_objects(self.query).candidate_ids, [])
            pending = self.store.query_objects(self.query, include_pending_recheck=True)
            self.assertEqual(pending.candidate_ids, ["b"] if state == ObjectState.PENDING_RECHECK else [])
        self.assertEqual(self.bag.failed_verify_count, 2)

        moved = replace(self.bag, xyz_m=(2, 3, 1))
        self.store.upsert_object(moved)
        result = self.store.verify_observation(self.verify, 105, True, True, "new")
        self.assertEqual(result.status, VerifyStatus.CONFIRMED)
        self.assertEqual((result.frame_stamp_ns, result.evidence_id), (105, "new"))
        self.assertEqual((moved.state, moved.failed_verify_count), (ObjectState.ACTIVE, 0))
        self.assertEqual((moved.last_confirmed_ns, moved.last_evidence_id), (105, "new"))
        self.assertEqual(self.store.query_objects(self.query).candidates["b"].xyz_m, (2, 3, 1))

    def test_keyframe_correction_and_reset(self):
        initial = Pose3D((0, 0, 0), (0, 0, 0, 1))
        kf = KeyframePose("demo", 2, "frame", 10, initial, "cal")
        self.store.ingest_keyframe_pose(kf)
        local = replace(self.bag, keyframe_id="frame", camera_xyz_m=(1, 2, 3))
        skipped = replace(self.bag, instance_id="skip", keyframe_id="frame")
        other = replace(self.bag, instance_id="other", keyframe_id="other", camera_xyz_m=(1, 2, 3))
        for obj in (local, skipped, other):
            self.store.upsert_object(obj)
        correction = replace(kf, revision=3, camera_to_map=Pose3D((5, 1, 0), (0, 0, 1, 0)))
        self.assertEqual(self.store.ingest_keyframe_pose(correction), 1)
        self.assertEqual(local.xyz_m, (4, -1, 3))
        self.assertEqual(skipped.xyz_m, (0, 0, 1))
        self.assertEqual(other.xyz_m, (0, 0, 1))
        self.assertEqual(self.store.query_objects(self.query).status, QueryStatus.STALE_MAP)
        for invalid in (kf, replace(correction, map_id="old"), replace(correction, revision=4, stamp_ns=11)):
            with self.assertRaises(ValueError):
                self.store.ingest_keyframe_pose(invalid)
        self.assertEqual(self.store.revision, 3)
        self.store.reset_map("new")
        self.assertEqual(self.store.revision, 0)
        self.assertFalse(self.store.objects)
        self.assertFalse(self.store.keyframes)
