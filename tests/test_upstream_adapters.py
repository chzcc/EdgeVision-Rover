"""Synthetic verification of A2 adapters and reranking with no ROS runtime."""

import json
import math
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from rover_memory.fusion import MultiViewInstanceFusion
from rover_memory.reranker import (
    cosine_similarity, estimate_dominant_color_hsv, rerank_query_candidates,
)
from rover_memory.store import SemanticMapStore
from rover_memory.types import KeyframePose, Pose3D, QueryRequest, QueryResponse, QueryStatus
from rover_perception.adapters import (
    apply_rtabmap_graph_update, load_bridge_config, map_detector_class,
    rtabmap_map_graph_to_keyframes, yolo_detection_to_observation,
)
from rover_perception.geometry import CameraIntrinsics

CONFIG_PATH = ROOT / "src" / "rover_perception" / "hp60c_bridge_config.json"
STAMP = 1_000_000_000
INTRINSICS = CameraIntrinsics(100, 100, 50, 40, 100, 80, 0.001, 0.2, 5, "cal")


def graph_pose(x, y=0, z_rotation=0, w_rotation=1):
    return {
        "position": {"x": x, "y": y, "z": 0},
        "orientation": {"x": 0, "y": 0, "z": z_rotation, "w": w_rotation},
    }


class BridgeConfigTests(unittest.TestCase):
    def test_bundled_hp60c_config(self):
        config = load_bridge_config()
        self.assertEqual(config.driver, "ascamera")
        self.assertIs(config.depth_registered, False)
        prefix = "/ascamera_hp60c/camera_publisher/"
        self.assertEqual(config.camera_topics, {
            "rgb_image": prefix + "rgb0/image",
            "rgb_camera_info": prefix + "rgb0/camera_info",
            "depth_image": prefix + "depth0/image_raw",
            "depth_camera_info": prefix + "depth0/camera_info",
            "points": prefix + "depth0/points",
        })
        self.assertEqual(config.detector_upstream, "mgonzs13/yolo_ros")
        self.assertEqual(config.detector_topics, {
            "detections_2d": "/yolo/detections",
            "detections_3d": "/yolo/detections_3d",
            "tracking": "/yolo/tracking",
        })
        self.assertEqual(config.class_map, {
            "backpack": "背包", "chair": "椅子", "dining table": "桌子",
            "suitcase": "箱子", "umbrella": "雨伞",
        })
        self.assertEqual(config.slam_upstream, "introlab/rtabmap_ros")
        self.assertEqual(config.slam_topics, {
            "map_graph": "/rtabmap/mapGraph", "cloud_map": "/rtabmap/cloud_map",
        })
        self.assertEqual(config.clip, {
            "upstream": "OFA-Sys/Chinese-CLIP", "model_arch": "ViT-B-16",
            "precision": "FP16", "image_size": 224, "max_text_len": 52,
        })
        self.assertNotRegex(CONFIG_PATH.read_text(encoding="utf-8"), r"(?i)[a-z]:[/\\]|/(?:home|users)/")

    def test_custom_config_validation(self):
        original = CONFIG_PATH.read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "bridge.json"
            data = json.loads(original)
            data["camera"]["depth_registered"] = True
            path.write_text(json.dumps(data), encoding="utf-8")
            self.assertIs(load_bridge_config(path).depth_registered, True)

            for section, key, value in (
                ("camera", "depth_registered", "false"),
                ("camera", "topics", {"rgb_image": "/example/rgb"}),
                ("detector", "topics", {
                    "detections_2d": "yolo/detections", "detections_3d": "/yolo/detections_3d",
                    "tracking": "/yolo/tracking",
                }),
                ("slam", "upstream", "D:/Users/example/workspace"),
                ("clip", "upstream", "/home/example/models"),
                ("clip", "image_size", True),
            ):
                with self.subTest(section=section, key=key, value=value):
                    data = json.loads(original)
                    data[section][key] = value
                    path.write_text(json.dumps(data), encoding="utf-8")
                    with self.assertRaises(ValueError):
                        load_bridge_config(path)


class YoloAdapterTests(unittest.TestCase):
    def setUp(self):
        self.pose = KeyframePose("map", 0, "rtabmap-1", STAMP, Pose3D((1, 2, 3), (0, 0, 0, 1)), "cal")
        self.detection = {"class_name": " BACKpack ", "score": 0.75, "truth_id": "discard-me"}

    def test_both_box_modes_and_center_shapes_feed_fusion(self):
        store = SemanticMapStore("map")
        fusion = MultiViewInstanceFusion()
        store.ingest_keyframe_pose(self.pose)
        for index, (box, center, raw_depth) in enumerate((
            ("bbox2d", {"x": 60, "y": 30}, 2000),
            ("bbox2d", [60, 30], 2000),
            ("bbox3d", {"x": 0.2, "y": -0.2, "z": 2}, None),
            ("bbox3d", [0.2, -0.2, 2], None),
        )):
            with self.subTest(box=box, center=center):
                obs = yolo_detection_to_observation(
                    {**self.detection, box: {"center": center}}, self.pose, INTRINSICS,
                    STAMP, STAMP + 33_000_000, raw_depth=raw_depth, aligned=True,
                    color="红色", appearance_embedding=(1, 0), evidence_id="synthetic-view",
                )
                self.assertEqual(obs.camera_xyz_m, (0.2, -0.2, 2))
                self.assertEqual(obs.map_xyz_m, (1.2, 1.8, 5))
                self.assertEqual((obs.keyframe_id, obs.stamp_ns), (self.pose.keyframe_id, STAMP))
                self.assertEqual((obs.category, obs.color, obs.confidence), ("背包", "红色", 0.75))
                self.assertEqual((obs.appearance_embedding, obs.evidence_id), ((1, 0), "synthetic-view"))
                self.assertIsNone(obs.truth_id)
                self.assertEqual(fusion.ingest_observation(store, obs), ("inst-001", index == 0))
        self.assertEqual(len(store.objects), 1)

    def test_alignment_sync_capture_and_calibration_gates_in_both_modes(self):
        for box, center, depth in (("bbox2d", [50, 40], 2000), ("bbox3d", [0, 0, 2], None)):
            detection = {**self.detection, box: {"center": center}}
            for pose, depth_stamp, aligned, message in (
                (self.pose, STAMP, False, "registered"),
                (self.pose, STAMP + 33_000_001, True, "out of sync"),
                (replace(self.pose, stamp_ns=STAMP - 1), STAMP, True, "capture time"),
                (replace(self.pose, calibration_id="other"), STAMP, True, "calibration"),
            ):
                with self.subTest(box=box, gate=message), self.assertRaisesRegex(ValueError, message):
                    yolo_detection_to_observation(
                        detection, pose, INTRINSICS, STAMP, depth_stamp, raw_depth=depth, aligned=aligned,
                    )

    def test_class_mapping_and_unknown(self):
        self.assertEqual(map_detector_class(" DINING\t TABLE "), "桌子")
        self.assertEqual(map_detector_class("  背包 ", {}), "背包")
        self.assertEqual(map_detector_class(" TRAVEL  BAG ", {"Travel Bag": "箱子"}), "箱子")
        self.assertIsNone(map_detector_class("airplane"))
        self.assertIsNone(map_detector_class("  "))
        unknown = {**self.detection, "class_name": "airplane"}
        self.assertIsNone(yolo_detection_to_observation(
            unknown, self.pose, INTRINSICS, STAMP, STAMP, aligned=True,
        ))
        with self.assertRaisesRegex(ValueError, "registered"):
            yolo_detection_to_observation(unknown, self.pose, INTRINSICS, STAMP, STAMP)

    def test_invalid_score_and_geometry(self):
        for score in (0, -0.1, 1.01, True, math.inf, math.nan):
            with self.subTest(score=score), self.assertRaisesRegex(ValueError, "score"):
                yolo_detection_to_observation(
                    {**self.detection, "score": score, "bbox3d": {"center": [0, 0, 2]}},
                    self.pose, INTRINSICS, STAMP, STAMP, aligned=True,
                )
        for changes in ({}, {"bbox2d": {"center": [50, 40]}},
                        {"bbox3d": {"center": [0, 0, 5.01]}},
                        {"bbox3d": {"center": [math.inf, 0, 2]}}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                yolo_detection_to_observation(
                    {**self.detection, **changes}, self.pose, INTRINSICS, STAMP, STAMP, aligned=True,
                )


class RTABMapAdapterTests(unittest.TestCase):
    def setUp(self):
        self.store = SemanticMapStore("synthetic-map")
        self.fusion = MultiViewInstanceFusion()
        self.initial = {
            "poses_id": [1, 2], "poses": [graph_pose(0), graph_pose(-1)], "stamps_ns": [STAMP, STAMP + 1],
        }
        self.corrected = {
            "poses_id": [1, 2],
            "poses": [graph_pose(4, 5, 2, 2), graph_pose(4, 4, 2, 2)],
            "node_stamps_ns": {2: STAMP + 1, 1: STAMP},
        }

    def _ingest_views(self):
        self.assertEqual(apply_rtabmap_graph_update(self.store, self.fusion, self.initial, 0, "cal"), 0)
        for node_id, x in ((1, 0), (2, 1)):
            frame = self.store.keyframes[f"rtabmap-{node_id}"]
            obs = yolo_detection_to_observation(
                {"class_name": "backpack", "score": 1, "bbox3d": {"center": [x, 0, 2]}},
                frame, INTRINSICS, frame.stamp_ns, frame.stamp_ns, aligned=True,
            )
            self.assertEqual(self.fusion.ingest_observation(self.store, obs), ("inst-001", node_id == 1))

    def test_loop_closure_reprojects_all_views_without_duplicates(self):
        self._ingest_views()
        self.assertEqual(self.store.objects["inst-001"].xyz_m, (0, 0, 2))
        self.assertEqual(apply_rtabmap_graph_update(self.store, self.fusion, self.corrected, 1, "cal"), 1)
        self.assertEqual(self.store.revision, 1)
        self.assertEqual(list(self.store.objects), ["inst-001"])
        points = [obs.map_xyz_m for obs in self.fusion.observations_by_instance["inst-001"]]
        points.append(self.store.objects["inst-001"].xyz_m)
        for point in points:
            for actual, expected in zip(point, (4, 5, 2)):
                self.assertAlmostEqual(actual, expected, places=12)
        quat = self.store.keyframes["rtabmap-2"].camera_to_map.xyzw
        self.assertEqual(quat[:2], (0, 0))
        self.assertAlmostEqual(quat[2], math.sqrt(0.5))
        self.assertAlmostEqual(quat[3], math.sqrt(0.5))
        self.assertEqual(self.store.query_objects(QueryRequest("synthetic-map", 0, "背包")).status,
                         QueryStatus.STALE_MAP)
        self.assertEqual(apply_rtabmap_graph_update(self.store, self.fusion, self.corrected, 1, "cal"), 1)

    def test_failed_graph_update_preserves_state_and_can_be_retried(self):
        self._ingest_views()
        bad_graph = {
            "poses_id": [2, 1], "poses": self.corrected["poses"][::-1],
            "node_stamps_ns": {1: STAMP - 1, 2: STAMP + 1},
        }
        original_frames = self.store.keyframes.copy()
        original_history = self.fusion.observations_by_instance["inst-001"].copy()
        with self.assertRaisesRegex(ValueError, "capture or calibration changed"):
            apply_rtabmap_graph_update(self.store, self.fusion, bad_graph, 1, "cal")
        self.assertEqual(self.store.revision, 0)
        self.assertEqual(self.store.keyframes, original_frames)
        self.assertEqual(self.store.objects["inst-001"].xyz_m, (0, 0, 2))
        self.assertEqual(self.fusion.observations_by_instance["inst-001"], original_history)
        self.assertEqual(apply_rtabmap_graph_update(self.store, self.fusion, self.corrected, 1, "cal"), 1)
        with self.assertRaisesRegex(ValueError, "STALE_MAP"):
            apply_rtabmap_graph_update(self.store, self.fusion, self.initial, 0, "cal")

    def test_invalid_graphs_and_no_map_session(self):
        for changes in (
            {"poses": [graph_pose(0)]}, {"poses_id": [1, 1]}, {"stamps_ns": [STAMP]},
            {"stamps_ns": [STAMP, True]}, {"stamps_ns": [STAMP, STAMP + 0.5]},
            {"poses": [graph_pose(0), graph_pose(0, w_rotation=0)]},
        ):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                rtabmap_map_graph_to_keyframes({**self.initial, **changes}, "map", 0, "cal")
        with self.assertRaisesRegex(ValueError, "ROS nanoseconds"):
            rtabmap_map_graph_to_keyframes(
                {**self.corrected, "node_stamps_ns": {1: STAMP}}, "map", 0, "cal",
            )
        with self.assertRaisesRegex(ValueError, "no map session"):
            apply_rtabmap_graph_update(SemanticMapStore(), self.fusion, self.initial, 0, "cal")


class RerankerTests(unittest.TestCase):
    def test_cosine_validates_and_handles_finite_extremes(self):
        self.assertEqual(cosine_similarity((1, 0), (-3, 0)), -1)
        self.assertEqual(cosine_similarity((0, 1), (1, 0)), 0)
        self.assertAlmostEqual(cosine_similarity((1.7e308, 1.7e308), (5e-324, 5e-324)), 1)
        for a, b in (((), ()), ((1,), (1, 2)), ((0, 0), (1, 1)), ((math.nan,), (1,)), ((1,), (math.inf,))):
            with self.subTest(a=a, b=b), self.assertRaises(ValueError):
                cosine_similarity(a, b)

    def test_unknown_and_stale_preserve_empty_results(self):
        for status in (QueryStatus.UNKNOWN, QueryStatus.STALE_MAP):
            with self.subTest(status=status):
                result = rerank_query_candidates(QueryResponse(status, ["bag"]), (), {"bag": (1, 0)})
                self.assertEqual(result.status, status)
                self.assertEqual((result.ranked_ids, result.scores), ([], {}))
                self.assertIsNone(result.margin)
                self.assertFalse(result.needs_clarification)

    def test_ambiguous_margin_ties_and_missing_embeddings(self):
        response = QueryResponse(QueryStatus.AMBIGUOUS, ["z", "b", "a", "y"])
        embeddings = {"a": (1, 0), "b": (2, 0), "outside": (1, 0)}
        result = rerank_query_candidates(response, (1, 0), embeddings, min_margin=0)
        self.assertEqual(result.status, QueryStatus.AMBIGUOUS)
        self.assertEqual(result.ranked_ids, ["a", "b", "y", "z"])
        self.assertEqual(result.scores, {"a": 1, "b": 1})
        self.assertEqual(result.margin, 0)
        self.assertTrue(result.needs_clarification)
        self.assertIn("Missing embeddings for y, z", result.reason)
        self.assertEqual(response.candidate_ids, ["z", "b", "a", "y"])

        two = QueryResponse(QueryStatus.AMBIGUOUS, ["b", "a"])
        for minimum, clarify in ((1.0, False), (1.01, True)):
            with self.subTest(minimum=minimum):
                result = rerank_query_candidates(two, (1, 0), {"a": (0, 1), "b": (1, 0)}, min_margin=minimum)
                self.assertEqual(result.status, QueryStatus.AMBIGUOUS)
                self.assertEqual(result.ranked_ids, ["b", "a"])
                self.assertEqual(result.margin, 1.0)
                self.assertIs(result.needs_clarification, clarify)
        one = rerank_query_candidates(two, (1, 0), {"a": (1, 0)})
        self.assertIsNone(one.margin)
        self.assertTrue(one.needs_clarification)

    def test_candidate_status_with_and_without_embedding(self):
        response = QueryResponse(QueryStatus.CANDIDATE, ["bag"])
        for embeddings, scores in (({"bag": (3, 4)}, {"bag": 0.6}), ({}, {})):
            with self.subTest(embeddings=embeddings):
                result = rerank_query_candidates(response, (1, 0), embeddings)
                self.assertEqual(result.status, QueryStatus.CANDIDATE)
                self.assertEqual(result.ranked_ids, ["bag"])
                self.assertEqual(result.scores, scores)
                self.assertIsNone(result.margin)
                self.assertFalse(result.needs_clarification)

    def test_invalid_margin_and_invalid_candidate_embedding(self):
        for margin in (-0.01, math.nan, math.inf):
            with self.subTest(margin=margin), self.assertRaisesRegex(ValueError, "min_margin"):
                rerank_query_candidates(QueryResponse(QueryStatus.UNKNOWN), (), {}, min_margin=margin)
        with self.assertRaisesRegex(ValueError, "nonzero"):
            rerank_query_candidates(QueryResponse(QueryStatus.CANDIDATE, ["bag"]), (1, 0), {"bag": (0, 0)})


class HSVColorTests(unittest.TestCase):
    def test_palette_majority_tie_and_empty(self):
        palette = {
            "红色": (255, 0, 0), "蓝色": (0, 0, 255), "绿色": (0, 255, 0), "黄色": (255, 255, 0),
            "黑色": (0, 0, 0), "白色": (255, 255, 255), "灰色": (128, 128, 128),
        }
        for name, pixel in palette.items():
            with self.subTest(color=name):
                self.assertEqual(estimate_dominant_color_hsv([*palette.values(), pixel]), name)
        self.assertEqual(estimate_dominant_color_hsv([palette["蓝色"], palette["红色"]]), "红色")
        self.assertIsNone(estimate_dominant_color_hsv([]))

    def test_invalid_rgb_components(self):
        for pixel in ((256, 0, 0), (-1, 0, 0), (True, 0, 0), (1.0, 0, 0), (0, 0)):
            with self.subTest(pixel=pixel), self.assertRaises(ValueError):
                estimate_dominant_color_hsv([pixel])
