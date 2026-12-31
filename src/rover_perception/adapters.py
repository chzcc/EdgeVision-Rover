"""Offline adapters for HP60C configuration, YOLO detections and RTAB-Map poses."""

import json
import math
import re
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

from rover_memory.fusion import DetectionObservation, MultiViewInstanceFusion
from rover_memory.store import SemanticMapStore
from rover_memory.types import KeyframePose, Pose3D

from .geometry import (
    CameraIntrinsics, check_rgb_depth_sync, normalize_quaternion,
    project_observation_to_map, transform_point,
)

_CAMERA_TOPICS = ("rgb_image", "rgb_camera_info", "depth_image", "depth_camera_info", "points")
_DETECTOR_TOPICS = ("detections_2d", "detections_3d", "tracking")
_SLAM_TOPICS = ("map_graph", "cloud_map")
_ROS_TOPIC = re.compile(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+")
_LOCAL_PATH = re.compile(
    r"\\|(?:^|[\s=])(?:[a-z]:/|file:|~/|//)|/(?:home|users|root)(?:/|$)", re.I,
)


@dataclass(frozen=True)
class CameraBridgeConfig:
    driver: str
    depth_registered: bool
    camera_topics: dict[str, str]
    detector_upstream: str
    detector_topics: dict[str, str]
    class_map: dict[str, str]
    slam_upstream: str
    slam_topics: dict[str, str]
    clip: dict[str, str | int]


def _check_config_paths(value: object) -> None:
    if isinstance(value, dict):
        for key, item in value.items():
            _check_config_paths(key)
            _check_config_paths(item)
    elif isinstance(value, list):
        for item in value:
            _check_config_paths(item)
    elif isinstance(value, str) and _LOCAL_PATH.search(value):
        raise ValueError("bridge configuration must not contain local paths")


def _config_text(value: object, field: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"expected nonempty text for {field}")
    return value


def _config_topics(section: dict, required: tuple[str, ...]) -> dict[str, str]:
    topics = section.get("topics")
    if not isinstance(topics, dict) or not all(key in topics for key in required):
        raise ValueError(f"expected topics for {', '.join(required)}")
    if any(not isinstance(topic, str) or not _ROS_TOPIC.fullmatch(topic) for topic in topics.values()):
        raise ValueError("topics must be absolute ROS topic names")
    return topics


def load_bridge_config(path: Path | None = None) -> CameraBridgeConfig:
    """Load the bundled or caller-supplied bridge configuration."""
    if path is None:
        path = Path(__file__).with_name("hp60c_bridge_config.json")
    data = json.loads(path.read_text(encoding="utf-8"))
    sections = ("camera", "detector", "slam", "clip")
    if not isinstance(data, dict) or any(not isinstance(data.get(key), dict) for key in sections):
        raise ValueError("expected camera, detector, slam and clip sections")
    _check_config_paths(data)
    camera, detector, slam, clip = (data[key] for key in sections)

    depth_registered = camera.get("depth_registered")
    if type(depth_registered) is not bool:
        raise ValueError("depth_registered must be a boolean")
    class_map = detector.get("class_map")
    if not isinstance(class_map, dict) or not class_map:
        raise ValueError("expected a nonempty detector class_map")
    for label, category in class_map.items():
        _config_text(label, "class_map label")
        _config_text(category, "class_map category")
    for key in ("upstream", "model_arch", "precision"):
        _config_text(clip.get(key), f"clip.{key}")
    for key in ("image_size", "max_text_len"):
        value = clip.get(key)
        if type(value) is not int or value <= 0:
            raise ValueError(f"clip.{key} must be a positive integer")

    return CameraBridgeConfig(
        driver=_config_text(camera.get("driver"), "camera.driver"),
        depth_registered=depth_registered,
        camera_topics=_config_topics(camera, _CAMERA_TOPICS),
        detector_upstream=_config_text(detector.get("upstream"), "detector.upstream"),
        detector_topics=_config_topics(detector, _DETECTOR_TOPICS),
        class_map=class_map,
        slam_upstream=_config_text(slam.get("upstream"), "slam.upstream"),
        slam_topics=_config_topics(slam, _SLAM_TOPICS),
        clip=clip,
    )


@lru_cache(maxsize=1)
def _default_class_map() -> dict[str, str]:
    return load_bridge_config().class_map


def _normalized_label(label: str) -> str:
    return " ".join(label.casefold().split())


def map_detector_class(class_name: str, class_map: dict[str, str] | None = None) -> str | None:
    label = _normalized_label(class_name)
    if not label:
        return None
    defaults = _default_class_map()
    labels = defaults if class_map is None else class_map
    if label in defaults.values() or label in labels.values():
        return label
    return next(
        (category for name, category in labels.items() if _normalized_label(name) == label), None,
    )


def _finite_number(value: object, field: str) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{field} must be finite")
    try:
        number = float(value)
    except OverflowError as error:
        raise ValueError(f"{field} must be finite") from error
    if not math.isfinite(number):
        raise ValueError(f"{field} must be finite")
    return number


def _coordinates(value: object, axes: str) -> tuple[float, ...]:
    if isinstance(value, dict):
        value = [value.get(axis) for axis in axes]
    if not isinstance(value, (list, tuple)) or len(value) != len(axes):
        raise ValueError(f"expected coordinates for {axes}")
    return tuple(_finite_number(component, axis) for axis, component in zip(axes, value))


def _box_center(detection: dict, box_name: str, axes: str) -> tuple[float, ...]:
    box = detection[box_name]
    if not isinstance(box, dict):
        raise ValueError(f"expected {box_name} with a center")
    return _coordinates(box.get("center"), axes)


def yolo_detection_to_observation(
    detection: dict,
    keyframe_pose: KeyframePose,
    intrinsics: CameraIntrinsics,
    rgb_stamp_ns: int,
    depth_stamp_ns: int,
    *,
    raw_depth: int | float | None = None,
    aligned: bool = False,
    max_skew_ms: float = 33.0,
    color: str | None = None,
    appearance_embedding: tuple[float, ...] | None = None,
    evidence_id: str | None = None,
    class_map: dict[str, str] | None = None,
) -> DetectionObservation | None:
    """Convert an aligned detection to an observation at the RGB capture time."""
    if aligned is not True:
        raise ValueError("depth must be registered to RGB")
    class_name = detection.get("class_name")
    if not isinstance(class_name, str):
        raise ValueError("class_name must be text")
    category = map_detector_class(class_name, class_map)
    if category is None:
        return None
    confidence = _finite_number(detection.get("score"), "score")
    if not 0 < confidence <= 1:
        raise ValueError("score must be in (0, 1]")

    if "bbox2d" in detection and raw_depth is not None:
        u, v = _box_center(detection, "bbox2d", "xy")
        camera_xyz_m, map_xyz_m = project_observation_to_map(
            u, v, _finite_number(raw_depth, "raw_depth"), intrinsics, keyframe_pose,
            rgb_stamp_ns, depth_stamp_ns, aligned=aligned, max_skew_ms=max_skew_ms,
        )
    elif "bbox3d" in detection:
        if not check_rgb_depth_sync(rgb_stamp_ns, depth_stamp_ns, max_skew_ms).in_sync:
            raise ValueError("RGB and depth out of sync")
        if keyframe_pose.stamp_ns != rgb_stamp_ns:
            raise ValueError("missing pose at RGB capture time")
        if keyframe_pose.calibration_id != intrinsics.calibration_id:
            raise ValueError("calibration mismatch")
        x, y, z = _box_center(detection, "bbox3d", "xyz")
        if not intrinsics.min_depth_m <= z <= intrinsics.max_depth_m:
            raise ValueError("invalid depth in metres")
        camera_xyz_m = (x, y, z)
        map_xyz_m = transform_point(camera_xyz_m, keyframe_pose.camera_to_map)
    else:
        raise ValueError("expected a 2D box with depth or a 3D box")

    detection_id = detection.get("id")
    if detection_id is None or detection_id == "":
        detection_id = f"{category}:{camera_xyz_m}"
    return DetectionObservation(
        observation_id=f"yolo:{keyframe_pose.keyframe_id}:{rgb_stamp_ns}:{detection_id}",
        keyframe_id=keyframe_pose.keyframe_id,
        stamp_ns=rgb_stamp_ns,
        category=category,
        color=color,
        camera_xyz_m=camera_xyz_m,
        map_xyz_m=map_xyz_m,
        confidence=confidence,
        appearance_embedding=appearance_embedding,
        evidence_id=evidence_id,
    )


def rtabmap_map_graph_to_keyframes(
    map_graph: dict, map_id: str, revision: int, calibration_id: str,
) -> list[KeyframePose]:
    """Decode camera optical to map poses and preserve their capture stamps."""
    node_ids = map_graph.get("poses_id")
    poses = map_graph.get("poses")
    if not isinstance(node_ids, list) or not isinstance(poses, list) or len(node_ids) != len(poses):
        raise ValueError("expected equally sized poses_id and poses lists")
    if any(type(node_id) is not int for node_id in node_ids) or len(set(node_ids)) != len(node_ids):
        raise ValueError("expected unique integer RTAB-Map node IDs")

    if "stamps_ns" in map_graph:
        stamps = map_graph["stamps_ns"]
        if not isinstance(stamps, list) or len(stamps) != len(node_ids):
            raise ValueError("stamps_ns length must match poses_id")
    else:
        node_stamps = map_graph.get("node_stamps_ns")
        if not isinstance(node_stamps, dict) or any(type(key) is not int for key in node_stamps):
            raise ValueError("expected node_stamps_ns keyed by integer node IDs")
        stamps = [node_stamps.get(node_id) for node_id in node_ids]

    keyframes = []
    for node_id, stamp, pose in zip(node_ids, stamps, poses):
        if not isinstance(pose, dict):
            raise ValueError("expected a pose with position and orientation")
        x, y, z = _coordinates(pose.get("position"), "xyz")
        orientation = normalize_quaternion(_coordinates(pose.get("orientation"), "xyzw"))
        keyframes.append(KeyframePose(
            map_id, revision, f"rtabmap-{node_id}", stamp, Pose3D((x, y, z), orientation), calibration_id,
        ))
    return keyframes


def apply_rtabmap_graph_update(
    store: SemanticMapStore,
    fusion: MultiViewInstanceFusion,
    map_graph: dict,
    revision: int,
    calibration_id: str,
) -> int:
    if store.map_id is None:
        raise ValueError("no map session")
    if type(revision) is not int or revision < store.revision:
        raise ValueError("STALE_MAP")
    keyframes = rtabmap_map_graph_to_keyframes(map_graph, store.map_id, revision, calibration_id)

    # Ingest moves individual bound objects before fusion reprojects their full histories.
    previous_revision = store.revision
    previous_keyframes = store.keyframes.copy()
    previous_positions = {key: obj.xyz_m for key, obj in store.objects.items()}
    previous_histories = fusion.observations_by_instance.copy()
    try:
        for keyframe in keyframes:
            store.ingest_keyframe_pose(keyframe)
        return fusion.reproject_instances(store)
    except Exception:
        store.revision = previous_revision
        store.keyframes.clear()
        store.keyframes.update(previous_keyframes)
        for key, xyz_m in previous_positions.items():
            store.objects[key].xyz_m = xyz_m
        fusion.observations_by_instance.update(previous_histories)
        raise
