"""Verify an instance using newly captured, registered RGB-D evidence."""

import math
from dataclasses import dataclass, replace

from rover_memory.reranker import cosine_similarity, estimate_dominant_color_hsv
from rover_memory.store import SemanticMapStore
from rover_memory.types import KeyframePose, ObjectState, Point3D, VerifyRequest, VerifyResponse

from .depth_estimator import ObjectDepthEstimate, estimate_object_depth_3d
from .geometry import CameraIntrinsics, check_rgb_depth_sync, transform_point


@dataclass(frozen=True)
class VisualVerifyConfig:
    max_position_error_m: float = 0.60
    min_valid_pixels: int = 8
    foreground_band_m: float = 0.25
    max_depth_std_m: float = 0.20
    apply_surface_offset: bool = True
    expected_color: str | None = None
    check_object_color: bool = True
    target_embedding: tuple[float, ...] | None = None
    min_appearance_cosine: float = 0.60
    near_category: str | None = None
    near_m: float | None = None
    min_detection_confidence: float = 0.0

    def __post_init__(self):
        if type(self.min_valid_pixels) is not int or self.min_valid_pixels < 1:
            raise ValueError("min_valid_pixels must be a positive integer")
        for name in ("max_position_error_m", "foreground_band_m", "max_depth_std_m", "near_m"):
            value = getattr(self, name)
            if name == "near_m" and value is None:
                continue
            if type(value) not in (int, float) or not 0 <= value < math.inf:
                raise ValueError(f"{name} must be finite and nonnegative")
        for name, lower in (("min_appearance_cosine", -1), ("min_detection_confidence", 0)):
            value = getattr(self, name)
            if type(value) not in (int, float) or not lower <= value <= 1:
                raise ValueError(f"{name} must be in [{lower}, 1]")


@dataclass(frozen=True)
class VisualCandidateDetection:
    category: str
    bbox_xyxy: tuple[float, float, float, float] | None = None
    mask: list[list[bool]] | None = None
    confidence: float = 1.0
    appearance_embedding: tuple[float, ...] | None = None


@dataclass(frozen=True)
class VisualVerifyOutcome:
    response: VerifyResponse
    detail_reason: str
    matched_map_xyz_m: Point3D | None = None
    position_error_m: float | None = None
    depth_estimate: ObjectDepthEstimate | None = None
    observed_color: str | None = None
    appearance_cosine: float | None = None
    checked_detection_count: int = 0
    sufficient_detection_count: int = 0


def _references(store, req, config, reference_category_points):
    category = config.near_category
    if category is None or config.near_m is None:
        return None
    if reference_category_points is not None:
        return reference_category_points.get(category, [])
    return [obj.xyz_m for obj in store.objects.values()
            if obj.state == ObjectState.ACTIVE and obj.category == category
            and obj.instance_id != req.instance_id]


def _match_reason(config, error, color, target_color, cosine, xyz, references):
    if not error <= config.max_position_error_m:
        return "POSITION_ERROR_EXCEEDED"
    if target_color is not None and color != target_color:
        return "COLOR_MISMATCH"
    if config.target_embedding is not None and (
        cosine is None or cosine < config.min_appearance_cosine
    ):
        return "APPEARANCE_MISMATCH"
    if references is not None and not any(
        math.hypot(xyz[0] - x, xyz[1] - y) <= config.near_m for x, y, _ in references
    ):
        return "NEAR_CONSTRAINT_FAILED"
    return "MATCH"


def verify_instance_from_rgbd(
    store: SemanticMapStore,
    req: VerifyRequest,
    *,
    frame_stamp_ns: int,
    depth_stamp_ns: int,
    depth_map,
    rgb_map,
    intrinsics: CameraIntrinsics,
    keyframe_pose: KeyframePose,
    detections: list[VisualCandidateDetection],
    evidence_id: str,
    aligned: bool = False,
    max_skew_ms: float = 33.0,
    config: VisualVerifyConfig = VisualVerifyConfig(),
    reference_category_points: dict[str, list[Point3D]] | None = None,
) -> VisualVerifyOutcome:
    """Let the store gate the capture and apply at most one state transition."""
    if aligned is not True:
        raise ValueError("depth must be registered to RGB")
    gate = store.verify_observation(req, frame_stamp_ns, False, False, evidence_id)
    if gate.reason != "INSUFFICIENT_EVIDENCE":
        return VisualVerifyOutcome(gate, gate.reason)
    if not check_rgb_depth_sync(frame_stamp_ns, depth_stamp_ns, max_skew_ms).in_sync:
        return VisualVerifyOutcome(gate, "RGB_DEPTH_OUT_OF_SYNC")
    if keyframe_pose.map_id != req.map_id:
        return VisualVerifyOutcome(gate, "POSE_MAP_MISMATCH")
    if keyframe_pose.stamp_ns != frame_stamp_ns:
        return VisualVerifyOutcome(gate, "POSE_STAMP_MISMATCH")
    if keyframe_pose.calibration_id != intrinsics.calibration_id:
        return VisualVerifyOutcome(gate, "CALIBRATION_MISMATCH")

    obj = store.objects[req.instance_id]
    target_color = config.expected_color
    if target_color is None and config.check_object_color:
        target_color = obj.color
    references = _references(store, req, config, reference_category_points)
    checked = sufficient = 0
    first_failure = best = best_rank = None
    for det in detections:
        if not (det.category == obj.category and det.confidence >= config.min_detection_confidence):
            continue
        checked += 1
        est = estimate_object_depth_3d(
            depth_map, rgb_map, intrinsics, bbox_xyxy=det.bbox_xyxy, mask=det.mask,
            method="mask_median" if det.mask is not None else "multilayer_median",
            expected_color=target_color, category=det.category, aligned=aligned,
            apply_surface_offset=config.apply_surface_offset, min_valid_pixels=config.min_valid_pixels,
            foreground_band_m=config.foreground_band_m, max_depth_std_m=config.max_depth_std_m,
        )
        if not est.sufficient:
            if first_failure is None:
                first_failure = est
            continue

        sufficient += 1
        xyz = transform_point(est.camera_xyz_m, keyframe_pose.camera_to_map)
        error = math.dist(xyz, obj.xyz_m)
        color = estimate_dominant_color_hsv(est.foreground_rgb)
        cosine = None
        if config.target_embedding is not None and det.appearance_embedding is not None:
            cosine = cosine_similarity(config.target_embedding, det.appearance_embedding)
        reason = _match_reason(config, error, color, target_color, cosine, xyz, references)
        # Prefer passing evidence. If none passes, explain the closest rejection.
        rank = (reason != "MATCH", error, -det.confidence)
        if best_rank is None or rank < best_rank:
            best_rank = rank
            best = VisualVerifyOutcome(gate, reason, xyz, error, est, color, cosine)

    if not checked:
        response = store.verify_observation(req, frame_stamp_ns, False, True, evidence_id)
        return VisualVerifyOutcome(response, "NO_CATEGORY_DETECTION")
    if not sufficient:
        response = store.verify_observation(req, frame_stamp_ns, False, False, evidence_id)
        return VisualVerifyOutcome(
            response, first_failure.reject_reason or "INSUFFICIENT_VALID_DEPTH",
            depth_estimate=first_failure, checked_detection_count=checked,
        )

    matched = best.detail_reason == "MATCH"
    response = store.verify_observation(req, frame_stamp_ns, matched, True, evidence_id)
    return replace(best, response=response, checked_detection_count=checked,
                   sufficient_detection_count=sufficient)
