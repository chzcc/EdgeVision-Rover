"""Multi-view association in map coordinates and synthetic instance metrics."""

import math
from collections import Counter
from dataclasses import dataclass, replace
from statistics import fmean

from rover_perception.geometry import transform_point

from .store import SemanticMapStore
from .types import ObjectInstance, ObjectState, Point3D, check_stamp


@dataclass(frozen=True)
class DetectionObservation:
    observation_id: str
    keyframe_id: str
    stamp_ns: int
    category: str
    color: str | None
    camera_xyz_m: Point3D
    map_xyz_m: Point3D
    confidence: float
    appearance_embedding: tuple[float, ...] | None = None
    evidence_id: str | None = None
    truth_id: str | None = None

    def __post_init__(self):
        check_stamp(self.stamp_ns)
        if isinstance(self.confidence, bool) or not 0 < self.confidence <= 1:
            raise ValueError("confidence must be finite and in (0, 1]")
        for point in (self.camera_xyz_m, self.map_xyz_m):
            if len(point) != 3 or not all(map(math.isfinite, point)):
                raise ValueError("expected a finite 3D point")
        if self.appearance_embedding is not None:
            norm = math.hypot(*self.appearance_embedding)
            if not norm or not math.isfinite(norm):
                raise ValueError("appearance requires a finite, nonzero vector")


@dataclass(frozen=True)
class FusionConfig:
    max_distance_m: float = 0.6
    require_same_category: bool = True
    require_same_color: bool = True
    min_appearance_cosine: float | None = 0.6
    reassociate_pending_recheck: bool = True

    def __post_init__(self):
        if not math.isfinite(self.max_distance_m) or self.max_distance_m < 0:
            raise ValueError("expected nonnegative finite distance")
        if self.min_appearance_cosine is not None and not -1 <= self.min_appearance_cosine <= 1:
            raise ValueError("cosine threshold outside [-1, 1]")


def _centroid(history: list[DetectionObservation]) -> Point3D:
    weight = math.fsum(o.confidence for o in history)
    return tuple(
        math.fsum(o.map_xyz_m[i] * o.confidence for o in history) / weight
        for i in range(3)
    )


class MultiViewInstanceFusion:
    def __init__(self, config: FusionConfig = FusionConfig()):
        self.config = config
        self.observations_by_instance: dict[str, list[DetectionObservation]] = {}
        self._map_id = None
        self._next_id = 1

    def _matches(self, obj: ObjectInstance, obs: DetectionObservation) -> bool:
        cfg = self.config
        if obj.state != ObjectState.ACTIVE and not (
            cfg.reassociate_pending_recheck and obj.state == ObjectState.PENDING_RECHECK
        ):
            return False
        if cfg.require_same_category and obj.category != obs.category:
            return False
        if cfg.require_same_color and obj.color and obs.color and obj.color != obs.color:
            return False

        # Keep the most recently supplied descriptor across views without one.
        incoming = obs.appearance_embedding
        if incoming is None or cfg.min_appearance_cosine is None:
            return True
        history = self.observations_by_instance.get(obj.instance_id, [])
        previous = next((o.appearance_embedding for o in reversed(history)
                         if o.appearance_embedding is not None), None)
        if previous is None:
            return True
        if len(previous) != len(incoming):
            return False
        a, b = math.hypot(*previous), math.hypot(*incoming)
        cosine = math.fsum((x / a) * (y / b) for x, y in zip(previous, incoming))
        return cosine >= cfg.min_appearance_cosine

    def ingest_observation(
        self, store: SemanticMapStore, obs: DetectionObservation
    ) -> tuple[str, bool]:
        if store.map_id is None:
            raise ValueError("no map session")
        if self._map_id != store.map_id:
            self.observations_by_instance.clear()
            self._next_id = 1
            self._map_id = store.map_id
        frame = store.keyframes.get(obs.keyframe_id)
        if frame is not None and frame.stamp_ns != obs.stamp_ns:
            raise ValueError("missing pose at capture time")

        candidates = []
        for obj in store.objects.values():
            distance = math.dist(obj.xyz_m, obs.map_xyz_m)
            if distance <= self.config.max_distance_m and self._matches(obj, obs):
                candidates.append((distance, obj.instance_id))
        if candidates:
            _, instance_id = min(candidates)
            obj = store.objects[instance_id]
        else:
            while f"inst-{self._next_id:03d}" in store.objects:
                self._next_id += 1
            instance_id = f"inst-{self._next_id:03d}"
            self._next_id += 1
            obj = ObjectInstance(instance_id, obs.category, obs.color, obs.map_xyz_m)
            store.upsert_object(obj)

        history = self.observations_by_instance.setdefault(instance_id, [])
        history.append(obs)
        obj.xyz_m = _centroid(history)
        if not obj.color:
            obj.color = obs.color
        if obj.last_observed_ns is None or obs.stamp_ns >= obj.last_observed_ns:
            obj.last_observed_ns = obs.stamp_ns
            obj.camera_xyz_m = obs.camera_xyz_m
            obj.keyframe_id = obs.keyframe_id
        if obs.evidence_id is not None:
            obj.last_evidence_id = obs.evidence_id
        if obj.state == ObjectState.PENDING_RECHECK:
            obj.state = ObjectState.ACTIVE
            obj.failed_verify_count = 0
        return instance_id, not candidates

    def reproject_instances(self, store: SemanticMapStore) -> int:
        """Apply the latest pose per capture after all corrections in a revision."""
        if self._map_id != store.map_id and self.observations_by_instance:
            raise ValueError("STALE_MAP")
        updates = {}
        for instance_id, history in self.observations_by_instance.items():
            if instance_id not in store.objects:
                raise ValueError("STALE_MAP")
            corrected = []
            for obs in history:
                frame = store.keyframes.get(obs.keyframe_id)
                if frame is None or frame.stamp_ns != obs.stamp_ns:
                    raise ValueError("missing pose at capture time")
                point = transform_point(obs.camera_xyz_m, frame.camera_to_map)
                corrected.append(replace(obs, map_xyz_m=point))
            updates[instance_id] = corrected

        for instance_id, history in updates.items():
            self.observations_by_instance[instance_id] = history
            store.objects[instance_id].xyz_m = _centroid(history)
        return len(updates)


EvaluationInstance = tuple[str, str, Point3D, list[DetectionObservation]]


def build_single_frame_baseline(observations: list[DetectionObservation]) -> list[EvaluationInstance]:
    return [(o.observation_id, o.category, o.map_xyz_m, [o]) for o in observations]


def evaluate_fusion_against_truth(
    instances: list[EvaluationInstance],
    truth_objects: dict[str, tuple[str, Point3D]],
    match_radius_m: float = 0.6,
) -> dict:
    """Count distinct archives per truth and mixed archives even outside the radius.

    Use the closest in-radius, same-category estimate per truth for position
    error. An unlabelled instance falls back to its nearest spatial match.
    """
    if not math.isfinite(match_radius_m) or match_radius_m < 0:
        raise ValueError("invalid match radius")
    archives = Counter()
    wrong_merges = 0
    errors = {}
    for _, category, point, history in instances:
        labels = {o.truth_id for o in history if o.truth_id}
        archives.update(labels)
        wrong_merges += len(labels) > 1
        nearest = min(
            ((math.dist(point, xyz), key) for key, (kind, xyz) in truth_objects.items()
             if kind == category and (not labels or key in labels)),
            default=None,
        )
        if nearest is None or nearest[0] > match_radius_m:
            continue
        distance, key = nearest
        if not labels:
            archives[key] += 1
        errors[key] = min(distance, errors.get(key, math.inf))
    return {
        "instance_count": len(instances),
        "duplicate_count": sum(n - 1 for n in archives.values()),
        "wrong_merge_count": wrong_merges,
        "matched_truth_count": len(errors),
        "total_truth_count": len(truth_objects),
        "mean_position_error_m": fmean(errors.values()) if errors else None,
        "max_position_error_m": max(errors.values(), default=None),
    }
