"""Multi-view association in map coordinates and synthetic instance metrics."""

import math
from collections import Counter
from dataclasses import dataclass, replace
from statistics import fmean, median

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
    uncertainty_m: float | None = None

    def __post_init__(self):
        check_stamp(self.stamp_ns)
        if isinstance(self.confidence, bool) or not 0 < self.confidence <= 1:
            raise ValueError("confidence must be finite and in (0, 1]")
        u = self.uncertainty_m
        if u is not None and (type(u) not in (int, float) or not 0 <= u < math.inf):
            raise ValueError("uncertainty_m must be finite and nonnegative")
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
    outlier_distance_m: float | None = 0.25

    def __post_init__(self):
        if not math.isfinite(self.max_distance_m) or self.max_distance_m < 0:
            raise ValueError("expected nonnegative finite distance")
        if self.min_appearance_cosine is not None and not -1 <= self.min_appearance_cosine <= 1:
            raise ValueError("cosine threshold outside [-1, 1]")
        limit = self.outlier_distance_m
        if limit is not None and (type(limit) not in (int, float) or not 0 <= limit < math.inf):
            raise ValueError("expected nonnegative finite outlier distance")


def _centroid(history: list[DetectionObservation], limit: float | None) -> Point3D:
    if limit is not None and len(history) >= 3:
        center = tuple(median(axis) for axis in zip(*(o.map_xyz_m for o in history)))
        inliers = [o for o in history if math.dist(o.map_xyz_m, center) <= limit]
        if inliers:
            history = inliers
    weights = [
        o.confidence if o.uncertainty_m is None else
        o.confidence / (1.0 + o.uncertainty_m * o.uncertainty_m)
        for o in history
    ]
    weight = math.fsum(weights)
    if not weight:
        # Scale out the smallest denominator if every squared uncertainty overflowed.
        norms = [math.hypot(1.0, o.uncertainty_m) for o in history]
        scale = min(norms)
        weights = [o.confidence * (scale / n) ** 2 for o, n in zip(history, norms)]
        weight = math.fsum(weights)
    return tuple(
        math.fsum(o.map_xyz_m[i] * w for o, w in zip(history, weights)) / weight
        for i in range(3)
    )


class MultiViewInstanceFusion:
    def __init__(self, config: FusionConfig = FusionConfig()):
        self.config = config
        self.observations_by_instance: dict[str, list[DetectionObservation]] = {}
        self.prototype_embeddings: dict[str, tuple[float, ...]] = {}
        self._embedding_sums: dict[str, tuple[float, tuple[float, ...]]] = {}
        self._map_id = None
        self._next_id = 1

    def _add_embedding(self, instance_id: str, embedding: tuple[float, ...] | None) -> None:
        if embedding is None:
            return
        # Keep a shared scale so even large finite descriptors can be summed
        # without overflow or changing their relative weights.
        scale = max(map(abs, embedding))
        previous = self._embedding_sums.get(instance_id)
        if previous is None:
            total = tuple(v / scale for v in embedding)
        else:
            old_scale, old_total = previous
            scale = max(scale, old_scale)
            factor = old_scale / scale
            total = tuple(a * factor + b / scale for a, b in zip(old_total, embedding))
        self._embedding_sums[instance_id] = scale, total
        # Normalizing the sum is equivalent to normalizing the mean.
        norm = math.hypot(*total)
        if norm:
            self.prototype_embeddings[instance_id] = tuple(v / norm for v in total)
        else:
            self.prototype_embeddings.pop(instance_id, None)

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

        incoming = obs.appearance_embedding
        if incoming is None:
            return True
        previous = self._embedding_sums.get(obj.instance_id)
        if previous is not None and len(previous[1]) != len(incoming):
            return False
        prototype = self.prototype_embeddings.get(obj.instance_id)
        if prototype is None or cfg.min_appearance_cosine is None:
            return True
        norm = math.hypot(*incoming)
        cosine = math.fsum(x * (y / norm) for x, y in zip(prototype, incoming))
        return cosine >= cfg.min_appearance_cosine

    def ingest_observation(
        self, store: SemanticMapStore, obs: DetectionObservation
    ) -> tuple[str, bool]:
        return self.ingest_frame_observations(store, [obs])[0]

    def ingest_frame_observations(
        self, store: SemanticMapStore, observations: list[DetectionObservation]
    ) -> list[tuple[str, bool]]:
        """Assign a single capture against the pre-frame map, then write in input order."""
        if store.map_id is None:
            raise ValueError("no map session")
        if self._map_id != store.map_id:
            self.observations_by_instance.clear()
            self.prototype_embeddings.clear()
            self._embedding_sums.clear()
            self._next_id = 1
            self._map_id = store.map_id
        if not observations:
            return []
        first = observations[0]
        if any(o.keyframe_id != first.keyframe_id or o.stamp_ns != first.stamp_ns
               for o in observations):
            raise ValueError("expected one keyframe and capture stamp")
        frame = store.keyframes.get(first.keyframe_id)
        if frame is not None and frame.stamp_ns != first.stamp_ns:
            raise ValueError("missing pose at capture time")

        edges = []
        for index, obs in enumerate(observations):
            for obj in store.objects.values():
                distance = math.dist(obj.xyz_m, obs.map_xyz_m)
                if distance <= self.config.max_distance_m and self._matches(obj, obs):
                    edges.append((distance, index, obj.instance_id))

        if len(observations) == 1:
            # Preserve the linear nearest-neighbor search for individual observations.
            return [self._record(store, first, min(edges)[2] if edges else None)]

        assignments = {}
        used_instances = set()
        edges.sort()
        for _, index, instance_id in edges:
            if index not in assignments and instance_id not in used_instances:
                assignments[index] = instance_id
                used_instances.add(instance_id)
        return [self._record(store, obs, assignments.get(i)) for i, obs in enumerate(observations)]

    def _record(
        self, store: SemanticMapStore, obs: DetectionObservation, instance_id: str | None
    ) -> tuple[str, bool]:
        created = instance_id is None
        if instance_id is None:
            while f"inst-{self._next_id:03d}" in store.objects:
                self._next_id += 1
            instance_id = f"inst-{self._next_id:03d}"
            self._next_id += 1
            obj = ObjectInstance(instance_id, obs.category, obs.color, obs.map_xyz_m)
            store.upsert_object(obj)
        else:
            obj = store.objects[instance_id]

        history = self.observations_by_instance.setdefault(instance_id, [])
        history.append(obs)
        self._add_embedding(instance_id, obs.appearance_embedding)
        obj.xyz_m = _centroid(history, self.config.outlier_distance_m)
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
        return instance_id, created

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

        # Pose changes affect only geometry. The descriptors and their sums stay valid.
        for instance_id, history in updates.items():
            self.observations_by_instance[instance_id] = history
            store.objects[instance_id].xyz_m = _centroid(history, self.config.outlier_distance_m)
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
