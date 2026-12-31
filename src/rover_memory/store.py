"""In-memory semantic map for synthetic snapshots and observations."""

import math

from rover_perception.geometry import transform_point

from .types import (
    Candidate, KeyframePose, ObjectInstance, ObjectState, QueryRequest, QueryResponse,
    QueryStatus, VerifyRequest, VerifyResponse, VerifyStatus, check_stamp,
)


class SemanticMapStore:
    def __init__(self, map_id: str | None = None, revision: int = 0, failure_threshold: int = 2):
        if type(failure_threshold) is not int or failure_threshold < 2:
            raise ValueError("first failure must allow a recheck")
        self.failure_threshold = failure_threshold
        self.map_id = None
        self.revision = 0
        self.objects: dict[str, ObjectInstance] = {}
        self.keyframes: dict[str, KeyframePose] = {}
        if map_id is not None:
            self.reset_map(map_id, revision)

    def reset_map(self, new_map_id: str, revision: int = 0) -> None:
        if not new_map_id or type(revision) is not int or revision < 0:
            raise ValueError("invalid map ID or revision")
        self.map_id = new_map_id
        self.revision = revision
        self.objects.clear()
        self.keyframes.clear()

    def _current(self, map_id: str, revision: int) -> bool:
        return (self.map_id is not None and map_id == self.map_id
                and type(revision) is int and revision == self.revision)

    def upsert_object(self, obj: ObjectInstance) -> None:
        if self.map_id is None:
            raise ValueError("no map session")
        self.objects[obj.instance_id] = obj

    def load_snapshot(self, snapshot_dict: dict) -> None:
        objects = [
            ObjectInstance(item["id"], item["category"], item.get("color"), tuple(item["xyz_m"]))
            for item in snapshot_dict["objects"]
        ]
        self.reset_map(snapshot_dict["map_id"], snapshot_dict["revision"])
        for obj in objects:
            self.upsert_object(obj)

    def ingest_keyframe_pose(self, kf: KeyframePose) -> int:
        """Return the count of bound objects skipped for missing local geometry."""
        if (self.map_id is None or kf.map_id != self.map_id
                or type(kf.revision) is not int or kf.revision < self.revision):
            raise ValueError("STALE_MAP")
        previous = self.keyframes.get(kf.keyframe_id)
        if previous is not None:
            if previous == kf:
                return 0
            if previous.revision == kf.revision:
                raise ValueError("pose correction requires a new revision")
            if previous.stamp_ns != kf.stamp_ns or previous.calibration_id != kf.calibration_id:
                raise ValueError("keyframe capture or calibration changed")

        # Several different keyframes may receive corrections in the same revision.
        skipped = 0
        for obj in self.objects.values():
            if obj.keyframe_id != kf.keyframe_id:
                continue
            if obj.camera_xyz_m is None:
                skipped += 1
            else:
                obj.xyz_m = transform_point(obj.camera_xyz_m, kf.camera_to_map)
        self.revision = kf.revision
        self.keyframes[kf.keyframe_id] = kf
        return skipped

    def query_objects(
        self, req: QueryRequest, include_pending_recheck: bool = False
    ) -> QueryResponse:
        if not self._current(req.map_id, req.revision):
            return QueryResponse(QueryStatus.STALE_MAP)
        if req.near is not None and (
            req.near_m is None or not math.isfinite(req.near_m) or req.near_m < 0
        ):
            raise ValueError("near requires a nonnegative distance in metres")

        allowed = {ObjectState.ACTIVE}
        if include_pending_recheck:
            allowed.add(ObjectState.PENDING_RECHECK)
        visible = [obj for obj in self.objects.values() if obj.state in allowed]
        reason = f"category={req.category}"
        if req.color is not None:
            reason += f", color={req.color}"
        if req.near is not None:
            ref_points = [(ref.instance_id, ref.xyz_m[0], ref.xyz_m[1])
                          for ref in visible if ref.category == req.near]
            if not ref_points:
                return QueryResponse(QueryStatus.UNKNOWN)
            ref_points.sort()
            radius = req.near_m
            near_m_sq = float(radius) * radius
            # Near the boundary, squaring a rounded radius can change inclusion.
            margin = 4 * math.ulp(near_m_sq)
            lower = near_m_sq - margin if math.isfinite(near_m_sq) else 0
            upper = near_m_sq + margin
            reason += f", near={req.near} within {radius} m"

        matches = {}
        for obj in visible:
            if obj.category != req.category or (req.color is not None and obj.color != req.color):
                continue
            references = ()
            if req.near is not None:
                ox, oy, _ = obj.xyz_m
                nearby = []
                for ref_id, rx, ry in ref_points:
                    if ref_id == obj.instance_id:
                        continue
                    dx = ox - rx
                    if abs(dx) > radius:
                        continue
                    dy = oy - ry
                    distance_sq = dx * dx + dy * dy
                    if lower <= distance_sq <= upper:
                        within = math.hypot(dx, dy) <= radius
                    else:
                        within = distance_sq <= near_m_sq
                    if within:
                        nearby.append(ref_id)
                if not nearby:
                    continue
                references = tuple(nearby)
            stamp = obj.last_observed_ns
            if stamp is None:
                stamp = obj.last_confirmed_ns
            matches[obj.instance_id] = Candidate(obj.xyz_m, references, reason, stamp)

        if not matches:
            return QueryResponse(QueryStatus.UNKNOWN)
        status = QueryStatus.CANDIDATE if len(matches) == 1 else QueryStatus.AMBIGUOUS
        return QueryResponse(status, sorted(matches), matches)

    def verify_observation(
        self,
        req: VerifyRequest,
        frame_stamp_ns: int,
        observed_match: bool,
        evidence_sufficient: bool,
        evidence_id: str,
    ) -> VerifyResponse:
        if not self._current(req.map_id, req.revision):
            return VerifyResponse(VerifyStatus.STALE_MAP, "STALE_MAP")
        obj = self.objects.get(req.instance_id)
        if obj is None:
            return VerifyResponse(VerifyStatus.INSUFFICIENT, "UNKNOWN_INSTANCE")
        check_stamp(frame_stamp_ns)
        if frame_stamp_ns <= req.settled_stamp_ns:
            return VerifyResponse(VerifyStatus.INSUFFICIENT, "STALE_FRAME_BEFORE_SETTLED")
        if not evidence_sufficient:
            return VerifyResponse(VerifyStatus.INSUFFICIENT, "INSUFFICIENT_EVIDENCE", frame_stamp_ns)

        if observed_match:
            obj.state = ObjectState.ACTIVE
            obj.failed_verify_count = 0
            obj.last_observed_ns = obj.last_confirmed_ns = frame_stamp_ns
            obj.last_evidence_id = evidence_id
            return VerifyResponse(VerifyStatus.CONFIRMED, "MATCH", frame_stamp_ns, evidence_id)

        obj.failed_verify_count += 1
        if obj.failed_verify_count >= self.failure_threshold:
            obj.state = ObjectState.ABSENT
        elif obj.state == ObjectState.ACTIVE:
            obj.state = ObjectState.PENDING_RECHECK
        return VerifyResponse(VerifyStatus.REJECTED, "NO_MATCH", frame_stamp_ns, evidence_id)
