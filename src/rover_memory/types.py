"""Offline v0 records. Positions are in metres and stamps in ROS nanoseconds."""

import math
from dataclasses import dataclass, field
from enum import Enum

Point3D = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


def check_stamp(stamp_ns: int) -> None:
    if type(stamp_ns) is not int:
        raise ValueError("expected integer ROS nanoseconds")


@dataclass(frozen=True)
class Pose3D:
    xyz_m: Point3D
    xyzw: Quaternion

    def __post_init__(self):
        if len(self.xyz_m) != 3 or not all(map(math.isfinite, self.xyz_m)):
            raise ValueError("expected a finite translation")
        if len(self.xyzw) != 4 or not math.isclose(math.hypot(*self.xyzw), 1, abs_tol=1e-6):
            raise ValueError("expected a unit quaternion in xyzw order")


@dataclass(frozen=True)
class KeyframePose:
    map_id: str
    revision: int
    keyframe_id: str
    stamp_ns: int
    camera_to_map: Pose3D
    calibration_id: str

    def __post_init__(self):
        check_stamp(self.stamp_ns)


class ObjectState(str, Enum):
    ACTIVE = "ACTIVE"
    PENDING_RECHECK = "PENDING_RECHECK"
    ABSENT = "ABSENT"


@dataclass
class ObjectInstance:
    instance_id: str
    category: str
    color: str | None
    xyz_m: Point3D
    camera_xyz_m: Point3D | None = None
    keyframe_id: str | None = None
    state: ObjectState = ObjectState.ACTIVE
    last_observed_ns: int | None = None
    last_confirmed_ns: int | None = None
    last_evidence_id: str | None = None
    failed_verify_count: int = 0

    def __post_init__(self):
        for stamp in (self.last_observed_ns, self.last_confirmed_ns):
            if stamp is not None:
                check_stamp(stamp)


class QueryStatus(str, Enum):
    CANDIDATE = "CANDIDATE"
    AMBIGUOUS = "AMBIGUOUS"
    UNKNOWN = "UNKNOWN"
    STALE_MAP = "STALE_MAP"


class VerifyStatus(str, Enum):
    CONFIRMED = "CONFIRMED"
    REJECTED = "REJECTED"
    INSUFFICIENT = "INSUFFICIENT"
    STALE_MAP = "STALE_MAP"


@dataclass(frozen=True)
class QueryRequest:
    map_id: str
    revision: int
    category: str
    color: str | None = None
    near: str | None = None
    near_m: float | None = None
    task_id: str = ""
    instruction: str = ""


@dataclass(frozen=True)
class Candidate:
    xyz_m: Point3D
    reference_ids: tuple[str, ...]
    reason: str
    evidence_stamp_ns: int | None


@dataclass
class QueryResponse:
    status: QueryStatus
    candidate_ids: list[str] = field(default_factory=list)
    candidates: dict[str, Candidate] = field(default_factory=dict)


@dataclass(frozen=True)
class VerifyRequest:
    map_id: str
    revision: int
    instance_id: str
    settled_stamp_ns: int
    task_id: str = ""
    attempt: int = 1

    def __post_init__(self):
        check_stamp(self.settled_stamp_ns)


@dataclass(frozen=True)
class VerifyResponse:
    status: VerifyStatus
    reason: str
    frame_stamp_ns: int | None = None
    evidence_id: str | None = None
