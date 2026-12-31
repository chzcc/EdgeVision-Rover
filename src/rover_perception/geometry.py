"""Pinhole projection for registered depth and capture-time optical poses."""

import math
from dataclasses import dataclass

from rover_memory.types import KeyframePose, Point3D, Pose3D, Quaternion, check_stamp


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    depth_scale_m_per_unit: float
    min_depth_m: float
    max_depth_m: float
    calibration_id: str

    def __post_init__(self):
        if any(type(n) is not int or n <= 0 for n in (self.width, self.height)):
            raise ValueError("image dimensions must be positive integers")
        if not (0 <= self.cx < self.width and 0 <= self.cy < self.height):
            raise ValueError("principal point outside image")
        for value in (self.fx, self.fy, self.depth_scale_m_per_unit, self.min_depth_m):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("focal lengths, scale and minimum depth must be positive")
        if not math.isfinite(self.max_depth_m) or self.max_depth_m <= self.min_depth_m:
            raise ValueError("invalid depth limits")
        if not self.calibration_id.strip():
            raise ValueError("missing calibration ID")


def raw_to_depth_m(raw_value: int | float, intrinsics: CameraIntrinsics) -> float | None:
    """Use the calibrated scale (0.001 for mm, 1 for metres)."""
    depth = raw_value * intrinsics.depth_scale_m_per_unit
    if intrinsics.min_depth_m <= depth <= intrinsics.max_depth_m:
        return depth
    return None


def pixel_to_camera_optical(
    u: float, v: float, depth_m: float, intrinsics: CameraIntrinsics, aligned: bool = True
) -> Point3D:
    if not aligned:
        raise ValueError("depth must be registered to RGB")
    if not (0 <= u < intrinsics.width and 0 <= v < intrinsics.height):
        raise ValueError("pixel outside image")
    if not intrinsics.min_depth_m <= depth_m <= intrinsics.max_depth_m:
        raise ValueError("invalid depth in metres")
    return (
        (u - intrinsics.cx) * depth_m / intrinsics.fx,
        (v - intrinsics.cy) * depth_m / intrinsics.fy,
        depth_m,
    )


def normalize_quaternion(xyzw: Quaternion) -> Quaternion:
    if len(xyzw) != 4 or not all(map(math.isfinite, xyzw)):
        raise ValueError("expected four finite quaternion components")
    scale = max(map(abs, xyzw))
    if not scale:
        raise ValueError("zero quaternion")
    x, y, z, w = (component / scale for component in xyzw)
    norm = math.hypot(x, y, z, w)
    return x / norm, y / norm, z / norm, w / norm


def transform_point(point_xyz: Point3D, pose: Pose3D) -> Point3D:
    """Rotate p using t = 2 * cross(q.xyz, p), then add translation."""
    return _transform_unit(point_xyz, normalize_quaternion(pose.xyzw), pose.xyz_m)


def _transform_unit(point_xyz: Point3D, rotation: Quaternion, translation: Point3D) -> Point3D:
    px, py, pz = point_xyz
    x, y, z, w = rotation
    tx = 2 * (y * pz - z * py)
    ty = 2 * (z * px - x * pz)
    tz = 2 * (x * py - y * px)
    dx, dy, dz = translation
    return (
        px + w * tx + y * tz - z * ty + dx,
        py + w * ty + z * tx - x * tz + dy,
        pz + w * tz + x * ty - y * tx + dz,
    )


def pose_to_matrix(pose: Pose3D) -> tuple[Point3D, Point3D, Point3D, Point3D]:
    """Return three rotation rows followed by the translation in metres."""
    x, y, z, w = normalize_quaternion(pose.xyzw)
    return (
        (1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)),
        (2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)),
        (2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)),
        pose.xyz_m,
    )


def transform_points_batch(points: list[Point3D], pose: Pose3D) -> list[Point3D]:
    (a, b, c), (d, e, f), (g, h, i), (tx, ty, tz) = pose_to_matrix(pose)
    return [
        (a*x + b*y + c*z + tx, d*x + e*y + f*z + ty, g*x + h*y + i*z + tz)
        for x, y, z in points
    ]


def interpolate_pose(
    pose_a: Pose3D, stamp_a_ns: int, pose_b: Pose3D, stamp_b_ns: int, target_stamp_ns: int,
) -> Pose3D:
    """Interpolate translation and the shortest rotation arc without extrapolation."""
    for stamp in (stamp_a_ns, stamp_b_ns, target_stamp_ns):
        check_stamp(stamp)
    if not stamp_a_ns <= target_stamp_ns <= stamp_b_ns:
        raise ValueError("target stamp outside pose interval")
    qa = normalize_quaternion(pose_a.xyzw)
    if stamp_a_ns == stamp_b_ns:
        return Pose3D(pose_a.xyz_m, qa)

    t = (target_stamp_ns - stamp_a_ns) / (stamp_b_ns - stamp_a_ns)
    xyz = tuple((1 - t) * a + t * b for a, b in zip(pose_a.xyz_m, pose_b.xyz_m))
    qb = normalize_quaternion(pose_b.xyzw)
    dot = math.fsum(a * b for a, b in zip(qa, qb))
    if dot < 0:
        qb = tuple(-v for v in qb)
        dot = -dot
    # Nearly parallel rotations use normalized linear interpolation.
    wa, wb = 1 - t, t
    if dot <= 0.9995:
        angle = math.acos(dot)
        sine = math.sin(angle)
        wa = math.sin((1 - t) * angle) / sine
        wb = math.sin(t * angle) / sine
    rotation = tuple(wa * a + wb * b for a, b in zip(qa, qb))
    return Pose3D(xyz, normalize_quaternion(rotation))


def lookup_keyframe_pose_at_stamp(
    keyframes: dict[str, KeyframePose], stamp_ns: int, *, max_dt_ms: float = 20.0,
) -> KeyframePose | None:
    """Use the nearest bracketing captures, never crossing a map or calibration change."""
    check_stamp(stamp_ns)
    if type(max_dt_ms) not in (float, int) or not 0 <= max_dt_ms < math.inf:
        raise ValueError("invalid pose lookup tolerance")
    left = right = exact = None
    for frame in keyframes.values():
        if frame.stamp_ns == stamp_ns:
            if exact is None or frame.keyframe_id < exact.keyframe_id:
                exact = frame
        elif frame.stamp_ns < stamp_ns:
            if left is None or (-frame.stamp_ns, frame.keyframe_id) < (-left.stamp_ns, left.keyframe_id):
                left = frame
        elif right is None or (frame.stamp_ns, frame.keyframe_id) < (right.stamp_ns, right.keyframe_id):
            right = frame
    if exact is not None:
        return exact
    if (left is None or right is None or left.map_id != right.map_id
            or left.calibration_id != right.calibration_id
            or max(stamp_ns - left.stamp_ns, right.stamp_ns - stamp_ns) > max_dt_ms * 1_000_000):
        return None
    pose = interpolate_pose(left.camera_to_map, left.stamp_ns, right.camera_to_map,
                            right.stamp_ns, stamp_ns)
    return KeyframePose(left.map_id, max(left.revision, right.revision), f"interp-{stamp_ns}",
                        stamp_ns, pose, left.calibration_id)


def optical_to_base_link_pose() -> Pose3D:
    """Level forward-facing camera, coincident origins: (x,y,z) -> (z,-x,-y)."""
    return Pose3D((0, 0, 0), (-0.5, 0.5, -0.5, 0.5))


@dataclass(frozen=True)
class SyncResult:
    in_sync: bool
    skew_ms: float


def check_rgb_depth_sync(
    rgb_stamp_ns: int, depth_stamp_ns: int, max_skew_ms: float = 33.0
) -> SyncResult:
    check_stamp(rgb_stamp_ns)
    check_stamp(depth_stamp_ns)
    if not math.isfinite(max_skew_ms) or max_skew_ms < 0:
        raise ValueError("invalid sync tolerance")
    skew_ms = abs(rgb_stamp_ns - depth_stamp_ns) / 1_000_000
    return SyncResult(skew_ms <= max_skew_ms, skew_ms)


def project_observation_to_map(
    u: float,
    v: float,
    raw_depth: int | float,
    intrinsics: CameraIntrinsics,
    keyframe_pose: KeyframePose,
    rgb_stamp_ns: int,
    depth_stamp_ns: int,
    aligned: bool = True,
    max_skew_ms: float = 33.0,
) -> tuple[Point3D, Point3D]:
    """The RGB observation defines the capture stamp for the registered pair."""
    if not aligned:
        raise ValueError("depth must be registered to RGB")
    if not check_rgb_depth_sync(rgb_stamp_ns, depth_stamp_ns, max_skew_ms).in_sync:
        raise ValueError("RGB and depth out of sync")
    if keyframe_pose.stamp_ns != rgb_stamp_ns:
        raise ValueError("missing pose at RGB capture time")
    if keyframe_pose.calibration_id != intrinsics.calibration_id:
        raise ValueError("calibration mismatch")
    depth_m = raw_to_depth_m(raw_depth, intrinsics)
    if depth_m is None:
        raise ValueError("invalid raw depth")
    camera = pixel_to_camera_optical(u, v, depth_m, intrinsics)
    return camera, transform_point(camera, keyframe_pose.camera_to_map)
