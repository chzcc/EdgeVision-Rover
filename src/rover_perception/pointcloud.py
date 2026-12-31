"""Registered RGB-D samples stored in capture-time camera optical coordinates."""

import math
from dataclasses import dataclass
from pathlib import Path

from rover_memory.store import SemanticMapStore
from rover_memory.types import Point3D

from .geometry import (
    CameraIntrinsics, _transform_unit, check_rgb_depth_sync, normalize_quaternion, pose_to_matrix,
)


@dataclass(frozen=True)
class ColoredPoint3D:
    xyz_m: Point3D
    rgb: tuple[int, int, int]
    keyframe_id: str


def _valid_samples(samples, intrinsics):
    """Check RGB even for discarded depths, and pixels only for valid depths."""
    width, height = intrinsics.width, intrinsics.height
    scale = intrinsics.depth_scale_m_per_unit
    min_depth, max_depth = intrinsics.min_depth_m, intrinsics.max_depth_m
    for u, v, raw_depth, rgb in samples:
        if not isinstance(rgb, (tuple, list)) or len(rgb) != 3:
            raise ValueError("expected three integer RGB components in [0, 255]")
        for channel in rgb:
            if type(channel) is not int or not 0 <= channel <= 255:
                raise ValueError("expected three integer RGB components in [0, 255]")
        depth = raw_depth * scale
        if not min_depth <= depth <= max_depth:
            continue
        if not (0 <= u < width and 0 <= v < height):
            raise ValueError("pixel outside image")
        yield u, v, depth, rgb


def _near_voxel_face(x, y, z, size, point, translation):
    # Cancellation can put a rotated coordinate on opposite sides of a face
    # in the matrix and cross-product formulas. Bound roundoff in voxel units.
    scale = max(map(abs, (*point, *translation)))
    tolerance = 32 * math.ulp(scale) / size
    return (abs(math.remainder(x / size, 1)) <= tolerance
            or abs(math.remainder(y / size, 1)) <= tolerance
            or abs(math.remainder(z / size, 1)) <= tolerance)


def _accumulate_frame(voxels, corrections, samples, frame, size):
    pose = frame.camera_to_map
    (a, b, c), (d, e, f), (g, h, i), (tx, ty, tz) = pose_to_matrix(pose)
    rotation = normalize_quaternion(pose.xyzw) if any(pose.xyzw[:3]) else None
    floor = math.floor
    for point, (red, green, blue) in samples:
        px, py, pz = point
        x = a*px + b*py + c*pz + tx
        y = d*px + e*py + f*pz + ty
        z = g*px + h*py + i*pz + tz
        if rotation and _near_voxel_face(x, y, z, size, point, pose.xyz_m):
            x, y, z = _transform_unit(point, rotation, pose.xyz_m)
        index = (floor(x / size), floor(y / size), floor(z / size))
        sums = voxels.get(index)
        if sums is None:
            voxels[index] = [1, x, y, z, red, green, blue, frame.keyframe_id]
            continue
        sums[0] += 1
        if sums[0] <= 32:
            sums[1] += x
            sums[2] += y
            sums[3] += z
        else:
            # Keep Kahan corrections only for dense voxels to bound accumulated drift.
            errors = corrections.get(index)
            if errors is None:
                errors = corrections[index] = [0.0, 0.0, 0.0]
            for axis, value in enumerate((x, y, z)):
                previous = sums[axis + 1]
                adjusted = value - errors[axis]
                total = previous + adjusted
                errors[axis] = (total - previous) - adjusted
                sums[axis + 1] = total
        sums[4] += red
        sums[5] += green
        sums[6] += blue


def _voxel_point(sums):
    count, x, y, z, red, green, blue, source = sums
    if count > 1:
        x, y, z = x / count, y / count, z / count
        half = count // 2
        red = (red + half) // count
        green = (green + half) // count
        blue = (blue + half) // count
    return ColoredPoint3D((x, y, z), (red, green, blue), source)


class KeyframePointCloudStore:
    def __init__(self):
        self.local_points_by_keyframe: dict[str, list[tuple[Point3D, tuple[int, int, int]]]] = {}
        self._map_id: str | None = None

    def add_registered_rgbd_samples(
        self,
        store: SemanticMapStore,
        keyframe_id: str,
        samples: list[tuple[float, float, int | float, tuple[int, int, int]]],
        intrinsics: CameraIntrinsics,
        rgb_stamp_ns: int,
        depth_stamp_ns: int,
        *,
        aligned: bool = False,
        max_skew_ms: float = 33.0,
    ) -> int:
        if aligned is not True:
            raise ValueError("depth must be registered to RGB")
        if not check_rgb_depth_sync(rgb_stamp_ns, depth_stamp_ns, max_skew_ms).in_sync:
            raise ValueError("RGB and depth out of sync")
        if store.map_id is None:
            raise ValueError("no map session")
        frame = store.keyframes.get(keyframe_id)
        if frame is None or frame.stamp_ns != rgb_stamp_ns:
            raise ValueError("missing pose at RGB capture time")
        if frame.calibration_id != intrinsics.calibration_id:
            raise ValueError("calibration mismatch")

        fx, fy, cx, cy = intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy
        inv_fx, inv_fy = 1.0 / fx, 1.0 / fy
        points = [
            (((u - cx) * depth * inv_fx, (v - cy) * depth * inv_fy, depth), tuple(rgb))
            for u, v, depth, rgb in _valid_samples(samples, intrinsics)
        ]
        if self._map_id != store.map_id:
            self.local_points_by_keyframe.clear()
            self._map_id = store.map_id
        if points:
            self.local_points_by_keyframe.setdefault(keyframe_id, []).extend(points)
        return len(points)

    def build_map_cloud(
        self, store: SemanticMapStore, *, voxel_size_m: float = 0.05,
    ) -> list[ColoredPoint3D]:
        """Average each voxel, using its lexicographically smallest source keyframe ID.

        Round RGB half up and return voxels in ascending index order.
        """
        if type(voxel_size_m) not in (int, float) or not 0 < voxel_size_m < math.inf:
            raise ValueError("voxel_size_m must be finite and positive")
        if self._map_id != store.map_id and self.local_points_by_keyframe:
            raise ValueError("STALE_MAP")

        # Accumulate count, XYZ sums, RGB sums and the first (smallest) source ID.
        voxels = {}
        corrections = {}
        for keyframe_id in sorted(self.local_points_by_keyframe):
            frame = store.keyframes.get(keyframe_id)
            if frame is None:
                raise ValueError("missing keyframe for point cloud")
            samples = self.local_points_by_keyframe[keyframe_id]
            _accumulate_frame(voxels, corrections, samples, frame, voxel_size_m)

        return [_voxel_point(voxels.pop(index)) for index in sorted(voxels)]


def write_ascii_ply(points: list[ColoredPoint3D], out_path: Path) -> int:
    """Write XYZ and RGB vertices in ASCII PLY format."""
    with out_path.open("w", encoding="ascii", newline="\n") as stream:
        stream.write(
            f"ply\nformat ascii 1.0\nelement vertex {len(points)}\n"
            "property float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
        )
        for point in points:
            stream.write(" ".join(map(str, (*point.xyz_m, *point.rgb))) + "\n")
    return len(points)
