"""Registered RGB-D samples stored in capture-time camera optical coordinates."""

import math
from dataclasses import dataclass
from pathlib import Path

from rover_memory.store import SemanticMapStore
from rover_memory.types import Point3D

from .geometry import (
    CameraIntrinsics, check_rgb_depth_sync, pixel_to_camera_optical, raw_to_depth_m,
    transform_point,
)


@dataclass(frozen=True)
class ColoredPoint3D:
    xyz_m: Point3D
    rgb: tuple[int, int, int]
    keyframe_id: str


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

        points = []
        for u, v, raw_depth, rgb in samples:
            if (not isinstance(rgb, (tuple, list)) or len(rgb) != 3
                    or any(type(channel) is not int or not 0 <= channel <= 255 for channel in rgb)):
                raise ValueError("expected three integer RGB components in [0, 255]")
            depth_m = raw_to_depth_m(raw_depth, intrinsics)
            if depth_m is not None:
                points.append((pixel_to_camera_optical(u, v, depth_m, intrinsics), tuple(rgb)))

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

        voxels: dict[tuple[int, int, int], list[ColoredPoint3D]] = {}
        for keyframe_id in sorted(self.local_points_by_keyframe):
            frame = store.keyframes.get(keyframe_id)
            if frame is None:
                raise ValueError("missing keyframe for point cloud")
            for xyz, rgb in self.local_points_by_keyframe[keyframe_id]:
                x, y, z = transform_point(xyz, frame.camera_to_map)
                index = (math.floor(x / voxel_size_m), math.floor(y / voxel_size_m),
                         math.floor(z / voxel_size_m))
                voxels.setdefault(index, []).append(ColoredPoint3D((x, y, z), rgb, keyframe_id))

        cloud = []
        for index in sorted(voxels):
            points = voxels[index]
            count = len(points)
            xyz = tuple(math.fsum(point.xyz_m[axis] for point in points) / count for axis in range(3))
            rgb = tuple(math.floor(sum(point.rgb[channel] for point in points) / count + 0.5)
                        for channel in range(3))
            cloud.append(ColoredPoint3D(xyz, rgb, points[0].keyframe_id))
        return cloud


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
