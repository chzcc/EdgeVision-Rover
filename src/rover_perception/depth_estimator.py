"""Foreground estimates from registered depth and half-open [x0,x1) × [y0,y1) boxes."""

import math
from dataclasses import dataclass
from statistics import median, pstdev

from rover_memory.types import Point3D

from .geometry import CameraIntrinsics, pixel_to_camera_optical, raw_to_depth_m


@dataclass(frozen=True)
class ObjectDepthEstimate:
    method: str
    camera_xyz_m: Point3D | None
    extent_m: Point3D | None
    valid_pixel_count: int
    total_pixel_count: int
    valid_ratio: float
    depth_std_m: float | None
    background_rejected_ratio: float
    foreground_rgb: list[tuple[int, int, int]]
    sufficient: bool
    reject_reason: str | None


def _clip_box(bbox_xyxy, width, height):
    if bbox_xyxy is None:
        raise ValueError("bbox_xyxy required for box methods")
    x0, y0, x1, y1 = bbox_xyxy
    if x1 <= x0 or y1 <= y0:
        return 0, 0, 0, 0
    return (max(0, math.floor(x0)), max(0, math.floor(y0)),
            min(width, math.ceil(x1)), min(height, math.ceil(y1)))


def extract_box_rgb(rgb_map, bbox_xyxy) -> list[tuple[int, int, int]]:
    """Round fractional bounds outwards, clip to the image and exclude x1, y1."""
    width = len(rgb_map[0]) if rgb_map else 0
    x0, y0, x1, y1 = _clip_box(bbox_xyxy, width, len(rgb_map))
    return [tuple(rgb_map[v][u]) for v in range(y0, y1) for u in range(x0, x1)]


def _inner_range(start, stop, ratio):
    length = stop - start
    if length <= 0:
        return range(0)
    size = max(1, round(length * ratio))
    first = start + (length - size + 1) // 2
    return range(first, first + size)


def _roi_pixels(intrinsics, method, bbox_xyxy, mask, ratio):
    if method == "mask_median":
        if mask is None:
            raise ValueError("mask required for mask_median")
        for v, row in enumerate(mask):
            for u, selected in enumerate(row):
                if selected == 1:  # Boolean True or a binary mask value.
                    yield u, v
        return
    x0, y0, x1, y1 = _clip_box(bbox_xyxy, intrinsics.width, intrinsics.height)
    if method == "center":
        ratio = 0  # One pixel, choosing the higher index for an even span.
    columns = _inner_range(x0, x1, ratio)
    for v in _inner_range(y0, y1, ratio):
        for u in columns:
            yield u, v


def estimate_object_depth_3d(
    depth_map, rgb_map, intrinsics: CameraIntrinsics, *, bbox_xyxy=None, mask=None,
    method="bbox_trimmed_median", aligned=False, min_valid_pixels=8, inner_crop_ratio=0.6,
    foreground_band_m=0.25, max_depth_std_m=0.20,
) -> ObjectDepthEstimate:
    """Count retained inliers relative to all selected pixels, including holes.

    Background rejection uses only valid depths as its denominator. Nonempty
    rejected estimates retain their diagnostics. Check sufficient before use.
    """
    if aligned is not True:
        raise ValueError("depth must be registered to RGB")
    for name, image in (("depth_map", depth_map), ("rgb_map", rgb_map), ("mask", mask)):
        if image is None and name != "depth_map":
            continue
        if (image is None or len(image) != intrinsics.height
                or any(len(row) != intrinsics.width for row in image)):
            raise ValueError(f"{name} dimensions must match intrinsics")
    if method not in ("center", "bbox_trimmed_median", "mask_median"):
        raise ValueError("unknown depth method")
    if type(min_valid_pixels) is not int or min_valid_pixels < 1:
        raise ValueError("min_valid_pixels must be a positive integer")
    if not 0 < inner_crop_ratio <= 1:
        raise ValueError("inner_crop_ratio must be in (0, 1]")
    for limit in (foreground_band_m, max_depth_std_m):
        if not 0 <= limit < math.inf:
            raise ValueError("depth thresholds must be finite and nonnegative")

    valid = []
    total = 0
    for u, v in _roi_pixels(intrinsics, method, bbox_xyxy, mask, inner_crop_ratio):
        total += 1
        z = raw_to_depth_m(depth_map[v][u], intrinsics)
        if z is not None:
            valid.append((u, v, z))

    inliers = valid
    if valid and method == "bbox_trimmed_median":
        depths = sorted(z for _, _, z in valid)
        anchor = depths[math.floor(0.30 * (len(depths) - 1))]
        inliers = [p for p in valid if anchor - 0.15 <= p[2] <= anchor + foreground_band_m]
    elif valid and method == "mask_median":
        anchor = median(z for _, _, z in valid)
        inliers = [p for p in valid if abs(p[2] - anchor) <= foreground_band_m]

    count = len(inliers)
    xyz = extent = std = None
    colors = []
    if count:
        points = [pixel_to_camera_optical(u, v, z, intrinsics, aligned=aligned)
                  for u, v, z in inliers]
        axes = tuple(zip(*points))
        xyz = tuple(median(axis) for axis in axes)
        extent = tuple(max(axis) - min(axis) for axis in axes)
        std = pstdev(axes[2])
        if rgb_map is not None:
            colors = [tuple(rgb_map[v][u]) for u, v, _ in inliers]

    reason = None
    if not total:
        reason = "EMPTY_ROI"
    elif count < (1 if method == "center" else min_valid_pixels):
        reason = "INSUFFICIENT_VALID_DEPTH"
    elif std is not None and std > max_depth_std_m:
        reason = "HIGH_DEPTH_DISPERSION"
    return ObjectDepthEstimate(
        method, xyz, extent, count, total, count / total if total else 0.0, std,
        (len(valid) - count) / len(valid) if valid else 0.0, colors, reason is None, reason,
    )
