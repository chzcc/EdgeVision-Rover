"""Seeded pixel-level synthetic RGB-D views and capture-time reconstruction."""

import math
from collections import Counter
from dataclasses import dataclass
from random import Random
from statistics import fmean

from rover_memory.fusion import DetectionObservation, MultiViewInstanceFusion
from rover_memory.reranker import estimate_dominant_color_hsv
from rover_memory.store import SemanticMapStore
from rover_memory.types import KeyframePose, Point3D, Pose3D

from .adapters import apply_rtabmap_graph_update
from .depth_estimator import estimate_object_depth_3d, extract_box_rgb
from .geometry import CameraIntrinsics, optical_to_base_link_pose, pose_to_matrix, transform_point
from .pointcloud import ColoredPoint3D, KeyframePointCloudStore

RGB = tuple[int, int, int]


@dataclass(frozen=True)
class SceneBox:
    box_id: str
    instance_key: str | None
    category: str | None
    color_name: str
    rgb: RGB
    min_xyz: Point3D
    max_xyz: Point3D


@dataclass(frozen=True)
class RenderedDetection:
    instance_key: str
    category: str
    color_name: str
    bbox_xyxy: tuple[int, int, int, int]
    mask: list[list[bool]]
    visible_pixels: int
    truth_xyz_m: Point3D


@dataclass(frozen=True)
class RenderedFrame:
    rgb_map: list[list[RGB]]
    depth_mm_map: list[list[int]]
    instance_id_map: list[list[str]]
    detections: list[RenderedDetection]


def build_scene_boxes() -> list[SceneBox]:
    """Map axes are forward, left and up. Only the floor and wall lack instances."""
    def chair(part, low, high):
        return SceneBox(part, "chair", "椅子", "黑色", (23, 24, 26), low, high)

    boxes = [
        SceneBox("floor", None, None, "灰色", (184, 184, 182),
                 (-1, -5, -0.04), (3.2, 5, 0)),
        SceneBox("wall", None, None, "白色", (236, 233, 224),
                 (3.10, -5, 0), (3.15, 5, 2.8)),
        chair("seat", (1.84, -0.26, 0.32), (2.26, 0.26, 0.41)),
        chair("back", (2.20, -0.26, 0.56), (2.26, 0.26, 0.94)),
        SceneBox("target", "target", "背包", "红色", (219, 32, 34),
                 (1.82, 0.36, 0), (2.08, 0.72, 0.51)),
        SceneBox("far", "far", "背包", "红色", (211, 29, 33),
                 (1.95, -1.43, 0), (2.25, -1.03, 0.55)),
        SceneBox("blue", "blue", "背包", "蓝色", (31, 64, 221),
                 (1.81, -0.74, 0), (2.07, -0.37, 0.48)),
        SceneBox("occluder", "occluder", "箱子", "灰色", (144, 144, 144),
                 (1.37, 0.72, 0), (1.63, 1.03, 0.37)),
    ]
    for end, x, top in (("front", 1.85, 0.32), ("rear", 2.20, 0.56)):
        for side, y in (("left", 0.20), ("right", -0.25)):
            boxes.append(chair(f"{end}-{side}", (x, y, 0), (x + 0.05, y + 0.05, top)))
    return boxes


def _ray_hit(origin, direction, boxes):
    """Intersect slabs. Signed 1-based face indices encode outward axis normals."""
    nearest, hit, normal = math.inf, None, 0
    for box in boxes:
        near, far = -math.inf, math.inf
        for axis in range(3):
            d, o = direction[axis], origin[axis]
            lo, hi = box.min_xyz[axis], box.max_xyz[axis]
            if abs(d) < 1e-12:
                if not lo <= o <= hi:
                    break
                continue
            a, b = (lo - o) / d, (hi - o) / d
            face = axis + 1
            if d > 0:
                face = -face
            else:
                a, b = b, a
            if a > near:
                near, entry = a, face
            if b < far:
                far, exit_face = b, -face
            if near > far or far <= 0 or near >= nearest:
                break
        else:
            # A ray starting inside a box hits its outward face first.
            z, face = (near, entry) if near > 0 else (far, exit_face)
            if z < nearest:
                nearest, hit, normal = z, box, face
    return nearest, hit, normal


def _detections(boxes, ids, pixels):
    """Use visible silhouettes for masks and the whole assembly for truth centers."""
    detections = []
    height, width = len(ids), len(ids[0])
    for key, coords in pixels.items():
        parts = [box for box in boxes if box.instance_key == key]
        center = tuple((min(p.min_xyz[i] for p in parts) + max(p.max_xyz[i] for p in parts)) / 2
                       for i in range(3))
        us, vs = zip(*coords)
        # Include a modest detector margin around each visible silhouette.
        dx, dy = round(0.1 * (max(us) - min(us) + 1)), round(0.1 * (max(vs) - min(vs) + 1))
        bounds = (max(0, min(us) - dx), max(0, min(vs) - dy),
                  min(width, max(us) + 1 + dx), min(height, max(vs) + 1 + dy))
        mask = [[False] * width for _ in range(height)]
        for u, v in coords:
            mask[v][u] = True
        detections.append(RenderedDetection(key, parts[0].category, parts[0].color_name,
                                            bounds, mask, len(coords), center))
    return detections


def render_rgbd_frame(
    scene_boxes, camera_to_map: Pose3D, intrinsics: CameraIntrinsics, *, rng: Random,
    depth_noise_base_m=0.004, depth_noise_k=0.006, dropout_prob=0.04,
    edge_bleed_prob=0.08, rgb_noise_std=10.0,
) -> RenderedFrame:
    """Render optical Z in millimetres, leaving RGB and visibility intact at depth holes."""
    if not (0 <= dropout_prob <= 1 and 0 <= edge_bleed_prob <= 1):
        raise ValueError("probabilities must be in [0, 1]")
    if any(not 0 <= s < math.inf for s in (depth_noise_base_m, depth_noise_k, rgb_noise_std)):
        raise ValueError("noise scales must be finite and nonnegative")
    width, height = intrinsics.width, intrinsics.height
    (a, b, c), (d, e, f), (g, h, i), origin = pose_to_matrix(camera_to_map)
    boxes = tuple(scene_boxes)
    pixels = {}
    ids = [["background"] * width for _ in range(height)]
    rgb = [[(0, 0, 0)] * width for _ in range(height)]
    depths = [[0.0] * width for _ in range(height)]
    shade = {-1: 0.98, 1: 0.75, -2: 0.80, 2: 0.90, -3: 0.65, 3: 1.0}
    for v in range(height):
        y = (v - intrinsics.cy) / intrinsics.fy
        for u in range(width):
            x = (u - intrinsics.cx) / intrinsics.fx
            # Rotating (x,y,1) without normalization makes the ray parameter optical Z.
            ray = (a*x + b*y + c, d*x + e*y + f, g*x + h*y + i)
            z, box, normal = _ray_hit(origin, ray, boxes)
            if box is None:
                continue
            ids[v][u] = box.instance_key or box.box_id
            if box.instance_key is not None:
                pixels.setdefault(box.instance_key, []).append((u, v))
            rgb[v][u] = tuple(
                min(255, max(0, round(rng.gauss(channel * shade[normal], rgb_noise_std))))
                for channel in box.rgb
            )
            depths[v][u] = z

    # Sample a farther, adjacent surface across a silhouette before adding noise.
    # Read only the clean depth buffer so a bleed cannot propagate down a row.
    mm = [[0] * width for _ in range(height)]
    for v, row in enumerate(depths):
        for u, z in enumerate(row):
            if not z or rng.random() < dropout_prob:
                continue
            if rng.random() < edge_bleed_prob:
                for x, y in ((u-1, v), (u+1, v), (u, v-1), (u, v+1)):
                    if (0 <= x < width and 0 <= y < height and ids[y][x] != ids[v][u]
                            and depths[y][x] > z):
                        z = depths[y][x]
                        break
            noisy = rng.gauss(z, depth_noise_base_m + depth_noise_k * z * z)
            if intrinsics.min_depth_m <= noisy <= intrinsics.max_depth_m:
                mm[v][u] = min(65535, round(noisy * 1000))
    return RenderedFrame(rgb, mm, ids, _detections(boxes, ids, pixels))


def _camera_pose(x, y, yaw):
    # Compose a map yaw with the level optical-to-base rotation.
    qx, qy, qz, qw = optical_to_base_link_pose().xyzw
    c, s = math.cos(yaw / 2), math.sin(yaw / 2)
    return Pose3D((x, y, 0.52), (c*qx - s*qy, s*qx + c*qy, c*qz + s*qw, c*qw - s*qz))


def _surface_distance(point, boxes):
    """Distance to the closest face, edge or corner, also for interior samples."""
    x, y, z = point
    best = math.inf
    for box in boxes:
        x0, y0, z0 = box.min_xyz
        x1, y1, z1 = box.max_xyz
        dx, dy, dz = max(x0-x, x-x1), max(y0-y, y-y1), max(z0-z, z-z1)
        if dx >= best or dy >= best or dz >= best:
            continue
        if dx <= 0 and dy <= 0 and dz <= 0:
            distance = -max(dx, dy, dz)
        else:
            distance = math.hypot(max(0, dx), max(0, dy), max(0, dz))
        best = min(best, distance)
    return best


def _preview(cloud):
    # The store sorts by voxel index. Sample evenly across this stable ordering.
    count = min(len(cloud), 1800)
    points = []
    for i in range(count):
        p = cloud[i * len(cloud) // count]
        points.append({"xyz_m": list(p.xyz_m), "rgb": list(p.rgb), "keyframe_id": p.keyframe_id})
    return points


def _fusion_snapshot(store, fusion, labels, centers):
    """Score observation memberships externally, without modifying fusion histories."""
    archives = Counter()
    mixed = 0
    errors = {}
    objects = []
    for key, history in fusion.observations_by_instance.items():
        obj = store.objects[key]
        members = {labels[obs.observation_id] for obs in history}
        archives.update(members)
        mixed += len(members) > 1
        for member in members:
            distance = math.dist(obj.xyz_m, centers[member])
            errors[member] = min(errors.get(member, math.inf), distance)
        objects.append({"instance_id": key, "category": obj.category, "color": obj.color,
                        "xyz_m": list(obj.xyz_m), "observation_count": len(history)})
    return {
        "revision": store.revision,
        "instance_count": len(objects),
        "duplicate_count": sum(n - 1 for n in archives.values()),
        "wrong_merge_count": mixed,
        "matched_truth_count": len(errors),
        "total_truth_count": len(centers),
        "mean_position_error_m": fmean(errors.values()) if errors else None,
        "max_position_error_m": max(errors.values(), default=None),
    }, objects


def _depth_stats(samples):
    errors = [error for error, _ in samples if error is not None]
    return {
        "count": len(samples), "sufficient_count": len(errors),
        "mean_error_m": fmean(errors) if errors else None,
        "max_error_m": max(errors, default=None),
        "mean_bg_rejected_ratio": fmean(r for _, r in samples) if samples else None,
    }


def _measure_detection(frame, det, pose, camera, samples, correct):
    estimates = {}
    for method, rows in samples.items():
        estimate = estimate_object_depth_3d(
            frame.depth_mm_map, frame.rgb_map, camera, method=method, aligned=True,
            bbox_xyxy=det.bbox_xyxy, mask=det.mask,
        )
        error = None
        if estimate.sufficient:
            point = transform_point(estimate.camera_xyz_m, pose)
            error = math.dist(point, det.truth_xyz_m)
        rows.append((error, estimate.background_rejected_ratio))
        estimates[method] = estimate

    trimmed = estimates["bbox_trimmed_median"]
    colors = {
        "full_bbox_rgb": estimate_dominant_color_hsv(extract_box_rgb(frame.rgb_map, det.bbox_xyxy)),
        "bbox_trimmed_foreground_rgb": estimate_dominant_color_hsv(trimmed.foreground_rgb),
        "mask_foreground_rgb": estimate_dominant_color_hsv(estimates["mask_median"].foreground_rgb),
    }
    for method, color in colors.items():
        correct[method] += color == det.color_name
    return trimmed, colors["bbox_trimmed_foreground_rgb"]


def reconstruct_visual_scene(
    *, seed: int, width: int, height: int, voxel_size_m: float,
) -> tuple[dict, list[ColoredPoint3D]]:
    """Return the report and the full corrected cloud for external PLY export."""
    rng = Random(seed)
    focal = 0.68 * width
    camera = CameraIntrinsics(focal, focal, (width-1)/2, (height-1)/2, width, height,
                              0.001, 0.15, 6.0, "visual-sim")
    boxes = build_scene_boxes()
    poses = (_camera_pose(0, 0, 0), _camera_pose(0.14, 0.94, -0.45),
             _camera_pose(0.12, -0.83, 0.32), _camera_pose(0.45, -1.18, 0.48))
    store = SemanticMapStore("synthetic-room", 1)
    fusion = MultiViewInstanceFusion()
    clouds = KeyframePointCloudStore()
    graph = {"poses_id": [], "poses": [], "stamps_ns": []}
    labels, centers = {}, {}
    samples = {"center": [], "bbox_trimmed_median": [], "mask_median": []}
    correct = {"full_bbox_rgb": 0, "bbox_trimmed_foreground_rgb": 0, "mask_foreground_rgb": 0}

    for index, pose in enumerate(poses, 1):
        frame = render_rgbd_frame(boxes, pose, camera, rng=rng)
        stamp = index * 1_000_000_000  # Synthetic ROS time, shared by RGB, depth and pose.
        key = f"rtabmap-{index}"
        shifted = tuple(t + index * delta for t, delta in zip(pose.xyz_m, (-0.05, 0.035, 0.02)))
        drifted = Pose3D(shifted, pose.xyzw)
        store.ingest_keyframe_pose(KeyframePose(store.map_id, 1, key, stamp, drifted,
                                               camera.calibration_id))
        graph["poses_id"].append(index)
        graph["poses"].append({"position": pose.xyz_m, "orientation": pose.xyzw})
        graph["stamps_ns"].append(stamp)
        pixels = [(u, v, depth, frame.rgb_map[v][u])
                  for v, row in enumerate(frame.depth_mm_map) for u, depth in enumerate(row)]
        clouds.add_registered_rgbd_samples(store, key, pixels, camera, stamp, stamp, aligned=True)
        for n, det in enumerate(frame.detections):
            centers[det.instance_key] = det.truth_xyz_m
            estimate, color = _measure_detection(frame, det, pose, camera, samples, correct)
            if not estimate.sufficient:
                continue
            obs = DetectionObservation(
                observation_id=f"{key}:{n}", keyframe_id=key, stamp_ns=stamp,
                category=det.category, color=color, camera_xyz_m=estimate.camera_xyz_m,
                map_xyz_m=transform_point(estimate.camera_xyz_m, drifted),
                confidence=estimate.valid_ratio,
            )
            fusion.ingest_observation(store, obs)
            labels[obs.observation_id] = det.instance_key

    before = clouds.build_map_cloud(store, voxel_size_m=voxel_size_m)
    stats_before, objects_before = _fusion_snapshot(store, fusion, labels, centers)
    apply_rtabmap_graph_update(store, fusion, graph, 2, camera.calibration_id)
    after = clouds.build_map_cloud(store, voxel_size_m=voxel_size_m)
    stats_after, objects_after = _fusion_snapshot(store, fusion, labels, centers)

    def surface_error(cloud):
        return fmean(_surface_distance(p.xyz_m, boxes) for p in cloud) if cloud else None

    total = len(samples["center"])
    report = {
        "seed": seed, "width": width, "height": height, "view_count": len(poses),
        "depth_ablation": {name: _depth_stats(rows) for name, rows in samples.items()},
        "color_ablation": {
            name: {"correct": hits, "total": total, "accuracy": hits / total if total else None}
            for name, hits in correct.items()
        },
        "point_cloud": {
            "before_count": len(before), "after_count": len(after),
            "surface_error_before_m": surface_error(before),
            "surface_error_after_m": surface_error(after),
            "before_points": _preview(before), "after_points": _preview(after),
        },
        "scene_boxes": [
            {"box_id": box.box_id, "min_xyz": list(box.min_xyz), "max_xyz": list(box.max_xyz),
             "rgb": list(box.rgb)}
            for box in boxes
        ],
        "fusion_before": stats_before, "fusion_after": stats_after,
        "fusion_before_objects": objects_before, "fusion_after_objects": objects_after,
    }
    return report, after


def run_visual_ablation_suite(
    *, seed: int = 42, width: int = 80, height: int = 60, voxel_size_m: float = 0.05,
) -> dict:
    """Run all four comparisons, limiting only the two visualization previews."""
    report, _ = reconstruct_visual_scene(seed=seed, width=width, height=height,
                                         voxel_size_m=voxel_size_m)
    return report
