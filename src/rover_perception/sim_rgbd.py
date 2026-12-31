"""Seeded, registered synthetic RGB-D samples in a simulated ROS time domain."""

import math
from dataclasses import dataclass, replace
from random import Random
from statistics import fmean

from rover_memory.chinese_parser import parse_instruction
from rover_memory.fusion import (
    DetectionObservation, MultiViewInstanceFusion, build_single_frame_baseline,
    evaluate_fusion_against_truth,
)
from rover_memory.reranker import rerank_query_candidates
from rover_memory.store import SemanticMapStore
from rover_memory.types import (
    KeyframePose, Point3D, Pose3D, QueryRequest, QueryStatus, VerifyRequest, VerifyStatus,
)
from tools.score_trials import score_rows

from .adapters import apply_rtabmap_graph_update, yolo_detection_to_observation
from .geometry import (
    CameraIntrinsics, check_rgb_depth_sync, normalize_quaternion, optical_to_base_link_pose,
    project_observation_to_map, raw_to_depth_m, transform_point,
)

_NS = 1_000_000_000
_CAMERA = CameraIntrinsics(400, 400, 320, 240, 640, 480, 0.001, 0.2, 6, "sim-rgbd")


@dataclass(frozen=True)
class NoiseProfile:
    base_depth_noise_m: float = 0.004
    depth_noise_k: float = 0.006
    pixel_noise_px: float = 1.0
    depth_dropout_prob: float = 0.0
    stamp_skew_ms_std: float = 3.0

    def __post_init__(self):
        if not 0 <= self.depth_dropout_prob <= 1:
            raise ValueError("dropout probability must be in [0, 1]")
        for scale in (self.base_depth_noise_m, self.depth_noise_k,
                      self.pixel_noise_px, self.stamp_skew_ms_std):
            if not math.isfinite(scale) or scale < 0:
                raise ValueError("noise scales must be finite and nonnegative")


@dataclass(frozen=True)
class DriftProfile:
    drift_per_step_xyz_m: Point3D = (0.04, -0.03, 0.0)
    yaw_drift_per_step_rad: float = 0.015


def invert_pose(pose: Pose3D) -> Pose3D:
    x, y, z, w = pose.xyzw
    inverse = normalize_quaternion((-x, -y, -z, w))
    dx, dy, dz = transform_point(pose.xyz_m, Pose3D((0, 0, 0), inverse))
    return Pose3D((-dx, -dy, -dz), inverse)


def project_world_to_pixel(
    world_xyz: Point3D, camera_to_map: Pose3D, intrinsics: CameraIntrinsics,
) -> tuple[float, float, float] | None:
    x, y, z = transform_point(world_xyz, invert_pose(camera_to_map))
    if not intrinsics.min_depth_m <= z <= intrinsics.max_depth_m:
        return None
    u = intrinsics.cx + intrinsics.fx * x / z
    v = intrinsics.cy + intrinsics.fy * y / z
    if 0 <= u < intrinsics.width and 0 <= v < intrinsics.height:
        return u, v, z
    return None


def _depth_stamp(stamp: int, rng: Random, noise: NoiseProfile) -> int:
    return stamp + round(rng.gauss(0, noise.stamp_skew_ms_std) * 1_000_000)


def _sample(
    pixel: tuple[float, float, float] | None, camera: CameraIntrinsics,
    rng: Random, noise: NoiseProfile,
) -> tuple[float, float, int] | None:
    """Drop invalid measurements before invoking the strict A0/A2 adapters."""
    if pixel is None or rng.random() < noise.depth_dropout_prob:
        return None
    u, v, z = pixel
    raw = round(rng.gauss(z, noise.base_depth_noise_m + noise.depth_noise_k * z * z)
                / camera.depth_scale_m_per_unit)
    u = rng.gauss(u, noise.pixel_noise_px)
    v = rng.gauss(v, noise.pixel_noise_px)
    if raw_to_depth_m(raw, camera) is None or not (0 <= u < camera.width and 0 <= v < camera.height):
        return None
    return u, v, raw


def evaluate_distance_tiers(
    intrinsics: CameraIntrinsics, distances_m: tuple[float, ...] = (0.8, 1.5, 2.5),
    samples_per_tier: int = 40, seed: int = 42, noise: NoiseProfile = NoiseProfile(),
) -> dict[str, dict]:
    if type(samples_per_tier) is not int or samples_per_tier <= 0:
        raise ValueError("expected a positive sample count")
    rng = Random(seed)
    pose = optical_to_base_link_pose()
    tiers = {}
    for tier, distance in enumerate(distances_m):
        truth = (distance, 0, 0)
        pixel = project_world_to_pixel(truth, pose, intrinsics)
        errors = []
        for i in range(samples_per_tier):
            stamp = (tier * samples_per_tier + i + 1) * _NS
            sample = _sample(pixel, intrinsics, rng, noise)
            depth_stamp = _depth_stamp(stamp, rng, noise)
            if sample is None or not check_rgb_depth_sync(stamp, depth_stamp).in_sync:
                continue
            u, v, raw = sample
            frame = KeyframePose("tiers", 1, str(stamp), stamp, pose, intrinsics.calibration_id)
            _, estimate = project_observation_to_map(u, v, raw, intrinsics, frame, stamp, depth_stamp)
            errors.append(math.dist(estimate, truth))
        tiers[str(distance)] = {
            "distance_m": distance, "sample_count": samples_per_tier, "valid_count": len(errors),
            "invalid_ratio": (samples_per_tier - len(errors)) / samples_per_tier,
            "mean_error_m": fmean(errors) if errors else None,
            "max_error_m": max(errors, default=None),
        }
    return tiers


def _camera_pose(xyz: Point3D, yaw: float = 0.0) -> Pose3D:
    # Compose map yaw with the level optical-to-base rotation.
    x, y, z, w = optical_to_base_link_pose().xyzw
    c, s = math.cos(yaw / 2), math.sin(yaw / 2)
    return Pose3D(xyz, (c * x - s * y, s * x + c * y, c * z + s * w, c * w - s * z))


@dataclass(frozen=True)
class _Object:
    label: str
    color: str
    xyz: Point3D


def _detect(
    obj: _Object, index: int, true_pose: Pose3D, frame: KeyframePose,
    depth_stamp: int, rng: Random, noise: NoiseProfile,
) -> DetectionObservation | None:
    # Render from the true camera. Only the reconstruction sees pose drift.
    pixel = project_world_to_pixel(obj.xyz, true_pose, _CAMERA)
    sample = _sample(pixel, _CAMERA, rng, noise)
    if sample is None or not check_rgb_depth_sync(frame.stamp_ns, depth_stamp).in_sync:
        return None
    u, v, raw = sample
    detection = {"id": index, "class_name": obj.label, "score": 0.9,
                 "bbox2d": {"center": (u, v)}}
    # Simple synthetic category/color descriptors, shared across like objects.
    embedding = (float(obj.label == "backpack"), float(obj.color == "红色"), 0.1)
    return yolo_detection_to_observation(
        detection, frame, _CAMERA, frame.stamp_ns, depth_stamp,
        raw_depth=raw, aligned=True, color=obj.color, appearance_embedding=embedding,
        evidence_id=f"{frame.map_id}-{frame.keyframe_id}",
    )


def run_loop_closure_drift_experiment(
    seed: int = 42, noise: NoiseProfile = NoiseProfile(), drift: DriftProfile = DriftProfile(),
) -> dict:
    rng = Random(seed)
    store = SemanticMapStore("sim-loop", 1)
    fusion = MultiViewInstanceFusion()
    truth = {"bag": ("背包", (2.0, 0.1, 0.25)), "neighbor": ("背包", (2.0, -0.75, 0.3))}
    labels = {}
    graph = {"poses_id": [], "poses": [], "stamps_ns": []}
    for step, lateral in enumerate((0.35, 0.0, -0.35), 1):
        xyz = (0.1 * step, lateral, 0.45)
        true_pose = _camera_pose(xyz)
        shifted = tuple(a + step * b for a, b in zip(xyz, drift.drift_per_step_xyz_m))
        estimate = _camera_pose(shifted, step * drift.yaw_drift_per_step_rad)
        stamp = step * _NS
        frame = KeyframePose(store.map_id, store.revision, f"rtabmap-{step}", stamp,
                             estimate, _CAMERA.calibration_id)
        store.ingest_keyframe_pose(frame)
        graph["poses_id"].append(step)
        graph["poses"].append({"position": xyz, "orientation": true_pose.xyzw})
        graph["stamps_ns"].append(stamp)
        depth_stamp = _depth_stamp(stamp, rng, noise)
        # The neighboring bag is revealed in the last view.
        for index, key in enumerate(("bag", "neighbor") if step == 3 else ("bag",)):
            obj = _Object("backpack", "红色", truth[key][1])
            obs = _detect(obj, index, true_pose, frame, depth_stamp, rng, noise)
            if obs is not None:
                fusion.ingest_observation(store, obs)
                labels[obs.observation_id] = key

    def metrics():
        # Attach labels to evaluation copies only, including after reprojection.
        fused, single = [], []
        for key, history in fusion.observations_by_instance.items():
            labelled = [replace(o, truth_id=labels[o.observation_id]) for o in history]
            obj = store.objects[key]
            fused.append((key, obj.category, obj.xyz_m, labelled))
            single.extend(build_single_frame_baseline(labelled))
        return {
            "revision": store.revision,
            "single_frame": evaluate_fusion_against_truth(single, truth),
            "fusion": evaluate_fusion_against_truth(fused, truth),
        }

    before = metrics()
    apply_rtabmap_graph_update(store, fusion, graph, store.revision + 1, _CAMERA.calibration_id)
    return {"before_loop": before, "after_loop": metrics()}


@dataclass
class MultiLayoutSimResult:
    rows: list[dict[str, str]]
    distance_tiers: dict[str, dict]
    loop_closure: dict
    scores: dict
    layout_count: int
    seed: int


class _Layout:
    """One persistent map across four scripted rounds. No navigation or return trial."""

    def __init__(self, number: int, rng: Random, noise: NoiseProfile):
        self.name = f"sim-{number}"
        self.store = SemanticMapStore(f"{self.name}-map", 1)
        self.fusion = MultiViewInstanceFusion()
        self.rng, self.noise = rng, noise
        x, y = rng.uniform(1.8, 2.3), rng.uniform(-0.2, 0.2)
        offset = rng.choice((-1, 1)) * rng.uniform(0.4, 0.5)
        self.scene = {
            "chair": _Object("chair", "黑色", (x, y, 0.45)),
            "target": _Object("backpack", "红色", (x, y + offset, 0.25)),
            "far": _Object("backpack", "红色", (x + 1.2, y + offset, 0.25)),
            "blue": _Object("backpack", "蓝色", (x + 0.3, y - offset, 0.3)),
        }
        self.moved = (x - 0.1, y - offset, 0.25)

    def capture(self, second: int, pose: Pose3D):
        stamp = second * _NS
        frame = KeyframePose(self.store.map_id, self.store.revision, f"view-{second}",
                             stamp, pose, _CAMERA.calibration_id)
        self.store.ingest_keyframe_pose(frame)
        depth_stamp = _depth_stamp(stamp, self.rng, self.noise)
        for index, (key, obj) in enumerate(self.scene.items()):
            obs = _detect(obj, index, pose, frame, depth_stamp, self.rng, self.noise)
            if obs is not None:
                yield key, obs

    def scan(self, start: int):
        for i, lateral in enumerate((-0.35, 0.0, 0.35)):
            pose = _camera_pose((0.1 * i, lateral, 0.45))
            for _, obs in self.capture(start + 5 * i, pose):
                self.fusion.ingest_observation(self.store, obs)

    def query(self, request: QueryRequest, trace: list[str]):
        response = self.store.query_objects(request)
        embeddings = {key: self.fusion.observations_by_instance[key][-1].appearance_embedding
                      for key in response.candidate_ids}
        ranked = rerank_query_candidates(response, (1, 1, 0), embeddings)
        trace.append(ranked.status.value)
        if ranked.status == QueryStatus.CANDIDATE:
            return ranked.ranked_ids[0]
        return None

    def verify(self, request: QueryRequest, candidate: str, second: int, attempt: int,
               trace: list[str], historical: bool = False):
        obj = self.store.objects[candidate]
        req = VerifyRequest(request.map_id, request.revision, candidate, (second - 1) * _NS,
                            request.task_id, attempt)
        seen = ""
        if historical:
            result = self.store.verify_observation(
                req, obj.last_confirmed_ns, True, True, obj.last_evidence_id,
            )
            if result.reason != "STALE_FRAME_BEFORE_SETTLED":
                raise RuntimeError("historical evidence passed the time gate")
            trace.append(result.reason)
        else:
            # Recheck the candidate's local neighborhood and reference in the new view.
            x, y, _ = obj.xyz_m
            view = list(self.capture(second, _camera_pose((x - 1.2, y, 0.45))))
            refs = [o.map_xyz_m for _, o in view if o.category == request.near]
            for key, obs in view:
                if (obs.category == request.category and obs.color == request.color
                        and math.dist(obs.map_xyz_m, obj.xyz_m) <= 0.2
                        and any(math.dist(obs.map_xyz_m[:2], p[:2]) <= request.near_m
                                for p in refs)):
                    seen = key
                    break
            result = self.store.verify_observation(
                req, second * _NS, bool(seen), bool(refs), f"{request.map_id}-view-{second}",
            )
        trace.extend((result.status.value, obj.state.value))
        return result, seen

    def trial(self, round_id: str) -> dict[str, str]:
        start = 100 * "ABCD".index(round_id)
        run_id = f"{self.name}-{round_id}"
        instruction = ("寻找靠近座椅的红书包，拍照" if round_id == "B"
                       else "找到椅子旁边的红色背包，靠近拍照")
        parsed = parse_instruction(instruction)
        request = QueryRequest(self.store.map_id, self.store.revision, parsed.category,
                               parsed.color, parsed.near_category, 0.7, run_id, instruction)
        if round_id == "A":
            # The start view faces away from the scene, before the first scan.
            for _, obs in self.capture(start + 1, _camera_pose((0, 0, 0.45), math.pi)):
                self.fusion.ingest_observation(self.store, obs)
        elif round_id == "C":
            self.scene["target"] = replace(self.scene["target"], xyz=self.moved)
        elif round_id == "D":
            del self.scene["target"]

        trace = []
        candidate = self.query(request, trace)
        attempt = 1
        # Revisit the previous position first. Scan again when memory has no answer.
        confirmed = evidence = confirm_time = ""
        status = "NOT_FOUND_IN_BUDGET"
        elapsed = 60
        for second in (12, 40):
            if second == 40:
                self.scan(start + 20)
                candidate = self.query(request, trace)
            if not candidate:
                continue
            if round_id == "C" and attempt == 1 and self.store.objects[candidate].last_confirmed_ns:
                self.verify(request, candidate, start + second, attempt, trace, historical=True)
                attempt += 1
            result, seen = self.verify(request, candidate, start + second, attempt, trace)
            attempt += 1
            if result.status == VerifyStatus.CONFIRMED:
                status, confirmed, evidence = result.status.value, seen, result.evidence_id
                elapsed = second
                if seen == "target":
                    confirm_time = str(second)
                break
            self.query(request, trace)

        return {
            "layout": self.name, "round": round_id, "run_id": run_id, "commit": "",
            "map_id": request.map_id, "revision": str(request.revision), "budget_s": "60",
            "truth_id": "target" if "target" in self.scene else "", "confirmed_id": confirmed,
            "search_status": status, "return_requested": "false", "return_status": "NOT_REQUESTED",
            "manual_takeover": "false", "time_to_confirm_s": confirm_time, "total_s": str(elapsed),
            "path_m": "", "evidence_id": evidence,
            "notes": f"SYNTHETIC scripted seconds {instruction} " + " -> ".join(trace),
        }


def run_multilayout_simulation(
    num_layouts: int = 5, seed: int = 42, noise: NoiseProfile = NoiseProfile(),
) -> MultiLayoutSimResult:
    if type(num_layouts) is not int or num_layouts <= 0:
        raise ValueError("layouts must be a positive integer")
    rng = Random(seed)
    rows = []
    for number in range(1, num_layouts + 1):
        layout = _Layout(number, rng, noise)
        rows.extend(layout.trial(r) for r in "ABCD")
    return MultiLayoutSimResult(
        rows, evaluate_distance_tiers(_CAMERA, seed=seed, noise=noise),
        run_loop_closure_drift_experiment(seed, noise), score_rows(rows), num_layouts, seed,
    )
