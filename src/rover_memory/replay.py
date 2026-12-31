"""Deterministic synthetic observations and trial records for the four rounds."""

import math
from dataclasses import dataclass

from rover_perception.geometry import (
    CameraIntrinsics, optical_to_base_link_pose, project_observation_to_map,
)

from .chinese_parser import parse_instruction
from .fusion import (
    DetectionObservation, MultiViewInstanceFusion, build_single_frame_baseline,
    evaluate_fusion_against_truth,
)
from .store import SemanticMapStore
from .types import KeyframePose, Pose3D, QueryRequest, QueryStatus, VerifyRequest, VerifyStatus

_NS = 1_000_000_000
_BUDGET_S = 60
_CAMERA = CameraIntrinsics(400, 400, 320, 240, 640, 480, 0.001, 0.2, 6, "synthetic-rgbd")
_FIRST = "找到椅子旁边的红色背包，靠近拍照，然后返回"
_REVISIT = "寻找靠近座椅的红书包，拍照返回"


@dataclass
class ReplaySuiteResult:
    rows: list[dict[str, str]]
    baseline_metrics: dict
    fusion_metrics: dict
    traces: dict[str, list[dict]]


def run_four_round_synthetic_suite(
    layout: str = "synthetic-layout-1", commit: str = "synthetic-dev"
) -> ReplaySuiteResult:
    store = SemanticMapStore(f"{layout}-map")
    fusion = MultiViewInstanceFusion()
    # Separate physical identities from the map's instance numbers.
    scene = {
        "chair": ("椅子", "黑色", (2.0, 0.0, 0.45)),
        "target": ("背包", "红色", (2.0, 0.5, 0.25)),
        "other": ("背包", "红色", (3.0, 1.1, 0.25)),
        "blue": ("背包", "蓝色", (2.0, -0.35, 0.25)),
    }
    rows = []
    traces = {}
    observations = []

    def observe(key: str, second: int, lateral_m: float, u: int, v: int, depth_mm: int):
        # Registered synthetic pixels from a level camera 0.45 m above the floor.
        stamp = second * _NS
        pose = Pose3D((0, lateral_m, 0.45), optical_to_base_link_pose().xyzw)
        frame = KeyframePose(store.map_id, store.revision, f"kf-{second}", stamp,
                             pose, _CAMERA.calibration_id)
        store.ingest_keyframe_pose(frame)
        camera, point = project_observation_to_map(u, v, depth_mm, _CAMERA, frame, stamp, stamp)
        kind, color, _ = scene[key]
        obs = DetectionObservation(f"obs-{second}", frame.keyframe_id, stamp, kind, color,
                                   camera, point, 0.9, evidence_id=f"view-{second}", truth_id=key)
        observations.append(obs)
        fusion.ingest_observation(store, obs)

    # Times and distances are scripted inputs, never wall-clock measurements.
    for index, (round_id, instruction, elapsed_s, total_s, path_m) in enumerate((
        ("A", _FIRST, 36, 48, 12),
        ("B", _REVISIT, 12, 24, 6),
        ("C", _FIRST, 42, 54, 14),
        ("D", "寻找靠近座椅的红书包，拍照", _BUDGET_S, _BUDGET_S, 16),
    )):
        start = index * 100
        run_id = f"{layout}-{round_id}"
        trace = traces[round_id] = []
        parsed = parse_instruction(instruction)
        request = QueryRequest(store.map_id, store.revision, parsed.category, parsed.color,
                               parsed.near_category, 0.7, run_id, instruction)

        def query(expected: QueryStatus):
            result = store.query_objects(request)
            trace.append({"query": result.status.value, "ids": result.candidate_ids})
            if result.status != expected:
                raise RuntimeError(f"{run_id}: unexpected query {result.status.value}")
            if expected == QueryStatus.CANDIDATE:
                return result.candidate_ids[0]
            return None

        def verify(instance_id: str, second: int, attempt: int, historical=False):
            settled = (start + second - 1) * _NS
            req = VerifyRequest(store.map_id, store.revision, instance_id, settled, run_id, attempt)
            obj = store.objects[instance_id]
            if historical:
                stamp, evidence = obj.last_confirmed_ns, obj.last_evidence_id
                match = True  # The old photo was positive at the time it was taken.
                seen = ""
            else:
                stamp, evidence = (start + second) * _NS, f"{run_id}-frame-{attempt}"
                # Simulate a local view at the candidate, independent of the desired ID.
                seen = next((key for key, (kind, color, xyz) in scene.items()
                             if kind == obj.category and color == obj.color
                             and math.dist(xyz, obj.xyz_m) <= 0.1), "")
                match = bool(seen)
            result = store.verify_observation(req, stamp, match, True, evidence)
            trace.append({"verify": result.status.value, "reason": result.reason,
                          "instance_id": instance_id, "state": obj.state.value,
                          "settled_stamp_ns": settled, "frame_stamp_ns": stamp,
                          "evidence_id": evidence})
            return result, seen

        if round_id == "A":
            query(QueryStatus.UNKNOWN)
            observe("chair", 5, 0, 320, 240, 2000)
            observe("target", 8, 0, 218, 280, 2000)
            observe("target", 10, 0.3, 280, 280, 2000)
            observe("target", 12, 0.8, 382, 280, 2000)
            observe("other", 15, 0.5, 240, 267, 3000)
            observe("blue", 18, 0, 390, 280, 2000)
            truth = {key: (kind, xyz) for key, (kind, _, xyz) in scene.items()}
            baseline = evaluate_fusion_against_truth(build_single_frame_baseline(observations), truth)
            fused = [(key, obj.category, obj.xyz_m, fusion.observations_by_instance[key])
                     for key, obj in store.objects.items()]
            metrics = evaluate_fusion_against_truth(fused, truth)
        elif round_id == "C":
            scene["target"] = ("背包", "红色", (2.0, -0.5, 0.25))
        elif round_id == "D":
            del scene["target"]

        candidate = query(QueryStatus.CANDIDATE)
        if round_id == "C":
            old, _ = verify(candidate, 12, 1, historical=True)
            if old.status != VerifyStatus.INSUFFICIENT or old.reason != "STALE_FRAME_BEFORE_SETTLED":
                raise RuntimeError("historical evidence was not rejected")
        if round_id in ("C", "D"):
            negative, _ = verify(candidate, 12, 2 if round_id == "C" else 1)
            if negative.status != VerifyStatus.REJECTED:
                raise RuntimeError("unexpected verification at vacated position")
            query(QueryStatus.UNKNOWN)

        if round_id == "D":
            # Revisit both distractors and check the map at the search deadline.
            observe("other", start + 30, 0.5, 240, 267, 3000)
            observe("blue", start + _BUDGET_S, 0, 390, 280, 2000)
            query(QueryStatus.UNKNOWN)
            status, confirmed, evidence, time_to_confirm = "NOT_FOUND_IN_BUDGET", "", "", ""
        else:
            if round_id == "C":
                observe("target", start + 35, 0, 420, 280, 2000)
                candidate = query(QueryStatus.CANDIDATE)
            result, seen = verify(candidate, elapsed_s, 3 if round_id == "C" else 1)
            status = result.status.value
            confirmed = seen if result.status == VerifyStatus.CONFIRMED else ""
            evidence = result.evidence_id or ""
            time_to_confirm = str(elapsed_s) if confirmed == "target" else ""

        returning = "return_home" in parsed.actions
        rows.append({
            "layout": layout, "round": round_id, "run_id": run_id, "commit": commit,
            "map_id": store.map_id, "revision": str(store.revision), "budget_s": str(_BUDGET_S),
            "truth_id": "target" if "target" in scene else "", "confirmed_id": confirmed,
            "search_status": status, "return_requested": str(returning).lower(),
            "return_status": "SUCCEEDED" if returning else "NOT_REQUESTED",
            "manual_takeover": "false", "time_to_confirm_s": time_to_confirm,
            "total_s": str(total_s), "path_m": str(path_m), "evidence_id": evidence,
            "notes": f"SYNTHETIC {instruction}",
        })
    return ReplaySuiteResult(rows, baseline, metrics, traces)
