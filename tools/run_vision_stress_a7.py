"""Deterministic synthetic RGB-D comparisons. All frames stay in memory."""

import argparse
import json
import math
import sys
from dataclasses import replace
from pathlib import Path
from random import Random
from statistics import fmean

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "src"))

from rover_memory.fusion import (
    DetectionObservation, FusionConfig, MultiViewInstanceFusion, evaluate_fusion_against_truth,
)
from rover_memory.reranker import estimate_dominant_color_hsv
from rover_memory.store import SemanticMapStore
from rover_memory.types import KeyframePose, ObjectInstance, VerifyRequest
from rover_perception.depth_estimator import estimate_object_depth_3d
from rover_perception.geometry import CameraIntrinsics, optical_to_base_link_pose
from rover_perception.visual_verifier import VisualCandidateDetection, verify_instance_from_rgbd

LABEL = "[SYNTHETIC VISION STRESS / 合成视觉算法压测，非实机画面]"
SEED = 42
CAMERA = CameraIntrinsics(40, 40, 9.5, 7.5, 20, 16, 0.001, 0.1, 6, "synthetic")
BOX = (0, 0, CAMERA.width, CAMERA.height)
RED = (220, 20, 20)


def _surface_bias():
    rng = Random(SEED)
    errors = {False: [], True: []}
    # Known physical thicknesses vary around the estimator's category priors.
    for category, thickness in (("背包", 0.28), ("椅子", 0.40), ("箱子", 0.25)):
        for center_m in (1.2, 1.8, 2.4, 3.0):
            surface_mm = 1000 * (center_m - thickness / 2)
            depth = [[round(rng.gauss(surface_mm, 8)) for _ in range(CAMERA.width)]
                     for _ in range(CAMERA.height)]
            for enabled in errors:
                est = estimate_object_depth_3d(
                    depth, None, CAMERA, bbox_xyxy=BOX, aligned=True, category=category,
                    apply_surface_offset=enabled,
                )
                errors[enabled].append(1000 * math.dist(est.camera_xyz_m, (0, 0, center_m)))
    before, after = fmean(errors[False]), fmean(errors[True])
    return dict(count=len(errors[False]), before_mean_error_mm=before, after_mean_error_mm=after,
                reduction_percent=100 * (before - after) / before)


def _occlusion():
    rng = Random(SEED)
    errors = {"bbox_trimmed_median": [], "multilayer_median": []}
    correct = dict.fromkeys(errors, 0)
    counts = {method: [] for method in errors}
    for width in (5, 6, 7, 8, 9):
        # Gray occluder, red target, then white wall, in the same registered box.
        depths = [1100] * width + [2000] * 7 + [3600] * (CAMERA.width - width - 7)
        palette = {1100: (130, 130, 130), 2000: RED, 3600: (240, 240, 240)}
        depth = [[round(rng.gauss(z, 10)) for z in depths] for _ in range(CAMERA.height)]
        rgb = [[palette[z] for z in depths] for _ in range(CAMERA.height)]
        for method in errors:
            est = estimate_object_depth_3d(
                depth, rgb, CAMERA, bbox_xyxy=BOX, aligned=True, inner_crop_ratio=1.0,
                method=method, expected_color="红色" if method == "multilayer_median" else None,
            )
            errors[method].append(1000 * abs(est.camera_xyz_m[2] - 2.0))
            correct[method] += estimate_dominant_color_hsv(est.foreground_rgb) == "红色"
            counts[method].append(est.depth_cluster_count)
    return {
        method: dict(count=len(values), mean_depth_error_mm=fmean(values),
                     color_accuracy=correct[method] / len(values),
                     depth_cluster_count=fmean(counts[method]))
        for method, values in errors.items()
    }


def _association():
    truth = {"left": ("背包", (2, 0.225, 0)), "right": ("背包", (2, -0.225, 0))}
    frames, labels = [], {}
    rng = Random(SEED)
    for stamp in range(1, 9):
        frame = []
        shift = rng.uniform(-0.015, 0.015)
        for label, (category, (x, y, z)) in truth.items():
            obs_id = f"o{len(labels)}"
            labels[obs_id] = label
            frame.append(DetectionObservation(
                obs_id, f"k{stamp}", stamp, category, "红色", (-y - shift, -z, x),
                (x, y + shift, z), 1.0, (1, 0),
            ))
        frames.append(frame if stamp % 2 else frame[::-1])

    metrics = {}
    for mode in ("sequential", "frame"):
        store = SemanticMapStore("pair")
        fusion = MultiViewInstanceFusion(FusionConfig(max_distance_m=0.60))
        for frame in frames:
            if mode == "frame":
                fusion.ingest_frame_observations(store, frame)
            else:
                for obs in frame:
                    fusion.ingest_observation(store, obs)
        # Label copies only after association for the existing truth evaluator.
        instances = []
        for key, history in fusion.observations_by_instance.items():
            obj = store.objects[key]
            labelled = [replace(o, truth_id=labels[o.observation_id]) for o in history]
            instances.append((key, obj.category, obj.xyz_m, labelled))
        stats = evaluate_fusion_against_truth(instances, truth)
        metrics[mode] = {name: stats[name] for name in
                         ("instance_count", "wrong_merge_count", "duplicate_count")}
    return dict(frame_count=len(frames), **metrics)


def _verification():
    store = SemanticMapStore("verify")
    obj = ObjectInstance("bag", "背包", "红色", (2.13, 0, 0))
    store.upsert_object(obj)
    req = VerifyRequest("verify", 0, "bag", 10)
    results = {}
    for name, stamp, raw, color in (
        ("stale", 9, 2000, RED),
        ("present", 11, 2000, RED),
        ("empty_depth", 12, 0, RED),
        ("wrong_color", 13, 2000, (20, 20, 220)),
    ):
        pose = KeyframePose("verify", 0, name, stamp, optical_to_base_link_pose(),
                            CAMERA.calibration_id)
        outcome = verify_instance_from_rgbd(
            store, req, frame_stamp_ns=stamp, depth_stamp_ns=stamp,
            depth_map=[[raw] * CAMERA.width for _ in range(CAMERA.height)],
            rgb_map=[[color] * CAMERA.width for _ in range(CAMERA.height)],
            intrinsics=CAMERA, keyframe_pose=pose, aligned=True,
            detections=[VisualCandidateDetection("背包", BOX)], evidence_id=name,
        )
        results[name] = dict(status=outcome.response.status.value, detail_reason=outcome.detail_reason,
                             state=obj.state.value, failures=obj.failed_verify_count)
    return results


def main():
    parser = argparse.ArgumentParser(description=LABEL)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    bias, layers, pair, verification = _surface_bias(), _occlusion(), _association(), _verification()
    if args.json:
        print(json.dumps(dict(label=LABEL, seed=SEED, surface_bias=bias, occlusion=layers,
                              association=pair, verification=verification),
                         ensure_ascii=False, allow_nan=False))
        return

    print(LABEL)
    print(f"Surface ({bias['count']} samples): mean 3D error {bias['before_mean_error_mm']:.3f}"
          f" -> {bias['after_mean_error_mm']:.3f} mm, reduction {bias['reduction_percent']:.2f}%")
    for method, stats in layers.items():
        print(f"Occlusion {method} ({stats['count']} boxes): "
              f"mean depth error {stats['mean_depth_error_mm']:.3f} mm, "
              f"color accuracy {stats['color_accuracy']:.1%}, "
              f"mean depth_cluster_count={stats['depth_cluster_count']:g}")
    for mode in ("sequential", "frame"):
        stats = pair[mode]
        print(f"Association {mode} ({pair['frame_count']} frames): "
              f"instance_count={stats['instance_count']}, wrong_merge_count={stats['wrong_merge_count']}, "
              f"duplicate_count={stats['duplicate_count']}")
    for case, result in verification.items():
        print(f"Verify {case}: {result['status']} ({result['detail_reason']}), "
              f"state={result['state']}, failures={result['failures']}")


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    main()
