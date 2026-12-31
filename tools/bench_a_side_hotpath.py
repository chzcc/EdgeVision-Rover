"""Single-process synthetic timings including Python allocation tracing."""

import argparse
import json
import random
import sys
import time
import tracemalloc
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.dont_write_bytecode = True
sys.path[:0] = [str(ROOT), str(ROOT / "src")]

from rover_memory.fusion import DetectionObservation, MultiViewInstanceFusion
from rover_memory.store import SemanticMapStore
from rover_memory.types import KeyframePose, ObjectInstance, Pose3D, QueryRequest
from rover_perception.geometry import CameraIntrinsics
from rover_perception.pointcloud import KeyframePointCloudStore

LABEL = "[SYNTHETIC BENCHMARK / 单进程离线性能基准，非 Jetson 实测]"


def measure(count, unit, operation):
    """Exclude fixture setup and report peak traced allocations per operation."""
    tracemalloc.start()
    try:
        start = time.perf_counter()
        result_count = operation()
        seconds = time.perf_counter() - start
        _, peak = tracemalloc.get_traced_memory()
    finally:
        tracemalloc.stop()
    return {
        "count": count, "unit": unit, "result_count": result_count,
        "elapsed_ms": seconds * 1000, "throughput_per_s": count / seconds,
        "peak_mib": peak / (1024 * 1024),
    }


def pointcloud_metrics(frame_count, per_frame):
    store = SemanticMapStore("synthetic")
    cloud = KeyframePointCloudStore()
    camera = CameraIntrinsics(525, 525, 320, 240, 640, 480, 0.001, 0.2, 5, "cal")
    rng = random.Random(42)
    batches = []
    for i in range(frame_count):
        pose = Pose3D((i * 0.02, 0, 0), (0, 0, 0, 1))
        frame = KeyframePose(store.map_id, 0, f"k{i:02d}", i * 33_000_000, pose, "cal")
        store.ingest_keyframe_pose(frame)
        samples = [(rng.randrange(640), rng.randrange(480), rng.randrange(500, 3000),
                    (j % 256, i, 128)) for j in range(per_frame)]
        batches.append((frame, samples))

    def ingest():
        return sum(cloud.add_registered_rgbd_samples(
            store, frame.keyframe_id, samples, camera, frame.stamp_ns, frame.stamp_ns,
            aligned=True,
        ) for frame, samples in batches)

    count = frame_count * per_frame
    return {
        "pc_ingest": measure(count, "points", ingest),
        "pc_build": measure(count, "points", lambda: len(cloud.build_map_cloud(store))),
    }


def fusion_metrics(observation_count, object_count):
    store = SemanticMapStore("synthetic")
    fusion = MultiViewInstanceFusion()
    observations = []
    for i in range(observation_count):
        key, stamp = f"k{i}", i * 33_000_000
        pose = Pose3D((0, 0, 0), (0, 0, 0, 1))
        store.ingest_keyframe_pose(KeyframePose(store.map_id, 0, key, stamp, pose, "cal"))
        obj = i % object_count
        point = (obj % 8, obj // 8, 2 + (i % 3) * 0.01)
        observations.append(DetectionObservation(
            f"o{i}", key, stamp, "背包", "红色", point, point, 0.9, (1, 0.1),
        ))

    def ingest():
        for obs in observations:
            fusion.ingest_observation(store, obs)
        return len(store.objects)

    metrics = {"fusion": measure(observation_count, "observations", ingest)}
    # Keep the correction workload at 40 objects even in the quick run.
    if object_count < 40:
        for i in range(object_count, 40):
            point = (i % 8, i // 8, 2)
            fusion.ingest_observation(store, replace(
                observations[0], observation_id=f"extra-{i}", camera_xyz_m=point, map_xyz_m=point,
            ))
    corrected = Pose3D((0.1, 0, 0), (0, 0, 0, 1))
    for frame in list(store.keyframes.values()):
        store.ingest_keyframe_pose(replace(frame, revision=1, camera_to_map=corrected))
    metrics["fusion_reproject"] = measure(40, "objects", lambda: fusion.reproject_instances(store))
    return metrics


def query_metrics(query_count, object_count):
    store = SemanticMapStore("synthetic")
    for i in range(object_count):
        category = "椅子" if i % 5 == 0 else "背包"
        store.upsert_object(ObjectInstance(f"obj-{i}", category, None, (i % 10, i // 10, 1)))
    req = QueryRequest(store.map_id, store.revision, "背包", near="椅子", near_m=1.5)

    def query():
        return sum(len(store.query_objects(req).candidate_ids) for _ in range(query_count))

    return measure(query_count, "queries", query)


def main():
    parser = argparse.ArgumentParser(description=LABEL)
    parser.add_argument("--quick", action="store_true")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    metrics = pointcloud_metrics(5, 400) if args.quick else pointcloud_metrics(20, 2500)
    metrics.update(fusion_metrics(120, 12) if args.quick else fusion_metrics(1000, 40))
    query_count, object_count = (60, 30) if args.quick else (500, 100)
    metrics["query"] = query_metrics(query_count, object_count)
    if args.json:
        print(json.dumps({"label": LABEL, "query_objects": object_count,
                          "metrics": metrics}, ensure_ascii=False, allow_nan=False))
        return
    print(LABEL)
    print(f"Query map contains {object_count} objects")
    for name, row in metrics.items():
        print(f"{name} ({row['count']} {row['unit']}): {row['elapsed_ms']:.2f} ms, "
              f"{row['throughput_per_s']:.1f} {row['unit']}/s, peak {row['peak_mib']:.3f} MiB, "
              f"result count {row['result_count']}")


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    main()
