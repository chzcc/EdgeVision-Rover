"""Run the offline perception demo or a sanitized synthetic JSON bundle.

Bundles contain map_id, intrinsics (CameraIntrinsics fields) and keyframes.
Each keyframe has keyframe_id, stamp_ns and camera_to_map (xyz_m, xyzw).
For RGB-D inputs include depth_stamp_ns, aligned, and samples and/or detections.
Optional raw_depths, colors and embeddings follow detection order.
Optional top-level revision sets the initial map revision. graph_update takes
map_graph (using stamps_ns), revision and an optional calibration_id. query takes
instruction and optional query_chinese keyword arguments. verify takes
frame_stamp_ns, settled_stamp_ns, observed_match, evidence_sufficient and
evidence_id. Supply instance_id if the query has no unique candidate.
"""

import argparse
import json
import math
import sys
from dataclasses import asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.dont_write_bytecode = True
sys.path[:0] = [str(ROOT), str(ROOT / "src")]

from rover_memory.types import KeyframePose, Pose3D, QueryStatus, VerifyRequest, VerifyStatus
from rover_perception.geometry import CameraIntrinsics, optical_to_base_link_pose
from rover_perception.pipeline import RoverPerceptionPipeline
from rover_perception.pointcloud import write_ascii_ply
from tools.check_hp60c_calibration import SYNTHETIC_LABEL, reject_private_metadata


def _demo_bundle() -> dict:
    stamp = 1_000_000_000
    pose = optical_to_base_link_pose()
    return {
        "map_id": "synthetic-a4",
        "intrinsics": {"fx": 500, "fy": 500, "cx": 320, "cy": 240, "width": 640, "height": 480,
                       "depth_scale_m_per_unit": 0.001, "min_depth_m": 0.2, "max_depth_m": 5.0,
                       "calibration_id": "synthetic-calib"},
        "keyframes": [{
            "keyframe_id": "rtabmap-1", "stamp_ns": stamp, "depth_stamp_ns": stamp + 5_000_000,
            "camera_to_map": asdict(pose), "aligned": True,
            "samples": [(320, 240, 1000, (220, 20, 30)), (270, 240, 1000, (170, 80, 50))],
            "detections": [
                {"id": "near-bag", "class_name": "backpack", "score": 0.95,
                 "bbox2d": {"center": [320, 240]}},
                {"id": "reference", "class_name": "chair", "score": 0.9,
                 "bbox2d": {"center": [195, 240]}},
                {"id": "far-bag", "class_name": "backpack", "score": 0.9,
                 "bbox3d": {"center": [1.3, 0, 1]}},
            ],
            "raw_depths": [1000, 1000, None], "colors": ["红色", None, "红色"],
            "evidence_id": "synthetic-detection",
        }],
        "graph_update": {
            "revision": 1,
            "map_graph": {"poses_id": [1], "stamps_ns": [stamp],
                          "poses": [{"position": [1, 0.25, 0], "orientation": pose.xyzw}]},
        },
        "query": {"instruction": "找到椅子旁边的红色背包，靠近拍照后返回",
                  "text_embedding": [1, 0], "instance_embeddings": {"inst-001": [1, 0], "inst-003": [0, 1]}},
        "verify": {"settled_stamp_ns": stamp + 100_000_000, "frame_stamp_ns": stamp + 110_000_000,
                   "observed_match": True, "evidence_sufficient": True, "evidence_id": "synthetic-new-frame"},
    }


def _run_bundle(bundle: dict, *, demo: bool) -> dict:
    if not isinstance(bundle, dict):
        raise ValueError("bundle must be a JSON object")
    reject_private_metadata(bundle)
    pipeline = RoverPerceptionPipeline()
    pipeline.reset_map(bundle["map_id"], bundle.get("revision", 0))
    intrinsics = CameraIntrinsics(**bundle["intrinsics"])
    for frame in bundle["keyframes"]:
        keyframe_id = frame["keyframe_id"]
        pose = frame["camera_to_map"]
        pipeline.ingest_keyframe_pose(KeyframePose(
            pipeline.store.map_id, pipeline.store.revision, keyframe_id, frame["stamp_ns"],
            Pose3D(tuple(pose["xyz_m"]), tuple(pose["xyzw"])), intrinsics.calibration_id,
        ))
        if "samples" in frame:
            pipeline.ingest_rgbd_cloud_samples(
                keyframe_id, frame["samples"], intrinsics, frame["stamp_ns"], frame["depth_stamp_ns"],
                aligned=frame.get("aligned"),
            )
        if "detections" in frame:
            pipeline.ingest_yolo_detections(
                frame["detections"], keyframe_id, intrinsics, frame["stamp_ns"], frame["depth_stamp_ns"],
                raw_depths=frame.get("raw_depths"), aligned=frame.get("aligned"), colors=frame.get("colors"),
                embeddings=frame.get("embeddings"), evidence_id=frame.get("evidence_id"),
            )

    before = pipeline.build_snapshot() if demo else None
    result = {"label": SYNTHETIC_LABEL}
    if "graph_update" in bundle:
        graph = bundle["graph_update"]
        previous_revision = pipeline.store.revision
        reprojected = pipeline.ingest_rtabmap_graph(
            graph["map_graph"], graph["revision"], graph.get("calibration_id", intrinsics.calibration_id),
        )
        result["loop_closure"] = {"from_revision": previous_revision, "to_revision": pipeline.store.revision,
                                  "reprojected_instances": reprojected}

    if "query" in bundle:
        result.update(pipeline.query_chinese(**bundle["query"]))
    if "verify" in bundle:
        verify = bundle["verify"]
        instance_id = verify.get("instance_id")
        if instance_id is None:
            query = result.get("query")
            if query is None or query.status != QueryStatus.CANDIDATE:
                raise ValueError("verify requires an instance_id or a unique query candidate")
            instance_id = query.candidate_ids[0]
        if any(type(verify[key]) is not bool for key in ("observed_match", "evidence_sufficient")):
            raise ValueError("observed_match and evidence_sufficient must be booleans")
        request = VerifyRequest(
            verify.get("map_id", pipeline.store.map_id), verify.get("revision", pipeline.store.revision),
            instance_id, verify["settled_stamp_ns"],
        )
        result["verify"] = pipeline.verify(
            request, verify["frame_stamp_ns"], verify["observed_match"], verify["evidence_sufficient"],
            verify["evidence_id"],
        )
    snapshot = pipeline.build_snapshot()
    if demo:
        _check_demo(before, snapshot, result)
    return {**result, **snapshot}


def _check_demo(before: dict, after: dict, result: dict) -> None:
    if (after["revision"] != before["revision"] + 1
            or after["point_count"] != before["point_count"] or not after["point_count"]
            or len(after["objects"]) != len(before["objects"]) or not after["objects"]):
        raise ValueError("demo loop closure did not preserve cloud and object counts and advance the revision")
    old_positions = [point.xyz_m for point in before["points"]] + [obj["xyz_m"] for obj in before["objects"]]
    new_positions = [point.xyz_m for point in after["points"]] + [obj["xyz_m"] for obj in after["objects"]]
    for (x, y, z), updated in zip(old_positions, new_positions):
        if math.dist((x + 1, y + 0.25, z), updated) > 1e-9:
            raise ValueError("demo loop closure did not move both cloud and semantic geometry")
    if (result["query"].candidate_ids != ["inst-001"] or result["rerank"].ranked_ids != ["inst-001"]
            or result["verify"].status != VerifyStatus.CONFIRMED):
        raise ValueError("demo query, reranking or fresh-frame verification failed")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--demo", action="store_true")
    source.add_argument("--input", type=Path)
    parser.add_argument("--out-ply", type=Path, help="write ASCII PLY outside the repository")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()

    try:
        bundle = _demo_bundle() if args.demo else json.loads(args.input.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        print("ERROR: cannot read bundle JSON", file=sys.stderr)
        return 1
    try:
        out_path = args.out_ply.resolve() if args.out_ply else None
        if out_path is not None and out_path.is_relative_to(ROOT):
            raise ValueError("--out-ply must be outside the repository")
        result = _run_bundle(bundle, demo=args.demo)
        if out_path is not None:
            write_ascii_ply(result["points"], out_path)
    except OSError:
        print("ERROR: cannot write PLY", file=sys.stderr)
        return 1
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 1

    if args.json:
        print(json.dumps(result, default=asdict, ensure_ascii=False))
    else:
        print(SYNTHETIC_LABEL)
        print(f"map_id={result['map_id']} revision={result['revision']} point_count={result['point_count']} "
              f"object_count={len(result['objects'])}")
        if "loop_closure" in result:
            loop = result["loop_closure"]
            print(f"loop_closure={loop['from_revision']}->{loop['to_revision']} "
                  f"reprojected_instances={loop['reprojected_instances']}")
        for obj in result["objects"]:
            print(f"{obj['instance_id']} {obj['category']} xyz_m={obj['xyz_m']} state={obj['state']}")
        if "query" in result:
            print(f"query={result['query'].status.value} candidate_ids={result['query'].candidate_ids}")
        if "rerank" in result:
            print(f"rerank={result['rerank'].ranked_ids} scores={result['rerank'].scores}")
        if "verify" in result:
            print(f"verify={result['verify'].status.value} evidence_id={result['verify'].evidence_id}")
        if out_path is not None:
            print(f"ply_vertices={result['point_count']}")
    return 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    raise SystemExit(main())
