"""Compose the offline RGB-D, semantic map, and Chinese query stages."""

from rover_memory.chinese_parser import parse_instruction
from rover_memory.fusion import MultiViewInstanceFusion
from rover_memory.reranker import rerank_query_candidates
from rover_memory.store import SemanticMapStore
from rover_memory.types import KeyframePose, QueryRequest, VerifyRequest, VerifyResponse

from .adapters import apply_rtabmap_graph_update, load_bridge_config, yolo_detection_to_observation
from .geometry import CameraIntrinsics
from .pointcloud import KeyframePointCloudStore


class RoverPerceptionPipeline:
    def __init__(self):
        self.config = load_bridge_config()
        self.store = SemanticMapStore()
        self.fusion = MultiViewInstanceFusion()
        self.pointcloud = KeyframePointCloudStore()

    def reset_map(self, map_id: str, revision: int = 0) -> None:
        self.store.reset_map(map_id, revision)
        self.fusion = MultiViewInstanceFusion()
        self.pointcloud = KeyframePointCloudStore()

    def ingest_keyframe_pose(self, kf: KeyframePose) -> int:
        previous = self.store.keyframes.get(kf.keyframe_id)
        skipped = self.store.ingest_keyframe_pose(kf)
        if previous is not None and previous != kf:
            self.fusion.reproject_instances(self.store)
        return skipped

    def ingest_rtabmap_graph(self, map_graph: dict, revision: int, calibration_id: str) -> int:
        return apply_rtabmap_graph_update(self.store, self.fusion, map_graph, revision, calibration_id)

    def ingest_yolo_detections(
        self,
        detections: list[dict],
        keyframe_id: str,
        intrinsics: CameraIntrinsics,
        rgb_stamp_ns: int,
        depth_stamp_ns: int,
        *,
        raw_depths=None,
        aligned: bool | None = None,
        colors=None,
        embeddings=None,
        evidence_id: str | None = None,
    ) -> list[tuple[str, bool]]:
        """Use optional depth, color and appearance sequences in detection order."""
        if aligned is None:
            aligned = self.config.depth_registered
        if aligned is not True:
            raise ValueError("depth must be registered to RGB")
        if self.store.map_id is None:
            raise ValueError("no map session")
        frame = self.store.keyframes.get(keyframe_id)
        if frame is None:
            raise ValueError("missing pose at RGB capture time")

        count = len(detections)
        per_detection = []
        for name, values in (("raw_depths", raw_depths), ("colors", colors), ("embeddings", embeddings)):
            if values is None:
                values = [None] * count
            if len(values) != count:
                raise ValueError(f"{name} must match the number of detections")
            per_detection.append(values)
        observations = [
            yolo_detection_to_observation(
                detection, frame, intrinsics, rgb_stamp_ns, depth_stamp_ns,
                raw_depth=depth, aligned=aligned, color=color, appearance_embedding=embedding,
                evidence_id=evidence_id, class_map=self.config.class_map,
            )
            for detection, depth, color, embedding in zip(detections, *per_detection)
        ]
        return [self.fusion.ingest_observation(self.store, obs) for obs in observations if obs is not None]

    def ingest_rgbd_cloud_samples(
        self,
        keyframe_id: str,
        samples: list,
        intrinsics: CameraIntrinsics,
        rgb_stamp_ns: int,
        depth_stamp_ns: int,
        *,
        aligned: bool | None = None,
    ) -> int:
        if aligned is None:
            aligned = self.config.depth_registered
        return self.pointcloud.add_registered_rgbd_samples(
            self.store, keyframe_id, samples, intrinsics, rgb_stamp_ns, depth_stamp_ns,
            aligned=aligned,
        )

    def query_chinese(
        self,
        instruction: str,
        *,
        map_id: str | None = None,
        revision: int | None = None,
        near_m: float = 0.7,
        include_pending_recheck: bool = False,
        text_embedding: tuple[float, ...] | None = None,
        instance_embeddings: dict[str, tuple[float, ...]] | None = None,
    ) -> dict:
        parsed = parse_instruction(instruction)
        req = QueryRequest(
            map_id=(self.store.map_id or "") if map_id is None else map_id,
            revision=self.store.revision if revision is None else revision,
            category=parsed.category, color=parsed.color, near=parsed.near_category,
            near_m=near_m, instruction=instruction,
        )
        query = self.store.query_objects(req, include_pending_recheck=include_pending_recheck)
        result = {"parsed": parsed, "query": query}
        if text_embedding is not None:
            result["rerank"] = rerank_query_candidates(query, text_embedding, instance_embeddings or {})
        return result

    def verify(
        self,
        req: VerifyRequest,
        frame_stamp_ns: int,
        observed_match: bool,
        evidence_sufficient: bool,
        evidence_id: str,
    ) -> VerifyResponse:
        return self.store.verify_observation(
            req, frame_stamp_ns, observed_match, evidence_sufficient, evidence_id,
        )

    def build_snapshot(self, voxel_size_m: float = 0.05) -> dict:
        points = self.pointcloud.build_map_cloud(self.store, voxel_size_m=voxel_size_m)
        objects = [
            {"instance_id": obj.instance_id, "category": obj.category, "color": obj.color,
             "xyz_m": obj.xyz_m, "state": obj.state.value, "last_evidence_id": obj.last_evidence_id}
            for obj in sorted(self.store.objects.values(), key=lambda obj: obj.instance_id)
        ]
        return {"map_id": self.store.map_id, "revision": self.store.revision,
                "point_count": len(points), "objects": objects, "points": points}
