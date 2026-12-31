# A2 · 成熟开源生态薄适配层与中文图文重排序

- **阶段标识**：`A2（成熟开源生态薄适配层 + 中文图文重排序接口，合成验证）`
- **责任方向**：A 侧（视觉感知与语义地图）
- **验证层级约束**：仅限 `合成数据 (synthetic)`，**严禁**将本任务合成测试标注为 M0/M2/M6/M8 实机完成。
- **运行环境约束**：仅使用 **Python 3.10+ 标准库**（无需安装 ROS 2、PyTorch、TensorRT 或任何第三方库），严禁拷贝第三方源码或权重入库。
- **参考文档**：[复用方案](../UPSTREAM_REUSE.md)、[项目设计](../PROJECT.md)、[双人接口](../INTERFACES.md)、[协作规范](../../AGENTS.md)。

## 1. 允许创建或修改的文件白名单

仅允许创建/修改以下文件：

- `src/rover_perception/adapters.py`
- `src/rover_perception/hp60c_bridge_config.json`
- `src/rover_memory/reranker.py`
- `tests/test_upstream_adapters.py`

## 2. 明确禁止（Non-Goals）

- 严禁修改 `AGENTS.md`、`README.md`、`CONTRIBUTING.md`、`docs/*`、`examples/*`、`.github/*`、`tools/*`、`src/rover_bringup/*`、`src/rover_navigation/*`。
- 严禁修改 A0 与 A1 已冻结文件：`src/rover_memory/__init__.py`、`types.py`、`store.py`、`chinese_parser.py`、`fusion.py`、`replay.py`；`src/rover_perception/__init__.py`、`geometry.py`；以及全部已有 `tests/test_*.py`。
- 严禁发布或构造任何底盘速度或执行器控制指令（须继续通过 `tests/test_safety_isolation.py`）。
- 严禁写入本机绝对路径、设备序列号、密钥或凭据；严禁执行 `git push`、创建 PR、`git reset --hard`、`git clean -fd` 或 force-push。

## 3. 模块技术规格

### 3.1 `src/rover_perception/hp60c_bridge_config.json`

脱敏 JSON 配置模板，须包含：
- `camera`：`driver`（`"ascamera"`）、`depth_registered`（**必须默认 `false`**，待 M0 实测确认）、`topics`（`rgb_image`、`/ascamera_hp60c/camera_publisher/rgb0/image` 等 5 个常见 HP60C 话题：`rgb_image`、`rgb_camera_info`、`depth_image`、`depth_camera_info`、`points`）。
- `detector`：`upstream`（`"mgonzs13/yolo_ros"`）、`topics`（`detections_2d`: `"/yolo/detections"`、`detections_3d`: `"/yolo/detections_3d"`、`tracking`: `"/yolo/tracking"`）、`class_map`（至少包含 `backpack`→`背包`、`chair`→`椅子`、`dining table`→`桌子`、`suitcase`→`箱子`、`umbrella`→`雨伞`）。
- `slam`：`upstream`（`"introlab/rtabmap_ros"`）、`topics`（`map_graph`: `"/rtabmap/mapGraph"`、`cloud_map`: `"/rtabmap/cloud_map"`）。
- `clip`：`upstream`（`"OFA-Sys/Chinese-CLIP"`）、`model_arch`（`"ViT-B-16"`）、`precision`（`"FP16"`）、`image_size`（`224`）、`max_text_len`（`52`）。

### 3.2 `src/rover_perception/adapters.py`

- **`CameraBridgeConfig`**（frozen dataclass）及 **`load_bridge_config(path: Path | None = None) -> CameraBridgeConfig`**：默认加载同目录 `hp60c_bridge_config.json`，解析并校验必要字段（`depth_registered` 为 `bool`，话题以 `/` 开头，无本机个人路径）。
- **`map_detector_class(class_name: str, class_map: dict[str, str] | None = None) -> str | None`**：归一化大小写与多余空白，映射英文 COCO 类别或已是中文标准类的标签；未知类别返回 `None`。
- **`yolo_detection_to_observation(...) -> DetectionObservation | None`**：
  签名包含：
  `(detection: dict, keyframe_pose: KeyframePose, intrinsics: CameraIntrinsics, rgb_stamp_ns: int, depth_stamp_ns: int, *, raw_depth: int | float | None = None, aligned: bool = False, max_skew_ms: float = 33.0, color: str | None = None, appearance_embedding: tuple[float, ...] | None = None, evidence_id: str | None = None, class_map: dict[str, str] | None = None)`
  - 校验 `aligned`：为 `False` 时**必须抛出 `ValueError`**（严禁未配准彩色像素索引原始深度或直接使用未配准 3D 框）。
  - 类别映射：从 `detection["class_name"]` 读取并通过 `map_detector_class` 映射，未知类别返回 `None`。
  - 置信度：从 `detection["score"]` 读取（有限值，`(0, 1]`）。
  - 支持两种 `mgonzs13/yolo_ros` 常见字典负载：
    1. **2D 框 + 深度模式**（含 `bbox2d` 且提供 `raw_depth`）：`bbox2d.center` 支持 `{"x": u, "y": v}` 或 `[u, v]`；复用 A0 `project_observation_to_map(..., aligned=aligned, max_skew_ms=max_skew_ms)` 反投影得到 `(camera_xyz_m, map_xyz_m)`。
    2. **3D 框模式**（含 `bbox3d`）：`bbox3d.center` 支持 `{"x": x, "y": y, "z": z}` 或 `[x, y, z]`（相机光学系，米）；须先校验 `check_rgb_depth_sync`、`keyframe_pose.stamp_ns == rgb_stamp_ns`、`keyframe_pose.calibration_id == intrinsics.calibration_id` 及 `z` 在 `[intrinsics.min_depth_m, intrinsics.max_depth_m]` 范围内，再调用 A0 `transform_point` 得到 `map_xyz_m`。
  - 两种模式都不存在时抛出 `ValueError`。
  - 产出的 `DetectionObservation.truth_id` **恒为 `None`**（严禁注入真值标签）。
- **`rtabmap_map_graph_to_keyframes(map_graph: dict, map_id: str, revision: int, calibration_id: str) -> list[KeyframePose]`**：
  - 适配 `rtabmap_msgs/msg/MapGraph` 字典形态：含 `poses_id: list[int]`、`poses: list[dict]`（每项含 `position: {x, y, z}` 与 `orientation: {x, y, z, w}`），以及节点时间戳 `stamps_ns: list[int]` 或 `node_stamps_ns: dict[int, int]`。
  - 校验列表长度一致、时间戳为整数 ROS 纳秒、四元数经 `normalize_quaternion` 归一化。
  - 生成 `KeyframePose(map_id, revision, f"rtabmap-{node_id}", stamp_ns, pose, calibration_id)`。
- **`apply_rtabmap_graph_update(store: SemanticMapStore, fusion: MultiViewInstanceFusion, map_graph: dict, revision: int, calibration_id: str) -> int`**：
  - 若 `store.map_id is None` 抛出 `ValueError`。
  - 调用 `rtabmap_map_graph_to_keyframes`，依次调用 `store.ingest_keyframe_pose(kf)`，最后调用 `fusion.reproject_instances(store)` 完成多视角融合实例回环重投影并返回更新的实例数。

### 3.3 `src/rover_memory/reranker.py`

- **`RerankEntry`**（frozen dataclass）：`instance_id: str`、`clip_cosine: float`
- **`RerankResult`**（frozen dataclass）：`status: QueryStatus`、`ranked_ids: list[str]`、`scores: dict[str, float]`、`margin: float | None`、`needs_clarification: bool`、`reason: str`
- **`cosine_similarity(vec_a: tuple[float, ...], vec_b: tuple[float, ...]) -> float`**：纯标准库，校验维度一致且非空、全有限、非零范数。
- **`rerank_query_candidates(response: QueryResponse, text_embedding: tuple[float, ...], instance_embeddings: dict[str, tuple[float, ...]], *, min_margin: float = 0.05) -> RerankResult`**：
  - 校验 `min_margin` 为有限非负数。
  - **红线 1**：若 `response.status in (QueryStatus.UNKNOWN, QueryStatus.STALE_MAP)`，**绝不**从 `instance_embeddings` 捏造候选，原样返回对应状态、`ranked_ids=[]`、`scores={}`、`margin=None`、`needs_clarification=False`。
  - **红线 2**：仅对 `response.candidate_ids` 内的候选打分排序；有有效嵌入的候选按 `(clip_cosine 降序, instance_id 升序)` 排列，缺失嵌入的候选排在后面（按 `instance_id` 升序）并在 `reason` 中注明缺失。
  - **红线 3**：若 `response.status == QueryStatus.AMBIGUOUS`，**保持 `status == QueryStatus.AMBIGUOUS`**（图文相似度不越权替代空间约束或现场复核确认）；当存在至少 2 个有效分数时 `margin = top1 - top2`；若缺失任一候选嵌入或 `margin is None` 或 `margin < min_margin`，则 `needs_clarification = True`，否则 `needs_clarification = False`。
  - 若 `response.status == QueryStatus.CANDIDATE`，保持 `CANDIDATE`、`needs_clarification = False`、`margin = None`，附可用分数。
- **`estimate_dominant_color_hsv(rgb_pixels: list[tuple[int, int, int]]) -> str | None`**：
  - 纯标准库（`colorsys.rgb_to_hsv`）实现掩码内像素颜色统计独立基准。
  - 空列表返回 `None`；每个分量须为 `0..255` 整数（否则抛 `ValueError`，拒绝 `bool`）。
  - 归类到 `红色`、`蓝色`、`绿色`、`黄色`、`黑色`、`白色`、`灰色`，按多数投票返回（平局按确定性顺序）。

### 3.4 `tests/test_upstream_adapters.py`

纯 `unittest` 覆盖：
1. `hp60c_bridge_config.json` 加载、默认 `depth_registered is False`、包含完整 `ascamera` HP60C 话题、无本机个人路径。
2. `yolo_detection_to_observation`：2D+深度模式与 3D 框模式均能正确投影并喂入 `MultiViewInstanceFusion`；`aligned=False` 必抛 `ValueError`；时间差超限必抛 `ValueError`；英文类别映射成功且未知类别返回 `None`；`truth_id` 恒为 `None`。
3. `apply_rtabmap_graph_update`：模拟 RTAB-Map 回环位姿修正（`revision` 递增且平移/旋转修正）后，多视角融合实例地图坐标精确重投影更新（零重影）。
4. `rerank_query_candidates`：`UNKNOWN`/`STALE_MAP` 绝不捏造候选；`AMBIGUOUS` 按余弦相似度确定性排序、保持 `AMBIGUOUS` 状态、正确处理 `margin` 与 `needs_clarification` 阈值及缺失嵌入；`CANDIDATE` 保留状态并附分数。
5. `estimate_dominant_color_hsv`：覆盖红/蓝/绿/黄/黑/白/灰像素块、空输入及非法 RGB 越界拦截。

## 4. 必跑验证命令

```bash
python tools/check_project.py
python -m unittest discover -s tests -v
python tools/run_synthetic_demo.py
```

汇报时严格遵循 `AGENTS.md` 第 4 节四项格式：验证层级、修改文件清单（相对路径）、命令与原始结果、遗留风险与未测项。
