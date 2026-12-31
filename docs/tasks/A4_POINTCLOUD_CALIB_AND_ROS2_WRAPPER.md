# A4 · 关键帧彩色点云、HP60C 标定核验工具与 A 侧统一离线流水线

- **阶段标识**：`A4（M6 关键帧彩色点云体素降采样 + M0/M1 HP60C 深度单位与彩深配准核验工具 + A 侧统一离线流水线，合成验证）`
- **责任方向**：A 侧（视觉感知与语义地图）
- **验证层级约束**：仅限 `合成数据 (synthetic)`，**严禁**将合成结果标注为 M0/M1/M6 实机完成；CLI 演示输出必须醒目标注 `[SYNTHETIC / 离线合成输入，非实车结果]`。
- **运行环境约束**：仅使用 **Python 3.10+ 标准库**（零第三方依赖、零 ROS 2 运行时依赖）。
- **参考文档**：[项目设计](../PROJECT.md)、[双人接口](../INTERFACES.md)、[M0 任务书](M0.md)、[M1 任务书](M1.md)、[复用方案](../UPSTREAM_REUSE.md)、[协作规范](../../AGENTS.md)。

## 1. 允许创建或修改的文件白名单

仅允许创建/修改以下文件：

- `src/rover_perception/pointcloud.py`
- `src/rover_perception/pipeline.py`
- `tools/check_hp60c_calibration.py`
- `tools/run_offline_pipeline.py`
- `tests/test_pointcloud_and_calib.py`
- `tests/test_offline_pipeline.py`

## 2. 明确禁止（Non-Goals）

- 严禁修改 `AGENTS.md`、`README.md`、`CONTRIBUTING.md`、`docs/*`、`examples/*`、`.github/*`、`src/rover_bringup/*`、`src/rover_navigation/*`。
- 严禁修改 A0 / A1 / A2 / A3 已提交冻结文件：`src/rover_interfaces/*`、`src/rover_memory/*`、`src/rover_perception/__init__.py`、`geometry.py`、`adapters.py`、`hp60c_bridge_config.json`、`sim_rgbd.py`、`tools/check_project.py`、`validate_dataset_index.py`、`m0_jetson_probe.sh`、`score_trials.py`、`run_synthetic_demo.py`、`compare_inference_baseline.py`、`run_sim_stress.py` 及全部已有 `tests/test_*.py`。
- 严禁发布或构造任何底盘速度或执行器控制指令；注意须通过 `tests/test_safety_isolation.py` 的静态扫描规则（`src/rover_perception/`、`tools/` 中严禁出现速度/执行器发布调用模式）。
- 严禁在仓库内留下 `.ply` 或临时输出文件；严禁写入本机绝对路径、设备序列号或凭据；严禁执行 `git push`、创建 PR、`git reset --hard`、`git clean -fd` 或 force-push。

## 3. 模块技术规格

### 3.1 `src/rover_perception/pointcloud.py`（对齐项目设计 §3 与 M6）

- **`ColoredPoint3D`**（frozen dataclass）：
  - `xyz_m: Point3D`
  - `rgb: tuple[int, int, int]`
  - `keyframe_id: str`
- **`KeyframePointCloudStore`**：
  - 按 `keyframe_id` 存储相机光学系下的局部彩色点 `local_points_by_keyframe: dict[str, list[tuple[Point3D, tuple[int, int, int]]]]`，并跟踪 `_map_id: str | None`。
  - 当 `store.map_id` 变更/重置且与 `_map_id` 不同时，旧点云在 `add_registered_rgbd_samples` 时自动清空，确保地图重置后旧坐标失效；在 `build_map_cloud` 时若 `_map_id != store.map_id` 且已有局部点则抛出 `ValueError("STALE_MAP")`。
  - **`add_registered_rgbd_samples(store: SemanticMapStore, keyframe_id: str, samples: list[tuple[float, float, int | float, tuple[int, int, int]]], intrinsics: CameraIntrinsics, rgb_stamp_ns: int, depth_stamp_ns: int, *, aligned: bool = False, max_skew_ms: float = 33.0) -> int`**：
    - 强制校验 `aligned is True`（否则抛 `ValueError`）。
    - 校验 `check_rgb_depth_sync`、`store.map_id is not None`、`keyframe_id in store.keyframes`、`frame.stamp_ns == rgb_stamp_ns`、`frame.calibration_id == intrinsics.calibration_id`。
    - 逐条校验 RGB 为 3 个 `[0, 255]` 整数（拒绝 `bool`）。
    - 调用 A0 `raw_to_depth_m` 过滤无效深度（跳过返回 `None` 的样本），有效样本经 `pixel_to_camera_optical` 反投影并存入相机光学系列表，返回有效入库点数。
  - **`build_map_cloud(store: SemanticMapStore, *, voxel_size_m: float = 0.05) -> list[ColoredPoint3D]`**：
    - 校验 `voxel_size_m` 为有限正数。
    - 使用 `store.keyframes[keyframe_id].camera_to_map`（反映最新回环 `revision`）将每个关键帧局部点经 `transform_point` 变换到地图系；若关键帧缺失抛出 `ValueError`。
    - 执行确定性体素网格降采样：体素索引 `(math.floor(x / voxel_size_m), math.floor(y / voxel_size_m), math.floor(z / voxel_size_m))`；每个体素内取 XYZ 均值（`math.fsum`）、四舍五入 RGB 均值，来源 `keyframe_id` 取体素内字典序最小者（在文档字符串中写明约定）；按体素索引升序输出 `list[ColoredPoint3D]`。
- **`write_ascii_ply(points: list[ColoredPoint3D], out_path: Path) -> int`**：
  - 写出标准 ASCII `.ply` 文件（含 `ply`、`format ascii 1.0`、`element vertex N`、`property float x/y/z`、`property uchar red/green/blue`、`end_header` 及逐行顶点数据），返回写入顶点数。

### 3.2 `tools/check_hp60c_calibration.py`（对齐 M0 A 侧核验与 M1 S01）

- 输入：脱敏 JSON 采集摘要，包含：
  - `calibration_id: str`
  - `depth_scale_m_per_unit: float`、`min_depth_m: float`、`max_depth_m: float`
  - `plane_trials: list[dict]`（每项含 `true_distance_m: float`、`raw_depth_samples: list[int | float]`）
  - `edge_alignment_pairs: list[dict]`（每项含 `rgb_uv: [u, v]`、`depth_uv: [u, v]`）
  - `frame_pair_stamps_ns: list[list[int]]`（每项含 `[rgb_stamp_ns, depth_stamp_ns]`）
- 隐私扫描：递归拒绝任何字符串中的个人本机路径（`C:\Users\`、`/Users/`、`/home/`）与敏感后缀（`.pem`/`.key`）。
- 指标计算：
  - 每档平面距离的 `true_distance_m`、`sample_count`、`valid_count`、`invalid_ratio`、`mean_error_m`、`signed_bias_m`、`max_error_m`。
  - 疑似 **1000 倍深度单位错配**检测：当原始均值乘 `depth_scale_m_per_unit` 与 `true_distance_m` 之比落在 `[500, 2000]` 或 `[0.0005, 0.002]`（检查未截断原始缩放值）时，置 `depth_unit_mismatch_suspected = True` 并阻止通过。
  - 彩深箱体边缘配准偏移统计：`mean_offset_px`、`max_offset_px`（欧氏像素距离）。
  - 彩深时间差统计：`mean_skew_ms`、`p95_skew_ms`（线性插值）、`max_skew_ms`、`out_of_sync_count`（阈值 `max_skew_ms=33.0`）。
  - `recommended_depth_registered: bool`：仅当 `plane_trials`、`edge_alignment_pairs`、`frame_pair_stamps_ns` 均非空，且所有平面距离都有有效样本、`depth_unit_mismatch_suspected is False`、最大距离误差 `<= max_depth_error_m`（默认 `0.08`）、`max_offset_px <= max_edge_offset_px`（默认 `2.0`）且 `out_of_sync_count == 0` 时才为 `True`。
- 提供 `evaluate_hp60c_capture(data: dict, *, max_depth_error_m: float = 0.08, max_edge_offset_px: float = 2.0, max_skew_ms: float = 33.0) -> dict` 与 CLI：`python tools/check_hp60c_calibration.py <capture.json> [--json]`。

### 3.3 `src/rover_perception/pipeline.py`（A 侧统一离线流水线，对齐项目设计 §4）

实现 `RoverPerceptionPipeline`（纯标准库，组合 A0/A1/A2/A4）：
- 初始化加载 `load_bridge_config()`（默认 `depth_registered = False`），创建 `SemanticMapStore`、`MultiViewInstanceFusion`、`KeyframePointCloudStore`。
- `reset_map(map_id: str, revision: int = 0) -> None`
- `ingest_keyframe_pose(kf: KeyframePose) -> int`
- `ingest_rtabmap_graph(map_graph: dict, revision: int, calibration_id: str) -> int`（调用 `apply_rtabmap_graph_update` 更新关键帧与融合实例，随后 `build_map_cloud` 自动读取最新位姿）
- `ingest_yolo_detections(detections: list[dict], keyframe_id: str, intrinsics: CameraIntrinsics, rgb_stamp_ns: int, depth_stamp_ns: int, *, raw_depths=None, aligned: bool | None = None, colors=None, embeddings=None, evidence_id: str | None = None) -> list[tuple[str, bool]]`：
  - `aligned` 为 `None` 时取 `self.config.depth_registered`（默认为 `False`，未实测确认配准前自动抛出 `ValueError` 拦截！）。
  - 经 `yolo_detection_to_observation` 转换后喂入 `MultiViewInstanceFusion.ingest_observation`。
- `ingest_rgbd_cloud_samples(keyframe_id: str, samples: list, intrinsics: CameraIntrinsics, rgb_stamp_ns: int, depth_stamp_ns: int, *, aligned: bool | None = None) -> int`：
  - `aligned` 为 `None` 时同样取 `self.config.depth_registered`。
- `query_chinese(instruction: str, *, map_id: str | None = None, revision: int | None = None, near_m: float = 0.7, include_pending_recheck: bool = False, text_embedding: tuple[float, ...] | None = None, instance_embeddings: dict[str, tuple[float, ...]] | None = None)`：
  - 解析中文指令 → 构造 `QueryRequest`（未显式传 `map_id`/`revision` 时取当前会话） → 调用 `store.query_objects` → 若提供 `text_embedding` 则调用 `rerank_query_candidates`（绝不越权改变 `UNKNOWN`/`STALE_MAP`/`AMBIGUOUS`）→ 返回包含 `parsed`、`query` 与可选 `rerank` 的结构化结果。
- `verify(req: VerifyRequest, frame_stamp_ns: int, observed_match: bool, evidence_sufficient: bool, evidence_id: str) -> VerifyResponse`
- `build_snapshot(voxel_size_m: float = 0.05) -> dict`：返回 `map_id`、`revision`、`point_count`、`objects`（含 `instance_id`、`category`、`color`、`xyz_m`、`state`、`last_evidence_id`）、`points`（`list[ColoredPoint3D]`）。

### 3.4 `tools/run_offline_pipeline.py`（A 侧单命令离线演示入口）

- 仓库根目录直接执行 `python tools/run_offline_pipeline.py --demo [--out-ply <path>] [--json]`（脚本内将 `ROOT` 与 `ROOT / "src"` 加入 `sys.path`）。
- 也可接受 `--input <bundle.json>`（对输入 JSON 执行隐私扫描，拦截个人路径与 `.pem`/`.key`）。
- `--demo` 跑通完整合成链路：注册关键帧 → 注入 RGB-D 彩色点云样本 + `yolo_ros` 检测（显式传 `aligned=True`）→ 触发一次 `rtabmap_ros` 回环位姿修正（`revision` 递增，同时验证实例坐标与彩色点云随新位姿更新）→ 执行中文指令查询（含重排序）与新帧复核 → 可选导出 ASCII `.ply` 到 `--out-ply` 指定路径（默认不写任何文件）→ 醒目标注 `[SYNTHETIC / 离线合成输入，非实车结果]`。

### 3.5 `tests/`（纯 `unittest` 测试套件）

- **`tests/test_pointcloud_and_calib.py`**：
  - `KeyframePointCloudStore`：`aligned=False` 拦截；无效深度过滤；RGB 越界/`bool` 拦截；体素降采样均值与来源 `keyframe_id` 确定性；回环位姿修正后点云精确跟随移动；地图重置后 `build_map_cloud` 报 `STALE_MAP` 且新入库清空旧点云；`write_ascii_ply` 写临时目录后校验头与顶点数。
  - `check_hp60c_calibration.py`：S01 三档通过→`recommended_depth_registered is True`；1000 倍单位错配拦截；边缘偏移超差拦截；时间差超限拦截；隐私路径拦截；CLI 退出码验证。
- **`tests/test_offline_pipeline.py`**：
  - `RoverPerceptionPipeline`：默认 `depth_registered=False` 对检测与点云均自动抛 `ValueError`；开启 `aligned=True` 后建云+融合+RTAB-Map 回环双更新+中文查询/重排序+`STALE_MAP` 与 `settled_stamp` 复核门控。
  - `tools/run_offline_pipeline.py --demo --out-ply <tmp.ply>` 与 `--json` CLI 验证（退出码 `0`、含 `[SYNTHETIC` 标识、临时 `.ply` 合法且仓库内无残留文件）。

## 4. 必跑验证命令

```bash
python tools/check_project.py
python -m unittest discover -s tests -v
python tools/run_synthetic_demo.py
python tools/run_sim_stress.py
python tools/run_offline_pipeline.py --demo
```

汇报时严格遵循 `AGENTS.md` 第 4 节四项格式：验证层级、修改文件清单（相对路径）、命令与原始结果、遗留风险与未测项。
