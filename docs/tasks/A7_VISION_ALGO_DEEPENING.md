# 任务书 A7：视觉核心算法深化（多层深度聚类、表面偏置补偿、同帧互斥关联与像素级现场复核）

- **执行角色**：Codex CLI（隔离执行 Worker）
- **推荐模型**：`gpt-6.3-astra`（`high`）
- **验证层级**：`合成数据 (synthetic)`（严禁标注为实机或 M0/M1 硬件完成）
- **前置提交**：`a05ec0c`（A6 视觉核心深度估计与 3D 像素级 RGB-D 仿真已合入本地 `main`）
- **参考契约**：
  - [AGENTS.md](../../AGENTS.md)
  - [docs/INTERFACES.md](../INTERFACES.md)
  - [docs/tasks/A6_VISION_CORE_AND_3D_SIM.md](A6_VISION_CORE_AND_3D_SIM.md)
  - [src/rover_perception/depth_estimator.py](../../src/rover_perception/depth_estimator.py)
  - [src/rover_perception/geometry.py](../../src/rover_perception/geometry.py)
  - [src/rover_memory/fusion.py](../../src/rover_memory/fusion.py)
  - [src/rover_memory/store.py](../../src/rover_memory/store.py)
  - [src/rover_memory/reranker.py](../../src/rover_memory/reranker.py)

## 1. 任务目标与背景

A6 的像素级三维 RGB-D 仿真揭示了两个直接影响实机视觉鲁棒性的算法瓶颈：

1. **单视角前表面偏置**：深度相机仅观测到物体朝向镜头的前表面，直接取表面中值会系统性低估物体三维中心深度。
2. **遮挡分层与近距同类误合并**：当检测框内同时出现“前景遮挡物 + 目标物体 + 背景墙面”三层深度时，单锚点 `bbox_trimmed_median` 容易锁定到前景遮挡物；当同帧出现两个相距较近（小于 `max_distance_m`）且外观相同的同类物体时，逐条 `ingest_observation` 会把它们误合并成同一实例。
3. **缺少像素级 `/rover/verify` 闭环**：当前 `SemanticMapStore.verify_observation` 仅接收布尔值，尚无从配准 RGB-D 帧出发完成“时间/标定校验 → 深度反投影 → 颜色/外观/邻近约束比对 → 状态机更新”的视觉复核模块。

本任务在不破坏任何既有 A0–A6 接口与测试的前提下，完成以上四项核心视觉算法深化与量化压测。

## 2. 允许修改与新增的白名单

仅允许操作以下文件（其余文件一律只读）：

- **修改**：
  - `src/rover_perception/depth_estimator.py`
  - `src/rover_memory/fusion.py`
- **新增**：
  - `src/rover_perception/visual_verifier.py`
  - `tools/run_vision_stress_a7.py`
  - `tests/test_vision_hardening_a7.py`

## 3. 非目标与工程红线

- **严禁修改**：`AGENTS.md`、`README.md`、`CONTRIBUTING.md`、`.gitignore`、`docs/*`、`examples/*`、`.github/*`、`site/*`、`src/rover_interfaces/*`、`src/rover_bringup/*`、`src/rover_navigation/*`、任何既有 `tests/test_*.py`、任何既有 `tools/*` 以及未列入白名单的其他 `src/` 模块。
- **零第三方依赖**：仅使用 Python 3.10+ 标准库与 `unittest`（本机无 `pytest`/`numpy`/`yaml`）。
- **安全隔离**：严禁出现 `/cmd_vel`、`Twist`、`create_publisher(`、`publish(`、`Publisher(`、`ros2 topic pub` 或任何执行器控制指令。
- **仓库卫生**：严禁提交或残留 `.ply`、图像、bag、个人本机绝对路径；严禁执行 `git push`、PR、`git reset --hard`、`git clean -fd`。
- **向后兼容**：既有 108 条单元测试必须零修改全部通过。

## 4. 详细设计要求

### 4.1 深度分层聚类、视线偏置补偿与不确定度（`src/rover_perception/depth_estimator.py`）

保持所有既有导出与默认行为 100% 向后兼容：

1. **扩展 `ObjectDepthEstimate`**（仅在末尾追加带默认值的字段）：
   - `position_uncertainty_m: float | None = None`
   - `depth_cluster_count: int = 0`
2. **新增类别默认前后厚度常量**：
   ```python
   DEFAULT_CATEGORY_DEPTH_M: dict[str, float] = {
       "背包": 0.26,
       "椅子": 0.42,
       "箱子": 0.26,
       "桌子": 0.60,
       "雨伞": 0.12,
   }
   ```
   （单位为米；表面到中心的近似补偿量取厚度一半 `thickness_m * 0.5`。）
3. **新增 `cluster_depth_layers(valid_points, *, gap_m=0.20) -> list[list[tuple[int, int, float]]]`**：
   - 校验 `gap_m` 为有限正数（`0 < gap_m < math.inf`），否则抛出 `ValueError`。
   - 对空输入返回 `[]`。
   - 按像素深度 `z` 升序排列（保持确定性 tie-break：`(z, v, u)`），相邻两点深度差严格大于 `gap_m` 时切分为新深度层；返回从近到远排列的簇列表。
4. **扩展 `estimate_object_depth_3d(...)`**（新增关键字参数均设默认值，兼容现有调用）：
   - `method` 新增 `"multilayer_median"`；未知 `method` 仍抛出 `ValueError`。
   - 新增参数：
     - `expected_color: str | None = None`
     - `surface_offset_m: float | None = None`
     - `category: str | None = None`
     - `apply_surface_offset: bool = False`
     - `cluster_gap_m: float = 0.20`
   - 参数校验：
     - `surface_offset_m` 若非 `None`，必须为非布尔有限非负数（否则 `ValueError`）。
     - `cluster_gap_m` 必须为非布尔有限正数（否则 `ValueError`）。
   - `"multilayer_median"` 选层逻辑：
     - 若 `valid` 非空，调用 `cluster_depth_layers(valid, gap_m=cluster_gap_m)`，记录 `depth_cluster_count = len(clusters)`。
     - 当 `expected_color is not None` 且 `rgb_map is not None` 时，使用 `estimate_dominant_color_hsv`（来自 `rover_memory.reranker`）对每个有效像素簇的主色打分：优先选择**主色等于 `expected_color`** 的簇中像素数最多者（平票取更近的簇）；若无主色匹配簇，则退回**期望色像素占比或近距默认簇**：优先选择像素数达到 `max(min_valid_pixels, ceil(0.15 * len(valid)))` 的最近簇，若仍无则取像素数最多簇（平票取最近）。
     - 当 `expected_color is None` 或 `rgb_map is None` 时，优先选择像素数达到 `min_valid_pixels`（不足时取全部簇）的簇中像素数最多者；若有显著前景簇（例如像素数 `>= max(min_valid_pixels, ceil(0.15 * len(valid)))` 且非最远背景簇），优先在满足阈值的簇中选择像素数最多者，避免被大面积背景墙吸走（注意：若仅有一个簇则直接用该簇）。
     - 对选中簇再取深度中值 `anchor`，并以 `abs(z - anchor) <= foreground_band_m` 过滤为 `inliers`。
   - 对既有方法（`"center"`、`"bbox_trimmed_median"`、`"mask_median"`）：保持原有内点过滤逻辑完全不变；若 `valid` 非空，可记录 `depth_cluster_count`（如通过 `cluster_depth_layers` 计算，不影响 `sufficient` 或既有数值）。
   - **沿光学射线方向的表面到中心偏置补偿**：
     - 仅当 `apply_surface_offset is True` 且 `xyz is not None` 时执行；默认 `False` 以确保现有测试数值逐位不变。
     - 计算偏移量 `offset`：若 `surface_offset_m is not None` 取 `surface_offset_m`；否则若 `category in DEFAULT_CATEGORY_DEPTH_M` 取 `DEFAULT_CATEGORY_DEPTH_M[category] * 0.5`；否则 `0.0`。
     - 计算单位光学射线 `norm = math.hypot(*xyz)`；当 `norm > 0` 且 `offset > 0` 时，将 `xyz` 替换为 `(x + offset * x / norm, y + offset * y / norm, z + offset * z / norm)`。
   - **位置不确定度估计 `position_uncertainty_m`**：
     - 当 `count > 0` 且 `xyz is not None`、`std is not None` 时，基于深度标准差、与距离平方相关的相机测距噪声下界 `noise_floor = 0.004 + 0.006 * z_surface * z_surface` 以及有效像素占比惩罚项计算有限正浮点数（例如 `math.hypot(std, noise_floor) / math.sqrt(max(valid_ratio, 0.05))`，其中 `z_surface` 为偏置补偿前的相机光学系 z 值）。当 `count == 0` 时保持 `None`。

### 4.2 不确定度加权与同帧互斥一对一关联（`src/rover_memory/fusion.py`）

保持 `ingest_observation`、`reproject_instances` 与全部既有契约 100% 向后兼容：

1. **扩展 `DetectionObservation`**：
   - 末尾追加可选字段 `uncertainty_m: float | None = None`。
   - 在 `__post_init__` 中校验：若 `uncertainty_m is not None`，须为非布尔有限非负数（`type(u) in (int, float)` 且 `0 <= u < math.inf`），否则抛出 `ValueError`。
2. **不确定度加权质心 `_centroid`**：
   - 将单条观察权重改为：若 `o.uncertainty_m is None`，权重仍为 `o.confidence`；否则为 `o.confidence / (1.0 + o.uncertainty_m * o.uncertainty_m)`。
   - 当所有观察的 `uncertainty_m` 均为 `None` 时，计算结果与原有实现完全一致。
3. **新增 `MultiViewInstanceFusion.ingest_frame_observations(self, store: SemanticMapStore, observations: list[DetectionObservation]) -> list[tuple[str, bool]]`**：
   - 返回与输入 `observations` 顺序一一对应的 `(instance_id, created)` 列表。
   - **禁止读取 `obs.truth_id`**。
   - 若 `store.map_id is None`，抛出 `ValueError("no map session")`。
   - 若 `observations` 为空，返回 `[]`。
   - 同步 `self._map_id`（与 `ingest_observation` 相同：切换地图时清空内部状态并重置计数器）。
   - 校验整批观察必须拥有完全相同的 `keyframe_id` 与 `stamp_ns`，否则抛出 `ValueError`；若 `keyframe_id` 已在 `store.keyframes` 中且 `stamp_ns` 不匹配，抛出 `ValueError("missing pose at capture time")`。
   - **同帧互斥与全局最小距离一对一匹配**：
     - 收集所有 `(distance, obs_idx, obj.instance_id)` 候选边，其中 `obj` 来自调用前已存在于 `store.objects` 的实例，且满足 `distance <= self.config.max_distance_m` 与 `self._matches(obj, observations[obs_idx])`。
     - 按 `(distance, obs_idx, instance_id)` 升序遍历执行确定性一对一贪心指派：`used_obs` 与 `used_inst` 互斥，确保同一既有实例在本帧最多接收一条观察，每条观察最多匹配一个既有实例。
     - 未匹配到既有实例的观察，**各自创建全新实例**（绝不与同帧其他观察或同帧新创建实例合并）。
     - 逐条完成 `store.objects` 写入、历史追加、原型向量更新、质心重算、颜色回填、`last_observed_ns` / `camera_xyz_m` / `keyframe_id` / `last_evidence_id` 更新以及 `PENDING_RECHECK -> ACTIVE` 恢复逻辑（建议抽取内部辅助方法，避免与 `ingest_observation` 重复）。

### 4.3 像素级现场复核模块（新增 `src/rover_perception/visual_verifier.py`）

提供从配准 RGB-D 帧到 `SemanticMapStore.verify_observation` 的完整视觉复核链路，严禁读取任何仿真真值或绕过 `store.verify_observation` 的状态机校验。

导出以下数据类与函数：

1. **`VisualVerifyConfig`（frozen dataclass）**：
   - `max_position_error_m: float = 0.60`
   - `min_valid_pixels: int = 8`
   - `foreground_band_m: float = 0.25`
   - `max_depth_std_m: float = 0.20`
   - `apply_surface_offset: bool = True`
   - `expected_color: str | None = None`
   - `check_object_color: bool = True`
   - `target_embedding: tuple[float, ...] | None = None`
   - `min_appearance_cosine: float = 0.60`
   - `near_category: str | None = None`
   - `near_m: float | None = None`
   - `min_detection_confidence: float = 0.0`
   - 在 `__post_init__` 中校验各类阈值有限性与范围（非布尔），非法则抛 `ValueError`。
2. **`VisualCandidateDetection`（frozen dataclass）**：
   - `category: str`
   - `bbox_xyxy: tuple[float, float, float, float] | None = None`
   - `mask: list[list[bool]] | None = None`
   - `confidence: float = 1.0`
   - `appearance_embedding: tuple[float, ...] | None = None`
3. **`VisualVerifyOutcome`（frozen dataclass）**：
   - `response: VerifyResponse`
   - `detail_reason: str`
   - `matched_map_xyz_m: Point3D | None = None`
   - `position_error_m: float | None = None`
   - `depth_estimate: ObjectDepthEstimate | None = None`
   - `observed_color: str | None = None`
   - `appearance_cosine: float | None = None`
   - `checked_detection_count: int = 0`
   - `sufficient_detection_count: int = 0`
4. **`verify_instance_from_rgbd(...) -> VisualVerifyOutcome`**：
   - 参数签名：
     ```python
     def verify_instance_from_rgbd(
         store: SemanticMapStore,
         req: VerifyRequest,
         *,
         frame_stamp_ns: int,
         depth_stamp_ns: int,
         depth_map,
         rgb_map,
         intrinsics: CameraIntrinsics,
         keyframe_pose: KeyframePose,
         detections: list[VisualCandidateDetection],
         evidence_id: str,
         aligned: bool = False,
         max_skew_ms: float = 33.0,
         config: VisualVerifyConfig = VisualVerifyConfig(),
         reference_category_points: dict[str, list[Point3D]] | None = None,
     ) -> VisualVerifyOutcome:
     ```
   - 校验与判定顺序：
     1. **强制配准检查**：若 `aligned is not True`，抛出 `ValueError("depth must be registered to RGB")`。
     2. **先委派地图与时间门禁**：先通过 `store.verify_observation(req, frame_stamp_ns, False, False, evidence_id)` 检查 `STALE_MAP`、`UNKNOWN_INSTANCE`、`STALE_FRAME_BEFORE_SETTLED`；若 `reason != "INSUFFICIENT_EVIDENCE"`，立即原样返回 `VisualVerifyOutcome(resp, resp.reason)`（确保过期帧或旧地图绝不修改实例状态、也不浪费算力做深度估计）。
     3. **彩深同步与位姿/标定检查**：
        - 调用 `check_rgb_depth_sync(frame_stamp_ns, depth_stamp_ns, max_skew_ms)`；若不同步，返回 `INSUFFICIENT`（`detail_reason="RGB_DEPTH_OUT_OF_SYNC"`，不降级实例）。
        - 检查 `keyframe_pose.map_id == req.map_id`、`keyframe_pose.stamp_ns == frame_stamp_ns`、`keyframe_pose.calibration_id == intrinsics.calibration_id`；任一不符返回 `INSUFFICIENT`（分别给出 `POSE_MAP_MISMATCH` / `POSE_STAMP_MISMATCH` / `CALIBRATION_MISMATCH`，不降级实例）。
     4. **同类检测筛选与深度反投影**：
        - 从 `detections` 中筛选 `det.category == obj.category` 且 `det.confidence >= config.min_detection_confidence` 的候选检测（计入 `checked_detection_count`）。
        - 对每个候选调用 `estimate_object_depth_3d`：若 `det.mask is not None` 使用 `method="mask_median"`，否则使用 `method="multilayer_median"`；传入 `expected_color=(config.expected_color if config.expected_color is not None else (obj.color if config.check_object_color else None))`、`category=det.category`、`apply_surface_offset=config.apply_surface_offset`、`min_valid_pixels=config.min_valid_pixels`、`foreground_band_m=config.foreground_band_m`、`max_depth_std_m=config.max_depth_std_m`、`aligned=aligned`。
        - 统计 `est.sufficient` 的候选数量 `sufficient_detection_count`。
     5. **证据不足判定（不降级）**：若 `checked_detection_count > 0` 且 `sufficient_detection_count == 0`，调用 `store.verify_observation(req, frame_stamp_ns, False, False, evidence_id)` 返回 `INSUFFICIENT`（`detail_reason` 取首个失败的 `est.reject_reason or "INSUFFICIENT_VALID_DEPTH"`）。
     6. **几何 + 语义约束匹配**：对每个 `est.sufficient` 候选：
        - 使用 `transform_point(est.camera_xyz_m, keyframe_pose.camera_to_map)` 得到 `map_xyz`。
        - 位置误差：`math.dist(map_xyz, obj.xyz_m) <= config.max_position_error_m`。
        - 颜色约束：当需校验颜色（`target_color = config.expected_color if config.expected_color is not None else (obj.color if config.check_object_color else None)`）时，用 `estimate_dominant_color_hsv(est.foreground_rgb)` 检查 `observed_color == target_color`。
        - 外观向量约束：当 `config.target_embedding is not None` 时，要求 `det.appearance_embedding is not None` 且 `cosine_similarity(config.target_embedding, det.appearance_embedding) >= config.min_appearance_cosine`。
        - 邻近约束：当 `config.near_category is not None` 且 `config.near_m is not None` 时，从 `reference_category_points.get(config.near_category)`（若传入 `reference_category_points`）否则从 `store.objects` 中取 `state == ObjectState.ACTIVE` 且 `category == config.near_category` 且 `instance_id != req.instance_id` 的点，检查二维水平距离 `math.hypot(ox - rx, oy - ry) <= config.near_m`。
     7. **最终状态机落盘**：
        - 若至少一个候选通过全部约束，选取误差最小者（平票取最高 `confidence`），调用 `store.verify_observation(req, frame_stamp_ns, True, True, evidence_id)` 返回 `CONFIRMED`。
        - 否则（无同类检测，或有深度有效检测但位置/颜色/外观/邻近任一约束未通过），调用 `store.verify_observation(req, frame_stamp_ns, False, True, evidence_id)` 返回 `REJECTED`（将 `ACTIVE` 降级为 `PENDING_RECHECK`，连续失败达阈值转为 `ABSENT`），并填写清晰的 `detail_reason`（如 `NO_CATEGORY_DETECTION`、`POSITION_ERROR_EXCEEDED`、`COLOR_MISMATCH`、`APPEARANCE_MISMATCH`、`NEAR_CONSTRAINT_FAILED`）。

### 4.4 四项量化压测工具（新增 `tools/run_vision_stress_a7.py`）

- 仅使用标准库与仓库内 `src/` 模块；支持命令行 `--json` 输出结构化指标；默认文本模式首行必须明确打印 `[SYNTHETIC VISION STRESS / 合成视觉算法压测，非实机画面]`。
- 运行并量化汇报以下 4 项独立压测（固定随机种子，纯确定性）：
  1. **表面偏置补偿误差对比**：对带已知厚度与真值中心的物体（如 `背包`、`椅子`、`箱子`），比较 `apply_surface_offset=False` 与 `apply_surface_offset=True` 的平均三维位置误差（mm）及降幅。
  2. **三层深度遮挡穿透对比**：构造同一检测框内包含“前景灰色遮挡物（近）+ 红色目标背包（中）+ 白色背景墙（远）”的配准 RGB-D 块，比较 `bbox_trimmed_median` 与 `multilayer_median(expected_color="红色")` 的深度误差、颜色准确率与 `depth_cluster_count`。
  3. **近距相同双背包关联压测**：同帧生成两个相距 `0.45 m`（小于 `max_distance_m=0.60`）且颜色、类别、外观向量完全一致的红色背包，对比逐条 `ingest_observation` 与 `ingest_frame_observations` 的实例数、误合并数（`wrong_merge_count`）与重复建档数（`duplicate_count`）；并覆盖多帧连续观测。
  4. **像素级 `/rover/verify` 四态闭环压测**：通过 `verify_instance_from_rgbd` 完整验证并输出 `CONFIRMED`、`INSUFFICIENT`（全遮挡/空深度且不降级）、`REJECTED`（目标被移走或颜色不符，降级为 `PENDING_RECHECK`）、`STALE_FRAME_BEFORE_SETTLED`（帧早于停稳时刻，不降级）四个状态。
- 压测脚本禁止写 `.ply` 或任何临时文件到仓库目录，总运行时间保持在数秒内。

### 4.5 单元测试（新增 `tests/test_vision_hardening_a7.py`）

- 使用纯 `unittest`（零第三方依赖），确保 `python -m unittest discover -s tests -v` 总运行时间保持快速（本测试文件控制在 3 秒内）。
- 覆盖要点：
  - `cluster_depth_layers` 空输入、单层、多层、边界 `gap_m`、非法参数校验。
  - `multilayer_median` 三层遮挡（有无 `expected_color`）、纯单层、高离散拒绝、`depth_cluster_count` 与 `position_uncertainty_m` 单调性（噪声/距离/空洞增大时不确定度上升）。
  - 表面偏置补偿：默认 `apply_surface_offset=False` 不变；开启后沿光学射线前移（包含非零像素偏离光轴场景）且显式 `surface_offset_m` 优先于类别默认表。
  - `DetectionObservation.uncertainty_m` 校验与加权质心（低不确定度观察权重高于高不确定度观察；`None` 兼容旧行为）。
  - `ingest_frame_observations`：同帧双相同物体互斥不合并、全局最小距离一对一指派、混入新旧实例、同帧 `keyframe_id`/`stamp_ns` 不一致抛错、不读取 `truth_id` 验证、空列表与跨 `map_id` 重置。
  - `verify_instance_from_rgbd`：`aligned=False` 抛错、RGB/D 不同步不降级、`STALE_MAP`、`UNKNOWN_INSTANCE`、`STALE_FRAME_BEFORE_SETTLED`、`POSE_STAMP_MISMATCH`、`CALIBRATION_MISMATCH`、深度不足 `INSUFFICIENT`（不降级）、颜色/外观向量/邻近约束 `REJECTED`（`ACTIVE -> PENDING_RECHECK`，两次 `-> ABSENT`）、有效帧 `CONFIRMED`。
  - CLI 烟雾测试：`tools/run_vision_stress_a7.py --json` 返回退出码 0 且 JSON 四项压测指标达标（偏置误差显著下降、多层穿透误差低于单锚点、同帧互斥 `wrong_merge_count == 0` 且 `duplicate_count == 0`、四态复核全部命中）。

## 5. 交付前必跑验证命令

1. `python tools/check_project.py`
2. `python -m unittest discover -s tests -v`
3. `python tools/run_visual_sim.py`
4. `python tools/run_vision_stress_a7.py`

## 6. 汇报要求

完成后按 `AGENTS.md` 第 4 节汇报：

1. 验证层级：`合成数据 (synthetic)`。
2. 修改/新增文件清单（仅列相对路径）。
3. 实际执行的 4 条命令、退出码与关键原始输出（含四项压测前后数值）。
4. 遗留风险与未测项（如实标明未在实机 HP60C/Jetson 上验证）。
