# A3 · ROS 2 接口包 v0 草案、有噪三维仿真与 M2/M3 基准比对工具

- **阶段标识**：`A3（ROS 2 接口包 v0 草案 + 有噪三维 RGB-D / 漂移回环 / 20 轮多布局仿真 + M2/M3 推理基线比对工具，合成仿真验证）`
- **责任方向**：A 侧（视觉感知与语义地图）；其中 `src/rover_interfaces/` 属双方共评 v0 草案（待 M1 评审与 B 侧冻结）。
- **验证层级约束**：仅限 `合成数据 (synthetic)` / 合成仿真验证，**严禁**将仿真或离线比对结果标注为 M0–M12 实车验收完成；仿真 CLI 输出必须醒目标注 `[SYNTHETIC SIMULATION / 合成仿真验证，非实车结果]`。
- **运行环境约束**：仅使用 **Python 3.10+ 标准库**（无需安装 ROS 2 或第三方库即可完成全部仿真、比对与契约测试）。
- **参考文档**：[项目设计](../PROJECT.md)、[双人接口](../INTERFACES.md)、[评测协议](../EVALUATION.md)、[复用方案](../UPSTREAM_REUSE.md)、[协作规范](../../AGENTS.md)。

## 1. 允许创建或修改的文件白名单

仅允许创建/修改以下文件：

- `src/rover_interfaces/package.xml`
- `src/rover_interfaces/CMakeLists.txt`
- `src/rover_interfaces/msg/KeyframePose.msg`
- `src/rover_interfaces/msg/ObjectCandidate.msg`
- `src/rover_interfaces/srv/QueryObjects.srv`
- `src/rover_interfaces/srv/VerifyObservation.srv`
- `src/rover_interfaces/action/SearchObject.action`
- `src/rover_perception/sim_rgbd.py`
- `tools/compare_inference_baseline.py`
- `tools/run_sim_stress.py`
- `tests/test_ros2_interfaces_contract.py`
- `tests/test_sim_and_benchmark.py`

## 2. 明确禁止（Non-Goals）

- 严禁修改 `AGENTS.md`、`README.md`、`CONTRIBUTING.md`、`docs/*`、`examples/*`、`.github/*`、`src/rover_bringup/*`、`src/rover_navigation/*`。
- 严禁修改 A0 / A1 / A2 已冻结文件：全部已有 `src/rover_memory/*.py`、`src/rover_perception/__init__.py`、`geometry.py`、`adapters.py`、`hp60c_bridge_config.json`、`tools/check_project.py`、`validate_dataset_index.py`、`m0_jetson_probe.sh`、`score_trials.py`、`run_synthetic_demo.py` 及已有 `tests/test_*.py`。
- 严禁引入第三方依赖，严禁定义或发布任何底盘速度、执行器控制消息或发布调用（须继续通过 `tests/test_safety_isolation.py`）。
- 严禁写入个人本机绝对路径、设备序列号、密钥或真实房间数据；严禁执行 `git push`、创建 PR、`git reset --hard`、`git clean -fd` 或 force-push。

## 3. 模块技术规格

### 3.1 `src/rover_interfaces/`（ROS 2 Humble 接口包 v0 草案）

- **`package.xml`**（format 3）：
  - 包名 `rover_interfaces`，注释注明 `v0 draft pending M1 joint freeze`。
  - 依赖 `ament_cmake`、`rosidl_default_generators`、`rosidl_default_runtime`、`builtin_interfaces`、`geometry_msgs`、`std_msgs`。
  - 包含 `<member_of_group>rosidl_interface_packages</member_of_group>`。
- **`CMakeLists.txt`**：
  - 标准 ROS 2 Humble `ament_cmake` + `rosidl_generate_interfaces(${PROJECT_NAME} ...)` 注册全部 5 个接口文件，依赖 `builtin_interfaces`、`geometry_msgs`、`std_msgs`。
- **`msg/KeyframePose.msg`**：
  - `string map_id`
  - `uint32 revision`
  - `string keyframe_id`
  - `builtin_interfaces/Time stamp`
  - `geometry_msgs/Pose camera_to_map`
  - `string calibration_id`
- **`msg/ObjectCandidate.msg`**：
  - `string instance_id`
  - `string category`
  - `string color`
  - `geometry_msgs/Point position_m`
  - `float32 position_uncertainty_m`
  - `string[] reference_ids`
  - `string reason`
  - `builtin_interfaces/Time evidence_stamp`
  - `float32 clip_score`
- **`srv/QueryObjects.srv`**：
  - Request：`string task_id`、`string map_id`、`uint32 revision`、`string raw_instruction`、`string category`、`string color`、`string near_category`、`float32 near_m`、`bool include_pending_recheck`
  - Response：`uint8 STATUS_CANDIDATE=0`、`uint8 STATUS_AMBIGUOUS=1`、`uint8 STATUS_UNKNOWN=2`、`uint8 STATUS_STALE_MAP=3`、`uint8 status`、`ObjectCandidate[] candidates`、`string message`
- **`srv/VerifyObservation.srv`**：
  - Request：`string task_id`、`uint32 attempt`、`string instance_id`、`string map_id`、`uint32 revision`、`builtin_interfaces/Time settled_stamp`
  - Response：`uint8 STATUS_CONFIRMED=0`、`uint8 STATUS_REJECTED=1`、`uint8 STATUS_INSUFFICIENT=2`、`uint8 STATUS_STALE_MAP=3`、`uint8 status`、`builtin_interfaces/Time frame_stamp`、`string evidence_id`、`string reason`
- **`action/SearchObject.action`**：
  - Goal：`string task_id`、`string instruction`、`float32 budget_s`、`bool return_home`
  - Result：`string search_status`、`string return_status`、`string confirmed_instance_id`、`string evidence_id`、`string detail`
  - Feedback：`string task_id`、`string stage`、`string[] candidate_ids`、`float32 elapsed_s`

### 3.2 `src/rover_perception/sim_rgbd.py`（有噪 RGB-D 仿真、漂移回环与 20 轮多布局评测）

- **`NoiseProfile`**（frozen dataclass）：
  - `base_depth_noise_m: float = 0.004`
  - `depth_noise_k: float = 0.006`（距离平方噪声模型：`sigma_z = base_depth_noise_m + depth_noise_k * z * z`）
  - `pixel_noise_px: float = 1.0`
  - `depth_dropout_prob: float = 0.0`
  - `stamp_skew_ms_std: float = 3.0`
- **`DriftProfile`**（frozen dataclass）：
  - `drift_per_step_xyz_m: Point3D = (0.04, -0.03, 0.0)`
  - `yaw_drift_per_step_rad: float = 0.015`
- **`invert_pose(pose: Pose3D) -> Pose3D`**：返回 `Pose3D` 的精确刚体逆变换（`q_inv = (-x, -y, -z, w)` 归一化，`t_inv = -R(q_inv) * t`）。
- **`project_world_to_pixel(world_xyz: Point3D, camera_to_map: Pose3D, intrinsics: CameraIntrinsics) -> tuple[float, float, float] | None`**：
  - 精确实现 `transform_point` 与 `pixel_to_camera_optical` 的逆投影：先将世界点变到相机光学系，仅当深度在 `[intrinsics.min_depth_m, intrinsics.max_depth_m]` 且投影像素在 `[0, width) x [0, height)` 内返回 `(u, v, depth_m)`，否则返回 `None`。
- **`evaluate_distance_tiers(intrinsics: CameraIntrinsics, distances_m: tuple[float, ...] = (0.8, 1.5, 2.5), samples_per_tier: int = 40, seed: int = 42, noise: NoiseProfile = NoiseProfile()) -> dict[str, dict]`**：
  - 在三档距离（`0.8` / `1.5` / `2.5` m）生成确定性有噪深度观测（考虑 `depth_dropout_prob` 与量化），调用 A0 `project_observation_to_map` 反投影，统计每档：`distance_m`、`sample_count`、`valid_count`、`invalid_ratio`、`mean_error_m`、`max_error_m`。
- **`run_loop_closure_drift_experiment(seed: int = 42, noise: NoiseProfile = NoiseProfile(), drift: DriftProfile = DriftProfile()) -> dict`**：
  - 构造多视角相机轨迹与物体真值（含同一背包 3 视角 + 相邻同类干扰背包），先按漂移位姿通过 A2 `yolo_detection_to_observation(..., aligned=True)` 喂入 A1 `MultiViewInstanceFusion`（严禁把 `truth_id` 传入融合），记录回环前 `before_loop` 指标（单帧基线 vs 多视角融合的重复数、误合并数与 3D 位置误差）。
  - 再构造 `rtabmap_ros` 格式 `MapGraph`（真实无漂移优化位姿，`revision` 递增），调用 A2 `apply_rtabmap_graph_update` 完成回环重投影，记录回环后 `after_loop` 指标，验证真实计算出的 `mean_position_error_m` 显著降低且无重影。
- **`MultiLayoutSimResult`**（dataclass）：含 `rows: list[dict[str, str]]`、`distance_tiers: dict[str, dict]`、`loop_closure: dict`、`scores: dict`、`layout_count: int`、`seed: int`。
- **`run_multilayout_simulation(num_layouts: int = 5, seed: int = 42, noise: NoiseProfile = NoiseProfile()) -> MultiLayoutSimResult`**：
  - 生成 `num_layouts`（默认 5）种不同空间布局，每种跑 A（首访）/ B（复访）/ C（移位：旧帧被拒 → 新帧降级 `PENDING_RECHECK` → 查询 `UNKNOWN` → 重搜发现并确认）/ D（缺失：零错误确认），共 `4 * num_layouts`（默认 20）轮。
  - 完整串联 A0（几何/中文解析/语义库）、A1（多视角融合）、A2（`yolo_detection_to_observation` + `rerank_query_candidates`），产出的 `rows` 严格对齐 `examples/trials.csv` 18 列表头（未测或不适用数值留空 `""`，绝不用 `0` 代替），并调用 `tools/score_trials.py` 的 `score_rows` 计算汇总。

### 3.3 `tools/compare_inference_baseline.py`（对齐 M2 / M3 与评测协议）

- 对比两份推理日志（`reference` vs `candidate`），每条帧记录含：
  - `frame_id: str`
  - `capture_stamp_ns: int`
  - `consume_stamp_ns: int`
  - `stage_ms: dict[str, float]`（如 `preprocess`、`infer`、`postprocess`）
  - `detections: list[dict]`（每项含 `category: str`、`bbox: [x1, y1, x2, y2]`、`score: float`）
  - 可选：`peak_rss_mib: float`、`dropped_frames: int`
- 隐私扫描：递归拦截所有字符串中的个人本机路径（`C:\Users\`、`/Users/`、`/home/`）及敏感后缀（`.pem`/`.key`）。
- 指标计算：
  - 按 `frame_id` 对齐并逐类贪心 IoU 匹配（默认 `iou_threshold=0.5`）：输出 `agreement_rate`、`mean_iou`、`matched_detections`、`reference_detections`、`candidate_detections`、`mismatched_frame_ids`（显式保留不一致样本清单）。
  - 统计各阶段与端到端耗时 `p50_ms` / `p95_ms`、采集至消费帧龄 `frame_age_p95_ms`（`(consume_stamp_ns - capture_stamp_ns) / 1e6`）、`effective_fps`、`peak_rss_mib`、`dropped_frames`。
  - 输出对比字段：`speedup_ratio`、`frame_age_delta_ms`、`memory_delta_mib`、`agreement_delta`、`is_negative_result: bool`（当优化版端到端 P95 更慢或 `agreement_rate < min_agreement` 时设为 `True`，允许负结果）。
- 提供 `compare_runs(reference_frames, candidate_frames, *, iou_threshold=0.5, min_agreement=0.95) -> dict` 与 CLI：`python tools/compare_inference_baseline.py <ref.json> <cand.json> [--json]`。

### 3.4 `tools/run_sim_stress.py`

- 从仓库根目录直接执行 `python tools/run_sim_stress.py`（脚本内将 `ROOT` 与 `ROOT / "src"` 加入 `sys.path`，无需额外设置 `PYTHONPATH`）。
- 支持 `--layouts`（默认 5）、`--seed`（默认 42）、`--out-csv <path>`、`--json`，默认仅打印 stdout 不写入仓库。
- 输出醒目标注 `[SYNTHETIC SIMULATION / 合成仿真验证，非实车结果]`，包含三档距离误差、漂移回环前后 3D 误差对比及 20 轮 `score_trials` 汇总。

### 3.5 `tests/`（纯 `unittest` 测试套件）

- **`tests/test_ros2_interfaces_contract.py`**：
  - 校验 `package.xml` XML 格式合法、包名、`rosidl_interface_packages` 成员组及必需依赖。
  - 校验 `CMakeLists.txt` 注册全部 5 个 `.msg/.srv/.action` 文件。
  - 解析全部 5 个接口文件字段名/类型/枚举常量，严格对齐 `docs/INTERFACES.md` v0 与 A0 `types.py`；确认不含任何底盘速度/执行器控制消息。
- **`tests/test_sim_and_benchmark.py`**：
  - 无噪声 `project_world_to_pixel` → `pixel_to_camera_optical` → `transform_point` 往返误差 `< 1e-9 m`，并覆盖相机后方/画幅外返回 `None`。
  - 三档距离（`0.8` / `1.5` / `2.5` m）平均误差随距离单调递增且样本数准确。
  - 漂移回环实验：回环后 `mean_position_error_m` 严格小于回环前，且 `duplicate_count == 0`、`wrong_merge_count == 0`。
  - 5 布局×4 回合（20 轮）仿真输出可被 `score_rows` 通过，`false_confirmations_d == 0`，同 seed 结果完全确定一致。
  - `compare_inference_baseline.py`：验证 IoU 匹配、不一致样本 `mismatched_frame_ids` 保留、P50/P95 耗时与帧龄计算、负结果标记、隐私路径拦截及 CLI。
  - `run_sim_stress.py` CLI 退出码 `0` 且含 `[SYNTHETIC SIMULATION` 标识；`--out-csv` 写入临时目录后可被 `tools/score_trials.py` CLI 直接通过。

## 4. 必跑验证命令

```bash
python tools/check_project.py
python -m unittest discover -s tests -v
python tools/run_synthetic_demo.py
python tools/run_sim_stress.py
```

汇报时严格遵循 `AGENTS.md` 第 4 节四项格式：验证层级、修改文件清单（相对路径）、命令与原始结果、遗留风险与未测项。
