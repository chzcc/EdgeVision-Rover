# A0 · 无硬件 A 侧离线前置底座

- **阶段标识**：`A0（无硬件前置底座，合成验证）`
- **责任方向**：A 侧（视觉感知与语义地图）
- **验证层级约束**：仅限 `合成数据 (synthetic)`，**严禁**将本任务结果标注为 M0/M1 硬件完成或实车指标；实机未验证项必须保持“未验证”。
- **运行环境约束**：仅使用 **Python 3.10+ 标准库**（禁止引入 `numpy`、`pytest`、`pyyaml` 或 ROS 2 运行时依赖），确保 Windows / Ubuntu / Jetson 与 CI 零依赖直接运行。
- **参考文档**：[项目设计](../PROJECT.md)、[双人接口](../INTERFACES.md)、[M0 任务书](M0.md)、[M1 任务书](M1.md)、[协作规范](../../AGENTS.md)。

## 1. 允许创建或修改的文件白名单

仅允许创建/修改以下文件：

- `src/rover_memory/__init__.py`
- `src/rover_memory/types.py`
- `src/rover_memory/chinese_parser.py`
- `src/rover_memory/store.py`
- `src/rover_perception/__init__.py`
- `src/rover_perception/geometry.py`
- `tools/validate_dataset_index.py`
- `tools/m0_jetson_probe.sh`
- `tests/__init__.py`
- `tests/test_rover_memory.py`
- `tests/test_rover_perception.py`
- `tests/test_dataset_index_validator.py`
- `tests/test_safety_isolation.py`

## 2. 明确禁止（Non-Goals）

- 严禁修改 `AGENTS.md`、`README.md`、`CONTRIBUTING.md`、`docs/*`、`examples/*`、`.github/*`、`tools/check_project.py`、`src/rover_bringup/*`、`src/rover_navigation/*`。
- 严禁发布或构造任何底盘速度控制指令或执行器控制逻辑（如 `/cmd_vel`、`geometry_msgs/msg/Twist` 等）。
- 严禁提交真实房间数据、密钥/凭据、设备序列号、个人本机绝对路径、原始图像/视频、录制包或模型权重。
- 严禁执行 `git push`、创建 PR、`git reset --hard`、`git clean -fd` 或 force-push。

## 3. 模块技术规格

### 3.1 `src/rover_memory/`（对齐接口草案 v0 与项目设计）

- **`types.py`**：
  - 定义 `Pose3D`（平移 `xyz_m` 单位米 + 单位四元数 `xyzw`）。
  - 定义 `KeyframePose`：`map_id`、`revision`、`keyframe_id`、`stamp_ns`、`camera_to_map: Pose3D`、`calibration_id`。
  - 定义 `ObjectState` 枚举：`ACTIVE`、`PENDING_RECHECK`、`ABSENT`。
  - 定义 `ObjectInstance`：`instance_id`、`category`、`color`、`xyz_m`、`camera_xyz_m`、`keyframe_id`、`state`、`last_observed_ns`、`last_confirmed_ns`、`last_evidence_id`、`failed_verify_count`。
  - 定义 `QueryStatus` 枚举：`CANDIDATE`、`AMBIGUOUS`、`UNKNOWN`、`STALE_MAP`。
  - 定义 `VerifyStatus` 枚举：`CONFIRMED`、`REJECTED`、`INSUFFICIENT`、`STALE_MAP`。
  - 定义 `QueryRequest` / `QueryResponse` 与 `VerifyRequest` / `VerifyResponse`。
  - 所有时间戳统一使用整数纳秒 `int`（ROS 时间域）。

- **`chinese_parser.py`**：
  - 固定语法中文指令解析器，抽取：
    - `category`（目标类别）
    - `color`（颜色属性，可选）
    - `near_category`（参照物类别，可选；例如“椅子旁边的红色背包”“靠近座椅的红书包”）
    - `actions`（动作白名单，仅允许 `capture` / `拍照`、`return_home` / `返回`）
  - 支持常见同义词归一化（例如 `双肩包`/`书包` → `背包`、`座椅` → `椅子`、`红色的`/`红` → `红色`）。
  - **不得静默丢弃约束**：对无法解析的目标/约束或非白名单动作给出明确错误/拒绝标记（结构化返回错误或抛出受控异常，并在测试中覆盖）。

- **`store.py`**：实现 `SemanticMapStore`，支持：
  - `reset_map(new_map_id, revision=0)`：切换地图会话并重置状态。
  - `upsert_object(...)`：新增或更新物体实例。
  - `load_snapshot(snapshot_dict)`：可直接加载 `examples/search_cases.json` 格式的快照。
  - `ingest_keyframe_pose(kf)`：校验 `map_id`（不一致须拒绝/报错）；若 `revision` 递增，则更新关键帧位姿并重算绑定到该 `keyframe_id` 的物体地图坐标（利用保存的 `camera_xyz_m` 与新 `camera_to_map`，模拟回环重投影防重影）。若物体缺少 `camera_xyz_m` 则保持原坐标并给出计数或明确跳过。
  - `query_objects(req)`：
    - 先校验 `map_id` 与 `revision`，不一致立即返回 `STALE_MAP` 与空候选。
    - 完整检查 `category`、`color` 与 `near`（二维地面平面距离 `<= near_m` 且参照物 `instance_id != obj.instance_id`）；缺失参照物不得静默放宽，必须返回 `UNKNOWN`。
    - 默认仅检索 `ACTIVE` 实例（提供 `include_pending_recheck: bool = False` 参数，避免 Round C 降级实例误充当有效确认候选）。
    - 唯一命中返回 `CANDIDATE`，多于一个返回 `AMBIGUOUS`，零命中返回 `UNKNOWN`。
    - 返回的 `candidate_ids` 按字典序排列（候选顺序不表达优先级），并附带匹配理由与证据时间。
  - `verify_observation(req, frame_stamp_ns, observed_match, evidence_sufficient, evidence_id)`：
    - 先校验 `map_id` 与 `revision`，不符返回 `STALE_MAP` 且不改动物体状态。
    - 校验 `instance_id` 是否存在（不存在返回 `INSUFFICIENT` 并给出明确理由）。
    - **强制新鲜帧门控**：必须满足 `frame_stamp_ns > req.settled_stamp_ns`，否则返回 `INSUFFICIENT` 且理由包含 `STALE_FRAME_BEFORE_SETTLED`，不改动物体状态。
    - 若 `not evidence_sufficient`，返回 `INSUFFICIENT`，不降级物体状态。
    - 若 `observed_match` 为真：置为 `ACTIVE`，清零 `failed_verify_count`，更新 `last_confirmed_ns` 与 `last_evidence_id`，返回 `CONFIRMED`。
    - 若 `observed_match` 为假：`failed_verify_count` 递增；`ACTIVE` 首次失败降级为 `PENDING_RECHECK`（不直接删除）并返回 `REJECTED`；累计失败达到阈值（默认 `2`）置为 `ABSENT` 并返回 `REJECTED`。

### 3.2 `src/rover_perception/geometry.py`（对齐接口草案 v0 与 M0 任务书）

- `CameraIntrinsics`：`fx`、`fy`、`cx`、`cy`、`width`、`height`、`depth_scale_m_per_unit`、`min_depth_m`、`max_depth_m`、`calibration_id`；构造时校验正值与合法边界。
- `raw_to_depth_m(raw_value, intrinsics)`：将原始深度（支持 `uint16` 毫米与 `float32` 米）转为米；拒绝 `0`、`NaN`、`inf` 和超出 `[min_depth_m, max_depth_m]` 的值（返回 `None`）。
- `pixel_to_camera_optical(u, v, depth_m, intrinsics, aligned=True)`：
  - 若 `aligned` 为 `False`，必须抛出 `ValueError`（禁止未配准彩色像素直接索引原始深度）。
  - 校验像素范围与有效深度。
  - 按相机光学系（x 向右、y 向下、z 向前）反投影返回 `(x, y, z)`（米）。
- `normalize_quaternion(xyzw)`：归一化单位四元数，零范数/非有限值抛出 `ValueError`。
- `transform_point(point_xyz, pose)`：用 `Pose3D`（米 + `xyzw` 单位四元数）将点从源坐标系变换到目标坐标系。
- `optical_to_base_link_pose()`：当相机光轴沿车体 `+x` 前向水平安装时，返回将光学系（x 右、y 下、z 前）映射到 `base_link`（x 前、y 左、z 上）的 `Pose3D`，满足 `x_base = z_opt`、`y_base = -x_opt`、`z_base = -y_opt`。
- `check_rgb_depth_sync(rgb_stamp_ns, depth_stamp_ns, max_skew_ms=33.0)`：返回包含 `in_sync: bool` 与 `skew_ms: float` 的结果。
- `project_observation_to_map(u, v, raw_depth, intrinsics, keyframe_pose, rgb_stamp_ns, depth_stamp_ns, aligned=True, max_skew_ms=33.0)`：串联配准检查、时间同步检查、深度单位转换、相机系反投影与关键帧位姿变换，返回 `(camera_xyz_m, map_xyz_m)`。

### 3.3 `tools/validate_dataset_index.py`（对齐 M1 数据索引表）

- 提供 CLI：`python tools/validate_dataset_index.py <index.json>`（通过退出码 `0`，失败输出错误并返回非零）。
- 提供可导入函数：`validate_index(data: dict) -> list[str]`（返回错误列表，空列表表示通过）。
- 校验 M1 必需顶级字段：`sample_id`、`commit`、`calibration_id`、`clock`、`start`、`end`、`topics`、`truth`、`quality`、`replay`。
- 校验时间区间 `end >= start` 与 `topics` 结构（每项含 `topic`、`type`、`qos`、`message_count`、`frame_id`）。
- 隐私与卫生扫描：递归检查所有字符串值，拦截疑似本机个人路径（如 `C:\Users\`、`/Users/`、`/home/`）及敏感文件后缀（`.pem`、`.key`）。
- 支持按 M1 规定部分采集（例如 `S01`/`S02` 已采集，而 `S03`/`S04` 明确标注为 `uncollected` 或 `未验证`），但禁止将未采运动样本伪造为静止真值（例如标记为 `uncollected`/`未验证` 却填 `static_truth` 或运动真值字段为已验证）。

### 3.4 `tools/m0_jetson_probe.sh`（对齐 M0 任务书 A 侧只读核验）

- 纯只读探针脚本（`set -euo pipefail`），支持 `--out <dir>`（默认 `/tmp/rover_m0_probe` 仓库外目录）。
- 严禁向任何 ROS 2 话题发布消息，严禁触碰底盘或执行器控制。
- 在对应命令存在时采集：
  - 硬件/系统摘要（架构、OS、Jetson/JetPack、CUDA、TensorRT、ROS 2 发行版）
  - 已连接 USB 设备摘要（`lsusb`）
  - 不导出个人环境变量、凭据或密钥
  - 当 ROS 2 环境可用时记录 `ros2 node list`、`ros2 topic list -t`，以及匹配 RGB/Depth/CameraInfo 话题的 `ros2 topic info -v`
- 输出脱敏 Markdown 摘要到 `<out>/m0_probe_report.md`。命令缺失时优雅降级并明确标注“未安装/未检测”，不得中断整个报告生成。

### 3.5 `tests/`（纯 `unittest` 测试套件）

- `tests/test_rover_memory.py`：
  - 回放 `examples/search_cases.json` 全部 6 个用例并断言状态与字典序 `ids`。
  - 中文指令解析与同义词归一化（含 Round B 同义改写、动作白名单与约束不可静默丢弃）。
  - `STALE_MAP` 在查询和复核中的拦截及状态不变性。
  - `/rover/verify` 新鲜帧门控（`frame_stamp_ns <= settled_stamp_ns` 拒绝且包含 `STALE_FRAME_BEFORE_SETTLED`）。
  - Round C 物体移位：`ACTIVE -> PENDING_RECHECK -> ABSENT` 降级、证据不足不降级、以及新位置重新确认。
  - 关键帧 `revision` 递增后重投影更新绑定物体地图坐标。
- `tests/test_rover_perception.py`：
  - 内参校验、mm/m 深度缩放、无效深度（`0`/`NaN`/`inf`/越界）过滤。
  - 光学系反投影、光学系到 `base_link` 坐标轴方向变换（含多个非对称测试点）。
  - 未配准深度 `aligned=False` 抛出 `ValueError`。
  - 彩深时间差阈值检查（`in_sync` 与 `skew_ms`）。
  - 端到端 `project_observation_to_map`。
- `tests/test_dataset_index_validator.py`：
  - 合法 M1 索引通过。
  - 缺字段、`end < start`、`topics` 字段缺失报错。
  - 本机个人路径（Windows/macOS/Linux）与敏感后缀（`.pem`/`.key`）拦截。
  - `S01`/`S02` 已采集 + `S03`/`S04` 显式未验证/uncollected 通过；未采样本伪造静止真值报错。
- `tests/test_safety_isolation.py`：
  - 静态扫描 `src/rover_perception/`、`src/rover_memory/`、`tools/`（排除本测试文件自身，并避免误报 `tools/m0_jetson_probe.sh` 中的注释说明），确认不包含任何底盘速度或执行器发布调用（如发布 `/cmd_vel`、`geometry_msgs/msg/Twist` 等）。

## 4. 必跑验证命令

完成实现后必须依次执行并贴出原始结果与退出码：

```bash
python tools/check_project.py
python -m unittest discover -s tests -v
```

汇报时严格遵循 `AGENTS.md` 第 4 节四项格式：验证层级、修改文件清单（相对路径）、命令与原始结果、遗留风险与未测项。
