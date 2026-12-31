# EdgeVision-Rover 协作规范（AGENTS.md）

本文件约定 **Antigravity + Codex CLI** 在 `EdgeVision-Rover` 仓库中的职责边界、工程红线与交付要求。执行任何任务前须先阅读本文件与任务书指定文档。

## 1. 项目定位与当前责任侧

- **项目**：`EdgeVision-Rover` — 室内移动机器人三维语义建图、自主探索与中文视觉语言导航。
- **目标平台**：ROSMASTER M1 豪华版 + Nuwa-HP60C + T-mini Plus + Jetson Orin Nano 8GB（软件栈：ROS 2 Humble / C++17 / CUDA / TensorRT）。
- **当前主推方向**：**A 侧 · 视觉感知与语义地图**。硬件未到位前，优先推进离线工程、接口定义、合成/回放验证工具与算法模块；硬件到位后衔接 M0/M1 上机核验。
- **目录所有权**：
  - **A 侧主责**：`src/rover_perception/`、`src/rover_memory/`、A 侧离线工具与测试（`tools/`、`tests/`）。
  - **双方共评**：`src/rover_interfaces/`、`examples/`（变更前须先更新 `docs/INTERFACES.md` 与 `examples/search_cases.json`）。
  - **B 侧主责**：`src/rover_bringup/`、`src/rover_navigation/`（除非任务书明确要求联调桩或测试，A 侧不越界修改 B 侧运行逻辑）。

## 2. Antigravity + Codex 协作分工（写审分离）

- **Antigravity（架构 / 规划 / 独立审查 / 派发）**：
  1. 与用户对齐方案并冻结接口契约。
  2. 维护 `AGENTS.md`、`docs/ROADMAP.md`、`docs/PROJECT.md`、`docs/INTERFACES.md`、`docs/tasks/*.md` 与 `docs/reviews/*.md`。
  3. 向 Codex 派发范围明确、可验证的单一任务。
  4. 独立审计 `git diff` 与原始运行日志，不以执行总结文本替代证据放行。
- **Codex CLI（隔离执行 Worker）**：
  1. 仅执行指定任务书（`docs/tasks/*.md`）或审查返工单（`docs/reviews/*.md`）中的明确范围。
  2. 仅修改任务书允许的代码、测试或工具目录（通常为 `src/`、`tools/`、`tests/`；仅在明确授权时修改 `examples/`）。
  3. **禁止越权编辑**：未经任务书明确授权，不得修改 `AGENTS.md`、`docs/ROADMAP.md`、`docs/PROJECT.md`、`docs/EVALUATION.md`、`docs/INTERFACES.md`、`docs/tasks/*.md`、`docs/reviews/*.md` 或 `.github/*`。
  4. **禁止危险或越界 Git 操作**：不得执行 `git push`、创建 PR、`git reset --hard`、`git clean -fd` 或 force-push。
  5. **严禁伪造实机结果**：禁止将合成数据、单元测试或离线模拟结果标注为 M0/M1 硬件完成或实车指标；实机未验证项必须明确标为“未验证”。
- **Codex 模型分档（下限 `gpt-6.2-sol`，不使用更低档模型）**：
  - **轻量 / 常规编码任务**：`gpt-6.2-sol`（只读巡检、简单脚本/小改用 `medium`；标准任务书实现、单元/回放测试、常规 review 返工用 `high`）。
  - **复杂 / 关键任务**：`gpt-6.3-astra`（`high`，硬骨头可升 `xhigh`），用于彩深配准与三维反投影、多视角实例融合、CUDA/TensorRT 性能调优、疑难时序/内存排错、跨模块重构及关键模块交叉审查（`-Mode review`）。

## 3. 工程与架构红线

依据 `docs/PROJECT.md`、`docs/INTERFACES.md` 与 `CONTRIBUTING.md`，所有实现必须满足：

- **运动控制与安全隔离**：A 侧代码绝不发布底盘速度指令或执行器控制命令；离线回放与合成测试必须与实车控制链路隔离。
- **坐标系与单位**：
  - 地图位置使用米（`m`），角度使用弧度（`rad`）。
  - 车体 `base_link`：x 向前、y 向左、z 向上；相机光学系：x 向右、y 向下、z 向前。
  - 三维反投影与坐标变换必须使用采集时刻（`stamp`）对应位姿，禁止直接用未配准彩色像素索引原始深度图，禁止将图像坐标直接当作车体坐标。
- **地图版本与过期保护**：
  - 严格校验 `map_id` 与 `revision`，不一致时返回 `STALE_MAP`。
  - 地图重置或位姿修正后，旧观察位必须重新计算；历史照片不得冒充现场复核证据。
  - `/rover/verify` 仅接受采集时间晚于停稳时刻（`settled_stamp`）的新画面。
- **时钟纪律**：传感器 `stamp` 统一使用 ROS 时间域，单进程耗时测量使用单调时钟，严禁混用系统壁钟与回放录制时间。
- **契约先行**：涉及话题、服务、Action、字段、坐标或查询状态变化时，须先由架构侧更新 `docs/INTERFACES.md` 与 `examples/search_cases.json`，再修改两端实现。
- **公开仓库隐私与卫生**：严禁提交密钥/凭据、设备序列号、个人本机绝对路径、真实房间地图、原始图像/视频、rosbag/mcap、模型权重或厂商镜像（遵循 `.gitignore`）。原始测试日志与大体积产物保存在仓库外目录或已忽略的本地目录。
- **物理硬件串行化（后续上机阶段）**：涉及共享物理板卡、相机或底盘时，严禁并行运行多个 Codex 任务或使用 `--worktree` 并发操作同一设备，必须串行执行。

## 4. 交付前必检与汇报格式

- **基线检查（必跑）**：`python tools/check_project.py`（Windows 也可用 `py -3 tools/check_project.py`）。
- **模块检查**：执行任务书指定的测试命令（如 `pytest`、`ctest`、`colcon test`）。
- **汇报必含四项**：
  1. **验证层级**：明确标注为 `合成数据 (synthetic)`、`离线回放 (offline-replay)`、`架空台架 (bench)` 或 `实车 (on-robot)`。
  2. **修改文件清单**：仅列相对路径。
  3. **命令与原始结果**：实际执行的命令、退出码与关键原始输出（不隐藏失败或跳过项）。
  4. **遗留风险与未测项**：如实列出阻塞点、假设及尚未覆盖的硬件或场景。
