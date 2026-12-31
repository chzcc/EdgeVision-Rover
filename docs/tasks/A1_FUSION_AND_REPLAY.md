# A1 · 多视角三维实例融合与 A/B/C/D 四回合离线回放

- **阶段标识**：`A1（多视角三维实例融合 + A/B/C/D 四回合离线回放与评测计分，合成验证）`
- **责任方向**：A 侧（视觉感知与语义地图）
- **验证层级约束**：仅限 `合成数据 (synthetic)`，**严禁**将合成回放或指标标注为 M7/M8/M9/M10/M12 实车验收完成；CLI 输出必须显式标注 `[SYNTHETIC / 合成数据，非实车结果]`。
- **运行环境约束**：仅使用 **Python 3.10+ 标准库**（禁止第三方依赖或 ROS 2 运行时依赖），复用 A0 已交付的 `src/rover_memory/` 与 `src/rover_perception/`。
- **参考文档**：[项目设计](../PROJECT.md)、[双人接口](../INTERFACES.md)、[评测协议](../EVALUATION.md)、[协作规范](../../AGENTS.md)、[A0 任务书](A0_OFFLINE_FOUNDATION.md)。

## 1. 允许创建或修改的文件白名单

仅允许创建/修改以下文件：

- `src/rover_memory/fusion.py`
- `src/rover_memory/replay.py`
- `tools/score_trials.py`
- `tools/run_synthetic_demo.py`
- `tests/test_fusion.py`
- `tests/test_replay_and_scoring.py`

## 2. 明确禁止（Non-Goals）

- 严禁修改 `AGENTS.md`、`README.md`、`CONTRIBUTING.md`、`docs/*`、`examples/*`、`.github/*`、`tools/check_project.py`、`src/rover_bringup/*`、`src/rover_navigation/*`。
- 严禁修改 A0 已冻结模块：`src/rover_memory/__init__.py`、`src/rover_memory/types.py`、`src/rover_memory/store.py`、`src/rover_memory/chinese_parser.py`、`src/rover_perception/__init__.py`、`src/rover_perception/geometry.py`、`tools/validate_dataset_index.py`、`tools/m0_jetson_probe.sh`、`tests/__init__.py`、`tests/test_rover_memory.py`、`tests/test_rover_perception.py`、`tests/test_dataset_index_validator.py`、`tests/test_safety_isolation.py`。新模块应在其上组合，保持零回归。
- 严禁发布或构造任何底盘速度或执行器控制指令（须继续通过 `tests/test_safety_isolation.py` 静态检查）。
- 严禁提交真实数据、密钥/凭据、设备序列号或个人本机绝对路径；严禁执行 `git push`、创建 PR、`git reset --hard`、`git clean -fd` 或 force-push。

## 3. 模块技术规格

### 3.1 `src/rover_memory/fusion.py`（对齐项目设计 §3.4 & §6、M7）

- **`DetectionObservation`**（frozen dataclass）：
  - `observation_id: str`
  - `keyframe_id: str`
  - `stamp_ns: int`（整数 ROS 纳秒，调用 `check_stamp` 校验）
  - `category: str`
  - `color: str | None`
  - `camera_xyz_m: Point3D`
  - `map_xyz_m: Point3D`
  - `confidence: float`（`(0, 1]` 有限值）
  - `appearance_embedding: tuple[float, ...] | None = None`
  - `evidence_id: str | None = None`
  - `truth_id: str | None = None`（仅合成评测使用，**融合关联算法本体严禁读取 `truth_id`**）

- **`FusionConfig`**（frozen dataclass）：
  - `max_distance_m: float = 0.6`
  - `require_same_category: bool = True`
  - `require_same_color: bool = True`
  - `min_appearance_cosine: float | None = 0.6`
  - `reassociate_pending_recheck: bool = True`

- **`MultiViewInstanceFusion`**：
  - 维护 `observations_by_instance: dict[str, list[DetectionObservation]]`。
  - `ingest_observation(store: SemanticMapStore, obs: DetectionObservation) -> tuple[str, bool]`（返回 `(instance_id, created_new)`）：
    - 仅与 `ACTIVE`（以及当 `reassociate_pending_recheck=True` 时的 `PENDING_RECHECK`）实例竞争关联；**绝不**与 `ABSENT` 实例合并。
    - 关联门控：类别一致（若启用）；双方均有非空 `color` 时颜色必须一致（若启用）；3D 欧氏距离 `<= max_distance_m`；双方均有 `appearance_embedding` 且 `min_appearance_cosine is not None` 时余弦相似度 `>= min_appearance_cosine`。
    - 多候选满足门控时，按 3D 距离最近（并列按字典序 `instance_id`）确定性择优。
    - 合并时按所有已融合观测的 `confidence` 加权均值更新 `ObjectInstance.xyz_m`；`last_observed_ns` 取最大；若提供 `evidence_id` 则更新 `last_evidence_id`；若原实例为 `PENDING_RECHECK` 且重新关联成功，恢复为 `ACTIVE` 并清零 `failed_verify_count`。
    - 无匹配时创建确定性编号的新 `ObjectInstance`（例如 `inst-001`、`inst-002`）并写入 `store`。
    - **红线**：关联决策路径严禁读取或依赖 `obs.truth_id`。
  - `reproject_instances(store: SemanticMapStore) -> int`：
    - 当 `store.keyframes` 在 `revision` 递增后更新了关键帧位姿时，对每个受管理实例，按其 `observations_by_instance` 中各条观测的 `(obs.camera_xyz_m, store.keyframes[obs.keyframe_id].camera_to_map)` 重算对应观测的 `map_xyz_m`（使用 `transform_point`），再以 `confidence` 加权均值更新 `ObjectInstance.xyz_m`（实现多视角融合后的回环重投影防重影），返回重投影更新的实例数。

- **`build_single_frame_baseline(observations: list[DetectionObservation]) -> list[tuple[str, str, Point3D, list[DetectionObservation]]]`**：每条观测独立建档的单帧基线，用于与多视角融合对照。

- **`evaluate_fusion_against_truth(instances, truth_objects: dict[str, tuple[str, Point3D]], match_radius_m: float = 0.6) -> dict`**：
  - 按 `docs/PROJECT.md` §6 与 `docs/EVALUATION.md` 统计：
    - `instance_count`
    - `duplicate_count`（重复建档数）
    - `wrong_merge_count`（不同真值物品被误合并到同一实例的数量）
    - `matched_truth_count`
    - `total_truth_count`
    - `mean_position_error_m`
    - `max_position_error_m`

### 3.2 `src/rover_memory/replay.py`（对齐项目设计 §1、接口草案 v0、评测协议）

- 纯离线合成四回合回放器（不发布任何底盘速度或执行器指令），提供：
  - `run_four_round_synthetic_suite(layout: str = "synthetic-layout-1", commit: str = "synthetic-dev") -> ReplaySuiteResult`
- 复用 A0 的 `CameraIntrinsics`、`project_observation_to_map`、`parse_instruction`、`SemanticMapStore` 与 A1 的 `MultiViewInstanceFusion`：
  - **Round A（首访）**：清空地图，通过多视角相机位姿 + 合成观测投影构建 1 把椅子 + 2 个红色背包（仅 1 个靠近椅子）+ 1 个蓝色背包（其中目标背包由 3 个不同视角观测，验证多视角融合不重复建档且不与另一红色背包误合并）→ 解析中文指令“找到椅子旁边的红色背包，靠近拍照，然后返回” → 查询命中 `CANDIDATE` → 停稳后以新帧（`frame_stamp_ns > settled_stamp_ns`）复核 → `CONFIRMED`。
  - **Round B（复访）**：保留 Round A 地图与实例，不重新探索，改用同义中文指令“寻找靠近座椅的红书包，拍照返回” → 直接查询命中历史 `CANDIDATE` → 新帧复核 `CONFIRMED` → 合成 `path_m` 与 `time_to_confirm_s` 严格低于 Round A。
  - **Round C（移位）**：保留 Round B 地图，目标背包移至新位置 → 在旧位置先验证拒绝历史旧帧（`frame_stamp_ns <= settled_stamp_ns` 返回 `INSUFFICIENT` / `STALE_FRAME_BEFORE_SETTLED`，不得误确认） → 再以新帧复核返回 `REJECTED` 并将旧实例降级为 `PENDING_RECHECK` → 再次查询返回 `UNKNOWN`（默认排除 `PENDING_RECHECK`） → 合成探索在新位置发现目标并关联入图 → 查询命中 `CANDIDATE` → 新帧复核 `CONFIRMED`。
  - **Round D（缺失）**：目标撤走仅留干扰物 → 预算内搜索后返回 `NOT_FOUND_IN_BUDGET`，`confirmed_id == ""`（零错误确认）。
- 输出严格匹配 `examples/trials.csv` 18 列表头的行字典列表（未测或不适用数值留空字符串 `""`，绝不用 `0` 代替），并附带单帧基线 vs 多视角融合对照统计，以及 Round C 关键状态轨迹（旧帧拒绝原因、降级状态、重搜确认）。

### 3.3 `tools/score_trials.py`（对齐评测协议与 `examples/trials.csv`）

- 校验输入 CSV 表头严格包含 `examples/trials.csv` 的 18 列；隐私扫描拒绝任何单元格中的个人路径（`C:\Users\`、`/Users/`、`/home/`）或敏感后缀（`.pem`/`.key`）。
- 按 `docs/EVALUATION.md` 精确计分：
  - `round` 区分 `A`、`B`、`C`、`D`。
  - `A` / `B` / `C` 各自与合计的**正确实例确认率**：分子为 `truth_id` 非空且 `confirmed_id == truth_id` 且 `search_status == "CONFIRMED"` 的轮数；分母为对应全部目标存在轮数（超时、误认、接管中止均计入分母，**绝不**将 Round D 计入分母）。
  - 单列：`false_confirmations_target_present`、`false_confirmations_d`（Round D 错误确认数）、`manual_takeovers`、`clarifications_requested`。
  - 单列：**自主完成率**（找对 + 若请求返回则 `return_status == "SUCCEEDED"` + 无人工接管）与**返回成功率**（`return_succeeded / return_requested_count`），确保“找对但返回失败”保留找物成功且返回记为失败。
  - **A vs B 配对比较**：按 `layout` 配对，统计 `paired_success_count`、`unpaired_failure_count`、以及仅在双方均成功的配对上的平均 `time_to_confirm_s` 与 `path_m` 节省量。
  - 留空字段（`""`）保持为未测（`None`），绝不转成 `0.0`。
- 提供可导入接口 `score_rows(rows: list[dict[str, str]]) -> dict`、`score_csv(path: Path) -> dict` 与 CLI：`python tools/score_trials.py <trials.csv> [--json]`。

### 3.4 `tools/run_synthetic_demo.py`

- 从仓库根目录直接执行 `python tools/run_synthetic_demo.py`（脚本内将 `ROOT / "src"` 加入 `sys.path`，无需额外设置 `PYTHONPATH`）。
- 一键运行 `run_four_round_synthetic_suite` 并调用 `score_rows` 打印可读摘要（醒目标注 `[SYNTHETIC / 合成数据，非实车结果]`），展示单帧基线 vs 多视角融合对照、四回合结果及计分汇总。
- 支持可选 `--out-csv <path>` 与 `--json`；默认不向仓库写入任何文件。

### 3.5 `tests/`（纯 `unittest` 测试套件）

- **`tests/test_fusion.py`**：
  - 同一背包三视角融合为 1 个实例（`duplicate_count == 0`），相邻另一同色背包独立保留（`wrong_merge_count == 0`），并对照单帧基线确认单帧存在重复建档。
  - 颜色不同或外观余弦相似度过低时拒绝合并。
  - 融合过程不依赖 `truth_id`（移除或置乱 `truth_id` 后融合分组结果完全一致）。
  - 关键帧 `revision` 递增位姿修正后调用 `reproject_instances` 正确更新多视角融合质心（零重影）。
  - `ABSENT` 实例绝不与新观测合并。
- **`tests/test_replay_and_scoring.py`**：
  - 端到端运行 `run_four_round_synthetic_suite`，断言 A/B/C/D 全部行为、Round B `path_m` 与 `time_to_confirm_s` 严格低于 Round A、Round C 拒绝历史旧帧并经历 `PENDING_RECHECK` 与 `UNKNOWN`、Round D 零错误确认。
  - 测试 `tools/score_trials.py`：Round D 不抬高找物成功率、找对但返回失败分开计分、留空不转 0、A/B 配对统计、非法表头与本机个人路径拦截。
  - 测试 `tools/run_synthetic_demo.py` CLI 退出码 `0` 且输出包含 `[SYNTHETIC` 标识；测试 `--out-csv` 写出的 CSV（写到临时目录）可被 `tools/score_trials.py` CLI 直接通过。

## 4. 必跑验证命令

完成实现后必须依次执行并贴出原始结果与退出码：

```bash
python tools/check_project.py
python -m unittest discover -s tests -v
python tools/run_synthetic_demo.py
```

汇报时严格遵循 `AGENTS.md` 第 4 节四项格式：验证层级、修改文件清单（相对路径）、命令与原始结果、遗留风险与未测项。
