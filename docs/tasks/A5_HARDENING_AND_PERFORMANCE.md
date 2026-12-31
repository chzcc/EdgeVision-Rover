# A5 · 核心模块鲁棒性加固与热路径性能优化

- **阶段标识**：`A5（核心模块鲁棒性加固 + 离线热路径性能优化 + 单调时钟基准脚本，合成验证）`
- **责任方向**：A 侧（视觉感知与语义地图）
- **验证层级约束**：仅限 `合成数据 (synthetic)`，**严禁**将离线单进程性能基准标注为 Jetson Orin Nano 实机性能；基准输出必须醒目标注 `[SYNTHETIC BENCHMARK / 单进程离线性能基准，非 Jetson 实测]`。
- **向后兼容硬红线**：**严禁修改任何已有 `tests/test_*.py` 文件**，现有全部 83 项单元测试必须零改动通过。
- **运行环境约束**：仅使用 **Python 3.10+ 标准库**，单进程耗时测量统一使用 `time.perf_counter()` 单调时钟。
- **参考文档**：[项目设计](../PROJECT.md)、[双人接口](../INTERFACES.md)、[评测协议](../EVALUATION.md)、[协作规范](../../AGENTS.md)。

## 1. 实测优化前基线（主机 Python 3.11，非 Jetson）

- `pc_ingest_50k`（20 关键帧 × 2,500 点）：`434.06 ms` / 峰值 `9.570 MiB`
- `pc_build_50k`（体素降采样 `0.05 m`，39,315 体素）：`3228.30 ms` / 峰值 `30.284 MiB`
- `query_500x100`（500 次 `near="椅子"` 空间查询，100 物体）：`609.87 ms`
- `fusion_1000obs_40obj`：`59.49 ms`
- `fusion_reproject_40obj`：`34.58 ms`

重点优化 `pc_build_50k`、`pc_ingest_50k` 与 `query_500x100` 三条热路径，同时加固中文解析、位姿插值与多视角融合的抗离群/原型向量能力。

## 2. 允许创建或修改的文件白名单

仅允许修改以下核心模块：

- `src/rover_memory/chinese_parser.py`
- `src/rover_memory/fusion.py`
- `src/rover_memory/store.py`
- `src/rover_perception/geometry.py`
- `src/rover_perception/pointcloud.py`

仅允许新增以下文件：

- `tools/bench_a_side_hotpath.py`
- `tests/test_hardening_and_perf.py`

## 3. 明确禁止（Non-Goals）

- 严禁修改 `AGENTS.md`、`README.md`、`CONTRIBUTING.md`、`docs/*`、`examples/*`、`.github/*`、`src/rover_interfaces/*`、`src/rover_bringup/*`、`src/rover_navigation/*`。
- 严禁修改任何已有 `tests/test_*.py` 文件，严禁修改 `src/rover_memory/types.py`、`replay.py`、`reranker.py`、`src/rover_perception/adapters.py`、`pipeline.py`、`sim_rgbd.py`、`hp60c_bridge_config.json` 及已有 `tools/*`。
- 严禁引入第三方依赖，严禁发布或构造任何底盘速度/执行器控制指令（须继续通过 `tests/test_safety_isolation.py`）。
- 严禁写入本机绝对路径、设备序列号或凭据；严禁执行 `git push`、创建 PR、`git reset --hard`、`git clean -fd` 或 force-push。

## 4. 模块加固与优化规格

### 4.1 `src/rover_memory/chinese_parser.py`（自然中文鲁棒性加固）

- 保持 `parse_instruction(instruction: str) -> ParsedInstruction` 签名与返回结构 100% 兼容。
- 扩展固定语法，自然支持 Round B 常见同义表达：
  - 前缀：`(?:请|帮我|麻烦)?(?:帮忙)?(?:去找|找一下|找到|寻找|找|搜索)?(?:一个|一只|那个|这个)?`
  - 空间位置：`(?:在)?(?P<beside>{_CATEGORY})(?:旁边|附近|旁|边上)`、`靠近(?P<near>{_CATEGORY})`
  - 动作白名单同义词：`拍照`/`拍张照`/`拍个照`/`靠近拍照`/`capture` → `capture`；`返回`/`回到起点`/`回起点`/`返回起点`/`回去`/`return_home` → `return_home`；动作连接词支持 `然后`/`并且`/`并`/`后`/`再`/`接着`。
- **红线**：必须完整消费整条指令，严禁静默丢弃未知修饰词（例如“很大的”）、未知类别、未知约束或非白名单动作（例如“打开门”“拿起来”），遇不支持内容仍必须抛出 `ValueError`。

### 4.2 `src/rover_perception/geometry.py`（矩阵预计算 + 最短弧 SLERP 位姿插值）

- 保持现有全部函数与类签名 100% 兼容。
- 新增 `pose_to_matrix(pose: Pose3D) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], Point3D]`：从归一化单位四元数预计算 3×3 旋转矩阵三行与平移向量 `(row0, row1, row2, xyz_m)`。
- 新增 `transform_points_batch(points: list[Point3D], pose: Pose3D) -> list[Point3D]`：复用 `pose_to_matrix` 批量变换点列，与逐点 `transform_point` 数学等价（误差 `< 1e-12 m`）。
- 新增 `interpolate_pose(pose_a: Pose3D, stamp_a_ns: int, pose_b: Pose3D, stamp_b_ns: int, target_stamp_ns: int) -> Pose3D`：
  - 校验三个时间戳均为整数 ROS 纳秒且 `stamp_a_ns <= target_stamp_ns <= stamp_b_ns`（否则抛 `ValueError`）。
  - `stamp_a_ns == stamp_b_ns` 时返回归一化后的 `pose_a`。
  - 平移做线性插值，旋转做最短弧四元数 SLERP（若点积 `< 0` 翻转 `q_b` 符号；若 `dot > 0.9995` 回退归一化 NLERP 避免除零）。
- 新增 `lookup_keyframe_pose_at_stamp(keyframes: dict[str, KeyframePose], stamp_ns: int, *, max_dt_ms: float = 20.0) -> KeyframePose | None`：
  - 校验 `stamp_ns` 为整数 ROS 纳秒、`max_dt_ms >= 0` 有限。
  - 若存在 `stamp_ns` 精确匹配的关键帧直接返回（多匹配按 `keyframe_id` 字典序最小确定性返回）。
  - 否则查找左右最近且与对方 `map_id`、`calibration_id` 相同的包络关键帧，仅当两侧时间差均 `<= max_dt_ms` 时返回插值 `KeyframePose`（`keyframe_id = f"interp-{stamp_ns}"`，`revision = max(left.revision, right.revision)`）；否则返回 `None`。

### 4.3 `src/rover_memory/fusion.py`（抗深度离群尖峰 + 外观原型向量）

- 保持现有全部公共 API 100% 兼容。
- `FusionConfig` 新增可选字段 `outlier_distance_m: float | None = 0.25`（构造校验：若非 `None`，须为有限正数或 0）。
- **抗离群稳健质心**：计算实例位置时，若 `outlier_distance_m is not None` 且 `len(history) >= 3`，先计算各轴坐标中位数 `median_xyz`，筛选距 `median_xyz` 欧氏距离 `<= outlier_distance_m` 的内点再做 `confidence` 加权均值；若内点为空则回退全量 `confidence` 加权均值。无离群或 `< 3` 条观测时与原有加权均值一致。
- **外观原型向量**：为每个受管理实例维护归一化平均外观向量 `prototype_embeddings: dict[str, tuple[float, ...]]`（增量融合或 `reproject_instances` / 换地图时同步维护/清空），`_matches` 中若实例已有原型向量且新观测带 `appearance_embedding`，则与原型向量做余弦匹配（替代仅看最后一条观测），维度不一致返回 `False`。
- **红线**：严禁在任何融合关联或质心计算路径读取 `obs.truth_id`。

### 4.4 `src/rover_perception/pointcloud.py`（核心热路径性能与内存优化）

- 保持 `ColoredPoint3D`、`KeyframePointCloudStore`、`write_ascii_ply` 全部公共签名、错误语义与输出格式（含 `STALE_MAP`、RGB `bool`/越界拦截、字典序最小 `keyframe_id`、RGB 四舍五入 half-up、体素索引升序）100% 兼容。
- **`add_registered_rgbd_samples` 优化**：将 `fx`、`fy`、`cx`、`cy`、`inv_fx = 1.0 / fx`、`inv_fy = 1.0 / fy`、`width`、`height`、`scale`、`min_depth`、`max_depth` 提到循环外，消除每点重复函数调用；严禁改变有效过滤或异常处理行为。
- **`build_map_cloud` 优化**：
  - 每个关键帧仅调用一次 `pose_to_matrix(frame.camera_to_map)`，在局部循环中直接内联 `3×3` 矩阵乘加，严禁每点调用 `transform_point` / `normalize_quaternion`；
  - 使用在线体素累加器 `[count, sx, sy, sz, sr, sg, sb, min_kf_id]` 替代为每个原始点创建 `ColoredPoint3D` 对象列表，大幅降低峰值内存与运行时间；
  - 因按 `sorted(self.local_points_by_keyframe)` 顺序遍历，体素首次创建时的 `keyframe_id` 即为字典序最小来源；
  - 与原实现输出逐点等价（XYZ 误差 `< 1e-12 m`，RGB、`keyframe_id` 与顺序完全一致）。

### 4.5 `src/rover_memory/store.py`（空间查询热路径优化）

- 保持 `SemanticMapStore` 全部公共 API 与状态语义 100% 兼容。
- 优化 `query_objects`：
  - 若 `req.near is not None`，提前一次筛选参照物坐标 `ref_points = [(ref.instance_id, ref.xyz_m[0], ref.xyz_m[1]) for ref in visible if ref.category == req.near]`；若 `ref_points` 为空直接返回 `QueryResponse(QueryStatus.UNKNOWN)`；
  - 内层循环使用 `dx = ox - rx; dy = oy - ry; if dx * dx + dy * dy <= near_m_sq` 快速判定（保持 `near_m == 0` 等边界语义正确），避免对每个候选重复扫描全表和重复 `math.dist` 开销。
  - 注意：`candidate_ids` 与 `reference_ids` 仍须按字典序返回。

### 4.6 `tools/bench_a_side_hotpath.py`（单调时钟离线性能基准）

- 仓库根目录直接运行 `python tools/bench_a_side_hotpath.py [--quick] [--json]`（脚本内将 `ROOT` 与 `ROOT / "src"` 加入 `sys.path`）。
- 使用 `time.perf_counter()` 与 `tracemalloc` 测量：
  1. 点云入库 + 体素降采样（默认 `20×2500=50,000` 点，`--quick` 下 `5×400=2,000` 点）
  2. 多视角融合（默认 `1,000` 观测 / `40` 物体，`--quick` 下 `120` / `12`）
  3. 回环重投影（`40` 物体，含 `fusion.reproject_instances`）
  4. 空间约束语义查询（默认 `500` 查询 / `100` 物体，`--quick` 下 `60` / `30`）
- 打印醒目标识 `[SYNTHETIC BENCHMARK / 单进程离线性能基准，非 Jetson 实测]`，输出耗时 `ms`、吞吐率与峰值内存 `MiB`，不写入任何文件。

### 4.7 `tests/test_hardening_and_perf.py`（纯 `unittest`）

1. 自然中文解析扩展同义说法（如“帮我找一下在椅子边上的红书包，拍张照然后回到起点”等），并断言未知修饰词（“很大的”）与非白名单动作（“打开门”）仍抛 `ValueError`。
2. `pose_to_matrix` / `transform_points_batch` 与 `transform_point` 等价（`< 1e-12 m`）；`interpolate_pose` 覆盖中点 SLERP、反号四元数最短弧、近平行 NLERP、越界报错；`lookup_keyframe_pose_at_stamp` 覆盖精确命中、窗口内插值、超窗/跨 `map_id` 返回 `None`。
3. 融合抗离群尖峰：3 条正常观测 + 1 条偏移 `0.45 m` 深度飞点，融合质心距真值 `< 0.05 m`；原型外观向量在 2 条正常向量 + 1 条单帧噪声向量后仍能关联第 4 条正常观测。
4. `KeyframePointCloudStore.build_map_cloud` 与朴素参考实现逐点等价（XYZ `< 1e-12 m`，RGB 与 `keyframe_id` 一致），并校验 `add_registered_rgbd_samples` 边界/RGB/单位错误拦截零回归。
5. `tools/bench_a_side_hotpath.py --quick --json` CLI 退出码 `0`、输出包含 `[SYNTHETIC BENCHMARK` 标识且数值合法有限。

## 5. 必跑验证命令

```bash
python tools/check_project.py
python -m unittest discover -s tests -v
python tools/run_synthetic_demo.py
python tools/run_sim_stress.py
python tools/run_offline_pipeline.py --demo
python tools/bench_a_side_hotpath.py --quick
```

汇报时严格遵循 `AGENTS.md` 第 4 节四项格式：验证层级、修改文件清单（相对路径）、命令与原始结果、遗留风险与未测项。
