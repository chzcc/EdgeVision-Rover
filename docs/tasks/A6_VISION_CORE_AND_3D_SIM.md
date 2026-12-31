# A6 · 视觉核心抗背景污染 3D 估计与 3D 室内场景像素级 RGB-D 仿真

- **阶段标识**：`A6（视觉核心抗背景污染 3D 估计模块 + 3D 室内场景像素级 RGB-D 渲染仿真与多视角点云重建，合成视觉仿真）`
- **责任方向**：A 侧（视觉感知与语义地图）
- **验证层级约束**：仅限 `合成数据 (synthetic)` / 合成视觉仿真，**严禁**将仿真结果标注为 HP60C 实机或 M2/M3/M6/M7 实车验收完成；所有 CLI 输出必须醒目标注 `[SYNTHETIC VISUAL SIM / 合成视觉仿真，非实机画面]`。
- **向后兼容硬红线**：**严禁修改任何 A0–A5 已提交文件及全部已有 `tests/test_*.py`**，现有全部 99 项单元测试必须零改动通过。
- **运行环境约束**：仅使用 **Python 3.10+ 标准库**，零第三方依赖；新增视觉仿真与单测必须保持快速（新增测试总耗时 `< 3 s`）。
- **参考文档**：[项目设计](../PROJECT.md)、[双人接口](../INTERFACES.md)、[复用方案](../UPSTREAM_REUSE.md)、[协作规范](../../AGENTS.md)。

## 1. 允许创建或修改的文件白名单

仅允许创建以下 4 个文件：

- `src/rover_perception/depth_estimator.py`
- `src/rover_perception/visual_sim.py`
- `tools/run_visual_sim.py`
- `tests/test_vision_depth_and_sim.py`

## 2. 明确禁止（Non-Goals）

- 严禁修改 `AGENTS.md`、`README.md`、`CONTRIBUTING.md`、`.gitignore`、`docs/*`、`examples/*`、`.github/*`、`site/*`、`src/rover_interfaces/*`、`src/rover_bringup/*`、`src/rover_navigation/*`。
- 严禁修改 A0–A5 任何已提交文件（`src/rover_memory/*`、`src/rover_perception/geometry.py`、`adapters.py`、`hp60c_bridge_config.json`、`sim_rgbd.py`、`pointcloud.py`、`pipeline.py`、全部已有 `tools/*` 及全部已有 `tests/test_*.py`）。
- 严禁在仓库内留下 `.ply` 或临时图像文件；严禁发布或构造底盘速度/执行器控制指令（须继续通过 `tests/test_safety_isolation.py`）。
- 严禁写入本机绝对路径、设备序列号或凭据；严禁执行 `git push`、创建 PR、`git reset --hard`、`git clean -fd` 或 force-push。

## 3. 模块技术规格

### 3.1 `src/rover_perception/depth_estimator.py`（上机直接复用的核心视觉算法）

- **`ObjectDepthEstimate`**（frozen dataclass）：
  - `method: str`（`"center"` / `"bbox_trimmed_median"` / `"mask_median"`）
  - `camera_xyz_m: Point3D | None`
  - `extent_m: Point3D | None`（前景内点三维包络尺寸 `(dx, dy, dz)`，米）
  - `valid_pixel_count: int`
  - `total_pixel_count: int`
  - `valid_ratio: float`
  - `depth_std_m: float | None`
  - `background_rejected_ratio: float`
  - `foreground_rgb: list[tuple[int, int, int]]`（仅前景内点对应的 RGB 像素，可直接送入 A2 `estimate_dominant_color_hsv`）
  - `sufficient: bool`
  - `reject_reason: str | None`（`"INSUFFICIENT_VALID_DEPTH"` / `"HIGH_DEPTH_DISPERSION"` / `"EMPTY_ROI"` 或 `None`）

- **`extract_box_rgb(rgb_map, bbox_xyxy) -> list[tuple[int, int, int]]`**：
  - 按闭区间或半开像素边界（写明约定并裁剪至图像范围）提取完整 2D 框内全部 RGB 像素，用于对照背景污染下的原始 HSV 颜色分类准确率。

- **`estimate_object_depth_3d(depth_map, rgb_map, intrinsics, *, bbox_xyxy=None, mask=None, method="bbox_trimmed_median", aligned=False, min_valid_pixels=8, inner_crop_ratio=0.6, foreground_band_m=0.25, max_depth_std_m=0.20) -> ObjectDepthEstimate`**：
  - **硬红线**：`aligned is not True` 必须抛出 `ValueError("depth must be registered to RGB")`！
  - 校验 `depth_map` 尺寸严格为 `intrinsics.height x intrinsics.width`；若传入 `rgb_map` 或 `mask` 也须尺寸一致。
  - 校验 `method` 在 `{"center", "bbox_trimmed_median", "mask_median"}` 内；校验 `0 < inner_crop_ratio <= 1`、`foreground_band_m >= 0`、`max_depth_std_m >= 0`、`min_valid_pixels >= 1`。
  - 三种估计模式：
    1. **`"center"`**：仅取 `bbox_xyxy` 中心单个像素（对照基线，易受深度孔洞/前景遮挡/背景穿透影响）；要求至少 1 个有效深度像素。
    2. **`"bbox_trimmed_median"`**：取 `bbox_xyxy` 内部按 `inner_crop_ratio` 收缩的核心 ROI（至少 1×1 像素），经 `raw_to_depth_m` 过滤无效深度；从有效深度升序数组中取低分位前景锚点（例如第 `30%` 分位，既避开稀疏近处飞点又锚定前景物体而非背景墙）；保留落在 `[anchor - 0.15, anchor + foreground_band_m]` 内的前景深度内点；对内点经 `pixel_to_camera_optical` 反投影后分别取 `(x, y, z)` 中位数作为 `camera_xyz_m`，用内点 `(max - min)` 计算 `extent_m`，计算深度总体标准差 `depth_std_m`、`background_rejected_ratio = (len(valid) - len(inliers)) / len(valid)`，并收集前景内点 RGB。
    3. **`"mask_median"`**：仅遍历 `mask[v][u] == True` 像素，经 `raw_to_depth_m` 过滤无效深度；取有效深度中位数 `median_z`，保留 `|z - median_z| <= foreground_band_m` 内点；反投影后取各轴中位数作为 `camera_xyz_m`，计算 `extent_m`、`depth_std_m`、`background_rejected_ratio` 与 `foreground_rgb`。
  - 质量门控：
    - ROI 为空 → `sufficient=False, reject_reason="EMPTY_ROI"`
    - 有效前景内点数 `< min_valid_pixels`（`"center"` 模式为 `< 1`）→ `sufficient=False, reject_reason="INSUFFICIENT_VALID_DEPTH"`
    - `depth_std_m is not None and depth_std_m > max_depth_std_m` → `sufficient=False, reject_reason="HIGH_DEPTH_DISPERSION"`
    - 否则 `sufficient=True, reject_reason=None`。

### 3.2 `src/rover_perception/visual_sim.py`（3D 室内场景 Ray-AABB RGB-D 仿真器）

- 建模带真实三维几何形状的室内房间（`SceneBox` frozen dataclass：`box_id`, `instance_key`, `category`, `color_name`, `rgb`, `min_xyz`, `max_xyz`）：
  - 地面（浅灰，例如 `z in [-0.04, 0.0]`）
  - 后墙（米白/浅灰，`x ≈ 3.1 m`，确保 2D 框四角存在真实背景墙污染）
  - 黑色椅子（**多部件**：座面 + 靠背 + 4 条椅腿，真实缝隙可透视后墙）
  - 目标红色背包（靠近椅子，`category="背包", color_name="红色"`）
  - 干扰红色背包（远离椅子）
  - 干扰蓝色背包（靠近椅子）
  - 灰色遮挡箱（放在目标红背包前侧偏左，使至少一个相机视角产生真实局部遮挡）
- **`render_rgbd_frame(scene_boxes, camera_to_map: Pose3D, intrinsics: CameraIntrinsics, *, rng: Random, depth_noise_base_m=0.004, depth_noise_k=0.006, dropout_prob=0.04, edge_bleed_prob=0.08, rgb_noise_std=10.0) -> RenderedFrame`**：
  - 使用解析 Ray-AABB slab 测试对每个像素 `(u, v)` 求最近交点与命中法向；生成：
    - `rgb_map`（含法向明暗调制 + 高斯噪声，裁剪 `[0, 255]` 整数元组）
    - `depth_mm_map`（`uint16` 毫米整数，含 `sigma_z = base + k * z^2` 噪声、随机 `0` 孔洞与物体边缘背景穿透飞点）
    - `instance_id_map`（命中语义物体键或背景标签）
    - `detections`（各可见语义物体 `instance_key`、`category`、`color_name`、`bbox_xyxy`、`mask`、`visible_pixels`、`truth_xyz_m`）
- **`run_visual_ablation_suite(*, seed: int = 42, width: int = 80, height: int = 60, voxel_size_m: float = 0.05) -> dict`**：
  - 从 4 个不同相机视角（正面、左侧含遮挡、右侧、斜视角）渲染真实像素级 RGB-D 帧：
  - **对照 1（深度估计与抗背景污染消融）**：在全部可见语义物体框上对比 `center`、`bbox_trimmed_median`、`mask_median` 的 `count`、`sufficient_count`、`mean_error_m`、`max_error_m`、`mean_bg_rejected_ratio`。
  - **对照 2（HSV 颜色抗背景污染消融）**：调用 A2 `estimate_dominant_color_hsv`，对比 `full_bbox_rgb`、`bbox_trimmed_foreground_rgb`、`mask_foreground_rgb` 的 `correct`、`total`、`accuracy`。
  - **对照 3（整场景 3D 彩色点云重建 + 漂移重影 vs RTAB-Map 回环对齐）**：
    - 将 4 帧渲染像素（按 `aligned=True`）喂入 A4/A5 `KeyframePointCloudStore` 重建体素降采样彩色点云；
    - 先用带漂移位姿（`rev=1`）重建点云 `cloud_before` 并计算点云点到真实场景 AABB 表面的最近距离均值 `surface_error_before_m`；
    - 再构造 `rtabmap_ros` `MapGraph`（真实无漂移位姿，`rev=2`）并调用 A2 `apply_rtabmap_graph_update` 同步重投影融合实例与彩色点云 `cloud_after`，计算 `surface_error_after_m`；
    - 返回 `point_cloud` 字典（含 `before_count`、`after_count`、`surface_error_before_m`、`surface_error_after_m`、`before_points`、`after_points`，每点为 `{"xyz_m": [...], "rgb": [...], "keyframe_id": ...}`，点数过大时确定性均匀抽样至最多 `1800` 点便于可视化）。
  - **对照 4（遮挡感知多视角融合）**：把 `bbox_trimmed_median` 产出的 `sufficient=True` 观测喂入 A5 `MultiViewInstanceFusion`（**严禁读取或传入 `truth_id`**），验证回环前后实例数、重复建档数、误合并数与 3D 误差改善。
  - 同时附带 `scene_boxes` 列表（仅几何定义与颜色，供 3D 视图绘制真值框）与 `fusion_before_objects` / `fusion_after_objects`。

### 3.3 `tools/run_visual_sim.py`

- 仓库根目录直接执行 `python tools/run_visual_sim.py [--width 80] [--height 60] [--seed 42] [--out-ply <external_path>] [--json]`（脚本内将 `ROOT` 与 `ROOT / "src"` 加入 `sys.path`）。
- 严格拒绝将 `--out-ply` 写入仓库根目录内（`out_path.is_relative_to(ROOT)` 返回非零错误）。
- 醒目输出 `[SYNTHETIC VISUAL SIM / 合成视觉仿真，非实机画面]` 与全部 4 组视觉消融指标摘要。

### 3.4 `tests/test_vision_depth_and_sim.py`（纯 `unittest`）

1. `depth_estimator.py`：`aligned=False` 必抛 `ValueError`；背景墙污染框测试证明 `bbox_trimmed_median` 与 `mask_median` 的 3D 误差显著低于被背景穿透的 `center` 模式；大面积孔洞触发 `sufficient=False` (`INSUFFICIENT_VALID_DEPTH`)；高离散度触发 `HIGH_DEPTH_DISPERSION`；前景过滤后的 `foreground_rgb` 送入 `estimate_dominant_color_hsv` 正确识别红色背包而未被灰墙带偏。
2. `visual_sim.py`：4 视角渲染重建出充足 3D 彩色点云（`>= 150` 体素）；RTAB-Map 回环后 `surface_error_after_m < surface_error_before_m` 且融合实例 3D 误差下降；多视角融合保持 `0` 重复 / `0` 误合并且不依赖 `truth_id`；同 `seed` 输出完全确定一致；运行快速。
3. `tools/run_visual_sim.py` CLI：`--json` 退出码 `0` 且含 `[SYNTHETIC VISUAL SIM`；`--out-ply` 写入仓库外临时目录生成合法 ASCII `.ply`；拒绝仓库内 `--out-ply` 且仓库内零 `.ply` 残留。

## 4. 必跑验证命令

```bash
python tools/check_project.py
python -m unittest discover -s tests -v
python tools/run_visual_sim.py
python tools/bench_a_side_hotpath.py --quick
```

汇报时严格遵循 `AGENTS.md` 第 4 节四项格式：验证层级、修改文件清单（相对路径）、命令与原始结果、遗留风险与未测项。
