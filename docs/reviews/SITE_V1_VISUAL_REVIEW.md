# 视觉审查返工单：SITE_V1_VISUAL_REVIEW（Pass 2 精修）

Pass 1 的整体结构、3D ROSMASTER M1 模型精细度（麦克纳姆轮、HP60C 双目镜头、Orin Nano 散热鳍片、T-mini Plus 雷达转塔、爆炸视图、双主题切换）已达到很高完成度，且构建零报错、零控制台/WebGL/网络错误。

根据独立浏览器截图逐屏审查结果，请完成以下 **4 项定点视觉精修**，使全站达到产品官网级质感。

## 授权范围
- **仅允许编辑 `site/**`**。
- **严禁修改**：`AGENTS.md`、`docs/**`、`src/**`、`tests/**`、`tools/**`、`examples/**`、`.gitignore` 以及其他任何未授权目录。
- 继续遵守 v1 红线：零外部 CDN/网络资源、零底层技术细节、保持 M0 诚实标注。

## 必须修复项

### 1. [Medium] `#modules` 模块 04「中文空间理解」干扰物色彩与标签对比度
位置：`site/src/ui/modulesStage.js`、`site/src/styles/main.css`、`site/src/ui/room.js`
- **问题**：
  - 当前 `.discard` 使用 `filter: grayscale(1); opacity: .38`，把左侧**蓝色背包**和右侧**远处红色背包**都冲成了相同的暗灰色，和下方说明文案“先排除蓝色背包，再看两个红色背包哪个靠近椅子”视觉不一致。
  - 上方三枚条件胶囊（`颜色：红色`、`物体：背包`、`位置：椅子旁边`）复用了带 `stroke-width: 5px` 描边的 `.caption` 样式，在暗色模式下显得发糊、不够利落；且模块切换的 `reveal` 动画偏慢（`0.48s`）。
- **要求修复**：
  1. 为被排除的干扰物新增语义化弱化样式（如 `.discard-soft { opacity: .48; }`，**不要用 `grayscale(1)`**），保留蓝色背包明显的冷蓝色与右侧远处红背包明显的红色（可稍微降低饱和度 `saturate(.68)`），并在两者旁各自标注克制的小字标签（如 `蓝包 · 已排除`、`红包 · 远离椅子`）。
  2. 目标红色背包（靠近椅子）保留高亮暖橙定位环，并增加一条连接它与椅子的纤细暖橙虚线与小标签 `靠近椅子`。
  3. 三枚顶部条件胶囊改用无描边高对比度的干净文本样式（`fill: var(--ink)`，`font-size: 16px`，`font-weight: 600`），胶囊边框略提亮并使用 `var(--surface2)` 实底，确保深浅双主题均清晰锐利。
  4. 将 `.drawing > svg` 的 `reveal` 动画缩短到 `.26s`（起始 `opacity: .35`），切换模块更干脆、不发灰。

### 2. [Low-Medium] Hero 3D 舞台底座柔化与引导标注 `01` 避让
位置：`site/src/scene/renderRover.js`、`site/src/scene/roverStage.js`、`site/src/styles/main.css`
- **问题**：
  - 底部圆形托盘在深浅两套主题下边缘略硬/略厚重，浅色模式下 `0xc7c6c1` 圆盘偏灰。
  - `01 Nuwa-HP60C 彩深相机` 标注右侧文字边缘略微贴近托盘前左边缘与阴影。
- **要求修复**：
  1. 柔化底座圆盘：半径略收至 `3.28`、高度更薄（`.028`），深色模式用更融合的深石墨色（`0x1c2026`、边圈 `0x3e444e`），浅色模式用更轻盈的暖白灰（`0xe3e1db`、边圈 `0xb9b6ae`），并让径向接触阴影边缘更自然柔和（浅色 `opacity: .42`，深色 `opacity: .88`），突出小车“稳稳落地但视觉轻盈”的产品摄影感。
  2. 优化 `#labels button`：增加极其克制的半透明背景衬垫（`background: color-mix(in srgb, var(--bg) 78%, transparent); padding: 1px 7px; border-radius: 5px; backdrop-filter: blur(6px);`），并微调 `leaders()` 中左下方标注垂直基准与起始引导点，确保 `01 Nuwa-HP60C 彩深相机` 清晰处于开放背景区、不压托盘边缘。

### 3. [Low] 等轴测房间线条明度微提（暗色主题）
位置：`site/src/styles/tokens.css`
- **问题**：深色模式下模块与场景等轴测房间的结构线（`--rule: #636b76`）对比略低，整体稍暗。
- **要求修复**：将深色模式 `--rule` 微提至 `#7c8694`、`--floor` 微提至 `#282f38`、`--wall` 微提至 `#3a424d`，让等轴测建筑轮廓在暗色底上更清晰精致，与 Hero 质感保持一致。

### 4. [Low] 移动端 `390x844` 首屏工具栏避免压线裁切
位置：`site/src/styles/main.css`
- **问题**：`390x844` 视口下，7 按钮横向模型工具栏正好卡在底部视口边缘被截一半。
- **要求修复**：在 `@media (max-width: 680px)` 中适度收紧首屏顶部留白与标题间距（`.hero { padding-top: 22px; gap: 12px }`，`h1 { margin: 14px 0 14px }`，`.actions { margin-top: 18px }`，`.viewport { height: max(296px, 74vw); padding-bottom: 48px }`），确保 `390x844` 下首屏文案、完整 3D 小车及整条工具栏均完整落于首屏以内，且仍保持零横向溢出。

## 验证要求
1. 在 `site/` 下运行（保持本地 npm 缓存配置）：
   - `npm.cmd run build`（退出码 `0`、零报错零警告）。
2. 检查 `site/index.html` 与 `site/src/**` 仍为零外部 `http://` / `https://` URL。
3. 在仓库根目录运行 `python tools/check_project.py`（退出码 `0`）。
4. 汇报修改的相对路径、命令及原始输出、以及仍需浏览器复核项。
