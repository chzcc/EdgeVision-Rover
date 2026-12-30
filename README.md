# EdgeVision-Rover

**三维语义建图 · 自主探索 · 中文视觉语言导航**

> 找到椅子旁边的红色背包，靠近拍照，然后回到起点。

项目目标是让一台室内移动机器人在陌生房间里完成这条指令。第一次任务从空地图出发。第二次任务复用空间记忆。第三次任务把背包移走，测试机器人能否发现旧记录失效并重新搜索。

**当前阶段为 M0，硬件与依赖待核验。** 仓库包含总体方案、接口草案和可离线检查的合成测试样例。ROS 2 功能包、模型部署与实车结果将在后续里程碑提交。

[总体方案](docs/PROJECT.md) · [里程碑](docs/ROADMAP.md) · [双人接口](docs/INTERFACES.md) · [评测协议](docs/EVALUATION.md) · [贡献指南](CONTRIBUTING.md) · [GitHub 进度](https://github.com/chzcc/EdgeVision-Rover/milestones)

## 开始协作

1. 阅读[项目设计](docs/PROJECT.md)和[双人接口](docs/INTERFACES.md)，确认地图坐标、观测时间和实例编号的约定。
2. 按 [M0 任务书](docs/tasks/M0.md)并行做 [#1 相机和 Jetson](https://github.com/chzcc/EdgeVision-Rover/issues/1)、[#2 底盘和定位](https://github.com/chzcc/EdgeVision-Rover/issues/2)，再做 [#3 联合验收](https://github.com/chzcc/EdgeVision-Rover/issues/3)。
3. 从[验收记录模板](docs/reviews/TEMPLATE.md)复制一份阶段记录，在 PR 中附上环境、复现步骤和失败样本编号。进入 M1 后按[数据采集协议](docs/tasks/M1.md)准备可重复输入。

没有实车也可以先检查文档链接和合成样例。使用 Python 3.10+，无需 ROS 2 或模型。

```bash
git clone https://github.com/chzcc/EdgeVision-Rover.git
cd EdgeVision-Rover
python3 tools/check_project.py
```

Windows 可将最后一条命令改为 `py -3 tools/check_project.py`。检查仅覆盖仓库内部链接及合成数据约定，不会启动底盘。

| 分工 | 负责模块 | 第一项交付 |
|---|---|---|
| A · 视觉感知与语义地图 | RGB-D、TensorRT、三维实例融合、中文图文检索 | HP60C 彩深样例、标定与深度单位验证 |
| B · 定位与自主导航 | 底盘、雷达、TF、SLAM、前沿探索、任务执行 | 雷达与里程计样例、坐标树和接管测试 |

## 目标架构

```mermaid
flowchart TD
  C["HP60C 彩色与深度"] --> V["目标检测与三维定位"]
  L["雷达、IMU 和轮速"] --> P["定位与二维行驶地图"]
  P -->|采集时刻的位姿| V
  V --> S["三维实例地图与证据图"]
  U["中文目标与空间约束"] --> Q["语义查询"]
  S --> Q
  Q -->|缺少候选| E["探索未知区域"]
  Q -->|存在候选| N["选择可达观察位"]
  P --> N
  E --> N
  N --> R["导航、停车、获取新帧"]
  R -->|更新观测| C
  R -->|复核通过| H["保存证据并返回"]
```

## 硬件与开发路线

首选亚博 ROSMASTER M1 豪华版、Nuwa-HP60C、T-mini Plus 和自备 Jetson Orin Nano 8GB。拟采用 ROS 2 Humble、C++17、CUDA 与 TensorRT。先核实载板、供电、JetPack 和驱动兼容性。RDK X5、LubanCat-4 作为可选评测平台。

| 里程碑 | 验收重点 |
|---|---|
| [M0–M1](https://github.com/chzcc/EdgeVision-Rover/milestone/1) | 核对硬件与驱动，双方能回放同一份带时间戳和标定的传感器数据 |
| [M2–M4](https://github.com/chzcc/EdgeVision-Rover/milestone/2) | 建立推理基线，对比 CUDA 预处理，验证三维位置误差 |
| [M5–M7](https://github.com/chzcc/EdgeVision-Rover/milestone/3) | 自主探索，重建点云，跨视角合并重复观测并区分同类物品 |
| [M8–M10](https://github.com/chzcc/EdgeVision-Rover/milestone/4) | 支持中文指令找物、到站复核、物体移动后重新搜索 |
| [M11–M12](https://github.com/chzcc/EdgeVision-Rover/milestone/5) | 扩展多步任务，评估端侧资源、长稳和失败恢复 |

## 版本库约定

从 `main` 创建短分支，PR 关联 Issue。提交源码、配置、脱敏记录和复现方法。原始录制、相机画面、厂商镜像、模型权重及本机凭据留在仓库外。实车运行与离线回放隔离，运动指令由导航控制端统一输出。
