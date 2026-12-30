# 双人协作指南

项目在 GitHub 公开维护。成员用 Issue 认领任务，外部贡献者可从自己的 fork 发起 PR。仓库公开不会自动授予写入权限。

## 一次提交从哪里开始

1. 从[里程碑](https://github.com/chzcc/EdgeVision-Rover/milestones)选择当前任务。A 用 `vision`，B 用 `navigation`，需要双方验证的工作用 `integration`。在 Issue 中列出输入、交付物和通过条件。
2. 从最新 main 创建短分支，例如 `vision/1-hp60c` 或 `navigation/2-odometry`。每个 PR 只处理一项可以验证的变更。
3. 涉及话题、坐标、时间或状态变化时，先更新[接口约定](docs/INTERFACES.md)与[样例](examples/search_cases.json)，再修改两端实现。无法同步升级时写明兼容方式。
4. 在根目录执行 `python3 tools/check_project.py`，并运行受影响模块自己的测试。附上[验收记录](docs/reviews/TEMPLATE.md)，标明模拟、回放、台架或实车。
5. PR 引用 Issue。只有完成全部验收才写 `Closes #编号`。建议另一人重点复核边界条件、证据和回退方案。未完成部分继续保留在任务列表。

当前由贡献者在本地运行检查。[GitHub Actions 模板](docs/templates/check.yml)保留在文档目录，尚未启用。提交 PR 时贴出脚本结果，便于复核。

## 新模块的建议位置

| 路径 | 责任 |
|---|---|
| `src/rover_interfaces` | 双方共同评审的 ROS 2 消息、服务与 Action |
| `src/rover_perception`、`src/rover_memory` | A 维护采集、推理、地图实例与查询 |
| `src/rover_bringup`、`src/rover_navigation` | B 维护设备接入、定位、探索和任务控制 |
| `tools/`、`examples/` | 可离线运行的检查、合成样例和复现工具 |
| `docs/tasks/`、`docs/reviews/` | 任务书和阶段验收。每轮评审单独留档，写明 Git 提交 |

这些 ROS 2 包随实现逐步建立。暂时无需安装机器人系统即可检查文档和数据样例。

## 公开提交前

- 用 `git diff --cached` 逐项核对改动。不要提交凭据、设备序列号、个人路径、真实房间地图、原始图像、录制包、模型权重和厂商安装包。
- 确认第三方代码与数据允许再分发。未核实授权时记录上游链接、版本和本地安装方法。
- 共享样例优先使用合成数据。真实记录仅共享匿名编号和统计结果。发现凭据或敏感数据时不要在公开 Issue 重贴内容。
- 回放与执行器隔离。改动运动链路要注明人工接管方式、异常停车验证范围和未测项。
