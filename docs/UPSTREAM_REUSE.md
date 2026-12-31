# 成熟开源复用方案与许可边界

本仓库优先复用成熟开源模块，仅自研薄适配层及核心语义记忆/查询/复核逻辑，**不将第三方驱动、厂商镜像、完整上游源码或模型权重拷贝入库**（遵循[协作指南](../CONTRIBUTING.md)）。下文所列上游版本与话题名在硬件到位后的 M0/M1 阶段仍需逐项实测核对。

## 1. 复用清单总览

| 模块 / 阶段 | 推荐上游方案 | 许可协议 | 复用方式 | 关键注意点 |
|---|---|---|---|---|
| **HP60C 相机驱动（M0/M1）** | 亚博/安思疆 `ascamera`（`hp60c.launch.py` / `yahboomcar_bringup`） | 厂商发行包（不入库） | 板端独立安装启动，本项目仅通过配置与探针订阅标准话题 | 实测确认 D2C 配准与深度单位前，默认 `depth_registered=false` |
| **目标检测与 3D 抬升（M2/M3/M4）** | 首选 [mgonzs13/yolo_ros](https://github.com/mgonzs13/yolo_ros)；可选 [isaac_ros_yolov8](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_object_detection) | 包装代码 MIT / Apache-2.0 | 消费 `/yolo/detections`、`/yolo/detections_3d`（`yolo_msgs/msg/DetectionArray`） | Ultralytics 官方 YOLO 权重为 **AGPL-3.0**（不入库）；公开分发/商用前可切换 Apache-2.0 权重（如 RT-DETR / YOLOX） |
| **RGB-D 关键帧位姿与点云（M6）** | [introlab/rtabmap_ros](https://github.com/introlab/rtabmap_ros)（`ros-humble-rtabmap-ros`） | BSD-3-Clause | 订阅 `/rtabmap/mapGraph`（`rtabmap_msgs/msg/MapGraph`）与 `/rtabmap/cloud_map` | 优化后位姿递增 `revision` 驱动 A 侧多视角重投影；避免两套 SLAM 同时发布 `map -> odom` |
| **中文图文检索（M8）** | [OFA-Sys/Chinese-CLIP](https://github.com/OFA-Sys/Chinese-CLIP) | MIT | 导出双塔 ONNX / TensorRT FP16，本项目维护纯标准库重排序接口 | Jetson Orin Nano 8GB 优先 **ViT-B/16**（~700–800 MB）或 **RN50**（~500 MB），避开 ViT-L/14（~2.6 GB）；图文相似度仅作候选排序，不替代几何约束与新帧复核 |

## 2. 上游默认话题备忘（待 M0 实测确认）

### 2.1 Angstrong Nuwa-HP60C（`ascamera`）

常见启动方式（参见[官方 HP60C 教程](https://www.yahboom.net/study/ROSMASTER-M1/16974/)）：

```bash
ros2 launch ascamera hp60c.launch.py
# 或
ros2 launch yahboomcar_bringup hp60c_view.launch.py
```

常见话题命名：

- `/ascamera_hp60c/camera_publisher/rgb0/image`（`sensor_msgs/msg/Image`）
- `/ascamera_hp60c/camera_publisher/rgb0/camera_info`（`sensor_msgs/msg/CameraInfo`）
- `/ascamera_hp60c/camera_publisher/depth0/image_raw`（`sensor_msgs/msg/Image`）
- `/ascamera_hp60c/camera_publisher/depth0/camera_info`（`sensor_msgs/msg/CameraInfo`）
- `/ascamera_hp60c/camera_publisher/depth0/points`（`sensor_msgs/msg/PointCloud2`）

**硬性门控**：未在实机用已知距离平面与箱体边缘核实 `depth0/image_raw` 已完成 D2C 配准前，配置文件默认保持 `depth_registered: false`，严禁直接用彩色像素索引原始深度图。

### 2.2 `mgonzs13/yolo_ros`

- 2D 检测：`/yolo/detections`（`yolo_msgs/msg/DetectionArray`）
- 3D 检测（深度抬升）：`/yolo/detections_3d`（`yolo_msgs/msg/DetectionArray`）
- 跟踪：`/yolo/tracking`（短期线索，跨视角身份由 A 侧多视角实例融合维护）

### 2.3 `introlab/rtabmap_ros`

- 优化位姿图：`/rtabmap/mapGraph`（`rtabmap_msgs/msg/MapGraph`）
- 全局彩色点云：`/rtabmap/cloud_map`（`sensor_msgs/msg/PointCloud2`）

## 3. 本项目薄适配层位置

对齐[总体方案](PROJECT.md)与[双人接口](INTERFACES.md)，适配代码保持零第三方依赖，离线即可验证：

- `src/rover_perception/hp60c_bridge_config.json`：HP60C、`yolo_ros`、`rtabmap_ros`、`Chinese-CLIP` 的脱敏默认配置模板。
- `src/rover_perception/adapters.py`：`yolo_ros` 2D/3D 检测与 `rtabmap_ros` `MapGraph` 到 A0/A1 内部数据结构的适配器。
- `src/rover_memory/reranker.py`：`Chinese-CLIP` 双塔余弦重排序接口与 HSV 像素颜色独立基准。
