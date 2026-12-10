# 工程消息包清单 (src/ 目录组织)

> 2026-08 重组：按"在用/依赖"分组。`autoware_deps/` 下为传递依赖包（编译需要、数据流不出现）。

## 顶层：本项目自研

| 包 | 内容 | 使用 |
|---|---|---|
| `vb300_interfaces` | ChassisCmd / ChassisState / InsNav | 底盘控制+状态、循迹定位，全链路核心 |
| `imu_msgs` | ASENSING / Imu / Gnss (+Imu0A/Imu04/Imu8B/ImuInitial/Odom) | pbox_node 发布 `/Ins`、`/Gnss`（后几种为官方驱动备用的历史帧型） |
| `vb300_nodes` | 全部业务节点 + 配置 + launch | — |

## 顶层：厂商驱动

`livox_ros_driver2`、`pbox_node`、`serial`、`seyond_sw_ros`

## 顶层：Autoware 感知节点（在用）

| 包 | 作用 |
|---|---|
| `autoware_ground_segmentation` | RANSAC 地面分割节点 |
| `autoware_euclidean_cluster` | 欧氏聚类节点 |
| `autoware_shape_estimation` | 包围盒估计（接绕行时启用） |

## 顶层：Autoware 消息（数据流在用）

| 包 | 在用消息 | 未用消息 |
|---|---|---|
| `autoware_perception_msgs` | **DetectedObject(s)**、DetectedObjectKinematics、ObjectClassification、Shape | Predicted*/Tracked*/Traffic*/TrafficSignal*/PredictedTrafficLightState（被 autoware_object_recognition_utils 引用，**不能删**） |
| `tier4_perception_msgs` | **DetectedObjectsWithFeature**（`/perception/objects` 类型）及嵌套：DetectedObjectWithFeature/DynamicObject(Array)/Feature/PredictedPath/Semantic/Shape/State | ~~traffic_light/~~（已删）、~~TrackedObjects(WithFeature)~~（已删，本就未构建） |

## autoware_deps/：传递依赖（编译需要，不出现于话题）

- 工具库：`autoware_utils` + 11 个子包（debug/diagnostics/geometry/logging/math/pcl/rclcpp/system/tf/uuid/visualization）、`autoware_interpolation`、`autoware_object_recognition_utils`、`autoware_point_types`、`autoware_ptv3`、`autoware_vehicle_info_utils`、`managed_transform_buffer`、`autoware_pointcloud_preprocessor`
- 构建工具：`autoware_cmake`、`autoware_lint_common`、`autoware_agnocast_wrapper`（未设 ENABLE_AGNOCAST 时走纯 ROS2 实现）
- 传递消息包：`autoware_internal_msgs`（+debug/localization/metric/perception/planning 5 子包）、`autoware_planning_msgs`、`autoware_common_msgs`、`autoware_vehicle_msgs`

## 备注

- `autoware_deps/` 下的包**不要删**——感知两包的编译依赖全在里面
- `autoware_perception_msgs` 里的 Traffic/Predicted/Tracked 系列**不能删**（被 object_recognition_utils 引用），但与我们的数据流无关
- 新增感知节点时，消息类型优先复用上述在用消息，避免再引入新 msg 包
