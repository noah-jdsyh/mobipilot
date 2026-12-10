---
description: VB300 自动驾驶栈（EAORA10 控制器）实车安全红线与工程硬约束
---

# VB300 / mobipilot 项目开发与实车调试规则

## 1. 实车安全红线
- **重启服务前必须核验拨杆**：在 EAORA10（`nvidia@192.168.1.123`）上执行 `sudo systemctl restart vb300.service` 之前，必须先检查实时 `can_bridge_ros` 日志确认 **`拨杆=遥控档`**（`remote_manual=True`）。若处于「默认档」，严禁直接重启服务，必须先请用户把遥控器拨杆切到「遥控档」后再操作（默认档满足安全条件会自动起步）。
- **不得擅自放开遥控档硬件接管**：涉及“遥控器关机是否允许智驾/远程”时，严禁将 CAN `0x301` 的 `byte6 bit0 == 0` 全部改判为默认档（会导致开机打遥控档无法接管），必须先经底盘厂家确认或实车 `candump can0,301:7FF` 验证可区分位。

## 2. 数据与地图保护
- **点云地图只读**：优化固定路线（如 `src/vb300_nodes/config/waypoints_flowerbed.yaml`）时，仅允许只读分析 `src/vb300_nodes/config/maps/*.pcd`，绝不修改、覆盖或删除原始 PCD 地图；修改路点文件前必须保留 `*_before_opt.yaml` 备份。

## 3. 编译与环境约束
- **`pbox_node` 编译注意事项**：`pbox_node` 曾因 `protocol_asensing.cpp` 缺少 `return` 在 `-O3` 下段错误（源码已修复，但 `deploy/sync_to_eaora10.sh` 暂保留无优化兜底重编）。日常同步优先增量编译修改包（`--packages-select vb300_nodes ...`），并在每次 `colcon build` 后执行 `bash fix_ros2run.sh`。
- **本机 ROS 2 环境**：开发机 `/home/kb` 已安装并在 `~/.bashrc` 中 source 了 ROS 2 Humble（`/opt/ros/humble/setup.bash`）与 `rviz2`。若沙箱视图中不可见 `/opt`，不可误判开发机未安装 ROS 2。
- **MQTT 远程驾驶约定**：Broker 为 `222.249.116.234:1883`（明文），主题基路径 `cabr/mobipilot/mobipilot001`（`cmd/move`、`cmd/video`、`state/location`、`state/vehicle`），`vb300.launch.py` 默认 `remote_drive:=true` 随开机自启。
