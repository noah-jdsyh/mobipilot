#!/bin/bash
# 从开发机同步代码到 EAORA10 并在目标端重新编译
# 用法 (在开发机仓库根目录):  bash deploy/sync_to_eaora10.sh [目标地址]
TARGET="${1:-nvidia@192.168.1.123}"
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# --exclude 保护目标端的 build/install/log 不被 --delete 清掉
rsync -a --delete \
  --exclude='build/' --exclude='install/' --exclude='log/' \
  "$WS/" "$TARGET:~/vb300_ws/"

ssh "$TARGET" 'source /opt/ros/humble/setup.bash && cd ~/vb300_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF && bash fix_ros2run.sh'
# pbox_node(INS驱动) 在 -O3 下会段错误，单独用无优化重建覆盖
ssh "$TARGET" 'source /opt/ros/humble/setup.bash && cd ~/vb300_ws && colcon build --packages-select pbox_node --cmake-force-configure --cmake-args -DCMAKE_BUILD_TYPE= && bash fix_ros2run.sh'
