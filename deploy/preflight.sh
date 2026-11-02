#!/bin/bash
# VB300 发车前一键预检: 定位/栅格/路径/底盘 四项全绿才可发车
# 前提: 全系统已在另一终端前台启动 (ros2 launch vb300_nodes vb300.launch.py)
# 用法: bash ~/preflight.sh   (或 ~/vb300_ws/deploy/preflight.sh)
source /opt/ros/humble/setup.bash
source ~/vb300_ws/install/setup.bash

python3 - <<'EOF'
import rclpy, time
from vb300_interfaces.msg import ChassisState, InsNav
from nav_msgs.msg import OccupancyGrid, Path
rclpy.init()
node = rclpy.create_node('preflight')
got = {}
node.create_subscription(InsNav, '/ins/nav', lambda m: got.update(nav=m), 10)
node.create_subscription(OccupancyGrid, '/grid/map', lambda m: got.update(grid=m), 10)
node.create_subscription(Path, '/plan/path', lambda m: got.update(path=m), 10)
node.create_subscription(ChassisState, '/state', lambda m: got.update(state=m), 10)
t0 = time.time()
while time.time() - t0 < 5:
    rclpy.spin_once(node, timeout_sec=0.1)
n, g, p, s = got.get('nav'), got.get('grid'), got.get('path'), got.get('state')
print(f"1.定位: {'✓ FIXED pos=(%+.2f,%+.2f)' % (n.x, n.y) if n and n.status==5 else '✗'}")
print(f"2.栅格: {'✓' if g else '✗'}")
print(f"3.路径: {'✓ %d位姿' % len(p.poses) if p and len(p.poses)>=2 else '✗'}")
print(f"4.底盘: {'✓ ready=%s 接管=%s' % (s.motor_ready, s.steer_takenover) if s else '✗'}")
node.destroy_node(); rclpy.shutdown()
EOF
