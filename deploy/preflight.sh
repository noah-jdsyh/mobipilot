#!/bin/bash
# VB300 停车发车预检: 时钟/定位/栅格/路径/底盘全绿才可发车
# 前提: 全系统已通过服务或另一终端启动, 车辆保持静止
# 用法: bash ~/preflight.sh   (或 ~/vb300_ws/deploy/preflight.sh)
source /opt/ros/humble/setup.bash
source ~/vb300_ws/install/setup.bash

# 0. 控制器时钟检查 (RTC 掉电可能回到1970; 时钟跳变会打乱雷达帧和停障)
if [ "$(date +%Y)" -lt 2025 ]; then
  echo "✗ 控制器时钟是 $(date '+%Y-%m-%d'), 先在 kb 上执行对时并重启服务:"
  echo "  ssh nvidia@192.168.1.123 \"echo nvidia | sudo -S date -s '\$(date '+%Y-%m-%d %H:%M:%S')' && echo nvidia | sudo -S systemctl restart vb300\""
  exit 1
fi
echo "0.时钟: ✓ $(date '+%Y-%m-%d %H:%M')"

python3 - <<'EOF'
import rclpy, time, math
from vb300_interfaces.msg import ChassisState, InsNav
from nav_msgs.msg import OccupancyGrid, Path
rclpy.init()
node = rclpy.create_node('preflight')
got = {}
stats = {'jumps': 0, 'faults': 0}
def nav_cb(m):
    prev = got.get('nav')
    if prev and prev.speed < 0.05 and m.speed < 0.05:
        if math.hypot(m.x - prev.x, m.y - prev.y) > 0.35:
            stats['jumps'] += 1
    if m.status == 7:
        stats['faults'] += 1
    got.update(nav=m)
node.create_subscription(InsNav, '/ins/nav', nav_cb, 10)
node.create_subscription(OccupancyGrid, '/grid/map', lambda m: got.update(grid=m), 10)
node.create_subscription(Path, '/plan/path', lambda m: got.update(path=m), 10)
node.create_subscription(ChassisState, '/state', lambda m: got.update(state=m), 10)
t0 = time.time()
while time.time() - t0 < 5:
    rclpy.spin_once(node, timeout_sec=0.1)
n, g, p, s = got.get('nav'), got.get('grid'), got.get('path'), got.get('state')
loc_ok = n and n.status == 5 and stats['jumps'] == 0 and stats['faults'] == 0
if n:
    print(f"1.定位: {'✓' if loc_ok else '✗'} status={n.status} pos=({n.x:+.2f},{n.y:+.2f}) "
          f"静止跳变={stats['jumps']} 故障帧={stats['faults']}")
else:
    print('1.定位: ✗ 无数据')
print(f"2.栅格: {'✓' if g else '✗'}")
print(f"3.路径: {'✓ %d位姿' % len(p.poses) if p and len(p.poses)>=2 else '✗'}")
print(f"4.底盘: {'✓ ready=%s 接管=%s' % (s.motor_ready, s.steer_takenover) if s else '✗'}")
node.destroy_node(); rclpy.shutdown()
EOF
