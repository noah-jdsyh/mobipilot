#!/usr/bin/env python3
"""
planner_node.py  —  路点规划 + 停障
输入: /ins/odom  /grid/map
输出: /plan/path  (Path),  /plan/stop  (Bool)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Path, OccupancyGrid, Odometry
from geometry_msgs.msg import PoseStamped, Point, Quaternion
from std_msgs.msg import Bool, Float32
from visualization_msgs.msg import Marker, MarkerArray
import yaml
import os
import math
import numpy as np


def scan_corridor(grid, x0, x1, width):
    """在 base_link 栅格中扫描前向走廊，返回 (是否占用, 最近距离, 横向偏移)。

    按栅格索引逐格遍历（覆盖走廊内全部格子）：0 ~ lookahead、
    -width/2 ~ +width/2。旧实现只查 y=0、±width/2 三条线且步长 0.208 m
    大于格子 0.1 m，侧向进入的行人（y≈0.2~0.4 m）会整片漏掉。
    """
    if grid is None:
        return False, 0.0, 0.0
    w, h, ox, oy, res, data = grid
    ix0 = max(int((x0 - ox) / res), 0)
    ix1 = min(int((x1 - ox) / res), w - 1)
    iy0 = max(int((-width / 2.0 - oy) / res), 0)
    iy1 = min(int((width / 2.0 - oy) / res), h - 1)
    for ix in range(ix0, ix1 + 1):
        row = ix
        for iy in range(iy0, iy1 + 1):
            if data[iy * w + row] >= 100:
                return True, ix * res + ox + 0.5 * res, iy * res + oy + 0.5 * res
    return False, 0.0, 0.0


class WaypointPlanner(Node):
    def __init__(self):
        super().__init__('planner_node')

        # ---- 加载路点 ----
        decl = self.declare_parameter('waypoints_file', '')
        wp_file = os.path.expanduser(self.get_parameter('waypoints_file').value)
        if not wp_file:
            # 默认路径
            from ament_index_python.packages import get_package_share_directory
            wp_file = os.path.join(get_package_share_directory('vb300_nodes'),
                                   'config', 'waypoints.yaml')

        self.waypoints = self.load_waypoints(wp_file)
        self.get_logger().info(f'已加载 {len(self.waypoints)} 个路点')

        # ---- 状态 ----
        self.current_index = 0
        self.pose = None
        self.yaw = 0.0
        self.grid = None    # (cells, cells, origin_x, origin_y, resolution)
        self.grid_time = None
        self._grid_seen = False
        self.v_act = 0.0
        self.stop_flag = False
        self._block_streak = 0   # 停障时间滤波计数
        self._clear_streak = 0   # 放行时间滤波计数
        self._stop_since = None  # 本次停障开始时刻 (日志用)
        self.finished = False

        # ---- 参数 ----
        self.declare_parameter('arrive_radius',  0.5)     # 到达半径 [m]
        self.declare_parameter('stop_lookahead', 3.0)     # 停障前瞻距离 [m] (从后轴起算!)
        self.declare_parameter('bumper_offset',  1.75)    # 保险杠相对后轴的距离 [m], 仅日志换算用
        self.declare_parameter('stop_width',     1.5)     # 近区停障宽度 [m] (±width/2)
        # 宽区预警: 侧向来人先在远段宽走廊里被发现 → 先降速, 进入近区才停车
        self.declare_parameter('stop_width_far',  2.0)    # 远区检测宽度 [m]
        self.declare_parameter('stop_far_zone',   2.5)    # 远区起始距离 [m] (从后轴)
        self.declare_parameter('stop_creep_speed', 0.4)   # 远区有占用时的限速 [m/s]
        # 制动距离自适应: 实际制动有减速过程, 不能只按固定 5m 前瞻
        # la = max(stop_lookahead, 保险杠 + 反应时间*v + v^2/(2a) + 安全余量)
        self.declare_parameter('stop_react_time', 0.5)    # 检测+滤波+控制响应 [s]
        self.declare_parameter('stop_decel',      1.5)    # 制动减速度 [m/s^2] (保守)
        self.declare_parameter('stop_clearance',  0.5)    # 停车后与障碍的余量 [m]
        self.declare_parameter('stale_grid_stop', True)   # 栅格过期时按停车处理 (fail-safe)
        self.declare_parameter('path_horizon',   4)       # path 包含的未来路点数 (折线, 防切弯)
        self.declare_parameter('loop_mode',      False)   # 环线模式: 到末点回绕继续跑, 不锁存停车
        # 索引重定位: 当前目标路点距离超过该值时, 全局搜索最近路点重设索引。
        # 贪心吸附只会前进且停在第一个局部极小: 环线有"近侧/远侧"两个极小,
        # 车被人工开到路线另一段时索引锁死在远侧路点, 使能即满舵追错点
        # (2026-11-05 事故: 锁到34.8m外的#45, 车实际在#113旁且航向对准, 使能直冲花坛)
        self.declare_parameter('reseed_dist',    2.5)     # [m] 正常循迹目标距离<1.5m; 倒车回退超2.5m即重定位索引

        # ---- 订阅 ----
        self.create_subscription(Odometry, '/ins/odom', self.odom_cb, 10)
        self.create_subscription(OccupancyGrid, '/grid/map', self.grid_cb, 10)
        self.create_subscription(Bool, '/engage', self.engage_cb, 10)
        self._engage_prev = False
        # 拨杆解锁终点锁存: 遥控档→默认档 的上升沿等效一次 /engage (2026-10-30)
        # 拨杆自动使能流程没有人发 /engage, 不修这个终点锁存永远解不开
        self.create_subscription(Bool, '/remote_manual', self.remote_cb, 10)
        self._remote_prev = True

        # ---- 发布 ----
        self.path_pub = self.create_publisher(Path, '/plan/path', 10)
        global_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.global_path_pub = self.create_publisher(Path, '/plan/global_path', global_qos)
        self.corridor_pub = self.create_publisher(MarkerArray, '/plan/corridor_marker', 10)
        self.stop_pub = self.create_publisher(Bool, '/plan/stop', 10)
        self.speed_pub = self.create_publisher(Float32, '/plan/target_speed', 10)
        self._publish_global_path()
        self.create_timer(5.0, self._publish_global_path)
        self.create_timer(0.1, self.plan)   # 10Hz

    def load_waypoints(self, path):
        with open(path, 'r') as f:
            data = yaml.safe_load(f)
        wps = data.get('waypoints', [])
        return [(w['x'], w['y'], w.get('speed', 0.5)) for w in wps]

    def _publish_global_path(self):
        """发布完整参考路径 (rviz 调试可视化)。"""
        if not self.waypoints:
            return
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'
        pts = list(self.waypoints)
        if self.get_parameter('loop_mode').value and len(pts) > 2:
            pts.append(pts[0])
        for wx, wy, _ in pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position = Point(x=float(wx), y=float(wy), z=0.05)
            ps.pose.orientation = Quaternion(w=1.0)
            path.poses.append(ps)
        self.global_path_pub.publish(path)

    def _publish_corridor_markers(self, la, sw, stop_flag, slow):
        """发布车身轮廓 + 前向停障走廊框 (base_link, rviz 调试可视化)。"""
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        body = Marker()
        body.header.stamp = stamp
        body.header.frame_id = 'base_link'
        body.ns = 'vehicle'
        body.id = 0
        body.type = Marker.CUBE
        body.action = Marker.ADD
        body.pose.position.x = 0.70
        body.pose.position.y = 0.0
        body.pose.position.z = 0.45
        body.pose.orientation.w = 1.0
        body.scale.x = 2.10
        body.scale.y = 1.20
        body.scale.z = 0.90
        body.color.r, body.color.g, body.color.b, body.color.a = 0.15, 0.55, 1.0, 0.45
        arr.markers.append(body)

        corridor = Marker()
        corridor.header.stamp = stamp
        corridor.header.frame_id = 'base_link'
        corridor.ns = 'corridor'
        corridor.id = 1
        corridor.type = Marker.CUBE
        corridor.action = Marker.ADD
        corridor.pose.position.x = la * 0.5
        corridor.pose.position.y = 0.0
        corridor.pose.position.z = 0.15
        corridor.pose.orientation.w = 1.0
        corridor.scale.x = float(la)
        corridor.scale.y = float(sw)
        corridor.scale.z = 0.20
        if stop_flag:
            corridor.color.r, corridor.color.g, corridor.color.b, corridor.color.a = 1.0, 0.15, 0.15, 0.45
        elif slow:
            corridor.color.r, corridor.color.g, corridor.color.b, corridor.color.a = 1.0, 0.75, 0.1, 0.35
        else:
            corridor.color.r, corridor.color.g, corridor.color.b, corridor.color.a = 0.15, 0.9, 0.3, 0.22
        arr.markers.append(corridor)
        self.corridor_pub.publish(arr)

    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = (p.x, p.y, p.z)
        # 四元数 → yaw
        siny = 2 * (q.w*q.z + q.x*q.y)
        cosy = 1 - 2 * (q.y*q.y + q.z*q.z)
        self.yaw = math.atan2(siny, cosy)
        self.v_act = float(msg.twist.twist.linear.x)

    def engage_cb(self, msg: Bool):
        """/engage 上升沿: 解除终点锁存, 开始新一圈 (2026-07-26)"""
        if msg.data and not self._engage_prev:
            self._release_finish_lock('/engage')
        self._engage_prev = msg.data

    def remote_cb(self, msg: Bool):
        """拨杆 遥控档→默认档 上升沿: 同 /engage, 解除终点锁存"""
        remote_manual = msg.data
        if self._remote_prev and not remote_manual:
            self._release_finish_lock('拨杆默认档')
        self._remote_prev = remote_manual

    def _release_finish_lock(self, src: str):
        if self.finished:
            self.finished = False
            # 吸附到最近路点重新开始, 避免沿用上圈末尾的索引
            if self.pose is not None:
                px, py, _ = self.pose
                self.current_index = min(
                    range(len(self.waypoints)),
                    key=lambda i: math.hypot(px - self.waypoints[i][0],
                                             py - self.waypoints[i][1]))
            self._block_streak = 0
            self._clear_streak = 0
            self.get_logger().info(
                f'[规划] {src}: 终点锁存解除, 从最近路点 {self.current_index + 1}/{len(self.waypoints)} 开始新一圈')

    def grid_cb(self, msg: OccupancyGrid):
        """将 OccupancyGrid 转为本地缓存"""
        if self.grid is None and self._grid_seen:
            self.get_logger().info('[规划] 栅格恢复更新')   # 从失效状态收到新栅格
        self._grid_seen = True
        w = msg.info.width
        h = msg.info.height
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y
        data = list(msg.data)
        self.grid = (w, h, ox, oy, res, data)
        self.grid_time = self.get_clock().now()

    def is_occupied(self, bx: float, by: float) -> bool:
        """检 base_link 坐标 (bx,by) 在栅格中是否占用 (栅格以车为中心, 车头+x 左+y)"""
        if self.grid is None:
            return False
        w, h, ox, oy, res, data = self.grid
        ix = int((bx - ox) / res)
        iy = int((by - oy) / res)
        if 0 <= ix < w and 0 <= iy < h:
            return data[iy * w + ix] >= 100   # 100=占用
        return False

    @staticmethod
    def _dist_to_seg(px, py, a, b):
        """点 (px,py) 到线段 a→b 的距离 (路点三元组取前两个分量)"""
        ax, ay = a[0], a[1]
        bx, by = b[0], b[1]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        if L2 < 1e-9:
            return math.hypot(px - ax, py - ay)
        t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
        return math.hypot(px - (ax + t * dx), py - (ay + t * dy))

    def plan(self):
        if self.pose is None:
            self.get_logger().warn('[规划] 等待定位数据 (/ins/odom), 规划未启动',
                                   throttle_duration_sec=5)
            return
        if self.finished:
            self.get_logger().warn('[规划] 终点锁存停车中 (拨杆 遥控→默认 一圈解锁, 或发 /engage true)',
                                   throttle_duration_sec=5)
            stop = Bool(data=True)
            self.stop_pub.publish(stop)
            self.speed_pub.publish(Float32(data=0.0))
            return

        px, py, _ = self.pose

        # 终点判定: 接近最后一个路点即完成并锁存 (不依赖索引严格推进;
        # 修复纯跟踪在终点前环绕导致永远进不了到达半径的问题 2026-07-24)
        # 需索引推进到末段才允许触发, 防止环线"起点≈终点"起步即锁存 (2026-10-30)
        # 环线模式下不判定终点, 跑到末点直接回绕 (2026-11-01)
        loop_mode = self.get_parameter('loop_mode').value
        if not loop_mode and not self.finished \
                and self.current_index >= len(self.waypoints) - 2:
            lx, ly, _ = self.waypoints[-1]
            if math.hypot(px - lx, py - ly) < self.get_parameter('arrive_radius').value * 1.5:
                self.finished = True
                self.get_logger().info('\033[92m============ 到达终点, 任务完成, 停车 ============\033[0m')
        if self.finished:
            self.stop_pub.publish(Bool(data=True))
            self.speed_pub.publish(Float32(data=0.0))
            return

        # 索引重定位: 目标路点距离超阈值 → 吸附锁在了错误局部极小, 全局重搜最近路点
        # 放在贪心吸附之前: 重定位后吸附从正确位置继续前进
        if self.current_index < len(self.waypoints):
            tx, ty, _ = self.waypoints[self.current_index]
            if math.hypot(px - tx, py - ty) > self.get_parameter('reseed_dist').value:
                imin = min(range(len(self.waypoints)),
                           key=lambda i: math.hypot(px - self.waypoints[i][0],
                                                    py - self.waypoints[i][1]))
                if imin != self.current_index:
                    self.get_logger().warn(
                        f'[规划] 索引重定位: {self.current_index}→{imin} '
                        f'(原目标在 {math.hypot(px - tx, py - ty):.1f}m 外, 吸附到最近路点)')
                self.current_index = imin

        # 索引吸附: 若下一路点比当前目标更近, 说明已越过当前目标, 直接前进索引
        # (修复: 起点距路点1超出到达半径时索引卡死, 导致追赶身后路点 2026-07-24)
        while self.current_index + 1 < len(self.waypoints):
            x0, y0, _ = self.waypoints[self.current_index]
            x1, y1, _ = self.waypoints[self.current_index + 1]
            if math.hypot(px - x1, py - y1) < math.hypot(px - x0, py - y0):
                self.current_index += 1
            else:
                break
        if loop_mode and len(self.waypoints) > 1 and self.current_index == len(self.waypoints) - 1:
            x0, y0, _ = self.waypoints[self.current_index]
            x1, y1, _ = self.waypoints[0]
            if math.hypot(px - x1, py - y1) < math.hypot(px - x0, py - y0):
                self.current_index = 0
                self.get_logger().info('[规划] 环线回绕, 开始下一圈')

        # 路点到达检测
        if self.current_index < len(self.waypoints):
            wx, wy, _ = self.waypoints[self.current_index]
            if math.hypot(px - wx, py - wy) < self.get_parameter('arrive_radius').value:
                self.current_index += 1
                self.get_logger().info(f'到达路点 {self.current_index}/{len(self.waypoints)}')

        if self.current_index >= len(self.waypoints):
            if loop_mode:
                # 环线: 回绕到起点继续下一圈, 不停车
                self.current_index = 0
                self.get_logger().info('[规划] 环线回绕, 开始下一圈')
            else:
                self.finished = True
                self.get_logger().info('全部路点到达, 停车')
                self.stop_pub.publish(Bool(data=True))
                self.speed_pub.publish(Float32(data=0.0))
                return

        # 停障检测: 在 base_link 系下查询 (栅格以车为中心, 车头 +x, 左 +y)
        # 栅格超过1秒未更新视为失效 (防止陈旧障碍帧导致误停车 2026-07-25)
        stale = False
        if self.grid is not None and \
                (self.get_clock().now() - self.grid_time).nanoseconds > 1.0e9:
            self.grid = None
            self._grid_seen = True
            stale = True
        elif self.grid is None and self._grid_seen:
            stale = True
        if stale:
            if self.get_parameter('stale_grid_stop').value:
                self.get_logger().error('[规划] 栅格超过1s未更新 → 按停车处理 (检查 grid_node/雷达)',
                                        throttle_duration_sec=2)
            else:
                self.get_logger().warn('[规划] 栅格超过1s未更新, 停障检测暂停',
                                       throttle_duration_sec=2)

        # 前瞻自适应: 制动有减速过程, 高速时按 v*T + v^2/(2a) 加长
        la_min = self.get_parameter('stop_lookahead').value
        sw = self.get_parameter('stop_width').value
        bumper = self.get_parameter('bumper_offset').value
        react = self.get_parameter('stop_react_time').value
        decel = max(self.get_parameter('stop_decel').value, 0.3)
        clear = self.get_parameter('stop_clearance').value
        v_now = abs(self.v_act)
        la = max(la_min, bumper + react * v_now + v_now * v_now / (2.0 * decel) + clear)

        blocked, block_d, block_y = scan_corridor(self.grid, 0.0, la, sw)
        if stale and self.get_parameter('stale_grid_stop').value:
            blocked = True

        # 宽区预警: 远段用更宽的走廊扫一遍, 只是降速不停车
        # (侧向来人往往先在 ±0.6m 之外, 进窄走廊时已很近, 2026-12-03 实车)
        slow = False
        far_d = far_y = 0.0
        sw_far = self.get_parameter('stop_width_far').value
        far_zone = self.get_parameter('stop_far_zone').value
        if (not blocked) and la > far_zone and sw_far > sw:
            slow, far_d, far_y = scan_corridor(self.grid, far_zone, la, sw_far)

        # 时间滤波: 连续3周期(0.3s)检测到障碍才停车; 停车后需连续10周期(1s)
        # 无障才放行 (消除栅格边缘抖动导致的走走停停 2026-07-26)
        prev_stop = self.stop_flag
        if blocked:
            self._block_streak += 1
            self._clear_streak = 0
        else:
            self._clear_streak += 1
            if self._clear_streak >= 10:
                self._block_streak = 0
        self.stop_flag = self._block_streak >= 3

        if self.stop_flag and not prev_stop:
            self._stop_since = self.get_clock().now()
            if stale:
                self.get_logger().warn('[规划] 停障触发: 栅格超过1s未更新 (fail-safe 停车)')
            else:
                self.get_logger().warn(
                    f'[规划] 停障触发: 后轴前方 {block_d:.1f}m (=保险杠前 '
                    f'{block_d - self.get_parameter("bumper_offset").value:.1f}m) '
                    f'横向{block_y:+.1f}m 检测到占用 (前瞻{la:.1f}m 宽±{sw/2:.2f}m 车速{v_now:.2f}m/s)')
        elif not self.stop_flag and prev_stop:
            dur = 0.0
            if self._stop_since is not None:
                dur = (self.get_clock().now() - self._stop_since).nanoseconds * 1e-9
            self.get_logger().info(f'[规划] 障碍清除, 放行 (本次停障持续 {dur:.1f}s)')
        elif self.stop_flag:
            if stale:
                self.get_logger().warn(
                    '[规划] 停障中: 栅格持续超时未更新',
                    throttle_duration_sec=5)
            else:
                self.get_logger().warn(
                    f'[规划] 停障中: 保险杠前 {block_d - self.get_parameter("bumper_offset").value:.1f}m '
                    f'横向{block_y:+.1f}m 持续占用',
                    throttle_duration_sec=5)

        # --- 发布 Path ---
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'

        # 当前位置
        ps0 = PoseStamped()
        ps0.header = path.header
        ps0.pose.position = Point(x=float(px), y=float(py), z=0.0)
        ps0.pose.orientation = Quaternion(w=1.0)
        path.poses.append(ps0)

        # 当前位置 + 前一路点 + 未来 path_horizon 个路点；前一路点用于使能横偏检查
        # 用滤波后的 stop_flag (非瞬时 blocked), 否则瞬时占用会让 path 只剩1位姿引发抖动
        if not self.stop_flag:
            n = self.get_parameter('path_horizon').value
            total = len(self.waypoints)
            indices = []
            if loop_mode and total > 1:
                indices.append((self.current_index - 1) % total)
                indices.extend((self.current_index + k) % total for k in range(n))
            else:
                if self.current_index > 0:
                    indices.append(self.current_index - 1)
                end = min(self.current_index + n, total)
                indices.extend(range(self.current_index, end))
            for i in indices:
                wx, wy, _ = self.waypoints[i]
                ps = PoseStamped()
                ps.header = path.header
                ps.pose.position = Point(x=float(wx), y=float(wy), z=0.0)
                ps.pose.orientation = Quaternion(w=1.0)
                path.poses.append(ps)

        # 目标速度: 取当前路点的 speed 字段 (供 control 变速, 终点为0)
        cur_speed = self.waypoints[min(self.current_index, len(self.waypoints) - 1)][2]
        if slow and not self.stop_flag:
            creep = self.get_parameter('stop_creep_speed').value
            if cur_speed > creep:
                cur_speed = creep
                self.get_logger().warn(
                    f'[规划] 宽区有占用: 后轴前方 {far_d:.1f}m 横向{far_y:+.1f}m → 限速 {creep:.1f}m/s',
                    throttle_duration_sec=2)

        self.path_pub.publish(path)
        self._publish_corridor_markers(la, sw, self.stop_flag, slow)
        # 发布滤波后的停障标志 (修复: 之前误发瞬时 blocked, 0.3s/1s 时间滤波形同虚设 2026-10-30)
        self.stop_pub.publish(Bool(data=self.stop_flag))
        self.speed_pub.publish(Float32(data=float(cur_speed)))

        # 规划心跳 (2s一条): 测试后排查"为什么停/走的哪条线"看这条
        # 横偏 = 车到完整路点折线的最近距离 (真值, 贴线精度分析用)
        seg_count = len(self.waypoints) if (loop_mode and len(self.waypoints) > 1) else len(self.waypoints) - 1
        cross = min(self._dist_to_seg(px, py, self.waypoints[i], self.waypoints[(i + 1) % len(self.waypoints)])
                    for i in range(seg_count))
        grid_age = (self.get_clock().now() - self.grid_time).nanoseconds * 1e-9 \
            if self.grid_time is not None else -1.0
        occ = ('%.1fm' % block_d) if blocked else '无'
        self.get_logger().info(
            f'[规划] 路点={self.current_index}/{len(self.waypoints)} '
            f'目标速={cur_speed:.2f}m/s 停障={self.stop_flag} '
            f'前瞻占用={occ} 栅格年龄={grid_age:.1f}s 横偏={cross:.2f}m '
            f'pos=({px:.2f},{py:.2f})',
            throttle_duration_sec=2)


def main():
    rclpy.init()
    node = WaypointPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
