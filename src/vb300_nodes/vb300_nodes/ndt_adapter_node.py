#!/usr/bin/env python3
"""
ndt_adapter_node.py — NDT 定位 → 现有循迹栈适配 (2026-11-06)

职责:
1. 订阅 NDT 输出 (map 系位姿 + transform_probability 匹配质量)
2. 以 50Hz 发布延迟补偿 + 运动学平滑后的 /ins/odom + /ins/nav, 与 ins_nav_node 完全一致:
   - 用 msg.header.stamp (点云采集时刻) 而非回调到达时刻作为外推基准, 补齐 NDT 匹配耗时
   - 基于底盘 (车速+前轮转角) 历史轨迹积分外推到当前时刻, 并以一阶时间常数平滑收敛,
     消除 10Hz 阶跃与单帧抖动激发的纯跟踪画龙
   - 坐标从地图系平移到路点 ENU 系 (offset_x/y: 地图原点相对路点原点的偏移)
   - status: NDT 收敛好(TP高)=5 (视同RTK固定), 差=4, 位姿跳变=7, 无输出=0
   - 速度取底盘 /state (NDT 无速度输出, 差分太噪)
3. 回喂: 延迟补偿后的位姿 → ekf_pose_with_covariance (50Hz), 作为下一帧匹配初值
4. 初始位姿: 启动后按参数 initial_* 连续发布, 直到 NDT 收敛; 也转发 /initialpose (rviz)
5. 激活: 启动后自动调 trigger_node_srv (std_srvs/SetBool), 否则 NDT 不工作
"""

from collections import deque
import copy
import math
import os
import yaml

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from autoware_internal_debug_msgs.msg import Float32Stamped
from autoware_map_msgs.srv import GetDifferentialPointCloudMap
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker
from vb300_interfaces.msg import ChassisState, InsNav


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quat_to_yaw(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def quat_tuple_to_yaw(q):
    qx, qy, qz, qw = q
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny, cosy)


def rotate_quat_yaw(q, delta_yaw):
    """绕 map 系 Z 轴增量旋转四元数 (x, y, z, w), 保留原始 roll/pitch 避免启停跳变。"""
    if abs(delta_yaw) < 1e-12:
        return q
    qx, qy, qz, qw = q
    half = 0.5 * delta_yaw
    s, c = math.sin(half), math.cos(half)
    return (
        c * qx - s * qy,
        c * qy + s * qx,
        c * qz + s * qw,
        c * qw - s * qz,
    )


def bicycle_step(x, y, yaw, v, steer, wheelbase, dt):
    """自行车模型中点积分一步, 返回 (x, y, yaw, d_yaw)。"""
    if abs(v) <= 0.05 or dt <= 0.0:
        return x, y, yaw, 0.0
    d_yaw = v * math.tan(steer) / wheelbase * dt
    yaw_mid = yaw + 0.5 * d_yaw
    x += v * dt * math.cos(yaw_mid)
    y += v * dt * math.sin(yaw_mid)
    return x, y, wrap_angle(yaw + d_yaw), d_yaw


def integrate_motion(x, y, q, t0_ns, t1_ns, hist, fallback_v, fallback_steer,
                     wheelbase, max_dt=0.8):
    """沿 [t0_ns, t1_ns] 的 (v, steer) 历史轨迹外推位姿, 补偿 NDT 匹配延迟。"""
    yaw = quat_tuple_to_yaw(q)
    if t1_ns <= t0_ns:
        return x, y, q, yaw

    min_t0 = t1_ns - int(max_dt * 1e9)
    if t0_ns < min_t0:
        t0_ns = min_t0

    cur_t = t0_ns
    cur_v, cur_steer = fallback_v, fallback_steer
    total_d_yaw = 0.0

    # 找 t0_ns 时刻生效的运动状态, 再逐段积分 [t0_ns, t1_ns] 内的变化
    for s_t, s_v, s_steer in hist:
        if s_t <= t0_ns:
            cur_v, cur_steer = s_v, s_steer
            continue
        if s_t >= t1_ns:
            break
        dt = (s_t - cur_t) * 1e-9
        x, y, yaw, dy = bicycle_step(x, y, yaw, cur_v, cur_steer, wheelbase, dt)
        total_d_yaw += dy
        cur_t = s_t
        cur_v, cur_steer = s_v, s_steer

    dt = (t1_ns - cur_t) * 1e-9
    x, y, yaw, dy = bicycle_step(x, y, yaw, cur_v, cur_steer, wheelbase, dt)
    total_d_yaw += dy
    return x, y, rotate_quat_yaw(q, total_d_yaw), yaw


class NdtAdapter(Node):
    def __init__(self):
        super().__init__('ndt_adapter')

        # 地图系 → 路点 ENU 系 平移 (地图原点相对路点原点, 由两个 origin 经纬度换算)
        # 花坛: 图origin(39.52017600,116.71638970) 路点origin(39.52017350,116.71637820)
        #     → 东+0.99 北+0.28 (2026-11-06 计算)
        self.declare_parameter('offset_x', 0.0)
        self.declare_parameter('offset_y', 0.0)
        self.declare_parameter('offset_z', 0.0)
        # 初始位姿 (地图系!): 车每次上电的停车点; 发车前改这里或用 rviz /initialpose
        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('initial_yaw_deg', 0.0)
        self.declare_parameter('auto_initial_pose', True)   # 启动自动发初始位姿
        # 路线任意点自动启动: 优先试上次停车位/起点(1s快锁), 未快锁则沿整条路线扫一遍选最高TP收敛
        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('auto_route_search', True)
        self.declare_parameter('route_search_step', 4.0)    # 沿路线候选点间距 [m]
        self.declare_parameter('route_search_dwell', 0.30)  # 每个候选点停留评估时间 [s]
        self.declare_parameter('route_search_fast_tp', 4.5) # 首个初值达到此TP则秒锁, 跳过全线扫描
        self.declare_parameter('last_pose_file', '')        # 持久化上次收敛位姿(原地重启秒锁)
        # 收敛判定: transform_probability 阈值 + 滞回时间
        self.declare_parameter('tp_threshold', 0.55)        # 低于此值认为匹配差
        self.declare_parameter('tp_bad_hold', 1.0)          # 持续低于阈值这么久才掉 status=5 [s]
        # 话题名
        self.declare_parameter('ndt_pose_topic', '/localization/ndt/pose_with_covariance')
        self.declare_parameter('tp_topic', '/localization/ndt/transform_probability')
        self.declare_parameter('ekf_feed_topic', '/localization/ekf_pose_with_covariance')
        # 运动预测与平滑 (50Hz 延迟补偿输出, 抑制 10Hz 阶跃与滞后引发的画龙)
        self.declare_parameter('wheelbase', 1.25)
        self.declare_parameter('publish_hz', 50.0)
        self.declare_parameter('max_extrap_dt', 0.8)        # 延迟补偿外推上限 [s]
        self.declare_parameter('smooth_tau_pos', 0.12)      # 位置收敛时间常数 [s], 0=关闭平滑
        self.declare_parameter('smooth_tau_yaw', 0.15)      # 航向收敛时间常数 [s], 0=关闭平滑
        # 位姿跳变故障: TP 高也可能匹配到错误位置, 必须另外检查物理运动连续性
        self.declare_parameter('max_pose_jump', 0.35)       # 静止/瞬时位置余量 [m]
        self.declare_parameter('max_yaw_jump_deg', 8.0)     # 静止/瞬时航向余量 [deg]
        self.declare_parameter('pose_fault_hold', 2.0)      # 最后一次跳变后的故障保持时间 [s]
        self.declare_parameter('pose_jump_confirm_frames', 2)  # 连续跳变帧数确认(过滤单帧丢包毛刺)

        self.offset = (self.get_parameter('offset_x').value,
                       self.get_parameter('offset_y').value,
                       self.get_parameter('offset_z').value)
        self.tp_threshold = self.get_parameter('tp_threshold').value
        self.tp_bad_hold = self.get_parameter('tp_bad_hold').value
        self.wheelbase = self.get_parameter('wheelbase').value
        self.publish_hz = max(10.0, float(self.get_parameter('publish_hz').value))
        self.max_extrap_dt = max(0.0, float(self.get_parameter('max_extrap_dt').value))
        self.smooth_tau_pos = max(0.0, float(self.get_parameter('smooth_tau_pos').value))
        self.smooth_tau_yaw = max(0.0, float(self.get_parameter('smooth_tau_yaw').value))
        self.pose_jump_confirm_frames = max(
            1, int(self.get_parameter('pose_jump_confirm_frames').value))

        # ---- 状态 ----
        self.ndt_pose = None          # 最近一次 NDT 位姿 (地图系 PoseWithCovarianceStamped)
        self.ndt_pose_time = None     # 最近一次收到 NDT 回调的时刻 (用于新鲜度看门狗)
        self.ndt_stamp_time = None    # 最近一次 NDT 位姿对应的点云时间戳 (用于延迟补偿外推)
        self.tp = 0.0
        self._tp_bad_since = None
        self.converged = False        # 曾收敛过 → 切换到回喂模式
        self.chassis_speed = 0.0
        self.chassis_gear = 0
        self.chassis_steer = 0.0      # 实际前轮转角 [rad], 运动预测用
        self._motion_hist = deque(maxlen=150)  # ~3s @ 50Hz: (t_ns, signed_v, steer)
        self._last_yaw = None
        self._last_yaw_t = None
        self._yaw_rate = 0.0
        self._pose_fault_until_ns = None
        self._pose_fault_active = False
        self._jump_streak = 0
        self._manual_initial_pose = None
        self._last_save_t = 0.0

        # 沿路线全局重定位状态机 (支持在路线任意位置上电启动, 无需回到起点)
        self._route_candidates = self._build_route_candidates()
        self._search_enabled = bool(
            self.get_parameter('auto_route_search').value and self._route_candidates)
        self._search_phase = 'fast' if self._search_enabled else 'off'
        self._search_idx = 0
        self._search_cand_start = None
        self._search_cand_pose = None
        self._search_cand_tp = None
        self._search_best_tp = -1.0
        self._search_best_pose = None
        self._search_best_cand = None
        self._search_lock_time = None
        self._ndt_ready = False
        self._fast_candidate = self._load_fast_candidate()

        # 50Hz 平滑状态估计 (地图系, 当前时刻)
        self._est_valid = False
        self._est_x = 0.0
        self._est_y = 0.0
        self._est_z = 0.0
        self._est_q = (0.0, 0.0, 0.0, 1.0)
        self._est_yaw = 0.0
        self._est_time = None
        self._corr_x = 0.0
        self._corr_y = 0.0
        self._corr_z = 0.0
        self._corr_yaw = 0.0

        # ---- 订阅 ----
        self.create_subscription(PoseWithCovarianceStamped,
                                 self.get_parameter('ndt_pose_topic').value,
                                 self.ndt_cb, 10)
        self.create_subscription(Float32Stamped, self.get_parameter('tp_topic').value,
                                 self.tp_cb, 10)
        self.create_subscription(ChassisState, '/state', self.state_cb, 10)
        # rviz 2D Pose Estimate 转发
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                                 self.initialpose_cb, 10)

        # ---- 发布 ----
        self.odom_pub = self.create_publisher(Odometry, '/ins/odom', 10)
        self.nav_pub = self.create_publisher(InsNav, '/ins/nav', 10)
        self.ekf_pub = self.create_publisher(
            PoseWithCovarianceStamped, self.get_parameter('ekf_feed_topic').value, 10)
        self.status_marker_pub = self.create_publisher(
            Marker, '/localization/ndt/status_marker', 10)
        self._marker_counter = 0

        # ---- 激活 NDT (is_activated_ 默认 false, 必须调服务) ----
        self.trigger_cli = self.create_client(SetBool, '/localization/ndt/trigger_node_srv')
        # 地图服务就绪前不能激活: NDT 首次请求地图只等1秒, 失败后记下位置且车不动就永远不再请求
        # (map_update_module 的设计缺陷, 2026-11-06 实测踩坑)
        self.map_cli = self.create_client(
            GetDifferentialPointCloudMap, '/map/get_differential_pcd_map')
        self._triggered = False

        self.create_timer(1.0 / self.publish_hz, self.loop)   # 50Hz: /ins/nav /ins/odom
        # ekf 初值/回喂必须显著快于点云帧率(10Hz): NDT 的 SmartPoseBuffer 每来一帧点云
        # 就 pop_old 清掉旧位姿, 10Hz 喂姿会导致 buffer 永远 <2 无法插值 (2026-11-06 实测)
        self.create_timer(0.02, self.feed_loop)  # 50Hz: ekf_pose_with_covariance
        self.get_logger().info(
            'NDT 适配节点已启动 (地图系→路点ENU系 偏移=%.2f,%.2f,%.2f, %.0fHz延迟补偿平滑, '
            '路线任意点搜索=%s/%d候选)'
            % (*self.offset, self.publish_hz,
               '开' if self._search_enabled else '关', len(self._route_candidates)))

    def _build_route_candidates(self):
        """从 waypoints_file 沿路线每隔 route_search_step 采样 (map_x, map_y, yaw) 候选集。"""
        wp_file = os.path.expanduser(str(self.get_parameter('waypoints_file').value or ''))
        if not wp_file or not os.path.isfile(wp_file):
            return []
        try:
            with open(wp_file, 'r') as f:
                data = yaml.safe_load(f) or {}
            wps = data.get('waypoints', [])
            if len(wps) < 2:
                return []
        except Exception as e:
            self.get_logger().warn(f'加载路线文件失败(跳过路线搜索): {e}')
            return []
        step = max(1.0, float(self.get_parameter('route_search_step').value))
        ox, oy, _ = self.offset
        cands = []
        acc = step
        n = len(wps)
        for i in range(n):
            x0, y0 = float(wps[i]['x']), float(wps[i]['y'])
            x1, y1 = float(wps[(i + 1) % n]['x']), float(wps[(i + 1) % n]['y'])
            seg = math.hypot(x1 - x0, y1 - y0)
            if acc >= step:
                yaw = math.atan2(y1 - y0, x1 - x0)
                cands.append((x0 - ox, y0 - oy, yaw))
                acc = 0.0
            acc += seg
        return cands

    def _load_fast_candidate(self):
        """优先读取上次关机前保存的地图系位姿, 否则回退到 vehicle.yaml 的 initial_*。"""
        path = os.path.expanduser(str(self.get_parameter('last_pose_file').value or ''))
        if path and os.path.isfile(path):
            try:
                with open(path, 'r') as f:
                    d = yaml.safe_load(f) or {}
                return (float(d['x']), float(d['y']), math.radians(float(d['yaw_deg'])))
            except Exception:
                pass
        return (
            float(self.get_parameter('initial_x').value),
            float(self.get_parameter('initial_y').value),
            math.radians(float(self.get_parameter('initial_yaw_deg').value)),
        )

    def _save_last_pose(self, x, y, yaw):
        path = os.path.expanduser(str(self.get_parameter('last_pose_file').value or ''))
        if not path:
            return
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if now_s - self._last_save_t < 2.0:
            return
        self._last_save_t = now_s
        try:
            tmp = path + '.tmp'
            with open(tmp, 'w') as f:
                yaml.safe_dump({
                    'x': round(float(x), 3),
                    'y': round(float(y), 3),
                    'yaw_deg': round(math.degrees(yaw), 2),
                }, f)
            os.replace(tmp, path)
        except OSError:
            pass

    def _active_search_candidate(self):
        if self._search_phase == 'fast':
            return self._fast_candidate
        if self._search_phase == 'lock' and self._search_best_cand is not None:
            return self._search_best_cand
        if self._search_phase == 'scan' and self._route_candidates:
            return self._route_candidates[self._search_idx % len(self._route_candidates)]
        return None

    def _advance_route_search(self, now):
        """驱动路线全局重定位状态机 (fast 1s 快锁 → scan 全线扫一遍取最高 TP)。"""
        if self.converged or not self._search_enabled or self._manual_initial_pose is not None:
            return
        if not self._triggered or not self._ndt_ready:
            return
        if self._search_cand_start is None:
            self._search_cand_start = now
            if self._search_phase == 'fast':
                fx, fy, fyaw = self._fast_candidate
                self.get_logger().info(
                    f'[定位NDT] 优先快检初始位姿 地图系({fx:.1f},{fy:.1f}, {math.degrees(fyaw):.0f}°)...')
            return

        elapsed = (now - self._search_cand_start).nanoseconds * 1e-9
        if self._search_phase == 'fast':
            if elapsed >= 1.2:
                self._search_phase = 'scan'
                self._search_idx = 0
                self._search_cand_start = now
                self._search_cand_pose = None
                self._search_cand_tp = None
                self._search_best_tp = -1.0
                self._search_best_pose = None
                self._search_best_cand = None
                self.get_logger().info(
                    f'[定位NDT] 快检未高分锁定(TP={self.tp:.2f}), 启动沿路线全线自动搜寻 '
                    f'({len(self._route_candidates)} 个候选点)...')
        elif self._search_phase == 'lock':
            # 已选出高分候选点, 持续喂姿等待 NDT 收敛并输出正式位姿; 若 3s 仍未收敛则回退重扫
            if elapsed >= 3.0:
                self.get_logger().warn(
                    f'[定位NDT] 候选点锁定超时(TP={self.tp:.2f}), 重新全线扫描...')
                self._search_phase = 'scan'
                self._search_idx = 0
                self._search_cand_start = now
                self._search_cand_pose = None
                self._search_cand_tp = None
                self._search_best_tp = -1.0
                self._search_best_pose = None
                self._search_best_cand = None
        elif self._search_phase == 'scan':
            dwell = max(0.15, float(self.get_parameter('route_search_dwell').value))
            # 事件驱动切点: 必须等到当前候选点真正收到 NDT 的 TP 评估(或超时1.5s兜底)才切下一个点,
            # 彻底避免 NDT 单帧耗时 > dwell 时跳过真实停车点!
            ready_to_advance = (elapsed >= dwell and self._search_cand_tp is not None) or elapsed >= 1.5
            if ready_to_advance:
                self._search_idx += 1
                self._search_cand_start = now
                self._search_cand_pose = None
                self._search_cand_tp = None
                if self._search_idx >= len(self._route_candidates):
                    if self._search_best_pose is not None and self._search_best_tp >= self.tp_threshold:
                        best = self._search_best_pose
                        self.ndt_pose = best
                        self.ndt_pose_time = now
                        self.ndt_stamp_time = now
                        self.tp = self._search_best_tp
                        self._tp_bad_since = None
                        self._jump_streak = 0
                        self._search_lock_time = now
                        self.converged = True
                        self._search_phase = 'done'
                        self._est_valid = False
                        p = best.pose.pose.position
                        yaw_d = math.degrees(quat_to_yaw(best.pose.pose.orientation))
                        self.get_logger().info(
                            f'✅ NDT 沿路线任意点自动定位成功: TP={self._search_best_tp:.2f} '
                            f'路点系pos=({p.x + self.offset[0]:+.2f},{p.y + self.offset[1]:+.2f}) '
                            f'航向={yaw_d:+.1f}°')
                    elif self._search_best_cand is not None and self._search_best_tp >= self.tp_threshold:
                        # 仅收到了高分 TP (例如冷收敛触及 max_iterations 暂未发位姿): 原地喂姿等收敛
                        self._search_phase = 'lock'
                        self._search_cand_start = now
                        self._search_cand_pose = None
                        self._search_cand_tp = None
                        cx, cy, cyaw = self._search_best_cand
                        self.get_logger().info(
                            f'[定位NDT] 选定全线最高分候选点(TP={self._search_best_tp:.2f}) '
                            f'地图系({cx:+.1f},{cy:+.1f},{math.degrees(cyaw):+.0f}°), 原地收敛锁定...')
                    else:
                        self.get_logger().warn(
                            f'[定位NDT] 全线扫描一轮未找到达标位姿(最高TP={self._search_best_tp:.2f}), 重新扫描...',
                            throttle_duration_sec=5)
                        self._search_idx = 0
                        self._search_best_tp = -1.0
                        self._search_best_pose = None
                        self._search_best_cand = None
                elif self._search_idx % 8 == 0:
                    self.get_logger().info(
                        f'[定位NDT] 路线搜寻进度 {self._search_idx}/{len(self._route_candidates)} '
                        f'(当前最高TP={max(0.0, self._search_best_tp):.2f})')

    def _eval_search_sample(self, now, stamp_time):
        """评估当前候选点的快锁/全线最优: 仅凭 TP 即可选出冠军候选点, 不因单帧未发位姿漏掉真位置。"""
        fast_tp = float(self.get_parameter('route_search_fast_tp').value)
        if self._search_phase == 'fast':
            if self._search_cand_pose is None:
                return False
            tp_val = self._search_cand_tp if self._search_cand_tp is not None else self.tp
            if tp_val >= fast_tp:
                msg = self._search_cand_pose
                self.ndt_pose = msg
                self.ndt_pose_time = now
                self.ndt_stamp_time = stamp_time
                self._tp_bad_since = None
                self._jump_streak = 0
                self.converged = True
                self._search_phase = 'done'
                p = msg.pose.pose.position
                self.get_logger().info(
                    f'✅ NDT 快检收敛: TP={tp_val:.2f} '
                    f'路点系({p.x + self.offset[0]:.2f},{p.y + self.offset[1]:.2f})')
                return True
        elif self._search_phase == 'lock':
            if self._search_cand_pose is not None and self.tp >= self.tp_threshold:
                msg = self._search_cand_pose
                self.ndt_pose = msg
                self.ndt_pose_time = now
                self.ndt_stamp_time = stamp_time
                self._tp_bad_since = None
                self._jump_streak = 0
                self._search_lock_time = now
                self.converged = True
                self._search_phase = 'done'
                p = msg.pose.pose.position
                yaw_d = math.degrees(quat_to_yaw(msg.pose.pose.orientation))
                self.get_logger().info(
                    f'✅ NDT 路线任意点收敛锁定: TP={self.tp:.2f} '
                    f'路点系pos=({p.x + self.offset[0]:+.2f},{p.y + self.offset[1]:+.2f}) '
                    f'航向={yaw_d:+.1f}°')
                return True
        elif self._search_phase == 'scan':
            if self._search_cand_tp is not None:
                cand = self._active_search_candidate()
                if self._search_cand_tp > self._search_best_tp:
                    self._search_best_tp = self._search_cand_tp
                    self._search_best_cand = cand
                    self._search_best_pose = self._search_cand_pose
                elif self._search_cand_tp == self._search_best_tp and self._search_cand_pose is not None:
                    self._search_best_pose = self._search_cand_pose
                # 扫到高分真匹配: 有位姿则直接秒锁, 暂未发位姿则切入 lock 原地稳 1 帧拿位姿
                if self._search_cand_tp >= fast_tp:
                    if self._search_cand_pose is not None:
                        msg = self._search_cand_pose
                        self.ndt_pose = msg
                        self.ndt_pose_time = now
                        self.ndt_stamp_time = stamp_time
                        self._tp_bad_since = None
                        self._jump_streak = 0
                        self._search_lock_time = now
                        self.converged = True
                        self._search_phase = 'done'
                        p = msg.pose.pose.position
                        yaw_d = math.degrees(quat_to_yaw(msg.pose.pose.orientation))
                        self.get_logger().info(
                            f'✅ NDT 路线搜寻高分秒锁 (#{self._search_idx}/{len(self._route_candidates)}): '
                            f'TP={self._search_cand_tp:.2f} '
                            f'路点系pos=({p.x + self.offset[0]:+.2f},{p.y + self.offset[1]:+.2f}) '
                            f'航向={yaw_d:+.1f}°')
                        return True
                    elif cand is not None:
                        tp_hit = self._search_cand_tp
                        self._search_best_cand = cand
                        self._search_phase = 'lock'
                        self._search_cand_start = now
                        self._search_cand_pose = None
                        self._search_cand_tp = None
                        cx, cy, cyaw = cand
                        self.get_logger().info(
                            f'[定位NDT] 扫到高分候选点 #{self._search_idx}/{len(self._route_candidates)} '
                            f'(TP={tp_hit:.2f}) 地图系({cx:+.1f},{cy:+.1f}), 原地收敛锁定...')
        return False

    def _signed_speed(self):
        return self.chassis_speed if self.chassis_gear == 1 else (
            -self.chassis_speed if self.chassis_gear == 2 else 0.0)

    def _msg_stamp_time(self, msg, fallback_now):
        st = getattr(getattr(msg, 'header', None), 'stamp', None)
        if st is not None and (getattr(st, 'sec', 0) > 0 or getattr(st, 'nanosec', 0) > 0):
            try:
                return Time.from_msg(st, clock_type=fallback_now.clock_type)
            except Exception:
                pass
        return fallback_now

    def _extrapolate_ndt_to(self, msg, stamp_time, target_time):
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        q0 = (o.x, o.y, o.z, o.w)
        x, y, q, yaw = integrate_motion(
            p.x, p.y, q0,
            stamp_time.nanoseconds, target_time.nanoseconds,
            self._motion_hist, self._signed_speed(), self.chassis_steer,
            self.wheelbase, self.max_extrap_dt,
        )
        return x, y, p.z, q, yaw

    # ---------- 订阅回调 ----------
    def ndt_cb(self, msg: PoseWithCovarianceStamped):
        now = self.get_clock().now()
        stamp_time = self._msg_stamp_time(msg, now)

        # 沿路线自动搜寻阶段: 只评估当前候选点的最新位姿+TP, 不提前误锁到低分局部极小
        if not self.converged and self._search_enabled and self._manual_initial_pose is None:
            settled = self._search_cand_start is not None and \
                (stamp_time - self._search_cand_start).nanoseconds * 1e-9 >= 0.06
            if settled:
                self._search_cand_pose = msg
                if not self._eval_search_sample(now, stamp_time):
                    return
            else:
                return

        # 刚结束全线扫描锁定时, 丢弃扫描末尾候选点仍在途的旧时间戳帧, 避免误触发 status=7 跳变
        if self._search_lock_time is not None and stamp_time < self._search_lock_time:
            return

        if self.converged and self.ndt_pose is not None and self.ndt_pose_time is not None:
            old = self.ndt_pose.pose.pose.position
            new = msg.pose.pose.position
            dt_stamp = (stamp_time - self.ndt_stamp_time).nanoseconds * 1e-9 \
                if self.ndt_stamp_time is not None else -1.0
            dt = dt_stamp if 0.0 < dt_stamp < 2.0 else \
                max((now - self.ndt_pose_time).nanoseconds * 1e-9, 0.0)
            distance = math.hypot(new.x - old.x, new.y - old.y)
            old_yaw = quat_to_yaw(self.ndt_pose.pose.pose.orientation)
            new_yaw = quat_to_yaw(msg.pose.pose.orientation)
            yaw_jump = abs(wrap_angle(new_yaw - old_yaw))
            speed = abs(self.chassis_speed)
            distance_limit = self.get_parameter('max_pose_jump').value + 1.5 * speed * dt
            yaw_rate = speed * math.tan(self.chassis_steer) / self.wheelbase
            yaw_limit = math.radians(self.get_parameter('max_yaw_jump_deg').value) \
                + 1.5 * abs(yaw_rate) * dt
            if distance > distance_limit or yaw_jump > yaw_limit:
                self._jump_streak += 1
                if self._jump_streak < self.pose_jump_confirm_frames:
                    self.get_logger().warn(
                        f'[定位NDT] 丢弃单帧位姿毛刺({self._jump_streak}/{self.pose_jump_confirm_frames}): '
                        f'位置={distance:.2f}m/{distance_limit:.2f}m '
                        f'航向={math.degrees(yaw_jump):.1f}°/{math.degrees(yaw_limit):.1f}°')
                    # 单帧毛刺绝不覆写 self.ndt_pose, 避免污染 feed_loop
                    return
                hold = self.get_parameter('pose_fault_hold').value
                self._pose_fault_until_ns = now.nanoseconds + int(hold * 1e9)
                if not self._pose_fault_active:
                    self.get_logger().error(
                        f'[定位NDT] 连续{self._jump_streak}帧位姿跳变故障: '
                        f'位置={distance:.2f}m/{distance_limit:.2f}m '
                        f'航向={math.degrees(yaw_jump):.1f}°/{math.degrees(yaw_limit):.1f}°, '
                        '发布 status=7 并同步新位姿防止死锁')
                self._pose_fault_active = True
                # 连续多帧确认后同步新位姿并重置平滑器, 避免长期卡死在旧坐标反复触发 status=7
                self._jump_streak = 0
                self.ndt_pose = msg
                self.ndt_pose_time = now
                self.ndt_stamp_time = stamp_time
                self._est_valid = False
                return

        self._jump_streak = 0
        self.ndt_pose = msg
        self.ndt_pose_time = now
        self.ndt_stamp_time = stamp_time

        if not self.converged and self.tp >= self.tp_threshold:
            self.converged = True
            self._manual_initial_pose = None
            p = msg.pose.pose.position
            self.get_logger().info(
                f'✅ NDT 收敛: 地图系({p.x:.2f},{p.y:.2f}) '
                f'→ 路点系({p.x + self.offset[0]:.2f},{p.y + self.offset[1]:.2f}), 切换回喂模式')

        # 将点云时刻的 NDT 观测量外推到当前时刻 now, 更新平滑修正残差
        mx, my, mz, mq, myaw = self._extrapolate_ndt_to(msg, stamp_time, now)
        if not self._est_valid:
            self._est_x, self._est_y, self._est_z = mx, my, mz
            self._est_q = mq
            self._est_yaw = myaw
            self._est_time = now
            self._corr_x = self._corr_y = self._corr_z = self._corr_yaw = 0.0
            self._est_valid = True
        else:
            self._step_estimator(now)
            self._corr_x = mx - self._est_x
            self._corr_y = my - self._est_y
            self._corr_z = mz - self._est_z
            self._corr_yaw = wrap_angle(myaw - self._est_yaw)
            # 同步最新 roll/pitch, 同时保持平滑航向连续不跳变
            self._est_q = rotate_quat_yaw(mq, wrap_angle(self._est_yaw - myaw))

    def _pose_fault(self):
        return self._pose_fault_until_ns is not None \
            and self.get_clock().now().nanoseconds < self._pose_fault_until_ns

    def tp_cb(self, msg):
        now = self.get_clock().now()
        self.tp = msg.data
        self._ndt_ready = True
        if not self.converged and self._search_enabled and self._manual_initial_pose is None:
            if self._search_cand_start is not None and \
                    (now - self._search_cand_start).nanoseconds * 1e-9 >= 0.06:
                self._search_cand_tp = msg.data
                self._eval_search_sample(now, now)
            return
        if msg.data < self.tp_threshold:
            if self._tp_bad_since is None:
                self._tp_bad_since = now
        else:
            self._tp_bad_since = None

    def state_cb(self, msg: ChassisState):
        self.chassis_speed = msg.speed
        self.chassis_gear = msg.gear
        self.chassis_steer = msg.steer_angle
        now_ns = self.get_clock().now().nanoseconds
        self._motion_hist.append((now_ns, self._signed_speed(), self.chassis_steer))

    def initialpose_cb(self, msg: PoseWithCovarianceStamped):
        """rviz 手动初始位姿: 取消自动路线搜索, 重置收敛与估计状态并持续回喂给 NDT"""
        msg.header.frame_id = 'map'
        self._manual_initial_pose = copy.deepcopy(msg)
        self._search_phase = 'off'
        self.converged = False
        self._est_valid = False
        self._pose_fault_until_ns = None
        self._pose_fault_active = False
        self._jump_streak = 0
        self.ekf_pub.publish(msg)
        self.get_logger().warn('收到 rviz 初始位姿, 重置收敛状态并转发给 NDT')

    # ---------- 主循环 ----------
    def _ndt_ok(self):
        """匹配质量判定: 位姿新鲜 + TP 滞回 + 物理运动连续性"""
        if self._pose_fault():
            return False
        if self.ndt_pose is None or self.ndt_pose_time is None:
            return False
        age = (self.get_clock().now() - self.ndt_pose_time).nanoseconds * 1e-9
        # 1.0s: NDT 个别帧满迭代约450ms, 0.5s 阈值会偶发误判掉解 (2026-11-09 实测)
        if age > 1.0:
            return False
        if self._tp_bad_since is not None:
            bad = (self.get_clock().now() - self._tp_bad_since).nanoseconds * 1e-9
            if bad > self.tp_bad_hold:
                return False
        return True

    def _step_estimator(self, now):
        """以 50Hz 推进平滑位姿估计: 自行车模型前向预测 + 残差指数平滑收敛。"""
        if not self._est_valid or self._est_time is None:
            return
        dt_step = (now - self._est_time).nanoseconds * 1e-9
        self._est_time = now
        if dt_step <= 0.0:
            return
        dt_step = min(dt_step, 0.1)

        # NDT 停止更新超过外推上限时停止盲推, 防止纯航位推算漂远
        ndt_age = (now - self.ndt_pose_time).nanoseconds * 1e-9 \
            if self.ndt_pose_time is not None else 1e9
        if ndt_age <= self.max_extrap_dt and not self._pose_fault():
            v = self._signed_speed()
            self._est_x, self._est_y, self._est_yaw, d_yaw = bicycle_step(
                self._est_x, self._est_y, self._est_yaw,
                v, self.chassis_steer, self.wheelbase, dt_step)
            self._est_q = rotate_quat_yaw(self._est_q, d_yaw)

        frac_p = 1.0 if self.smooth_tau_pos <= 1e-3 else (
            1.0 - math.exp(-dt_step / self.smooth_tau_pos))
        frac_y = 1.0 if self.smooth_tau_yaw <= 1e-3 else (
            1.0 - math.exp(-dt_step / self.smooth_tau_yaw))

        self._est_x += frac_p * self._corr_x
        self._est_y += frac_p * self._corr_y
        self._est_z += frac_p * self._corr_z
        self._corr_x *= (1.0 - frac_p)
        self._corr_y *= (1.0 - frac_p)
        self._corr_z *= (1.0 - frac_p)

        step_yaw = frac_y * self._corr_yaw
        self._est_yaw = wrap_angle(self._est_yaw + step_yaw)
        self._est_q = rotate_quat_yaw(self._est_q, step_yaw)
        self._corr_yaw *= (1.0 - frac_y)

    def feed_loop(self):
        """50Hz 发布 ekf 初值/回喂 (地图系, 不加偏移!) — 频率必须远高于点云帧率,
        否则 NDT 的 SmartPoseBuffer 每帧点云 pop_old 后 buffer 永远 <2 无法插值 (2026-11-06 实测)

        行驶时从点云采集时间戳 ndt_stamp_time 沿 (车速+前轮转角) 历史外推到当前时刻,
        补齐 NDT 匹配耗时并保留原始 roll/pitch, 防止初值滞后导致局部极小跳变。"""
        now = self.get_clock().now()
        feed = PoseWithCovarianceStamped()
        feed.header.stamp = now.to_msg()
        feed.header.frame_id = 'map'
        if self.converged and self.ndt_pose is not None:
            feed.pose = copy.deepcopy(self.ndt_pose.pose)
            stamp_t = self.ndt_stamp_time if self.ndt_stamp_time is not None else self.ndt_pose_time
            if stamp_t is not None:
                fx, fy, _fz, fq, _fyaw = self._extrapolate_ndt_to(self.ndt_pose, stamp_t, now)
                feed.pose.pose.position.x = fx
                feed.pose.pose.position.y = fy
                feed.pose.pose.orientation.x = fq[0]
                feed.pose.pose.orientation.y = fq[1]
                feed.pose.pose.orientation.z = fq[2]
                feed.pose.pose.orientation.w = fq[3]
        elif self._manual_initial_pose is not None:
            feed.pose = copy.deepcopy(self._manual_initial_pose.pose)
        elif self._search_enabled and self._active_search_candidate() is not None:
            cx, cy, cyaw = self._active_search_candidate()
            feed.pose.pose.position.x = cx
            feed.pose.pose.position.y = cy
            qx, qy, qz, qw = yaw_to_quat(cyaw)
            feed.pose.pose.orientation.x = qx
            feed.pose.pose.orientation.y = qy
            feed.pose.pose.orientation.z = qz
            feed.pose.pose.orientation.w = qw
            for i in (0, 7, 14, 21, 28, 35):
                feed.pose.covariance[i] = 0.25
        elif self.get_parameter('auto_initial_pose').value:
            yaw = math.radians(self.get_parameter('initial_yaw_deg').value)
            feed.pose.pose.position.x = self.get_parameter('initial_x').value
            feed.pose.pose.position.y = self.get_parameter('initial_y').value
            qx, qy, qz, qw = yaw_to_quat(yaw)
            feed.pose.pose.orientation.x = qx
            feed.pose.pose.orientation.y = qy
            feed.pose.pose.orientation.z = qz
            feed.pose.pose.orientation.w = qw
            for i in (0, 7, 14, 21, 28, 35):
                feed.pose.covariance[i] = 0.25
        else:
            return
        self.ekf_pub.publish(feed)

    def loop(self):
        # 1. 激活 NDT (必须等地图服务也就绪, 见 __init__ 注释)
        if not self._triggered:
            if not self.map_cli.service_is_ready():
                self.get_logger().warn('等待 pcd 地图服务...', throttle_duration_sec=5)
            elif self.trigger_cli.service_is_ready():
                req = SetBool.Request()
                req.data = True
                self.trigger_cli.call_async(req)
                self._triggered = True
                self.get_logger().info('已调用 trigger_node_srv 激活 NDT')
            else:
                self.get_logger().warn('等待 NDT trigger 服务...', throttle_duration_sec=5)

        # 1.5 推进路线任意点自动搜索
        now = self.get_clock().now()
        self._advance_route_search(now)

        # 2. 发布 /ins/odom + /ins/nav
        if not self.converged and self._search_enabled and self._manual_initial_pose is None:
            # 路线全局搜寻期间发 status=1 (ALIGNING), 禁止控制使能, 并在 RViz 显示搜索进度
            self._marker_counter += 1
            if self._marker_counter % 10 == 0:
                self._publish_status_marker(now.to_msg(), 1, 0.0, 0.0, 0.0, 0.0)
            return

        ok = self._ndt_ok()
        if self.ndt_pose is None:
            self.get_logger().warn('[定位NDT] 等待 NDT 位姿输出...', throttle_duration_sec=5)
            return

        if self._est_valid:
            self._step_estimator(now)
            px, py, pz = self._est_x, self._est_y, self._est_z
            qx, qy, qz, qw = self._est_q
            yaw = self._est_yaw
        else:
            p = self.ndt_pose.pose.pose.position
            q = self.ndt_pose.pose.pose.orientation
            px, py, pz = p.x, p.y, p.z
            qx, qy, qz, qw = q.x, q.y, q.z, q.w
            yaw = quat_to_yaw(q)

        # 速度: 底盘车速 (D挡正 R挡负)
        v = self._signed_speed()
        # 偏航角速度: 行驶中用运动学角速度(无差分噪声), 静止时用位姿低通差分
        if abs(v) > 0.05:
            self._yaw_rate = v * math.tan(self.chassis_steer) / self.wheelbase
        elif self._last_yaw is not None:
            dt = (now - self._last_yaw_t).nanoseconds * 1e-9
            if dt > 0.01:
                dyaw = wrap_angle(yaw - self._last_yaw)
                self._yaw_rate = 0.7 * self._yaw_rate + 0.3 * (dyaw / dt)
        self._last_yaw, self._last_yaw_t = yaw, now

        ox, oy, oz = self.offset
        pose_fault = self._pose_fault()
        if self._pose_fault_active and not pose_fault:
            self.get_logger().warn('[定位NDT] 位姿跳变故障保持时间结束, 等待人工确认后重新使能')
            self._pose_fault_active = False
        status = 7 if pose_fault else (5 if ok else 4)

        stamp = now.to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'map'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = px + ox
        odom.pose.pose.position.y = py + oy
        odom.pose.pose.position.z = pz + oz
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = self._yaw_rate

        nav = InsNav()
        nav.header.stamp = stamp
        nav.header.frame_id = 'map'
        nav.latitude = 0.0
        nav.longitude = 0.0
        nav.altitude = pz + oz
        nav.x = px + ox
        nav.y = py + oy
        nav.z = pz + oz
        nav.roll = 0.0
        nav.pitch = 0.0
        nav.yaw = yaw
        nav.speed = abs(v)
        nav.ve = v * math.cos(yaw)
        nav.vn = v * math.sin(yaw)
        nav.vd = 0.0
        nav.yaw_rate = self._yaw_rate
        nav.status = status
        nav.position_type = 50 if ok else 0
        nav.numsv = 0
        nav.aligned = ok
        # 故障状态必须先于跳变位姿到达控制节点
        self.nav_pub.publish(nav)
        self.odom_pub.publish(odom)
        if self.converged and ok:
            self._save_last_pose(px, py, yaw)

        # 5Hz 发布悬浮定位状态文字供 RViz 调试查看
        self._marker_counter += 1
        if self._marker_counter % 10 == 0:
            self._publish_status_marker(stamp, status, px + ox, py + oy, yaw, v)

        # 心跳 (5s一条)
        self.get_logger().info(
            f'[定位NDT] status={status} TP={self.tp:.2f} 路点系pos=({px + ox:+.2f},{py + oy:+.2f}) '
            f'航向={math.degrees(yaw):+.1f}° v={v:.2f}m/s',
            throttle_duration_sec=5)

    def _publish_status_marker(self, stamp, status, x, y, yaw, v):
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = 'base_link'
        m.ns = 'ndt_status'
        m.id = 0
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.x = 0.5
        m.pose.position.y = 0.0
        m.pose.position.z = 2.2
        m.pose.orientation.w = 1.0
        m.scale.z = 0.45
        if status == 1:
            label = f'SEARCH {self._search_idx}/{len(self._route_candidates)}'
            m.color.r, m.color.g, m.color.b, m.color.a = 0.2, 0.85, 1.0, 1.0
            m.text = f'NDT {label} | bestTP={max(0.0, self._search_best_tp):.2f}'
            self.status_marker_pub.publish(m)
            return
        if status == 5:
            label = 'FIXED'
            m.color.r, m.color.g, m.color.b, m.color.a = 0.15, 0.95, 0.25, 1.0
        elif status == 7:
            label = 'JUMP_FAULT'
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.15, 0.15, 1.0
        else:
            label = f'DEGRADED({status})'
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.8, 0.1, 1.0
        m.text = (
            f'NDT {label} | TP={self.tp:.2f} | v={v:.2f}m/s\n'
            f'pos=({x:+.2f},{y:+.2f}) yaw={math.degrees(yaw):+.1f}deg'
        )
        self.status_marker_pub.publish(m)


def main():
    rclpy.init()
    node = NdtAdapter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
