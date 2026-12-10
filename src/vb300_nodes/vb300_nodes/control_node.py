#!/usr/bin/env python3
"""
control_node.py  —  Pure Pursuit 转向 + PID 速度
输入: /ins/odom  /plan/path  /plan/stop  /state
输出: /cmd  (ChassisCmd)

注: /cmd 只是运动意图, 最终下发 CAN 由 can_bridge_ros 的模式门控决定
    (遥控接管/故障/看门狗在 can_bridge_ros 还有第二道防线, 2026-10-30)
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from std_msgs.msg import Bool, Float32
from vb300_interfaces.msg import ChassisCmd, ChassisState, InsNav
from .control_math import (
    distance_to_route,
    limit_steer_rate,
    select_forward_target,
    wrap_angle,
)
import math


class PurePursuitController(Node):
    def __init__(self):
        super().__init__('control_node')

        # ---- 车辆参数 ----
        self.declare_parameter('wheelbase',      1.25)    # 轴距 [m]
        self.declare_parameter('max_steer_angle', 0.55)   # 最大前轮转角 [rad] (机械极限0.5585)
        self.declare_parameter('max_steer_rate',  0.35)   # 指令转角变化率上限 [rad/s]
        self.declare_parameter('max_speed',       1.39)   # 最高车速 m/s (5km/h)
        self.declare_parameter('min_lookahead',   1.5)    # 最小前视距离 [m]
        self.declare_parameter('lookahead_gain',  0.5)    # 速度增益
        # PID 参数
        self.declare_parameter('kp_speed', 10.0)
        self.declare_parameter('ki_speed', 2.0)
        self.declare_parameter('kd_speed', 0.0)

        # ---- 状态 ----
        self.pose = (0.0, 0.0, 0.0)   # x, y, yaw
        self.cur_speed = 0.0
        self.previous_steer_cmd = 0.0
        self._target_xy = None
        self.path = None
        self.stop_flag = False
        self.chassis_state = None
        self.last_odom_time = self.get_clock().now()
        # 定位看门狗: 超过 odom_timeout 秒没收定位→急停
        # 实测园区树荫/楼宇下 GNSS 短时波动 0.3~1.4s, 取 1.5s 区分瞬时波动与真断链
        self.declare_parameter('odom_timeout', 1.5)
        self.odom_timeout = self.get_parameter('odom_timeout').value

        # PID 积分项
        self.speed_error_sum = 0.0
        self.last_error = 0.0
        self._takeover_since = None   # 接管标志消抖计时

        # ---- 自动驾驶开关 ----
        self.engaged = False  # 默认关闭, 需手动发送 /engage

        # ---- 遥控器拨杆联动 (2026-10-30) ----
        # /remote_manual: True=遥控档(人工接管) False=默认档(允许智驾)
        # 默认档 + 安全条件满足 → 自动使能; 遥控档 → 立即退出
        self.declare_parameter('remote_auto_engage', True)
        self.remote_auto_engage = self.get_parameter('remote_auto_engage').value
        self.remote_manual = True   # 失安全: 未收到拨杆状态前按遥控档处理
        self.sw_inhibit = False     # 软件急停抑制: /engage false 置位, 拨杆循环一次解除

        # ---- RTK 固定解门控 (2026-10-30) ----
        # 浮点解位置可能偏数米, 严禁循迹: 使能需 status==5, 行驶中掉解超 rtk_lost_timeout → 急停
        self.declare_parameter('require_rtk_fixed', True)
        self.require_rtk_fixed = self.get_parameter('require_rtk_fixed').value
        self.declare_parameter('rtk_lost_timeout', 3.0)   # [s]
        self.rtk_lost_timeout = self.get_parameter('rtk_lost_timeout').value
        self.nav_status = None      # /ins/nav status: 5=RTK固定
        self._rtk_lost_since = None

        # ---- 使能对齐门控 (2026-11-05) ----
        # 使能时车头方向必须与"规划路径方向"大致一致, 否则纯跟踪会满舵掰向路径。
        # 双保险: planner 索引锁错(路径指向错误方向)或车真的横停在路线上,
        # 两种情况的使能瞬间表现都是满舵冲刺, 在这里一并拦下
        self.declare_parameter('engage_max_heading_deg', 30.0)  # 使能时航向与路径方向允许偏差
        self.declare_parameter('engage_max_dist', 1.2)          # 使能时离路径最大距离 [m]
        self.declare_parameter('engage_stationary_speed', 0.1)  # 使能前低速阈值 [m/s]
        self.declare_parameter('engage_stationary_time', 0.5)   # 使能前静止确认时间 [s]
        self.declare_parameter('engage_target_heading_deg', 30.0)  # 超过该目标点误差进入回线 [deg]
        self.declare_parameter('recovery_max_heading_deg', 45.0)   # 允许低速回线的最大目标点误差 [deg]
        self.declare_parameter('recovery_abort_heading_deg', 60.0) # 回线中误差扩大到此值则停车 [deg]
        self.declare_parameter('recovery_max_dist', 1.5)        # 回线中允许的最大横偏 [m]
        self.declare_parameter('recovery_speed', 0.3)           # 回线最高速度 [m/s]
        self.declare_parameter('recovery_lookahead', 3.0)       # 回线预瞄距离 [m]
        self.declare_parameter('recovery_max_steer_angle', 0.25)# 回线最大前轮转角 [rad]
        self.declare_parameter('recovery_max_steer_rate', 0.15) # 回线转角变化率 [rad/s]
        self.declare_parameter('recovery_exit_heading_deg', 10.0)
        self.declare_parameter('recovery_exit_dist', 0.4)
        self.declare_parameter('recovery_exit_hold', 1.0)       # 满足退出条件需持续的时间 [s]
        self.declare_parameter('recovery_timeout', 8.0)         # 回线最长持续时间 [s]
        self.recovery = False
        self.recovery_since = None
        self.recovery_good_since = None
        self.stationary_since = None

        # ---- 订阅 ----
        self.create_subscription(Odometry, '/ins/odom', self.odom_cb, 10)
        self.create_subscription(Path, '/plan/path', self.path_cb, 10)
        self.create_subscription(Bool, '/plan/stop', self.stop_cb, 10)
        self.create_subscription(ChassisState, '/state', self.state_cb, 10)
        self.create_subscription(Bool, '/engage', self.engage_cb, 10)
        self.create_subscription(Bool, '/remote_manual', self.remote_cb, 10)
        self.create_subscription(InsNav, '/ins/nav', self.nav_cb, 10)
        self.create_subscription(Float32, '/plan/target_speed', self.target_speed_cb, 10)
        self.target_speed = None      # 来自 planner 的路点速度, None=用默认值

        # ---- 发布 ----
        self.cmd_pub = self.create_publisher(ChassisCmd, '/cmd', 10)
        self.create_timer(0.02, self.control_loop)   # 50Hz

        self.get_logger().info('Pure Pursuit 控制器已启动')

    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = (p.x, p.y, p.z)
        siny = 2*(q.w*q.z + q.x*q.y)
        cosy = 1 - 2*(q.y*q.y + q.z*q.z)
        self.pose = (p.x, p.y, math.atan2(siny, cosy))
        self.cur_speed = msg.twist.twist.linear.x
        self.last_odom_time = self.get_clock().now()

    def path_cb(self, msg: Path):
        self.path = msg

    def stop_cb(self, msg: Bool):
        self.stop_flag = msg.data

    def target_speed_cb(self, msg: Float32):
        self.target_speed = msg.data

    def state_cb(self, msg: ChassisState):
        self.chassis_state = msg

    def nav_cb(self, msg: InsNav):
        """/ins/nav: status 5=RTK固定; 掉解计时供急停判断"""
        if msg.status == 5:
            self._rtk_lost_since = None
        elif self._rtk_lost_since is None:
            self._rtk_lost_since = self.get_clock().now()
        if msg.status != self.nav_status:
            names = {0: 'UNINIT', 1: 'ALIGNING', 2: 'SINGLE', 3: 'DGPS',
                     4: 'FLOAT_RTK', 5: 'FIXED_RTK', 6: 'INS_ONLY', 7: 'FAULT'}
            old = names.get(self.nav_status, '?')
            new = names.get(msg.status, '?')
            if msg.status == 5:
                self.get_logger().info(f'[定位] RTK: {old} → {new}')
            else:
                self.get_logger().warn(f'[定位] RTK掉解: {old} → {new} (使能/续驶都要求固定解)')
        self.nav_status = msg.status

    def _rtk_fixed(self):
        return (not self.require_rtk_fixed) or self.nav_status == 5

    def _reset_engagement_state(self):
        self.recovery = False
        self.recovery_since = None
        self.recovery_good_since = None
        self.speed_error_sum = 0.0
        self.last_error = 0.0
        self.previous_steer_cmd = 0.0

    def _start_engage(self, recovery, alpha):
        self._reset_engagement_state()
        self.engaged = True
        self.recovery = recovery
        if recovery:
            self.recovery_since = self.get_clock().now()
        mode = '低速回线' if recovery else '正常循迹'
        self.get_logger().info(
            f'✅ 自动驾驶已启用 ({mode}, 目标点误差{math.degrees(alpha):+.1f}°), PID积分已清零')

    def _target_error(self, lookahead):
        if self.path is None or len(self.path.poses) < 2:
            return None, None
        px, py, yaw = self.pose
        points = [(ps.pose.position.x, ps.pose.position.y) for ps in self.path.poses]
        target = select_forward_target(points, px, py, yaw, lookahead)
        if target is None:
            return None, None
        tx, ty = target
        alpha = wrap_angle(math.atan2(ty - py, tx - px) - yaw)
        return target, alpha

    def _engage_check(self):
        """返回 (允许使能, 是否回线, 目标点误差, 横偏, 拒绝原因)。"""
        if abs(self.cur_speed) > self.get_parameter('engage_stationary_speed').value:
            self.stationary_since = None
            return False, False, None, None, '车速未降到0.1m/s以下'
        if self.stationary_since is None:
            return False, False, None, None, '静止确认中(需持续0.5s)'
        stationary = (self.get_clock().now() - self.stationary_since).nanoseconds * 1e-9
        if stationary < self.get_parameter('engage_stationary_time').value:
            return False, False, None, None, f'静止确认中({stationary:.1f}/0.5s)'

        route_err, dist = self._align_error()
        if route_err is None:
            return False, False, None, None, '无有效路径'
        if abs(math.degrees(route_err)) >= self.get_parameter('engage_max_heading_deg').value \
                or dist >= self.get_parameter('engage_max_dist').value:
            return False, False, None, dist, (
                f'路线方向/横偏不满足(偏{math.degrees(route_err):+.0f}°/离{dist:.1f}m)')

        _, alpha = self._target_error(self.get_parameter('min_lookahead').value)
        if alpha is None:
            return False, False, None, dist, '路径内无车头前向目标点'
        alpha_deg = math.degrees(alpha)
        if abs(alpha_deg) > self.get_parameter('recovery_max_heading_deg').value:
            return False, False, alpha, dist, (
                f'目标点误差{alpha_deg:+.1f}°超过45°, 请人工对准路线')
        recovery = abs(alpha_deg) > self.get_parameter('engage_target_heading_deg').value
        return True, recovery, alpha, dist, ''

    def remote_cb(self, msg: Bool):
        """遥控器拨杆: True=遥控档(人工), False=默认档(智驾)"""
        prev = self.remote_manual
        self.remote_manual = msg.data
        if msg.data:
            if self.engaged:
                self.get_logger().warn('⛔ 拨杆切到遥控档, 自动驾驶退出, 人工接管')
            self.engaged = False
            self._reset_engagement_state()
        if prev and not msg.data:
            # 完成一次 遥控→默认 循环, 解除软件急停抑制
            if self.sw_inhibit:
                self.sw_inhibit = False
                self.get_logger().info('软件急停抑制已解除 (拨杆循环)')

    def engage_cb(self, msg: Bool):
        """/engage 话题: True=启用自动驾驶, False=关闭(并抑制自动使能, 拨杆循环一次解除)"""
        if msg.data and not self.engaged:
            self.sw_inhibit = False
            if self.chassis_state is None:
                self.get_logger().warn('底盘状态未知, 无法启用自动驾驶')
                return
            if not self.chassis_state.motor_ready:
                self.get_logger().warn('电机未就绪, 无法启用自动驾驶')
                return
            if not self._rtk_fixed():
                self.get_logger().warn(f'RTK 未固定 (status={self.nav_status}), 无法启用自动驾驶')
                return
            allowed, recovery, alpha, _, reason = self._engage_check()
            if not allowed:
                self.get_logger().warn(f'重新使能检查未通过: {reason}')
                return
            self._start_engage(recovery, alpha)
        elif not msg.data:
            if self.engaged:
                self.get_logger().info('⛔ 自动驾驶已退出')
            self.engaged = False
            self.sw_inhibit = True
            self._reset_engagement_state()

    def _align_error(self):
        """返回 (航向偏差rad, 离线距离m); 无路径返回 (None, None)。
        距离按路线段计算，跳过pose[0]=车当前位置，避免把前方路点距离误当横偏。"""
        if self.path is None or len(self.path.poses) < 2:
            return None, None
        px, py, yaw = self.pose
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in self.path.poses[1:]]
        if not pts:
            return None, None
        if len(pts) >= 2:
            route_yaw = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
        else:
            route_yaw = math.atan2(pts[0][1] - py, pts[0][0] - px)
        return wrap_angle(route_yaw - yaw), distance_to_route(pts, px, py)

    def control_loop(self):
        """主控制循环 50Hz"""
        cmd = ChassisCmd()
        cmd.gear = 1              # D挡
        cmd.auto_enable = self.engaged  # 自动驾驶模式与engaged状态一致
        cmd.epb_release = True

        px, py, yaw = self.pose

        # ---- 紧急停车 ----
        emergency = False
        odom_elapsed = (self.get_clock().now() - self.last_odom_time).nanoseconds * 1e-9

        if odom_elapsed > self.odom_timeout:
            emergency = True
            self.get_logger().error(f'INS 数据中断 {odom_elapsed:.2f}s!', throttle_duration_sec=1)

        # 定位跳变故障: 立即停车并锁存, 必须拨回遥控档人工确认后重新使能
        if self.engaged and self.nav_status == 7:
            emergency = True
            self.sw_inhibit = True
            self.get_logger().error(
                '定位跳变故障 (status=7), 急停并锁存, 请切遥控档检查定位!',
                throttle_duration_sec=1)

        # ---- RTK 掉解急停: 行驶中(engaged)非固定解持续超 rtk_lost_timeout ----
        if self.engaged and self.require_rtk_fixed and self.nav_status != 5 \
                and self._rtk_lost_since is not None:
            rtk_lost = (self.get_clock().now() - self._rtk_lost_since).nanoseconds * 1e-9
            if rtk_lost > self.rtk_lost_timeout:
                emergency = True
                self.get_logger().error(
                    f'RTK 非固定解 {rtk_lost:.1f}s (status={self.nav_status}), 急停!',
                    throttle_duration_sec=1)

        # ---- 停障: 刹停等待, 障碍清除后自动继续 (不退出 engaged, 不拉EPB) ----
        # 与急停区分: 停障是常规交互(行人经过), 急停只留给定位中断和硬件故障
        if self.stop_flag and self.engaged:
            cmd.steer_angle = 0.0
            self.previous_steer_cmd = 0.0
            if self.recovery:
                self.recovery_since = self.get_clock().now()
                self.recovery_good_since = None
            cmd.throttle_pct = 0.0
            cmd.brake_pct = 100.0         # 全力刹停 (60%实测刹不住会蠕行 2026-07-26)
            cmd.auto_enable = True
            self.cmd_pub.publish(cmd)
            self.get_logger().warn('[控制] 规划请求停车, 制动100% (原因看 planner 日志: 停障 或 终点锁存)',
                                   throttle_duration_sec=5)
            return

        if self.chassis_state is not None:
            # steer_takenover 标志实测语义存疑: 转向执行期间会置位, 但并不影响
            # 底盘执行指令(2026-07 实车多次验证), 且遥控器关机时也会锁存。
            # 因此降级为告警日志, 不作为急停触发 (2026-07-24 实车决定,
            # 真正的人工接管保护依赖: 遥控器掌控 + CAN看门狗 + 停障)。
            if self.engaged and self.chassis_state.steer_takenover:
                self.get_logger().warn('EPS人工干预标志置位 (已降级为提示)',
                                       throttle_duration_sec=10)
            if self.chassis_state.ehb_fault_level > 0:
                emergency = True
                self.get_logger().error(f'EHB故障 等级{self.chassis_state.ehb_fault_level}', throttle_duration_sec=1)
            if self.chassis_state.eps_fault:
                emergency = True
                self.get_logger().error('EPS转向故障!', throttle_duration_sec=1)
            # 铅酸电池不支持SOC/温度检测，跳过电池检查
            # if self.chassis_state.battery_soc < 5.0:
            #     emergency = True
            #     self.get_logger().error(f'电量过低 {self.chassis_state.battery_soc:.0f}%!', throttle_duration_sec=1)
            # if self.chassis_state.battery_temp > 70.0:
            #     emergency = True
            #     self.get_logger().error(f'电池过热 {self.chassis_state.battery_temp:.0f}°C!', throttle_duration_sec=1)

        if emergency:
            self.engaged = False
            self._reset_engagement_state()
            cmd.steer_angle = 0.0
            cmd.throttle_pct = 0.0
            cmd.brake_pct = 100.0
            cmd.epb_release = False
            cmd.auto_enable = False
            self.cmd_pub.publish(cmd)
            return

        if abs(self.cur_speed) <= self.get_parameter('engage_stationary_speed').value:
            if self.stationary_since is None:
                self.stationary_since = self.get_clock().now()
        else:
            self.stationary_since = None

        allowed, recovery, engage_alpha, engage_dist, engage_reason = (False, False, None, None, '')
        if not self.engaged:
            allowed, recovery, engage_alpha, engage_dist, engage_reason = self._engage_check()

        # ---- 未启用自动驾驶 → 上电自举序列 ----
        # 底盘联锁: EPB释放需自动模式(实测), 电机就绪需EPB释放, engage需电机就绪
        # 因此未使能时也保持自动模式+N档+零油门, 让EPB自动释放完成就绪
        basic_ready = (not self.engaged and self.remote_auto_engage
                       and not self.remote_manual and not self.sw_inhibit
                       and self.chassis_state is not None
                       and self.chassis_state.motor_ready
                       and not self.chassis_state.eps_fault
                       and self.chassis_state.ehb_fault_level == 0
                       and odom_elapsed <= self.odom_timeout
                       and self._rtk_fixed())
        if basic_ready and allowed:
            self._start_engage(recovery, engage_alpha)
        elif basic_ready and engage_reason:
            self.get_logger().warn(
                f'[控制] 重新使能检查未通过: {engage_reason}',
                throttle_duration_sec=5)

        if not self.engaged:
            self._reset_engagement_state()
            cmd.steer_angle = 0.0
            cmd.throttle_pct = 0.0
            cmd.brake_pct = 0.0
            cmd.gear = 0              # N档, 不会动
            # 遥控档时彻底交出控制权 (不发自动模式), 默认档保持自举
            cmd.auto_enable = not self.remote_manual
            cmd.epb_release = True
            self.cmd_pub.publish(cmd)
            # 未使能心跳 (5s一条): 现场排查"为什么不走"先看这条, 缺哪个条件一目了然
            reason = []
            if self.remote_manual:
                reason.append('拨杆=遥控档')
            if self.sw_inhibit:
                reason.append('软件急停抑制(拨杆循环一次解除)')
            if self.chassis_state is None:
                reason.append('底盘状态未知')
            elif not self.chassis_state.motor_ready:
                reason.append('电机未就绪')
            if not self._rtk_fixed():
                reason.append(f'RTK未固定(status={self.nav_status})')
            if odom_elapsed > self.odom_timeout:
                reason.append(f'定位中断{odom_elapsed:.1f}s')
            if self.path is None or len(self.path.poses) < 2:
                reason.append('无路径')
            elif engage_reason:
                reason.append(engage_reason)
            self.get_logger().info(
                f'[控制] 未使能: {"; ".join(reason) if reason else "条件满足,等待使能"} '
                f'v={self.cur_speed:.2f}m/s',
                throttle_duration_sec=5)
            return

        # ---- 正常控制 ----
        if self.path is None or len(self.path.poses) < 2:
            # 没有路径 → 停车
            cmd.steer_angle = 0.0
            self.previous_steer_cmd = 0.0
            cmd.throttle_pct = 0.0
            cmd.brake_pct = 10.0
            self.cmd_pub.publish(cmd)
            return

        # --- Pure Pursuit 转向: 回线参数只在 recovery 状态生效 ---
        wb = self.get_parameter('wheelbase').value
        recovery_active = self.recovery
        if recovery_active:
            Ld = self.get_parameter('recovery_lookahead').value
            max_st = self.get_parameter('recovery_max_steer_angle').value
            max_rate = self.get_parameter('recovery_max_steer_rate').value
        else:
            Ld = self.get_parameter('min_lookahead').value \
                + self.get_parameter('lookahead_gain').value * self.cur_speed
            max_st = self.get_parameter('max_steer_angle').value
            max_rate = self.get_parameter('max_steer_rate').value

        target, alpha = self._target_error(Ld)
        self._target_xy = target
        if target is None:
            self.engaged = False
            self.sw_inhibit = True
            self._reset_engagement_state()
            cmd.steer_angle = 0.0
            cmd.throttle_pct = 0.0
            cmd.brake_pct = 100.0
            cmd.epb_release = False
            cmd.auto_enable = False
            self.cmd_pub.publish(cmd)
            self.get_logger().error(
                '[控制] 路径内无车头前向目标点, 制动并锁存, 请重新规划或人工接管',
                throttle_duration_sec=2)
            return

        self._alpha_deg = math.degrees(alpha)
        recovery_dist = None
        if recovery_active:
            _, recovery_dist = self._align_error()
            now = self.get_clock().now()
            elapsed = (now - self.recovery_since).nanoseconds * 1e-9
            abort_reason = ''
            if abs(self._alpha_deg) > self.get_parameter('recovery_abort_heading_deg').value:
                abort_reason = f'目标点误差扩大到{self._alpha_deg:+.1f}°'
            elif recovery_dist is None or recovery_dist > self.get_parameter('recovery_max_dist').value:
                abort_reason = f'横偏超过1.5m ({recovery_dist})'
            elif elapsed > self.get_parameter('recovery_timeout').value:
                abort_reason = f'回线{elapsed:.1f}s未收敛'

            if abort_reason:
                self.engaged = False
                self.sw_inhibit = True
                self._reset_engagement_state()
                cmd.steer_angle = 0.0
                cmd.throttle_pct = 0.0
                cmd.brake_pct = 100.0
                cmd.epb_release = False
                cmd.auto_enable = False
                self.cmd_pub.publish(cmd)
                self.get_logger().error(
                    f'[控制] 低速回线失败: {abort_reason}, 制动并锁存, 请人工接管',
                    throttle_duration_sec=2)
                return

            if abs(self._alpha_deg) < self.get_parameter('recovery_exit_heading_deg').value \
                    and recovery_dist < self.get_parameter('recovery_exit_dist').value:
                if self.recovery_good_since is None:
                    self.recovery_good_since = now
                good_time = (now - self.recovery_good_since).nanoseconds * 1e-9
                if good_time >= self.get_parameter('recovery_exit_hold').value:
                    self.recovery = False
                    self.recovery_since = None
                    self.recovery_good_since = None
                    self.speed_error_sum = 0.0
                    self.last_error = 0.0
                    self.get_logger().info('[控制] 低速回线完成, 下一周期恢复正常循迹')
            else:
                self.recovery_good_since = None

        steer = math.atan2(2.0 * wb * math.sin(alpha), Ld)
        steer = max(-max_st, min(max_st, steer))
        cmd.steer_angle = limit_steer_rate(steer, self.previous_steer_cmd, max_rate)
        self.previous_steer_cmd = cmd.steer_angle

        # --- PID 速度控制 ---
        # 目标速度: 优先用 planner 下发的路点速度 (含终点0), 否则默认0.5
        # max_speed 硬上限: 无论路点写多大, 都不超过该值 (2026-10-30 实车限速)
        target_speed = self.target_speed if self.target_speed is not None else 0.5
        target_speed = min(target_speed, self.get_parameter('max_speed').value)
        if recovery_active:
            target_speed = min(target_speed, self.get_parameter('recovery_speed').value)
        vel_err = target_speed - self.cur_speed

        kp = self.get_parameter('kp_speed').value
        ki = self.get_parameter('ki_speed').value
        self.speed_error_sum += vel_err * 0.02   # dt=20ms
        self.speed_error_sum = max(-10, min(10, self.speed_error_sum))

        throttle = kp * vel_err + ki * self.speed_error_sum
        throttle = max(0.0, min(80.0, throttle))  # 最大80%油门

        cmd.throttle_pct = float(throttle)
        cmd.brake_pct = 0.0

        # 减速制动
        if vel_err < -0.3:
            brake = min(abs(vel_err) * 30, 100.0)
            cmd.brake_pct = float(brake)
            cmd.throttle_pct = 0.0
            self.get_logger().info(
                f'[控制] 超速减速制动: v={self.cur_speed:.2f} 目标={target_speed:.2f} 制动={brake:.0f}%',
                throttle_duration_sec=2)

        cmd.auto_enable = self.engaged
        self.cmd_pub.publish(cmd)

        # 循迹状态周期日志 (2s一条): 现场排查"为什么制动/为什么不走/为什么偏航"看这条
        recovery_log = f' 横偏={recovery_dist:.2f}m' if recovery_active else ''
        self.get_logger().info(
            f'[控制] 模式={"回线" if recovery_active else "循迹"} '
            f'v={self.cur_speed:.2f}m/s 目标={target_speed:.2f} '
            f'油门={cmd.throttle_pct:.0f}% 制动={cmd.brake_pct:.0f}% '
            f'转向={cmd.steer_angle:+.3f}rad 航向误差={self._alpha_deg:+.1f}° '
            f'目标点={self._target_xy} 预瞄={Ld:.1f}m{recovery_log} '
            f'RTK={self.nav_status} 定位延迟={odom_elapsed:.2f}s',
            throttle_duration_sec=2)


def main():
    rclpy.init()
    node = PurePursuitController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
