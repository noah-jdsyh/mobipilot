"""车端远程驾驶桥：MQTT ⇄ ROS 2。

对接平台《通用底盘远程操作接口文档》(cabr/mobipilot/{设备ID}/ 前缀, 明文 MQTT, JSON):
  下行 cabr/mobipilot/{id}/cmd/move       {linear,-100~100; angular,-480~480 方向盘角度; gear,P/D/R=0/1/2; stamp}
  上行 cabr/mobipilot/{id}/state/location {x,y,z,stamp[,latitude,longitude,speed,heading]} 2s/次, QoS0
  上行 cabr/mobipilot/{id}/state/vehicle  {stamp,speed,steer_deg,gear,x,y,lat,lon,...} 2Hz/次, QoS0
  下行 cabr/mobipilot/{id}/cmd/video      视频推流控制 (暂只记录, 不实现推流)

linear 为速度比例(100 = max_speed), 行驶方向由 gear 决定; angular 是方向盘角度,
按 steer_ratio 折算前轮转角后下发。本节点把下行指令映射为 /cmd_remote (ChassisCmd),
由 can_bridge_ros 优先于 /cmd 下发; 上行从 /state、/ins/nav、/ins/odom 取值。安全逻辑:
  - 0.8s 无新指令 → 制动(满刹、零油门), 不切空挡;
  - 拨杆在遥控档 → 让出控制(can_bridge 的 REMOTE 优先);
  - control_node 正在自动驾驶(auto_enable=True 且 gear≠0) → 让出控制, 不与之抢总线;
  - EPS/EHB 故障、电机未就绪 → 制动。
"""

import json
import math
import threading
import time

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from vb300_interfaces.msg import ChassisCmd, ChassisState, InsNav

from vb300_nodes.mqtt_client import MqttClient


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def map_steer(angular_deg, steer_ratio, max_tire_rad):
    """方向盘角度(°) → 前轮转角(rad), 按 can_bridge 的 steer_ratio 换算并限幅。"""
    if not math.isfinite(angular_deg) or steer_ratio <= 0:
        return 0.0
    tire_rad = math.radians(angular_deg / steer_ratio)
    return clamp(tire_rad, -max_tire_rad, max_tire_rad)


def speed_loop(v_abs, target, kp, kff, brake_kp, max_throttle):
    """速度环: 返回 (throttle_pct, brake_pct)。v_abs/target 均为标量速度。"""
    err = target - v_abs
    if target <= 1e-3:
        throttle = 0.0
        brake = 100.0 if v_abs < 0.15 else clamp(brake_kp * v_abs, 20.0, 100.0)
        return throttle, brake
    if err > 0.05:
        return clamp(kff * target + kp * err, 0.0, max_throttle), 0.0
    if err < -0.08:
        return 0.0, clamp(brake_kp * (-err), 10.0, 100.0)
    return 0.0, 0.0


class RemoteDriveNode(Node):
    def __init__(self):
        super().__init__('remote_drive_node')

        # ---- 参数 ----
        self.broker_host = self.declare_parameter('broker_host', '127.0.0.1').value
        self.broker_port = self.declare_parameter('broker_port', 1883).value
        self.device_id = self.declare_parameter('device_id', 'mobipilot001').value
        self.topic_prefix = self.declare_parameter('topic_prefix', 'cabr/mobipilot').value
        self.keepalive = self.declare_parameter('keepalive', 30).value

        self.cmd_timeout = self.declare_parameter('cmd_timeout', 0.8).value
        self.cmd_hz = self.declare_parameter('cmd_hz', 50.0).value
        self.status_hz = self.declare_parameter('status_hz', 2.0).value
        self.location_hz = self.declare_parameter('location_hz', 0.5).value

        self.steer_ratio = self.declare_parameter('steer_ratio', 24.375).value
        self.max_tire_rad = self.declare_parameter('max_tire_rad', 0.55).value
        self.max_steer_rate = self.declare_parameter('max_steer_rate', 1.0).value
        self.max_speed = self.declare_parameter('max_speed', 1.0).value
        self.max_throttle = self.declare_parameter('max_throttle', 50.0).value
        self.speed_kp = self.declare_parameter('speed_kp', 8.0).value
        self.speed_kff = self.declare_parameter('speed_kff', 10.0).value
        self.brake_kp = self.declare_parameter('brake_kp', 80.0).value
        self.gear_shift_speed = self.declare_parameter('gear_shift_speed', 0.2).value
        self.auto_cmd_timeout = self.declare_parameter('auto_cmd_timeout', 0.5).value

        # ---- 状态缓存 ----
        self._lock = threading.Lock()
        self.state = None
        self.chassis_mode = ''
        self.remote_manual = False
        self.ins_nav = None
        self.odom = None
        self.move_cmd = None
        self.move_stamp = 0.0
        self._auto_cmd = None
        self._auto_cmd_stamp = 0.0
        self._prev_steer = 0.0
        self._mode = 'idle'

        # ---- ROS 接口 ----
        self.state_sub = self.create_subscription(ChassisState, '/state', self._on_state, 10)
        self.mode_sub = self.create_subscription(String, '/chassis_mode', self._on_mode, 10)
        self.manual_sub = self.create_subscription(Bool, '/remote_manual', self._on_manual, 10)
        self.nav_sub = self.create_subscription(InsNav, '/ins/nav', self._on_nav, 10)
        self.odom_sub = self.create_subscription(Odometry, '/ins/odom', self._on_odom, 10)
        # 只用于判断 control_node 是否正在自动驾驶，不转发
        self.auto_sub = self.create_subscription(ChassisCmd, '/cmd', self._on_auto_cmd, 10)
        self.cmd_pub = self.create_publisher(ChassisCmd, '/cmd_remote', 10)

        # ---- MQTT ----
        base = f'{self.topic_prefix}/{self.device_id}'
        self.topic_cmd = f'{base}/cmd/move'
        self.topic_video = f'{base}/cmd/video'
        self.topic_location = f'{base}/state/location'   # 接口文档 3.1: 定位上报
        self.topic_status = f'{base}/state/vehicle'      # 平台订阅的整包状态
        self._video_cmd = None
        self._last_cmd_stamp = None
        self.mqtt = MqttClient(
            self.broker_host, self.broker_port,
            client_id=f'vb300-{self.device_id}',
            keepalive=self.keepalive,
            on_message=self._on_mqtt,
        )
        self.mqtt.subscribe(self.topic_cmd, qos=1)
        self.mqtt.subscribe(self.topic_video, qos=1)
        self.mqtt.start()

        self.create_timer(1.0 / self.cmd_hz, self._control_step)
        self.create_timer(1.0 / self.status_hz, self._publish_status)
        self.create_timer(1.0 / self.location_hz, self._publish_location)

        self.get_logger().info(
            f'远程驾驶桥已启动: broker={self.broker_host}:{self.broker_port} '
            f'cmd={self.topic_cmd} video={self.topic_video} '
            f'定位={self.topic_location} 状态={self.topic_status}')

    # ------------------------- 回调 -------------------------
    def _on_state(self, msg):
        self.state = msg

    def _on_mode(self, msg):
        self.chassis_mode = msg.data

    def _on_manual(self, msg):
        self.remote_manual = bool(msg.data)

    def _on_nav(self, msg):
        self.ins_nav = msg

    def _on_odom(self, msg):
        self.odom = msg

    def _on_auto_cmd(self, msg):
        self._auto_cmd = msg
        self._auto_cmd_stamp = time.monotonic()

    def _on_mqtt(self, topic, payload, qos):
        if topic == self.topic_video:
            # 视频推流暂未实现, 只记录, 不改变车辆状态
            self._video_cmd = payload.decode('utf-8', 'replace')[:200]
            self.get_logger().info(f'收到 cmd/video (暂不实现推流): {self._video_cmd}')
            return
        if topic != self.topic_cmd:
            return
        try:
            data = json.loads(payload.decode('utf-8'))
        except (ValueError, UnicodeDecodeError) as e:
            self.get_logger().warn(f'下行指令解析失败: {e}')
            return
        try:
            linear = float(data.get('linear', 0.0))
            angular = float(data.get('angular', 0.0))
            gear = int(data.get('gear', 0))
            stamp = float(data.get('stamp', 0.0))
        except (TypeError, ValueError):
            self.get_logger().warn(f'下行指令字段非法: {data}')
            return
        linear = clamp(linear, -100.0, 100.0)
        angular = clamp(angular, -480.0, 480.0)
        gear = gear if gear in (0, 1, 2) else 0
        # 接口文档: linear 正=前进, 负=后退; gear 0/1/2 = P/D/R. 两者取并集定方向
        gear_eff = 0 if gear == 0 else (2 if (gear == 2 or linear < 0) else 1)
        with self._lock:
            # 弱网乱序/重发: 时间戳不新于上一条则丢弃(平台每次下发都带 stamp)
            if stamp > 0.0 and self._last_cmd_stamp is not None and stamp <= self._last_cmd_stamp:
                return
            if stamp > 0.0:
                self._last_cmd_stamp = stamp
            self.move_cmd = {'linear': abs(linear), 'angular': angular, 'gear': gear_eff}
            self.move_stamp = time.monotonic()
        self.get_logger().info(
            f'收到 cmd/move: linear={linear:.0f} angular={angular:.0f} gear={gear}→{gear_eff}',
            throttle_duration_sec=2)

    # ------------------------- 控制 -------------------------
    def _auto_engaged(self):
        if self._auto_cmd is None:
            return False
        if time.monotonic() - self._auto_cmd_stamp > self.auto_cmd_timeout:
            return False
        return bool(self._auto_cmd.auto_enable) and int(self._auto_cmd.gear) != 0

    def _stop_cmd(self, keep_gear=None, park=False):
        cmd = ChassisCmd()
        cmd.gear = 0 if park else (keep_gear if keep_gear is not None else 1)
        cmd.steer_angle = self._prev_steer
        cmd.throttle_pct = 0.0
        cmd.brake_pct = 100.0
        cmd.auto_enable = not park
        cmd.epb_release = not park
        return cmd

    def _control_step(self):
        now = time.monotonic()
        with self._lock:
            move = dict(self.move_cmd) if self.move_cmd else None
            age = now - self.move_stamp if self.move_cmd else None

        st = self.state
        # 1) 拨杆遥控档: can_bridge 的 REMOTE 已阻止 CAN 执行, 这里让出, 不抢 /cmd
        if self.remote_manual:
            self._set_mode('blocked_joystick')
            return
        # 2) control_node 正在自动驾驶: 让出, 避免两路指令打架
        if self._auto_engaged():
            self._set_mode('blocked_auto')
            return
        if self.chassis_mode == 'ESTOP':
            self._set_mode('estop')
            return

        # 3) 无指令: 从未收到过或超时已超过释放窗口 → 让出(不发 /cmd_remote, 避免抢占底盘)
        if move is None:
            self._set_mode('idle')
            return
        if age is not None and age > max(self.cmd_timeout * 6.0, 5.0):
            self._set_mode('idle')
            with self._lock:
                self.move_cmd = None
                self._last_cmd_stamp = None
            return

        # 4) 远程驾驶会话活跃期内出现底盘故障/未就绪: 制动
        if st is not None and (st.eps_fault or st.ehb_fault_level > 0 or not st.motor_ready):
            self._set_mode('fault')
            self.cmd_pub.publish(self._stop_cmd(keep_gear=st.gear if st.gear != 0 else 1))
            return

        # 5) 收到过指令但看门狗超时 → 制动, 不切空挡
        if age is None or age > self.cmd_timeout:
            self._set_mode('timeout')
            gear = st.gear if st is not None and st.gear != 0 else 1
            self.cmd_pub.publish(self._stop_cmd(keep_gear=gear))
            return

        # 5) 正常遥控
        st = self.state
        v_abs = abs(st.speed) if st is not None else 0.0
        gear = move['gear']

        if gear == 0:
            # 行驶中收到 P: 先按原挡位制动, 停稳后再切 N + 拉 EPB
            if st is not None and v_abs > self.gear_shift_speed:
                self._set_mode('parking')
                self.cmd_pub.publish(self._stop_cmd(keep_gear=st.gear if st.gear else 1))
                return
            self._set_mode('park')
            self.cmd_pub.publish(self._stop_cmd(park=True))
            return

        # 行驶中禁止换向/换挡
        if st is not None and st.gear != 0 and st.gear != gear and v_abs > self.gear_shift_speed:
            self._set_mode('blocked_shift')
            self.cmd_pub.publish(self._stop_cmd(keep_gear=st.gear))
            return

        target = abs(move['linear']) / 100.0 * self.max_speed
        # linear 为 0 时按 target=0 处理, 速度环自然制动
        throttle, brake = speed_loop(v_abs, target, self.speed_kp, self.speed_kff,
                                     self.brake_kp, self.max_throttle)
        steer = map_steer(move['angular'], self.steer_ratio, self.max_tire_rad)
        dt = 1.0 / max(self.cmd_hz, 1.0)
        max_delta = self.max_steer_rate * dt
        steer = clamp(steer, self._prev_steer - max_delta, self._prev_steer + max_delta)
        self._prev_steer = steer

        cmd = ChassisCmd()
        cmd.gear = gear
        cmd.steer_angle = float(steer)
        cmd.throttle_pct = float(throttle)
        cmd.brake_pct = float(brake)
        cmd.auto_enable = True
        cmd.epb_release = True
        cmd.reversing_light = gear == 2
        cmd.braking_light = brake > 5.0
        self.cmd_pub.publish(cmd)
        self._set_mode('remote')

    def _set_mode(self, mode):
        if mode != self._mode:
            self.get_logger().info(f'远程驾驶状态: {self._mode} → {mode}')
            self._mode = mode

    # ------------------------- 上行 -------------------------
    def _pose(self):
        """当前位姿: 优先 RTK 对齐后的 /ins/nav, 退化到 /ins/odom。"""
        nav = self.ins_nav
        odom = self.odom
        if nav is not None and nav.aligned:
            return {
                'x': float(nav.x), 'y': float(nav.y), 'z': float(nav.z),
                'latitude': float(nav.latitude), 'longitude': float(nav.longitude),
                'heading': float(nav.yaw),
                'gps_status': int(nav.status), 'satellites': int(nav.numsv),
            }
        if odom is not None:
            p = odom.pose.pose.position
            q = odom.pose.pose.orientation
            heading = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                 1 - 2 * (q.y * q.y + q.z * q.z))
            return {
                'x': float(p.x), 'y': float(p.y), 'z': float(p.z),
                'latitude': 0.0, 'longitude': 0.0, 'heading': heading,
                'gps_status': 0, 'satellites': 0,
            }
        return {
            'x': 0.0, 'y': 0.0, 'z': 0.0,
            'latitude': 0.0, 'longitude': 0.0, 'heading': 0.0,
            'gps_status': 0, 'satellites': 0,
        }

    def _publish_location(self):
        """接口文档 3.1: cabr/mobipilot/{id}/state/location, 2s/次, QoS0。"""
        pose = self._pose()
        st = self.state
        payload = {
            'x': round(pose['x'], 3),
            'y': round(pose['y'], 3),
            'z': round(pose['z'], 3),
            'stamp': time.time(),
            # 文档表格里的附加字段: 局部坐标系未约定原点时平台可先用经纬度
            'latitude': round(pose['latitude'], 8),
            'longitude': round(pose['longitude'], 8),
            'heading': round(pose['heading'], 4),
            'speed': round(float(st.speed), 3) if st is not None else 0.0,
        }
        self.mqtt.publish(self.topic_location, json.dumps(payload, ensure_ascii=False), qos=0)

    def _publish_status(self):
        st = self.state
        pose = self._pose()
        px, py, pz = pose['x'], pose['y'], pose['z']
        lat, lon, heading = pose['latitude'], pose['longitude'], pose['heading']
        gps_status, sats = pose['gps_status'], pose['satellites']

        payload = {
            'stamp': time.time(),
            'mode': self._mode,                 # remote/timeout/park/fault/blocked_* ...
            'speed': round(float(st.speed), 3) if st is not None else 0.0,
            'steer_deg': round(math.degrees(st.steer_angle), 2) if st is not None else 0.0,
            'steer_cmd_deg': round(math.degrees(self._prev_steer), 2),
            'gear': int(st.gear) if st is not None else 0,
            'brake_pct': round(float(st.brake_pressure), 1) if st is not None else 0.0,
            'auto_active': bool(st.auto_active) if st is not None else False,
            'chassis_mode': self.chassis_mode,
            'remote_manual': self.remote_manual,
            'battery_soc': round(float(st.battery_soc), 1) if st is not None else 0.0,
            'x': round(px, 3), 'y': round(py, 3), 'z': round(pz, 3),
            'lat': round(lat, 8), 'lon': round(lon, 8), 'heading': round(heading, 4),
            'gps_status': gps_status, 'satellites': sats,
            'faults': {
                'eps': bool(st.eps_fault) if st is not None else True,
                'ehb_level': int(st.ehb_fault_level) if st is not None else 0,
                'steer_takenover': bool(st.steer_takenover) if st is not None else False,
                'motor_ready': bool(st.motor_ready) if st is not None else False,
            },
            'video_cmd': self._video_cmd,
        }
        self.mqtt.publish(self.topic_status, json.dumps(payload, ensure_ascii=False), qos=0)

    def destroy_node(self):
        try:
            self.mqtt.stop()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RemoteDriveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
