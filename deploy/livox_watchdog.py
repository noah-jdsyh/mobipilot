#!/usr/bin/env python3
"""Livox 单驱动健康看门狗.

Fast DDS 死锁时 livox_ros_driver2 进程仍然存活, launch 的 respawn 不会触发.
本节点按点云接收时间检测假死: 先请求退出自驾, 再重启驱动进程.
"""

import os
import signal
import time
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool

TOPICS = (
    '/livox/lidar_192_168_1_33',
    '/livox/lidar_192_168_1_34',
)
DRIVER_EXE = ('/home/nvidia/vb300_ws/install/livox_ros_driver2/lib/'
              'livox_ros_driver2/livox_ros_driver2_node')
STARTUP_GRACE = 25.0
RESTART_GRACE = 15.0
DATA_TIMEOUT = 1.5
COOLDOWN = 10.0
RESTART_WINDOW = 600.0
MAX_RESTARTS = 3


class LivoxWatchdog(Node):
    def __init__(self):
        super().__init__('livox_watchdog')
        self.last_seen = {topic: 0.0 for topic in TOPICS}
        self.started_at = time.monotonic()
        self.grace_until = self.started_at + STARTUP_GRACE
        self.next_action_at = 0.0
        self.restart_times = deque()
        self.pending_kills = {}
        self.last_limit_log_at = 0.0
        self.ever_seen = set()
        self.armed = False
        self.last_wait_log_at = 0.0

        self.stop_pub = self.create_publisher(Bool, '/engage', 10)
        for topic in TOPICS:
            self.create_subscription(
                PointCloud2,
                topic,
                lambda _msg, t=topic: self.cloud_cb(t),
                qos_profile_sensor_data,
            )
        self.create_timer(0.5, self.check)
        self.get_logger().info(
            f'Livox 看门狗已启动: 超时={DATA_TIMEOUT}s, '
            f'启动宽限={STARTUP_GRACE}s, 最多{MAX_RESTARTS}次/10min')

    def cloud_cb(self, topic):
        self.last_seen[topic] = time.monotonic()
        self.ever_seen.add(topic)
        if not self.armed and all(item in self.ever_seen for item in TOPICS):
            self.armed = True
            self.get_logger().info('两路 Livox 点云均已确认, 看门狗进入监控状态')

    @staticmethod
    def _driver_pids():
        pids = []
        for entry in os.scandir('/proc'):
            if not entry.name.isdigit():
                continue
            try:
                exe = os.readlink(f'/proc/{entry.name}/exe')
            except OSError:
                continue
            if exe == DRIVER_EXE:
                pids.append(int(entry.name))
        return pids

    def _finish_pending_kills(self, now):
        for pid, kill_at in list(self.pending_kills.items()):
            if now < kill_at:
                continue
            try:
                os.kill(pid, signal.SIGKILL)
                self.get_logger().error(f'Livox 驱动 {pid} 未响应 SIGTERM, 已强制结束')
            except ProcessLookupError:
                pass
            except PermissionError as exc:
                self.get_logger().error(f'无法结束 Livox 驱动 {pid}: {exc}')
            self.pending_kills.pop(pid, None)

    def _restart_driver(self, now):
        self.armed = False
        self.ever_seen.clear()
        self.last_seen = {topic: 0.0 for topic in TOPICS}
        pids = self._driver_pids()
        if not pids:
            self.get_logger().error('Livox 驱动无数据且进程不存在, 等待 launch respawn')
            self.grace_until = now + RESTART_GRACE
            return
        for pid in pids:
            try:
                os.kill(pid, signal.SIGTERM)
                self.pending_kills[pid] = now + 2.0
                self.get_logger().error(f'Livox 驱动 {pid} 无点云, 已请求重启')
            except ProcessLookupError:
                pass
            except PermissionError as exc:
                self.get_logger().error(f'无法重启 Livox 驱动 {pid}: {exc}')
        self.grace_until = now + RESTART_GRACE

    def check(self):
        now = time.monotonic()
        self._finish_pending_kills(now)
        if now < self.grace_until:
            return
        if not self.armed:
            if now - self.last_wait_log_at > 30.0:
                self.get_logger().warn(
                    f'尚未确认两路 Livox 点云, 不自动重启 (已收到 {sorted(self.ever_seen)})')
                self.last_wait_log_at = now
            return

        missing = [topic for topic in TOPICS
                   if now - self.last_seen[topic] > DATA_TIMEOUT]
        if not missing:
            return
        if now < self.next_action_at:
            return

        self.next_action_at = now + COOLDOWN
        self.stop_pub.publish(Bool(data=False))
        while self.restart_times and now - self.restart_times[0] > RESTART_WINDOW:
            self.restart_times.popleft()
        if len(self.restart_times) >= MAX_RESTARTS:
            if now - self.last_limit_log_at > 60.0:
                self.get_logger().error(
                    f'Livox 看门狗 10 分钟内已重启 {MAX_RESTARTS} 次, '
                    f'停止自动重启; 缺失={missing}')
                self.last_limit_log_at = now
            return

        self.get_logger().error(
            f'点云超时: {missing}; 先退出自驾并重启 Livox 驱动')
        self.restart_times.append(now)
        self._restart_driver(now)


def main():
    rclpy.init()
    node = LivoxWatchdog()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
