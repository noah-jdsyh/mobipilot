#!/usr/bin/env python3
"""
cloud_relay_node.py — 点云 frame_id 转发节点 (仅用于 rviz 可视化)

Livox 驱动对所有雷达共用一个 frame_id (livox_frame), 两台 Mid-360 的点云
无法通过 TF 区分。本节点把三路点云降采样、限频后转发, 并改写 frame_id:
  /livox/lidar_192_168_1_33 → /livox/points_left  (frame_id: livox_left)
  /livox/lidar_192_168_1_34 → /livox/points_right (frame_id: livox_right)
  /iv_points                → /perception/seyond_points (frame_id: seyond)

Livox 使用传感器自身时间戳；Seyond 的帧时间戳不是系统纪元，RViz 会丢弃，
因此第三路转发时改写为当前系统时间。配合静态 TF, rviz 可在 base_link 下显示
三雷达点云。感知链路仍消费原始 /livox/lidar_* 和 /iv_points, 不受影响。
"""

import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2


class CloudRelay(Node):
    def __init__(self):
        super().__init__('cloud_relay')
        self.declare_parameter('topic_in_1',  '/livox/lidar_192_168_1_33')
        self.declare_parameter('topic_in_2',  '/livox/lidar_192_168_1_34')
        self.declare_parameter('topic_in_3',  '/iv_points')
        self.declare_parameter('topic_out_1', '/livox/points_left')
        self.declare_parameter('topic_out_2', '/livox/points_right')
        self.declare_parameter('topic_out_3', '/perception/seyond_points')
        self.declare_parameter('frame_1', 'livox_left')
        self.declare_parameter('frame_2', 'livox_right')
        self.declare_parameter('frame_3', 'seyond')
        self.declare_parameter('stamp_now_3', True)
        self.declare_parameter('viz_rate', 5.0)      # Livox 可视化最大发布频率 [Hz]
        self.declare_parameter('viz_stride', 4)      # Livox 每N点保留1点
        self.declare_parameter('viz_rate_3', 2.0)    # Seyond 单独降频 [Hz]
        self.declare_parameter('viz_stride_3', 20)   # Seyond 单独抽稀

        self.viz_rate = max(0.0, float(self.get_parameter('viz_rate').value))
        self.viz_stride = max(1, int(self.get_parameter('viz_stride').value))
        self.viz_rate_3 = max(0.0, float(self.get_parameter('viz_rate_3').value))
        self.viz_stride_3 = max(1, int(self.get_parameter('viz_stride_3').value))
        self.last_time = {}

        sub_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        pub_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)

        for i in ('1', '2', '3'):
            tin  = self.get_parameter(f'topic_in_{i}').value
            tout = self.get_parameter(f'topic_out_{i}').value
            frame = self.get_parameter(f'frame_{i}').value
            stamp_now = bool(self.get_parameter(f'stamp_now_{i}').value) \
                if i == '3' else False
            rate = self.viz_rate_3 if i == '3' else self.viz_rate
            stride = self.viz_stride_3 if i == '3' else self.viz_stride
            min_interval = 1.0 / rate if rate > 0.0 else 0.0
            pub = self.create_publisher(PointCloud2, tout, pub_qos)
            self.create_subscription(
                PointCloud2, tin,
                lambda msg, p=pub, f=frame, s=stamp_now, k=tout, st=stride, mi=min_interval:
                    self._relay(msg, p, f, s, k, st, mi),
                sub_qos)
            self.get_logger().info(
                f'{tin} → {tout} (frame_id={frame}, stamp_now={stamp_now}, '
                f'{rate:.1f}Hz, stride={stride})')

    def _relay(self, msg: PointCloud2, pub, frame: str, stamp_now: bool, key: str,
               stride: int, min_interval: float):
        now = time.monotonic()
        if min_interval > 0.0 and key in self.last_time:
            if now - self.last_time[key] < min_interval:
                return
        self.last_time[key] = now

        point_step = int(msg.point_step)
        total = int(msg.width) * int(msg.height)
        if stride > 1 and point_step > 0 and total > 0 \
                and len(msg.data) == total * point_step:
            raw = np.frombuffer(msg.data, dtype=np.uint8)
            sampled = raw.reshape(total, point_step)[::stride]
            msg.width = int(sampled.shape[0])
            msg.height = 1
            msg.row_step = msg.width * point_step
            msg.data = sampled.tobytes()

        msg.header.frame_id = frame
        if stamp_now:
            msg.header.stamp = self.get_clock().now().to_msg()
        pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CloudRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
