#!/usr/bin/env python3
"""
perception_merge_node.py — 多雷达点云合并降采样 (Autoware 感知前级)

三路点云 → 各自外参变换到 base_link → 体素降采样 → 合并发布:
  输入: /livox/lidar_192_168_1_33, /livox/lidar_192_168_1_34 (Mid-360)
        /iv_points (Seyond Robin W1G, 未接入时该路静默等待)
  输出: /perception/input_cloud (PointCloud2, frame_id=base_link)
下游: ransac_ground_filter (base_frame=base_link) → euclidean_cluster

体素降采样是硬约束: 图达通 128万点/秒, 不降采样下游 RANSAC+聚类跑不动。
"""

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
import math


# PointField datatype → numpy dtype
_FMT = {1: np.int8, 2: np.uint8, 3: np.int16, 4: np.uint16,
        5: np.int32, 6: np.uint32, 7: np.float32, 8: np.float64}


class PerceptionMerge(Node):
    def __init__(self):
        super().__init__('perception_merge')

        # 话题
        self.declare_parameter('topics', ['/livox/lidar_192_168_1_33',
                                          '/livox/lidar_192_168_1_34',
                                          '/iv_points'])
        # 每路外参前缀 (与 vehicle.yaml grid_perception 一致)
        self.declare_parameter('lidar_names', ['lidar_33', 'lidar_34', 'seyond'])
        for lidar in ('lidar_33', 'lidar_34', 'seyond'):
            for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
                self.declare_parameter(f'{lidar}_{k}', 0.0)
        self.declare_parameter('voxel_size', 0.08)     # 全局体素边长 [m]
        self.declare_parameter('max_range', 40.0)      # 全局距离上限 [m]
        # 每路可单独覆盖体素/距离 (图达通86万点/帧, 需要更大的体素+更近的裁剪)
        for lidar in ('lidar_33', 'lidar_34', 'seyond'):
            self.declare_parameter(f'{lidar}_voxel_size', 0.0)  # 0=用全局
            self.declare_parameter(f'{lidar}_max_range', 0.0)
        self.declare_parameter('out_topic', '/perception/input_cloud')
        self.declare_parameter('out_frame', 'base_link')

        out_topic = self.get_parameter('out_topic').value
        self.out_frame = self.get_parameter('out_frame').value
        g_voxel = self.get_parameter('voxel_size').value
        g_range = self.get_parameter('max_range').value

        topics = self.get_parameter('topics').value
        names = self.get_parameter('lidar_names').value
        if len(topics) != len(names):
            raise ValueError('topics 与 lidar_names 数量不一致')

        self.pub = self.create_publisher(PointCloud2, out_topic, 10)
        for t, n in zip(topics, names):
            R, tt = self._build_extrinsic(n)
            v = self.get_parameter(f'{n}_voxel_size').value or g_voxel
            mr = self.get_parameter(f'{n}_max_range').value or g_range
            cfg = (R, tt, v, mr)
            self.create_subscription(
                PointCloud2, t,
                lambda msg, c=cfg: self.cloud_cb(msg, c), 10)
            self.get_logger().info(f'订阅 {t} ({n}) 体素={v}m 距离上限={mr}m')

    def _build_extrinsic(self, prefix):
        x, y, z, r, p, yw = (self.get_parameter(f'{prefix}_{k}').value
                             for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'))
        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)
        cy, sy = math.cos(yw), math.sin(yw)
        Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
        return Rz @ Ry @ Rx, np.array([x, y, z])

    @staticmethod
    def unpack_cloud(msg: PointCloud2):
        """PointCloud2 → (N,3) float32, 按字段表取向量化解包"""
        names, formats, offsets = [], [], []
        for f in msg.fields:
            if f.name not in ('x', 'y', 'z'):
                continue
            names.append(f.name)
            formats.append(_FMT[f.datatype])
            offsets.append(f.offset)
        dt = np.dtype({'names': names, 'formats': formats,
                       'offsets': offsets, 'itemsize': msg.point_step})
        arr = np.frombuffer(msg.data, dtype=dt, count=msg.width * msg.height)
        return np.column_stack([arr['x'], arr['y'], arr['z']]).astype(np.float32)

    def cloud_cb(self, msg: PointCloud2, cfg):
        pts = self.unpack_cloud(msg)
        if len(pts) == 0:
            return
        R, t, voxel, max_range = cfg
        pts = pts @ R.T + t

        # 距离裁剪 + NaN 剔除
        r = np.linalg.norm(pts, axis=1)
        pts = pts[np.isfinite(r) & (r < max_range)]
        if len(pts) == 0:
            return

        # 体素降采样: 每体素保留首个点
        # 1-D 编码键 (范围±2048体素足够覆盖 max_range/voxel), 比 unique(axis=0) 快一个量级
        q = np.floor(pts / voxel).astype(np.int64)
        keys = ((q[:, 0] + 2048) << 24) + ((q[:, 1] + 2048) << 12) + (q[:, 2] + 2048)
        _, idx = np.unique(keys, return_index=True)
        pts = pts[np.sort(idx)]

        self.publish_cloud(pts, msg.header.stamp)

    def publish_cloud(self, pts: np.ndarray, stamp):
        msg = PointCloud2()
        msg.header = Header(stamp=stamp, frame_id=self.out_frame)
        msg.height = 1
        msg.width = len(pts)
        msg.fields = [
            PointField(name='x', offset=0,  datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4,  datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8,  datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = msg.point_step * len(pts)
        msg.is_dense = True
        msg.data = pts.astype(np.float32).tobytes()
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionMerge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
