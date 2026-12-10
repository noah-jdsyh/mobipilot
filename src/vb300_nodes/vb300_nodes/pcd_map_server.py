#!/usr/bin/env python3
"""
pcd_map_server.py — 极简 pcd 地图服务 (2026-11-06)
替代 Autoware pointcloud_map_loader: 只支持"一张小图全量下发"
服务: GetDifferentialPointCloudMap — 客户端(ndt_scan_matcher)按车位置请求地图,
      本节点把整个 pcd 作为单个 cell (id="0") 下发一次, 之后客户端缓存不再重复请求
调试: transient_local 发布 /map/pointcloud_map 供 rviz 查看
"""

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy

from autoware_map_msgs.srv import GetDifferentialPointCloudMap
from autoware_map_msgs.msg import PointCloudMapCellWithID
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


class PcdMapServer(Node):
    CELL_ID = '0'

    def __init__(self):
        super().__init__('pcd_map_server')
        self.declare_parameter('pcd_path', '')
        self.declare_parameter('frame_id', 'map')

        path = self.get_parameter('pcd_path').value
        self.frame_id = self.get_parameter('frame_id').value
        pts = self._read_pcd(path)
        self.get_logger().info(
            f'已加载地图 {path}: {len(pts)} 点 '
            f'x[{pts[:,0].min():.1f},{pts[:,0].max():.1f}] y[{pts[:,1].min():.1f},{pts[:,1].max():.1f}]')

        self.cloud_msg = self._make_cloud(pts)
        self.cloud_msg.header.frame_id = self.frame_id
        self.min_x, self.min_y = float(pts[:, 0].min()), float(pts[:, 1].min())
        self.max_x, self.max_y = float(pts[:, 0].max()), float(pts[:, 1].max())

        # 绝对路径: NDT 客户端经 launch remap 到 /map/get_differential_pcd_map,
        # 用相对名会注册成 /get_differential_pcd_map 导致客户端永远调不到 (2026-11-06 实测)
        self.create_service(GetDifferentialPointCloudMap, '/map/get_differential_pcd_map',
                            self._serve)
        # rviz 调试用: 锁存发布一次全图
        pub_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(PointCloud2, '/map/pointcloud_map', pub_qos)
        self.create_timer(2.0, self._publish_once)

    def _read_pcd(self, path):
        """读取二进制 pcd (fields x y z intensity, float32*4)"""
        with open(path, 'rb') as f:
            point_step = None
            while True:
                line = f.readline()
                if line.startswith(b'DATA'):
                    if line.split()[1] != b'binary':
                        raise RuntimeError('只支持二进制 pcd')
                    break
                if line.startswith(b'SIZE'):
                    sizes = [int(s) for s in line.split()[1:]]
                    point_step = sum(sizes)
            buf = f.read()
        buf = buf[:len(buf) // point_step * point_step]
        pts = np.frombuffer(buf, dtype=np.float32)
        return pts.reshape(-1, point_step // 4)[:, :4].copy()

    def _make_cloud(self, pts):
        msg = PointCloud2()
        msg.height = 1
        msg.width = len(pts)
        msg.is_bigendian = False
        msg.is_dense = True
        msg.point_step = 16
        msg.row_step = 16 * len(pts)
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.data = pts.astype(np.float32).tobytes()
        return msg

    def _publish_once(self):
        self.cloud_msg.header.stamp = self.get_clock().now().to_msg()
        self.map_pub.publish(self.cloud_msg)

    def _serve(self, request, response):
        if self.CELL_ID not in request.cached_ids:
            cell = PointCloudMapCellWithID()
            cell.cell_id = self.CELL_ID
            self.cloud_msg.header.stamp = self.get_clock().now().to_msg()
            cell.pointcloud = self.cloud_msg
            cell.metadata.min_x = self.min_x
            cell.metadata.min_y = self.min_y
            cell.metadata.max_x = self.max_x
            cell.metadata.max_y = self.max_y
            response.new_pointcloud_with_ids.append(cell)
            self.get_logger().info(
                f'下发全图 {self.cloud_msg.width} 点 '
                f'(请求区域中心=({request.area.center_x:.1f},{request.area.center_y:.1f}) '
                f'半径={request.area.radius:.0f}m)')
        response.header.stamp = self.get_clock().now().to_msg()
        return response


def main():
    rclpy.init()
    node = PcdMapServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
