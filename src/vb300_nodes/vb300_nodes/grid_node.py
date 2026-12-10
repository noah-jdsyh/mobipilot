#!/usr/bin/env python3
"""
grid_node.py  —  多雷达点云 → 2D 占用栅格
输入: /livox/lidar_192_168_1_33, ...34 + 可选第三路 lidar_topic_3 (图达通 /iv_points)
输出: /grid/map  (OccupancyGrid, 50m×50m, 0.1m, frame_id=base_link, 以车为中心)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose, Point, Quaternion
import numpy as np
import math


class GridPerception(Node):
    def __init__(self):
        super().__init__('grid_perception')

        self.declare_parameter('grid_size',  50.0)
        self.declare_parameter('resolution',  0.1)
        self.declare_parameter('ground_z_min', -0.1)
        self.declare_parameter('ground_z_max',  0.2)
        self.declare_parameter('occ_threshold', 2)
        # 车身自遮挡过滤 (base_link 矩形盒, 盒内点不视为障碍)
        # 车身长1.925m(后悬0.22→车头1.7含雷达支架), 宽0.9m+支架, 需留余量
        self.declare_parameter('body_x_min', -0.35)
        self.declare_parameter('body_x_max',  1.75)
        self.declare_parameter('body_y_abs',  0.8)
        self.declare_parameter('lidar_topic_1', '/livox/lidar_192_168_1_33')
        self.declare_parameter('lidar_topic_2', '/livox/lidar_192_168_1_34')
        # 第三路输入 (图达通, 可选, 留空不用): 正装前向高线数, 补 mid360 倒置
        # 看不到人体躯干 + 近场点稀的短板 (行人停障不灵敏的修复 2026-11-05)
        self.declare_parameter('lidar_topic_3', '')
        self.declare_parameter('lidar_3_decimation', 4)   # 抽稀: 每N点取1 (85万点/帧, 降CPU)
        # 雷达外参 (livox→base_link): x/y/z [m], roll/pitch/yaw [rad] (ZYX 内旋)
        # 实际安装: 左右对称倒置(球罩朝地, roll=π), 见 vehicle.yaml
        for lidar in ('lidar_33', 'lidar_34', 'lidar_3'):
            for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
                self.declare_parameter(f'{lidar}_{k}', 0.0)

        self.grid_size   = self.get_parameter('grid_size').value
        self.resolution  = self.get_parameter('resolution').value
        self.gnd_z_min   = self.get_parameter('ground_z_min').value
        self.gnd_z_max   = self.get_parameter('ground_z_max').value
        self.occ_thresh  = self.get_parameter('occ_threshold').value
        self.body_x_min  = self.get_parameter('body_x_min').value
        self.body_x_max  = self.get_parameter('body_x_max').value
        self.body_y_abs  = self.get_parameter('body_y_abs').value

        self.cells = int(self.grid_size / self.resolution)
        self.half   = self.grid_size / 2.0

        # 多源融合窗口 (2026-11-05): 此前每帧点云单独发栅格, 三路源交替到达,
        # planner 的"连续3周期占用才停车"滤波在交替栅格上永远攒不够3次 →
        # 只有图达通看得见的人(躯干)触发不了停障, 快撞到人才被 mid360 腿点触发。
        # 修复: 滚动保留最近 fuse_frames 帧做单帧最大值融合, 每周期都含全部源。
        # 1m/s 下 0.4s 窗拖影 0.4m, 方向偏保守(障碍物显远→提前停), 可接受
        self.declare_parameter('fuse_frames', 12)   # ~0.4s @ 三路30Hz
        from collections import deque
        self.recent = deque(maxlen=int(self.get_parameter('fuse_frames').value))

        # 输入源: (名称, 话题参数, 外参前缀, 抽稀步长); 话题留空则跳过
        dec3 = self.get_parameter('lidar_3_decimation').value
        specs = [('livox_33', 'lidar_topic_1', 'lidar_33', 1),
                 ('livox_34', 'lidar_topic_2', 'lidar_34', 1),
                 ('seyond',   'lidar_topic_3', 'lidar_3', dec3)]
        topics = []
        for name, tparam, eprefix, dec in specs:
            topic = self.get_parameter(tparam).value
            if not topic:
                continue
            # 每个雷达的外参: (旋转矩阵 R[3x3], 平移 t[3]), R = Rz(yaw)Ry(pitch)Rx(roll)
            ext = self._build_extrinsic(eprefix)
            self.create_subscription(
                PointCloud2, topic,
                lambda msg, n=name, e=ext, d=dec: self.cloud_cb(msg, n, e, d), 10)
            topics.append(f'{name}={topic}')
        self.grid_pub = self.create_publisher(OccupancyGrid, '/grid/map', 10)

        self.get_logger().info(f'栅格感知输入: {", ".join(topics)}')

    def _build_extrinsic(self, prefix):
        """从参数构建外参: 返回 (R[3x3], t[3]), R = Rz(yaw)Ry(pitch)Rx(roll)"""
        x, y, z, r, p, yw = (self.get_parameter(f'{prefix}_{k}').value
                             for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'))
        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)
        cy, sy = math.cos(yw), math.sin(yw)
        Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
        R = Rz @ Ry @ Rx
        t = np.array([x, y, z])
        self.get_logger().info(
            f'{prefix}: t=({x:.3f},{y:.3f},{z:.3f}) rpy=({r:.3f},{p:.3f},{yw:.3f})')
        return R, t

    def cloud_cb(self, msg: PointCloud2, name: str, ext, decimation: int = 1):
        points = self.unpack_cloud(msg)
        if decimation > 1:
            points = points[::decimation]   # 抽稀降CPU: 停障走廊3m内密度仍绰绰有余
        if len(points) < 100:
            return

        # 刚体变换: 雷达系 → base_link, p_b = R @ p_l + t
        R, t = ext
        pts_b = points @ R.T + t
        xb, yb, zb = pts_b[:, 0], pts_b[:, 1], pts_b[:, 2]

        # 车身自遮挡过滤: 盒内点(车身/支架/货箱)不视为障碍
        body = (xb > self.body_x_min) & (xb < self.body_x_max) & (np.abs(yb) < self.body_y_abs)

        # 地面/高度带之外的点投影为障碍
        mask = ((zb <= self.gnd_z_min) | (zb >= self.gnd_z_max)) & (~body)

        grid = np.zeros((self.cells, self.cells), dtype=np.int16)

        ix = ((xb[mask] + self.half) / self.resolution).astype(np.int32)
        iy = ((yb[mask] + self.half) / self.resolution).astype(np.int32)
        valid = (ix >= 0) & (ix < self.cells) & (iy >= 0) & (iy < self.cells)
        np.add.at(grid, (iy[valid], ix[valid]), 1)

        occ_data = np.zeros_like(grid, dtype=np.int8)
        occ_data[grid >= self.occ_thresh] = 100
        occ_data[(grid > 0) & (grid < self.occ_thresh)] = 50

        occ_n = int((occ_data == 100).sum())

        # 多源融合: 最近 fuse_frames 帧取最大值 (三路源交替到达, 不融合则
        # planner 连续3周期滤波在单源栅格上攒不够 → 只有一路看得见的人不触发停障)
        self.recent.append(occ_data)
        fused = np.maximum.reduce(list(self.recent)) if len(self.recent) > 1 else occ_data

        og = OccupancyGrid()
        # 用本机时钟, 不用雷达时间戳: livox 用雷达内部时钟, 系统时间跳变后会漂移,
        # planner 按栅格年龄判新鲜度会误判"栅格过期"导致停障失效 (2026-11-09 实测)
        og.header.stamp = self.get_clock().now().to_msg()
        og.header.frame_id = 'base_link'   # 以车为中心的栅格: 车头 +x, 左 +y
        og.info.resolution = self.resolution
        og.info.width  = self.cells
        og.info.height = self.cells
        og.info.origin = Pose(position=Point(
            x=-self.half, y=-self.half, z=0.0),
            orientation=Quaternion(w=1.0))
        og.data = fused.flatten().tolist()

        self.grid_pub.publish(og)
        # 停障心跳 (2s一条): 测试后排查误停/漏停看这条, name 区分是哪路雷达的帧
        self.get_logger().info(
            f'[停障] {name} 输入点={len(points)} 障碍点={int(mask.sum())} '
            f'占用格={occ_n} 融合占用格={int((fused == 100).sum())}',
            throttle_duration_sec=2)

    @staticmethod
    def unpack_cloud(msg: PointCloud2):
        """PointCloud2 → (N,3) float32, 按字段表构建结构化 dtype 向量化解包"""
        fmt_map = {1: np.int8, 2: np.uint8, 3: np.int16, 4: np.uint16,
                   5: np.int32, 6: np.uint32, 7: np.float32, 8: np.float64}
        names, formats, offsets = [], [], []
        for f in msg.fields:
            if f.name not in ('x', 'y', 'z'):
                continue
            names.append(f.name)
            formats.append(fmt_map[f.datatype])
            offsets.append(f.offset)
        dt = np.dtype({'names': names, 'formats': formats,
                       'offsets': offsets, 'itemsize': msg.point_step})
        arr = np.frombuffer(msg.data, dtype=dt, count=msg.width * msg.height)
        return np.column_stack([arr['x'], arr['y'], arr['z']]).astype(np.float32)


def main():
    rclpy.init()
    node = GridPerception()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
