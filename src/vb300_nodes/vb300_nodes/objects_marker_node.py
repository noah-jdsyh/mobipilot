#!/usr/bin/env python3
"""
objects_marker_node.py — 聚类目标 → rviz 可视化 (MarkerArray)

订阅 /perception/objects_with_shape (tier4/DetectedObjectsWithFeature),
为每个目标发布 CUBE 包围盒 + 点数 TEXT 标记, rviz 直接添加 MarkerArray 即可看。
仅可视化用途, 不参与任何控制/停障逻辑。
"""

import rclpy
from rclpy.node import Node
from tier4_perception_msgs.msg import DetectedObjectsWithFeature
from visualization_msgs.msg import Marker, MarkerArray


class ObjectsMarker(Node):
    def __init__(self):
        super().__init__('objects_marker')
        self.declare_parameter('in_topic', '/perception/objects_with_shape')
        self.declare_parameter('out_topic', '/perception/markers')
        self.pub = self.create_publisher(
            MarkerArray, self.get_parameter('out_topic').value, 10)
        self.create_subscription(
            DetectedObjectsWithFeature,
            self.get_parameter('in_topic').value, self.cb, 10)

    def cb(self, msg: DetectedObjectsWithFeature):
        arr = MarkerArray()
        # 先清掉上一帧可能更多的旧 marker (发 DELETE 覆盖旧 id 段)
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        for i, fo in enumerate(msg.feature_objects):
            obj = fo.object
            pose = obj.kinematics.pose_with_covariance.pose
            dims = obj.shape.dimensions
            n_pts = fo.feature.cluster.width * fo.feature.cluster.height
            z_top = pose.position.z + max(dims.z, 0.05)

            if obj.shape.type == 2 and len(obj.shape.footprint.points) >= 3:
                # POLYGON: 底面+顶面凸包轮廓 + 竖直棱线
                m = Marker()
                m.header = msg.header
                m.ns = 'objects'
                m.id = i * 2
                m.type = Marker.LINE_LIST
                m.action = Marker.ADD
                m.scale.x = 0.05
                m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.2, 0.9
                m.lifetime.nanosec = 500_000_000
                fp = obj.shape.footprint.points
                n = len(fp)
                for k in range(n):
                    p0, p1 = fp[k], fp[(k + 1) % n]
                    for zz in (pose.position.z, z_top):
                        a, b = self._pt(pose, p0, zz), self._pt(pose, p1, zz)
                        m.points.extend([a, b])
                    m.points.extend([self._pt(pose, p0, pose.position.z),
                                     self._pt(pose, p0, z_top)])
                arr.markers.append(m)
            else:
                # BOUNDING_BOX/CYLINDER/其他: 立方体
                cube = Marker()
                cube.header = msg.header
                cube.ns = 'objects'
                cube.id = i * 2
                cube.type = Marker.CUBE
                cube.action = Marker.ADD
                cube.pose = pose
                cube.scale.x = max(dims.x, 0.05)
                cube.scale.y = max(dims.y, 0.05)
                cube.scale.z = max(dims.z, 0.05)
                cube.color.r, cube.color.g, cube.color.b, cube.color.a = \
                    0.1, 0.9, 0.2, 0.6
                cube.lifetime.nanosec = 500_000_000
                arr.markers.append(cube)

            text = Marker()
            text.header = msg.header
            text.ns = 'objects'
            text.id = i * 2 + 1
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = pose.position.x
            text.pose.position.y = pose.position.y
            text.pose.position.z = z_top + 0.3
            text.scale.z = 0.3
            text.color.r, text.color.g, text.color.b, text.color.a = \
                1.0, 1.0, 1.0, 1.0
            text.text = f'#{i} {n_pts}pts {dims.x:.1f}x{dims.y:.1f}x{dims.z:.1f}m'
            text.lifetime.nanosec = 500_000_000
            arr.markers.append(text)

        self.pub.publish(arr)

    @staticmethod
    def _pt(pose, fp, z):
        from geometry_msgs.msg import Point
        p = Point()
        p.x = pose.position.x + fp.x
        p.y = pose.position.y + fp.y
        p.z = z
        return p


def main(args=None):
    rclpy.init(args=args)
    node = ObjectsMarker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
