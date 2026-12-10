import math
import os
import tempfile
import unittest
import yaml

try:
    import rclpy
    from rclpy.duration import Duration
    from autoware_internal_debug_msgs.msg import Float32Stamped
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from vb300_interfaces.msg import ChassisState
    from vb300_nodes.ndt_adapter_node import (
        NdtAdapter,
        integrate_motion,
        quat_tuple_to_yaw,
        rotate_quat_yaw,
        yaw_to_quat,
    )
except ImportError:
    rclpy = None


@unittest.skipIf(rclpy is None, '需要 ROS 2 环境')
class NdtAdapterTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = NdtAdapter()
        self.nav_msgs = []
        self.odom_msgs = []
        self.ekf_msgs = []
        self.node.nav_pub.publish = self.nav_msgs.append
        self.node.odom_pub.publish = self.odom_msgs.append
        self.node.ekf_pub.publish = self.ekf_msgs.append
        self.node._triggered = True

    def tearDown(self):
        self.node.destroy_node()

    def test_rotate_quat_preserves_roll_pitch(self):
        # 5 deg roll + 3 deg pitch + 0 yaw
        r, p = math.radians(5.0), math.radians(3.0)
        cr, sr = math.cos(r / 2), math.sin(r / 2)
        cp, sp = math.cos(p / 2), math.sin(p / 2)
        q0 = (sr * cp, cr * sp, -sr * sp, cr * cp)
        q1 = rotate_quat_yaw(q0, math.radians(20.0))
        self.assertAlmostEqual(quat_tuple_to_yaw(q1), math.radians(20.0), places=5)
        # roll/pitch magnitude preserved (q_x^2 + q_y^2 invariant under Z rotation)
        self.assertAlmostEqual(q0[0] ** 2 + q0[1] ** 2, q1[0] ** 2 + q1[1] ** 2, places=6)

    def test_integrate_motion_uses_history_segments(self):
        q0 = yaw_to_quat(0.0)
        hist = [
            (0, 1.0, 0.0),
            (200_000_000, 2.0, 0.0),
        ]
        x, y, _q, yaw = integrate_motion(
            0.0, 0.0, q0, 0, 400_000_000, hist, 2.0, 0.0, 1.25, max_dt=0.8)
        # 0.2s @ 1m/s + 0.2s @ 2m/s = 0.6m
        self.assertAlmostEqual(x, 0.6, places=5)
        self.assertAlmostEqual(y, 0.0, places=5)
        self.assertAlmostEqual(yaw, 0.0, places=5)

    def test_ndt_latency_compensated_and_smoothed(self):
        self.node.tp = 5.0
        self.node.state_cb(ChassisState(speed=1.0, gear=1, steer_angle=0.0))

        # NDT pose stamped 0.3s in the past at x=1.0 -> current x should be ~1.3
        msg = PoseWithCovarianceStamped()
        stamp = self.node.get_clock().now() - Duration(seconds=0.3)
        msg.header.stamp = stamp.to_msg()
        msg.pose.pose.position.x = 1.0
        msg.pose.pose.orientation.w = 1.0

        self.node.ndt_cb(msg)
        self.node.feed_loop()
        self.node.loop()

        self.assertGreater(self.ekf_msgs[-1].pose.pose.position.x, 1.25)
        self.assertGreater(self.nav_msgs[-1].x, 1.25)
        self.assertAlmostEqual(self.nav_msgs[-1].ve, 1.0, places=3)
        self.assertAlmostEqual(self.nav_msgs[-1].vn, 0.0, places=3)

    def test_single_jump_discarded_and_two_jumps_trigger_fault_without_poisoning(self):
        self.node.tp = 5.0
        good = PoseWithCovarianceStamped()
        good.header.stamp = self.node.get_clock().now().to_msg()
        good.pose.pose.position.x = 1.0
        good.pose.pose.orientation.w = 1.0
        self.node.ndt_cb(good)
        self.assertTrue(self.node.converged)

        # Single glitch frame: discarded, no status=7, ndt_pose NOT poisoned
        bad1 = PoseWithCovarianceStamped()
        bad1.header.stamp = self.node.get_clock().now().to_msg()
        bad1.pose.pose.position.x = 10.0
        bad1.pose.pose.orientation.w = 1.0
        self.node.ndt_cb(bad1)
        self.node.feed_loop()
        self.node.loop()
        self.assertEqual(self.nav_msgs[-1].status, 5)
        self.assertAlmostEqual(self.ekf_msgs[-1].pose.pose.position.x, 1.0, places=3)

        # Second consecutive jump triggers status=7 and syncs new pose to avoid permanent deadlock
        bad2 = PoseWithCovarianceStamped()
        bad2.header.stamp = self.node.get_clock().now().to_msg()
        bad2.pose.pose.position.x = 10.5
        bad2.pose.pose.orientation.w = 1.0
        self.node.ndt_cb(bad2)
        self.node.feed_loop()
        self.node.loop()
        self.assertEqual(self.nav_msgs[-1].status, 7)
        self.assertAlmostEqual(self.ekf_msgs[-1].pose.pose.position.x, 10.5, places=3)

    def test_route_search_picks_global_best_and_ignores_stale_scan_frame(self):
        # 构造 3 个沿路线候选点 (间隔 4m)
        with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
            yaml.safe_dump({
                'waypoints': [
                    {'x': 0.0, 'y': 0.0},
                    {'x': 4.0, 'y': 0.0},
                    {'x': 8.0, 'y': 0.0},
                    {'x': 12.0, 'y': 0.0},
                ]
            }, f)
            wp_path = f.name
        try:
            self.node.set_parameters([
                rclpy.parameter.Parameter('waypoints_file', value=wp_path),
                rclpy.parameter.Parameter('auto_route_search', value=True),
                rclpy.parameter.Parameter('route_search_step', value=4.0),
                rclpy.parameter.Parameter('route_search_dwell', value=0.2),
                rclpy.parameter.Parameter('route_search_fast_tp', value=4.5),
                rclpy.parameter.Parameter('tp_threshold', value=3.0),
            ])
            self.node.tp_threshold = 3.0
            self.node._route_candidates = self.node._build_route_candidates()
            self.node._search_enabled = True
            self.node._search_phase = 'scan'
            self.node._search_idx = 0
            self.node._search_best_tp = -1.0
            self.node._search_best_pose = None
            self.node.converged = False

            # 模拟依次扫描每个候选点: 第 1 点 TP=3.2, 第 2 点 TP=4.1 (全局最高但低于快锁阈值4.5), 其余 TP=1.0
            scores = [3.2, 4.1, 1.0, 1.0]
            now = self.node.get_clock().now()
            for idx, score in enumerate(scores[:len(self.node._route_candidates)]):
                self.node._search_idx = idx
                self.node._search_cand_start = now - Duration(seconds=0.1)
                self.node._search_cand_pose = None
                self.node._search_cand_tp = None
                pmsg = PoseWithCovarianceStamped()
                pmsg.header.stamp = now.to_msg()
                pmsg.pose.pose.position.x = float(idx * 4.0)
                pmsg.pose.pose.orientation.w = 1.0
                self.node.ndt_cb(pmsg)
                self.node.tp_cb(Float32Stamped(data=score))
                self.assertFalse(self.node.converged)

            # 推进到扫描结束, 应锁定全局最高 TP=4.1 (x=4.0)
            self.node._search_idx = len(self.node._route_candidates) - 1
            self.node._search_cand_start = now - Duration(seconds=0.3)
            self.node._advance_route_search(now)
            self.assertTrue(self.node.converged)
            self.assertAlmostEqual(self.node.ndt_pose.pose.pose.position.x, 4.0, places=3)
            self.assertAlmostEqual(self.node.tp, 4.1, places=2)

            # 扫描结束后若收到一帧早于锁定时刻的末尾候选点在途帧, 必须丢弃且不触发跳变故障
            stale = PoseWithCovarianceStamped()
            stale.header.stamp = (now - Duration(seconds=0.05)).to_msg()
            stale.pose.pose.position.x = 12.0
            stale.pose.pose.orientation.w = 1.0
            self.node.ndt_cb(stale)
            self.node.loop()
            self.assertEqual(self.nav_msgs[-1].status, 5)
            self.assertAlmostEqual(self.nav_msgs[-1].x, 4.0, places=3)
        finally:
            os.unlink(wp_path)

    def test_initialpose_cancels_route_search(self):
        self.node._search_enabled = True
        self.node._search_phase = 'scan'
        init = PoseWithCovarianceStamped()
        init.pose.pose.position.x = 5.0
        init.pose.pose.orientation.w = 1.0
        self.node.initialpose_cb(init)
        self.assertEqual(self.node._search_phase, 'off')
        self.assertIsNotNone(self.node._manual_initial_pose)


if __name__ == '__main__':
    unittest.main()
