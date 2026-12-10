import math
import unittest
from pathlib import Path

try:
    import rclpy
    from rclpy.duration import Duration
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path as RosPath
    from std_msgs.msg import Bool
    from vb300_interfaces.msg import ChassisState
    from vb300_nodes.control_node import PurePursuitController
except ImportError:
    rclpy = None


@unittest.skipIf(rclpy is None, '需要 ROS 2 环境')
class ControlRecoveryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        config = Path(__file__).resolve().parents[1] / 'config' / 'vehicle.yaml'
        rclpy.init(args=['--ros-args', '--params-file', str(config)])

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = PurePursuitController()
        self.sent = []
        self.node.cmd_pub.publish = self.sent.append
        self.node.chassis_state = ChassisState(motor_ready=True)
        self.node.nav_status = 5
        self.node.remote_manual = True
        self.node.target_speed = 1.0
        self.node.pose = (0.0, 0.0, 0.0)
        self.node.last_odom_time = self.node.get_clock().now()

    def tearDown(self):
        self.node.destroy_node()

    def set_path(self, points):
        path = RosPath()
        for x, y in points:
            pose = PoseStamped()
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.node.path = path

    def mark_stationary(self):
        self.node.cur_speed = 0.0
        self.node.stationary_since = self.node.get_clock().now() - Duration(seconds=1.0)

    def test_stationary_confirmation_is_required(self):
        self.set_path([(0.0, 0.0), (-1.0, 0.0), (1.0, 0.0), (2.0, 0.0)])
        allowed, _, _, _, reason = self.node._engage_check()
        self.assertFalse(allowed)
        self.assertIn('静止确认', reason)

    def test_large_target_angle_is_rejected(self):
        self.mark_stationary()
        self.set_path([(0.0, 0.0), (-1.0, 0.0), (0.2, -1.0)])
        self.node._align_error = lambda: (0.0, 0.8)
        allowed, recovery, alpha, _, reason = self.node._engage_check()
        self.assertFalse(allowed)
        self.assertFalse(recovery)
        self.assertLess(math.degrees(alpha), -45.0)
        self.assertIn('超过45°', reason)

    def test_moderate_target_angle_uses_recovery(self):
        self.mark_stationary()
        self.set_path([(0.0, 0.0), (-1.0, 0.0), (1.0, 0.75), (3.0, 0.75)])
        self.node._align_error = lambda: (0.0, 0.8)
        allowed, recovery, alpha, _, _ = self.node._engage_check()
        self.assertTrue(allowed)
        self.assertTrue(recovery)
        self.node.speed_error_sum = 5.0
        self.node._start_engage(recovery, alpha)
        self.assertEqual(self.node.speed_error_sum, 0.0)
        self.node.last_odom_time = self.node.get_clock().now()
        self.node.control_loop()
        cmd = self.sent[-1]
        self.assertTrue(cmd.auto_enable)
        self.assertAlmostEqual(cmd.steer_angle, 0.003, places=6)
        self.assertLessEqual(abs(cmd.steer_angle), 0.25)
        self.assertEqual(self.node._target_xy, (3.0, 0.75))
        self.assertGreater(cmd.throttle_pct, 0.0)
        self.assertLess(cmd.throttle_pct, 10.0)

    def test_recovery_timeout_brakes_and_latches(self):
        self.node.engaged = True
        self.node.recovery = True
        timeout = self.node.get_parameter('recovery_timeout').value
        self.node.recovery_since = self.node.get_clock().now() - Duration(seconds=timeout + 1.0)
        self.set_path([(0.0, 0.0), (-1.0, 0.0), (1.0, 0.0), (4.0, 0.0)])
        self.node._align_error = lambda: (0.0, 0.8)
        self.node.control_loop()
        cmd = self.sent[-1]
        self.assertEqual(cmd.brake_pct, 100.0)
        self.assertFalse(cmd.auto_enable)
        self.assertFalse(self.node.engaged)
        self.assertTrue(self.node.sw_inhibit)

    def test_recovery_exits_to_normal_tracking(self):
        self.node.engaged = True
        self.node.recovery = True
        self.node.recovery_since = self.node.get_clock().now()
        self.node.recovery_good_since = self.node.get_clock().now() - Duration(seconds=1.1)
        self.set_path([(0.0, 0.0), (-1.0, 0.0), (1.0, 0.0), (4.0, 0.0)])
        self.node._align_error = lambda: (0.0, 0.0)
        self.node.control_loop()
        self.assertFalse(self.node.recovery)
        self.node.last_odom_time = self.node.get_clock().now()
        self.node.control_loop()
        self.assertEqual(self.node._target_xy, (4.0, 0.0))
        self.assertGreater(self.node.speed_error_sum, 0.0)

    def test_remote_takeover_clears_pid_and_recovery(self):
        self.node.engaged = True
        self.node.recovery = True
        self.node.speed_error_sum = 5.0
        self.node.remote_cb(Bool(data=True))
        self.assertFalse(self.node.engaged)
        self.assertFalse(self.node.recovery)
        self.assertEqual(self.node.speed_error_sum, 0.0)


if __name__ == '__main__':
    unittest.main()
