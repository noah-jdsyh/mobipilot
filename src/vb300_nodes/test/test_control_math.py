import math
import unittest

from vb300_nodes.control_math import (
    distance_to_route,
    limit_steer_rate,
    select_forward_target,
    wrap_angle,
)


class ControlMathTest(unittest.TestCase):
    def test_behind_waypoint_is_skipped(self):
        yaw = math.radians(25.2)
        points = [(20.04, 3.23), (19.974, 2.235), (20.972, 2.368)]
        self.assertEqual(select_forward_target(points, 20.04, 3.23, yaw, 1.0),
                         (20.972, 2.368))

    def test_all_targets_behind_returns_none(self):
        points = [(0.0, 0.0), (-1.0, 0.0), (-2.0, 0.0)]
        self.assertIsNone(select_forward_target(points, 0.0, 0.0, 0.0, 1.0))

    def test_last_forward_waypoint_is_fallback(self):
        points = [(0.0, 0.0), (0.4, 0.0), (0.8, 0.0), (-1.0, 0.0)]
        self.assertEqual(select_forward_target(points, 0.0, 0.0, 0.0, 2.0),
                         (0.8, 0.0))

    def test_route_distance_uses_segments(self):
        points = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]
        self.assertAlmostEqual(distance_to_route(points, 0.5, 0.52), 0.52)
        self.assertAlmostEqual(distance_to_route(points, 3.0, 1.0), math.sqrt(2.0))

    def test_steer_rate_is_limited(self):
        self.assertAlmostEqual(limit_steer_rate(0.55, 0.0, 0.35), 0.007)
        self.assertAlmostEqual(limit_steer_rate(-0.55, 0.0, 0.35), -0.007)
        self.assertAlmostEqual(limit_steer_rate(0.003, 0.0, 0.35), 0.003)

    def test_angle_is_normalized(self):
        self.assertAlmostEqual(wrap_angle(math.radians(190.0)), math.radians(-170.0))
        self.assertAlmostEqual(wrap_angle(math.radians(-190.0)), math.radians(170.0))


if __name__ == '__main__':
    unittest.main()
