import math
import unittest

import numpy as np

from drone_flight.guidance import (
    direct_leg_command, direct_leg_timeout, enu_yaw_rate_to_ned, wrap_angle, yaw_rate_toward, yaw_settled,
)


class GuidanceTests(unittest.TestCase):
    def test_wrap_angle(self):
        self.assertAlmostEqual(wrap_angle(3 * math.pi / 2), -math.pi / 2)
        self.assertAlmostEqual(wrap_angle(-3 * math.pi / 2), math.pi / 2)
        self.assertAlmostEqual(wrap_angle(0.25), 0.25)

    def test_yaw_rate_turns_the_short_way_across_pi_and_is_bounded(self):
        # From 170 deg to -170 deg is +20 deg, not -340 deg.
        rate = yaw_rate_toward(math.radians(170), math.radians(-170), max_rate=0.5, gain=1.0)
        self.assertGreater(rate, 0)
        self.assertAlmostEqual(rate, math.radians(20))
        self.assertEqual(yaw_rate_toward(0.0, 3.0, max_rate=0.5), 0.5)
        self.assertEqual(yaw_rate_toward(0.0, -3.0, max_rate=0.5), -0.5)

    def test_yaw_converges_in_simulation(self):
        yaw, target, dt = math.radians(-150), math.radians(160), 0.1
        for _ in range(400):
            if yaw_settled(yaw, target):
                break
            yaw = wrap_angle(yaw + yaw_rate_toward(yaw, target) * dt)
        self.assertTrue(yaw_settled(yaw, target))

    def test_ned_yaw_rate_sign(self):
        self.assertEqual(enu_yaw_rate_to_ned(0.3), -0.3)

    def test_direct_leg_heads_for_the_goal_and_slows_down(self):
        direction, speed = direct_leg_command([2.0, 0.0, 0.0])
        np.testing.assert_allclose(direction, [1.0, 0.0, 0.0])
        self.assertAlmostEqual(speed, 0.3)
        _, near = direct_leg_command([0.15, 0.0, 0.0])
        self.assertLess(near, 0.3)
        self.assertGreaterEqual(near, 0.05)
        zero, stop = direct_leg_command([0.0, 0.0, 0.0])
        self.assertEqual(stop, 0.0)
        self.assertFalse(zero.any())

    def test_direct_leg_timeout(self):
        self.assertAlmostEqual(direct_leg_timeout(1.6), 2 * 1.6 / 0.3 + 20.0)


if __name__ == '__main__':
    unittest.main()
