"""Experimental reversed XY correction: actual C outputs and fault-stop guards.

Synthetic poses only; this does not establish physical axis correctness.
"""
import math
import unittest

import test_ops_navigation as nav


class ReversedCorrectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        nav.OpsNavigationTests.setUpClass()
        cls.c = nav.OpsNavigationTests.c
        cls.tx = nav.OpsNavigationTests.tx

    setUp = nav.OpsNavigationTests.setUp
    feed = nav.OpsNavigationTests.feed
    step = nav.OpsNavigationTests.step
    prime = nav.OpsNavigationTests.prime
    start = nav.OpsNavigationTests.start
    reach_hold = nav.OpsNavigationTests.reach_hold

    def test_positive_and_negative_xy_errors_reverse_independently(self):
        for x, y, expected_vx, expected_vy in (
                (.2, 0, 0, -.15), (-.2, 0, 0, .15),
                (0, .2, -.15, 0), (0, -.2, .15, 0)):
            with self.subTest(x=x, y=y):
                self.c.test_reset()
                self.prime()
                self.start(x, y)
                vx, vy, wz = self.step(10)
                self.assertAlmostEqual(vx, expected_vx, places=5)
                self.assertAlmostEqual(vy, expected_vy, places=5)
                self.assertEqual(wz, 0)
                self.assertAlmostEqual(self.debug.ex, x, places=5)
                self.assertAlmostEqual(self.debug.ey, y, places=5)

    def test_rotated_pose_keeps_transform_and_heading_direction(self):
        self.prime(yaw=math.pi / 2)
        self.start(.2, 0, 95)
        vx, vy, wz = self.step(10)
        self.assertAlmostEqual(vx, -.15, places=5)
        self.assertAlmostEqual(vy, 0, places=5)
        self.assertAlmostEqual(wz, 2 * math.radians(5), places=5)

    def test_hold_disturbance_reverses_xy_then_still_times_out(self):
        self.reach_hold()
        self.feed(nav.packet(.02, .08), 220)
        vx, vy, wz = self.step(220)
        self.assertLess(vx, 0)
        self.assertGreater(vy, 0)
        self.assertEqual(wz, 0)
        for tick in range(320, 10221, 100):
            self.feed(nav.packet(.02, .08), tick)
            result = self.step(tick)
        self.assertEqual(result, (0, 0, 0))
        self.assertEqual(self.debug.state, 8)

    test_crc_resync_nan_inf_and_partial_timeout = nav.OpsNavigationTests.test_crc_resync_nan_inf_and_partial_timeout
    test_hold_explicit_stop_and_link_recovery_never_resume = nav.OpsNavigationTests.test_hold_explicit_stop_and_link_recovery_never_resume
    test_uart_error_overflow_and_controller_lease = nav.OpsNavigationTests.test_uart_error_overflow_and_controller_lease
    test_pose_jump_timeout_and_explicit_stop = nav.OpsNavigationTests.test_pose_jump_timeout_and_explicit_stop


if __name__ == '__main__':
    unittest.main()
