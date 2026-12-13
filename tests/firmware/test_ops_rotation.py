"""OPS fixed-position rotation against actual C; synthetic poses, not hardware."""
import ctypes as C
import math
import unittest

import test_ops_navigation as harness

packet = harness.packet


class OpsRotationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not hasattr(harness.OpsNavigationTests, 'c'):
            harness.OpsNavigationTests.setUpClass()
        cls.c = harness.OpsNavigationTests.c
        cls.c.ops_nav_rotate_in_place.argtypes = [C.c_float]
        cls.c.ops_nav_rotate_in_place.restype = C.c_uint32
        cls.c.ops_nav_rotate_90.argtypes = []
        cls.c.ops_nav_rotate_90.restype = C.c_uint32

    setUp = harness.OpsNavigationTests.setUp
    feed = harness.OpsNavigationTests.feed
    step = harness.OpsNavigationTests.step
    prime = harness.OpsNavigationTests.prime

    def test_submission_busy_invalid_and_locked_target(self):
        self.assertEqual(self.c.ops_nav_rotate_90(), 0)
        self.prime(.3, -.2, math.radians(15))
        for angle in (float('nan'), float('inf'), 181, -181):
            self.assertEqual(self.c.ops_nav_rotate_in_place(angle), 0)
        request = self.c.ops_nav_rotate_90()
        self.assertGreater(request, 0)
        self.assertEqual(self.c.ops_nav_rotate_90(), 0)
        self.assertEqual(self.step(10)[:2], (0, 0))
        self.assertEqual(self.debug.ack, request)
        self.assertAlmostEqual(self.debug.target_x, .3)
        self.assertAlmostEqual(self.debug.target_y, -.2)
        self.assertAlmostEqual(self.debug.target_yaw, 105, places=4)
        self.assertEqual(self.c.ops_nav_rotate_90(), 0)

    def test_large_heading_error_corrects_drift_at_all_headings(self):
        for yaw in (0, math.pi/2, -math.pi/2, math.radians(170)):
            self.c.test_reset(); self.prime(.3, -.2, yaw)
            self.c.ops_nav_rotate_90(); self.step(10)
            self.feed(packet(.32, -.21, yaw), 20)
            vx, vy, wz = self.step(20)
            # Body -> OPS: +X forward, +Y right, CCW yaw positive.
            dx = math.cos(yaw)*vx - math.sin(yaw)*vy
            dy = -math.sin(yaw)*vx - math.cos(yaw)*vy
            self.assertLess(dx, 0); self.assertGreater(dy, 0)
            self.assertGreater(wz, 0)
            self.assertLessEqual(math.hypot(vx, vy), self.goal.speed + 1e-6)
            self.assertAlmostEqual(self.debug.target_x, .3)
            self.assertAlmostEqual(self.debug.target_y, -.2)

    def test_small_drift_deadband_and_speed_limits(self):
        self.prime(); self.c.ops_nav_rotate_90(); self.step(10)
        self.assertAlmostEqual(self.goal.speed, .30)
        self.feed(packet(.003, .003), 20)
        self.assertEqual(self.step(20)[:2], (0, 0))
        self.feed(packet(.006, .006), 30)
        vx, vy, _ = self.step(30)
        self.assertAlmostEqual(math.hypot(vx, vy), .02, places=6)
        self.assertGreater(abs(vx), .01); self.assertGreater(abs(vy), .01)
        for t in range(40, 141, 10):
            self.feed(packet(.006 + (t-30)*.002, .006), t)
            vx, vy, wz = self.step(t)
            self.assertLessEqual(math.hypot(vx, vy), self.goal.speed + 1e-6)
            self.assertLessEqual(abs(wz), self.goal.wz + 1e-6)

    def test_ideal_rotation_with_drift_and_yaw_wrap_reaches_and_stops(self):
        for angle, yaw in ((90, 0), (-90, 0), (90, math.radians(170)), (-90, math.radians(-170)),
                           (180, math.pi/2), (-180, math.pi), (-90, 3*math.pi/2)):
            self.c.test_reset(); self.prime(.3, -.2, yaw)
            self.assertGreater(self.c.ops_nav_rotate_in_place(angle), 0)
            self.step(10)
            x, y, target_yaw = .3, -.2, yaw + math.radians(angle)
            for t in range(20, 10011, 10):
                # Inject drift early, while yaw error still exceeds 20 degrees.
                if t == 100:
                    x += .025; y -= .015
                self.feed(packet(x, y, yaw), t)
                vx, vy, wz = self.step(t)
                x += (math.cos(yaw)*vx-math.sin(yaw)*vy)*.01
                y += (-math.sin(yaw)*vx-math.cos(yaw)*vy)*.01
                yaw += wz*.01
                if self.debug.state == 3:
                    break
            self.assertEqual(self.debug.state, 3, (angle, x, y, yaw))
            self.assertLessEqual(math.hypot(x-.3, y+.2), .0051)
            self.assertLessEqual(abs(math.remainder(yaw-target_yaw, 2*math.pi)), math.radians(2.1))
            self.feed(packet(x+.02, y, yaw), t+10)
            self.assertEqual(self.step(t+10), (0, 0, 0))

    def test_link_loss_fault_not_ready_and_timeout_stop_without_resume(self):
        for failure, expected in (('link', 5), ('rx', 6), ('ready', 5), ('timeout', 8)):
            self.c.test_reset(); self.prime()
            self.c.ops_nav_rotate_90(); self.assertGreater(self.step(10)[2], 0)
            if failure == 'link':
                result = self.step(161)
            elif failure == 'rx':
                self.c.ops_nav_rx_error_isr(); result = self.step(20)
            elif failure == 'ready':
                result = self.step(20, ready=0)
            else:
                self.assertEqual(self.goal.timeout, 20000)
                for t in range(20, 10 + self.goal.timeout, 10):
                    self.feed(packet(), t)
                    self.assertGreater(self.step(t)[2], 0)
                deadline = 10 + self.goal.timeout
                self.feed(packet(), deadline)
                result = self.step(deadline)
            self.assertEqual(result, (0, 0, 0))
            self.assertEqual(self.debug.state, expected)
            for t in (20020, 20030):
                self.feed(packet(), t)
                self.assertEqual(self.step(t), (0, 0, 0))

    def test_crc_and_explicit_stop(self):
        self.prime(); self.c.ops_nav_rotate_90(); self.step(10)
        corrupt = bytearray(packet()); corrupt[-1] ^= 1
        self.feed(corrupt, 100); self.step(100)
        self.assertGreater(self.debug.bad, 0)
        self.assertEqual(self.step(161), (0, 0, 0))
        self.c.test_reset(); self.prime(); self.c.ops_nav_rotate_90(); self.step(10)
        self.goal.command = 2; self.goal.request += 1
        self.assertEqual(self.step(20), (0, 0, 0))
        self.assertEqual(self.debug.state, 4)


if __name__ == '__main__':
    unittest.main()
