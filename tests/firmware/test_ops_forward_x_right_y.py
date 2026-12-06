"""Actual C controller; synthetic forward-X/right-Y installation, no hardware."""
import math
import unittest
import test_ops_navigation as nav


class ForwardXRightYTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        nav.OpsNavigationTests.setUpClass()
        cls.c=nav.OpsNavigationTests.c
        cls.tx=nav.OpsNavigationTests.tx

    setUp=nav.OpsNavigationTests.setUp
    feed=nav.OpsNavigationTests.feed
    step=nav.OpsNavigationTests.step
    prime=nav.OpsNavigationTests.prime
    start=nav.OpsNavigationTests.start
    reach_hold=nav.OpsNavigationTests.reach_hold

    def test_absolute_world_axes_at_multiple_headings(self):
        for yaw in (0, math.pi/2, -.7):
            for x,y in ((.2,0),(-.2,0),(0,.2),(0,-.2)):
                self.c.test_reset();self.prime(yaw=yaw)
                self.start(x,y,math.degrees(yaw))
                vx,vy,wz=self.step(10)
                # Independent physical projection into the new OPS world frame.
                dx=math.cos(yaw)*vx-math.sin(yaw)*vy
                dy=-math.sin(yaw)*vx-math.cos(yaw)*vy
                self.assertAlmostEqual(dx,x*.75,places=5)
                self.assertAlmostEqual(dy,y*.75,places=5)
                self.assertAlmostEqual(wz,0,places=5)

    def test_relative_forward_and_left_capture(self):
        for yaw in (0, math.pi/2, -.7):
            for forward,left in ((.1,0),(0,.1)):
                self.c.test_reset();self.prime(.3,.4,yaw)
                self.assertGreater(self.c.ops_nav_move_relative(forward,left,0),0)
                vx,vy,_=self.step(10)
                self.assertAlmostEqual(self.debug.target_x,.3+math.cos(yaw)*forward-math.sin(yaw)*left,places=5)
                self.assertAlmostEqual(self.debug.target_y,.4-math.sin(yaw)*forward-math.cos(yaw)*left,places=5)
                self.assertAlmostEqual(vx,forward,places=5)
                self.assertAlmostEqual(vy,left,places=5)

    def test_timed_world_y_is_right_and_x_is_forward(self):
        for x,y in ((.1,0),(0,.1)):
            self.c.test_reset();self.prime()
            self.goal.left=x;self.goal.forward=y
            self.goal.command=6;self.goal.request=1
            vx,vy,wz=self.step(10)
            self.assertAlmostEqual(vx,x,places=5)
            self.assertAlmostEqual(vy,-y,places=5)
            self.assertEqual(wz,0)

    def test_synthetic_hold_converges_and_stays_stopped(self):
        for target_x,target_y in ((.1,0),(0,.1),(-.1,-.1)):
            self.c.test_reset();self.prime()
            self.assertGreater(self.c.ops_nav_hold_at(target_x,target_y,0),0)
            x=y=0
            for tick in range(10,4011,10):
                self.feed(nav.packet(x,y),tick)
                vx,vy,wz=self.step(tick)
                x+=vx*.01;y-=vy*.01
                self.assertEqual(wz,0)
            self.assertEqual(self.debug.state,11)
            self.assertLessEqual(math.hypot(x-target_x,y-target_y),.0051)
            self.assertEqual((vx,vy,wz),(0,0,0))

    test_crc_resync_nan_inf_and_partial_timeout=nav.OpsNavigationTests.test_crc_resync_nan_inf_and_partial_timeout
    test_hold_explicit_stop_and_link_recovery_never_resume=nav.OpsNavigationTests.test_hold_explicit_stop_and_link_recovery_never_resume
    test_uart_error_overflow_and_controller_lease=nav.OpsNavigationTests.test_uart_error_overflow_and_controller_lease
    test_pose_jump_timeout_and_explicit_stop=nav.OpsNavigationTests.test_pose_jump_timeout_and_explicit_stop


if __name__=='__main__':
    unittest.main()
