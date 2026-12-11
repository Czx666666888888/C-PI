"""Three-stage sequencing with actual C and nonzero synthetic test waypoints."""
import ctypes as C
import math
from pathlib import Path
import re
import subprocess
import unittest
import test_ops_navigation as nav


class PlaceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        nav.OpsNavigationTests.setUpClass()
        out=nav.ROOT/'.local/ops-navigation-tests'
        source=(nav.ROOT/'firmware/Core/Src/ops_navigation.c').read_text(encoding='utf-8')
        for key,value in {'Place_rotate_Yaw1':'90.0f','Place_X_MM':'30.00f',
                          'Place_Y_MM':'-30.00f','Place_rotate_Yaw2':'90.0f'}.items():
            source=re.sub(r'(#define '+key+r')\s+[^\s]+',r'\g<1> '+value,source)
        (out/'place_fixture.c').write_text(source,encoding='utf-8')
        harness=(out/'harness.c').read_text(encoding='utf-8')
        harness=harness.replace('#include "ops_navigation.c"','#include "place_fixture.c"')
        harness=harness.replace(' key_hold_x=0;', ' g_ops_place_state=0;place_request_id=0;\n key_hold_x=0;')
        (out/'place_harness.c').write_text(harness,encoding='utf-8')
        dll=out/'ops_place.dll'
        subprocess.run(['gcc','-std=c99','-shared','-Wall','-Wextra','-Werror',
                        '-I'+str(nav.ROOT/'tests/firmware/stubs'),
                        '-I'+str(nav.ROOT/'firmware/Core/Inc'),
                        str(out/'place_harness.c'),'-o',str(dll),'-lm'],check=True)
        cls.c=C.CDLL(str(dll))
        for name in ('ops_nav_rx_byte_isr','ops_nav_motion_permitted','ops_nav_step',
                     'ops_nav_debug_key_start','ops_nav_debug_key_poll','ops_nav_move_to'):
            getattr(cls.c,name).argtypes=getattr(nav.OpsNavigationTests.c,name).argtypes
            getattr(cls.c,name).restype=getattr(nav.OpsNavigationTests.c,name).restype

    setUp=nav.OpsNavigationTests.setUp
    feed=nav.OpsNavigationTests.feed
    step=nav.OpsNavigationTests.step
    prime=nav.OpsNavigationTests.prime
    start=nav.OpsNavigationTests.start

    def stage(self):
        return C.c_uint32.in_dll(self.c,'g_ops_place_state').value

    def launch(self):
        self.c.ops_nav_Place()
        self.assertEqual(self.goal.request,0)
        self.c.ops_nav_debug_key_start(0)
        for tick in (0,10,110,210):
            self.feed(nav.packet(),tick);self.step(tick)
            self.c.ops_nav_debug_key_poll(tick,1)
        self.assertEqual(self.stage(),2)

    def test_sequence_waits_for_each_reached_and_finishes_once(self):
        self.launch()
        x=y=yaw=0
        stages={2}
        for tick in range(220,15001,10):
            self.feed(nav.packet(x,y,yaw),tick)
            vx,vy,wz=self.step(tick)
            stages.add(self.stage())
            x+=(math.cos(yaw)*vx-math.sin(yaw)*vy)*.01
            y+=(-math.sin(yaw)*vx-math.cos(yaw)*vy)*.01
            yaw+=wz*.01
            if self.stage()==5:break
        self.assertEqual(stages,{2,3,4,5})
        self.assertEqual(self.goal.request,3)
        self.assertEqual(self.debug.state,3)
        self.assertLess(math.hypot(x-.03,y+.03),.0051)
        self.assertLess(abs(yaw-math.radians(self.debug.target_yaw)),math.radians(2.1))
        # Each turn is relative to its actual start, so tolerance can accumulate.
        self.assertLess(abs(math.radians(self.debug.target_yaw)-math.pi),math.radians(2.1))
        self.c.ops_nav_Place()  # completed boot sequence cannot accidentally restart
        self.feed(nav.packet(x,y,yaw),tick+10)
        self.assertEqual(self.step(tick+10),(0,0,0))
        self.assertEqual(self.goal.request,3)

    def test_fault_stop_override_and_timeout_never_advance(self):
        for fault in ('rx','link','ready','stop','override','timeout'):
            self.c.test_reset();self.launch();self.step(220)
            if fault=='rx':self.c.ops_nav_rx_error_isr()
            if fault=='stop':self.goal.command=2;self.goal.request+=1
            if fault=='override':self.start(.5,0)
            if fault=='timeout':
                for t in range(230,221+self.goal.timeout,10):
                    self.feed(nav.packet(),t);self.step(t)
            else:self.step(400 if fault=='link' else 230,0 if fault=='ready' else 1)
            self.assertEqual(self.stage(),6,fault)
            request=self.goal.request
            for t in (230+self.goal.timeout,330+self.goal.timeout):
                self.feed(nav.packet(),t);self.step(t)
            self.assertEqual(self.goal.request,request,fault)

    def test_key_wait_is_bounded_and_does_not_start_without_pose(self):
        self.c.ops_nav_Place();self.c.ops_nav_debug_key_start(0)
        self.c.ops_nav_debug_key_poll(5000,1);self.step(5000)
        self.assertEqual(self.stage(),6)
        self.assertEqual(self.goal.request,0)

    test_crc_resync_nan_inf_and_partial_timeout=nav.OpsNavigationTests.test_crc_resync_nan_inf_and_partial_timeout
    test_uart_error_overflow_and_controller_lease=nav.OpsNavigationTests.test_uart_error_overflow_and_controller_lease


if __name__=='__main__':unittest.main()
