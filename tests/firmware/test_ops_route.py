"""Actual C route, nonzero test map, ideal motion only; not hardware validation."""
import ctypes as C
import math
import re
import subprocess
import unittest
import test_ops_navigation as nav


class RouteTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        nav.OpsNavigationTests.setUpClass()
        out=nav.ROOT/'.local/ops-navigation-tests'
        text=(nav.ROOT/'firmware/Core/Src/ops_navigation.c').read_text(encoding='utf-8')
        values={'QRcode_X_MM':'20.00f','QRcode_Y_MM':'0.0f',
                'Catch_X_MM_1':'40.00f','Catch_Y_MM_1':'0.0f','Catch_middle_rotate_Yaw':'90.0f',
                'Catch_X_MM_2':'40.00f','Catch_Y_MM_2':'20.00f',
                'Place_rotate_Yaw1':'90.0f','Place_X_MM':'20.00f','Place_Y_MM':'20.00f',
                'Place_rotate_Yaw2':'90.0f','Stacking_X_MM_1':'20.00f','Stacking_Y_MM_1':'0.0f',
                'Stacking_middle_rotate_Yaw':'-90.0f','Stacking_X_MM_2':'0.0f','Stacking_Y_MM_2':'0.0f'}
        for key,value in values.items():
            text=re.sub(r'(#define '+key+r')\s+[^\s]+',r'\g<1> '+value,text)
        (out/'route_fixture.c').write_text(text,encoding='utf-8')
        harness=(out/'harness.c').read_text(encoding='utf-8').replace('"ops_navigation.c"','"route_fixture.c"')
        harness=harness.replace(' key_hold_x=0;', ''' g_ops_route_state=g_ops_route_step=route_request_id=route_dwell_at=route_dwelling=0;
 g_ops_catch_state=g_ops_place_state=g_ops_stacking_state=0;
 key_hold_x=0;''')
        (out/'route_harness.c').write_text(harness,encoding='utf-8')
        dll=out/'ops_route.dll'
        subprocess.run(['gcc','-std=c99','-shared','-Wall','-Wextra','-Werror',
                        '-I'+str(nav.ROOT/'tests/firmware/stubs'),'-I'+str(nav.ROOT/'firmware/Core/Inc'),
                        str(out/'route_harness.c'),'-o',str(dll),'-lm'],check=True)
        cls.c=C.CDLL(str(dll))
        for name in ('ops_nav_rx_byte_isr','ops_nav_motion_permitted','ops_nav_step',
                     'ops_nav_debug_key_start','ops_nav_debug_key_poll'):
            getattr(cls.c,name).argtypes=getattr(nav.OpsNavigationTests.c,name).argtypes
            getattr(cls.c,name).restype=getattr(nav.OpsNavigationTests.c,name).restype

    setUp=nav.OpsNavigationTests.setUp
    feed=nav.OpsNavigationTests.feed
    step=nav.OpsNavigationTests.step
    prime=nav.OpsNavigationTests.prime
    start=nav.OpsNavigationTests.start

    def state(self):return C.c_uint32.in_dll(self.c,'g_ops_route_state').value
    def index(self):return C.c_uint32.in_dll(self.c,'g_ops_route_step').value

    def launch(self):
        self.c.ops_nav_test_route()
        self.assertEqual(self.goal.request,0)
        self.c.ops_nav_debug_key_start(0)
        for tick in (0,10,110,210):
            self.feed(nav.packet(),tick);self.step(tick);self.c.ops_nav_debug_key_poll(tick,1)
        self.assertEqual(self.state(),2)

    def run_to(self,phase):
        x=y=yaw=0.;dwells={};completed=set();requests={};previous=0
        for tick in range(220,60001,10):
            self.feed(nav.packet(x,y,yaw),tick)
            vx,vy,wz=self.step(tick)
            index=self.index()
            if self.goal.request!=previous:
                previous=self.goal.request
                requests[index]=(self.goal.command,self.goal.x,self.goal.y,self.goal.delta_yaw)
            if self.state()==3:
                dwells.setdefault(index,tick)
                self.assertEqual((vx,vy,wz),(0,0,0))
            for old,begin in dwells.items():
                if old<index or self.state()==4:
                    self.assertGreaterEqual(tick-begin,3000)
                    completed.add(old)
            x+=(math.cos(yaw)*vx-math.sin(yaw)*vy)*.01
            y+=(-math.sin(yaw)*vx-math.cos(yaw)*vy)*.01
            yaw+=wz*.01
            self.assertNotEqual(self.state(),5)
            if self.state()==phase:return tick,x,y,yaw,completed,requests
        self.fail('route did not reach requested phase')

    def test_full_order_six_dwells_and_final_hold_correction(self):
        self.launch()
        tick,x,y,yaw,dwells,requests=self.run_to(4)
        self.assertEqual(dwells,{0,1,3,5,7,9})
        self.assertEqual(self.goal.request,10)
        self.assertEqual([requests[i][0] for i in range(10)],[1,1,7,1,7,1,7,1,7,1])
        for i,point in {0:(.02,0),1:(.04,0),3:(.04,.02),5:(.02,.02),7:(.02,0),9:(0,0)}.items():
            self.assertAlmostEqual(requests[i][1],point[0],places=5)
            self.assertAlmostEqual(requests[i][2],point[1],places=5)
        self.assertEqual([requests[i][3] for i in (2,4,6,8)],[90,90,90,-90])
        for t in range(tick+10,tick+12011,10):
            self.feed(nav.packet(x,y,yaw),t);self.assertEqual(self.step(t),(0,0,0))
        self.assertEqual(self.state(),4)
        self.assertTrue(self.c.ops_nav_motion_permitted(t))
        self.feed(nav.packet(x+.02,y,yaw),t+10)
        vx,vy,_=self.step(t+10)
        self.assertLess(math.cos(yaw)*vx-math.sin(yaw)*vy,0)
        self.assertEqual(self.goal.request,10)
        self.assertAlmostEqual(self.debug.target_x,0)
        self.assertAlmostEqual(self.debug.target_y,0)

    def test_all_four_turns_correct_drift_while_heading_error_is_large(self):
        self.launch()
        x=y=yaw=0.; injected=set(); corrected=set()
        for tick in range(220,60001,10):
            self.feed(nav.packet(x,y,yaw),tick)
            vx,vy,wz=self.step(tick)
            index=self.index()
            dx=math.cos(yaw)*vx-math.sin(yaw)*vy
            dy=-math.sin(yaw)*vx-math.cos(yaw)*vy
            if index in injected and index not in corrected:
                self.assertGreater(abs(self.debug.eyaw),20)
                self.assertLess(dx,0);self.assertGreater(dy,0)
                corrected.add(index)
            x+=dx*.01;y+=dy*.01;yaw+=wz*.01
            if (index in (2,4,6,8) and index not in injected and
                    self.debug.ack==self.goal.request):
                self.assertEqual(self.goal.command,7)
                self.assertEqual((self.goal.forward,self.goal.left),(0,0))
                x+=.02;y-=.01;injected.add(index)
            self.assertNotEqual(self.state(),5)
            if self.state()==4:break
        self.assertEqual(self.state(),4)
        self.assertEqual(corrected,{2,4,6,8})

    def test_failures_during_move_dwell_and_final_hold_never_resume(self):
        for phase in (2,3,4):
            for fault in ('rx','gap','ready','stop','override'):
                self.c.test_reset();self.launch()
                tick,x,y,yaw,_,_=self.run_to(phase)
                if fault=='rx':self.c.ops_nav_rx_error_isr()
                if fault=='stop':self.goal.command=2;self.goal.request+=1
                if fault=='override':self.start(.5,0)
                when=tick+200 if fault=='gap' else tick+10
                self.step(when,0 if fault=='ready' else 1)
                self.assertEqual(self.state(),5,(phase,fault))
                request=self.goal.request
                for t in (when+10,when+110):
                    self.feed(nav.packet(x,y,yaw),t);self.step(t)
                self.assertEqual(self.goal.request,request)

    def test_dwell_restarts_after_displacement(self):
        self.launch();tick,x,y,yaw,_,_=self.run_to(3)
        for t in range(tick+10,tick+2010,10):
            self.feed(nav.packet(x,y,yaw),t);self.step(t)
        self.feed(nav.packet(x+.02,y,yaw),t+10);self.step(t+10)
        self.assertEqual(self.state(),2)
        begin=None
        for t in range(t+20,t+5010,10):
            self.feed(nav.packet(x,y,yaw),t);self.step(t)
            if self.state()==3 and begin is None:begin=t
            if self.index()==1:
                self.assertIsNotNone(begin);self.assertGreaterEqual(t-begin,3000);break
        self.assertEqual(self.index(),1)

    def test_motion_timeout_and_key_timeout_abort(self):
        self.launch();self.step(220)
        for t in range(230,221+self.goal.timeout,10):
            self.feed(nav.packet(),t);self.step(t)
        self.assertEqual(self.state(),5)
        self.assertEqual(self.goal.request,1)
        self.c.test_reset();self.c.ops_nav_test_route();self.c.ops_nav_debug_key_start(0)
        self.c.ops_nav_debug_key_poll(5000,1);self.step(5000)
        self.assertEqual(self.state(),5)
        self.assertEqual(self.goal.request,0)

    test_crc_resync_nan_inf_and_partial_timeout=nav.OpsNavigationTests.test_crc_resync_nan_inf_and_partial_timeout
    test_uart_error_overflow_and_controller_lease=nav.OpsNavigationTests.test_uart_error_overflow_and_controller_lease


if __name__=='__main__':unittest.main()
