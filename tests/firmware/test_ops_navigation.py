"""Actual C OPS9 parser/controller, synthetic poses and ideal chassis only.
Not hardware, wheel traction, IMU latency or accuracy validation.
"""
import ctypes as C
import math
from pathlib import Path
import shutil
import struct
import subprocess
import unittest

ROOT = Path(__file__).resolve().parents[2]


class Pose(C.Structure):
    _fields_ = [(n, C.c_float) for n in ('x', 'y', 'yaw', 'yaw_deg')] + [
        (n, C.c_uint32) for n in ('tick', 'age', 'frames')] + [('valid', C.c_uint8)]


class Goal(C.Structure):
    _fields_ = [(n, C.c_float) for n in ('x', 'y', 'yaw_deg', 'speed', 'wz')] + [
        (n, C.c_uint32) for n in ('timeout', 'command', 'request')] + [
        (n, C.c_float) for n in ('forward', 'left', 'delta_yaw')] + [('hold', C.c_uint32)]


class Debug(C.Structure):
    _fields_ = [(n, C.c_uint32) for n in ('state', 'ack', 'bad', 'rxerr', 'jumps')] + [
        (n, C.c_float) for n in ('ex', 'ey', 'eyaw', 'vx', 'vy', 'wz', 'target_x', 'target_y', 'target_yaw')]


def packet(x=0., y=0., yaw=0.):
    data = b'\x5c' + struct.pack('<fff', x, y, yaw)
    crc = 0xff
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8c if crc & 1 else 0)
    return data + bytes([crc])


class OpsNavigationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not shutil.which('gcc'):
            raise unittest.SkipTest('GCC is required for actual C host tests')
        out = ROOT / '.local/ops-navigation-tests'
        out.mkdir(exist_ok=True)
        source = out / 'harness.c'
        source.write_text('''#include "ops_navigation.c"
/* Navigation fixtures intentionally have no active Pi visual task. */
void pi_link_get_control_target(pi_target_t *target) { memset(target,0,sizeof(*target)); }
uint8_t pi_link_heartbeat_online(void) { return 0U; }
void test_reset(void) {
 key_hold_x=0;key_hold_y=.10f;straight_axis=0;
 key_waiting=key_stable=0; key_at=key_stable_at=key_frames=key_request=key_rx_errors=0;
 g_ops_debug_key_state=0;
 g_ops_debug_y10cm_trigger=g_ops_debug_y10cm_request_id=0;
 head=tail=0;rx_fault_epoch=seen_fault_epoch=last_byte_tick=0;
 used=have_pose=streak=running=settling=arming=relative_pending=holding=0;
 goal_at=settle_at=settle_frame=control_tick=0;
 memset((void*)&g_ops_pose,0,sizeof(g_ops_pose));
 memset((void*)&g_ops_nav,0,sizeof(g_ops_nav));
 memset((void*)&g_ops_goal,0,sizeof(g_ops_goal));
 g_ops_goal.max_speed_mps=.15f;g_ops_goal.max_wz_radps=.4f;g_ops_goal.timeout_ms=10000;
}
''', encoding='utf-8')
        dll = out / 'ops_navigation.dll'
        subprocess.run(['gcc', '-std=c99', '-shared', '-O2', '-Wall', '-Wextra', '-Werror',
                        '-I'+str(ROOT/'tests/firmware/stubs'),
                        '-I'+str(ROOT/'firmware/Core/Inc'), '-I'+str(ROOT/'firmware/Core/Src'),
                        str(source), '-o', str(dll), '-lm'], check=True)
        cls.c = C.CDLL(str(dll))
        cls.c.ops_nav_rx_byte_isr.argtypes = [C.c_uint8, C.c_uint32]
        cls.c.ops_nav_motion_permitted.argtypes = [C.c_uint32]
        cls.c.ops_nav_motion_permitted.restype = C.c_uint8
        cls.c.ops_nav_step.argtypes = [C.c_uint32, C.c_uint8] + [C.POINTER(C.c_float)]*3
        cls.c.ops_nav_move_to.argtypes = [C.c_float]*3
        cls.c.ops_nav_move_to.restype = C.c_uint32
        cls.c.ops_nav_hold_at.argtypes = [C.c_float]*3
        cls.c.ops_nav_hold_at.restype = C.c_uint32
        cls.c.ops_nav_debug_y10cm.restype = C.c_uint32
        cls.c.ops_nav_debug_key_start.argtypes = [C.c_uint32]
        cls.c.ops_nav_debug_key_poll.argtypes = [C.c_uint32,C.c_uint8]
        cls.c.ops_nav_forward.argtypes = [C.c_float]
        cls.c.ops_nav_forward.restype = C.c_uint32
        cls.c.ops_nav_move_relative.argtypes = [C.c_float]*3
        cls.c.ops_nav_move_relative.restype = C.c_uint32
        txroot = ROOT/'OPS9/firmware/ops9_sdi_20261125'
        txsource = out/'transmitter.c'
        txsource.write_text('''#include "ops_core.h"
#include "ops_config.h"
void test_emit(int32_t x,int32_t y,float yaw,uint8_t out[14]){
 OpsGeometry g;OpsPose p={0,0,0};
 ops_geometry(&g,OPS_AXIS_X_DEG,OPS_AXIS_Y_DEG,0,0,0,0,
  OPS_DIAMETER_X_MM,OPS_DIAMETER_Y_MM,OPS_PPR_X,OPS_PPR_Y);
 g.yaw_xy_sign=OPS_YAW_TO_XY_SIGN;
 ops_integrate(&p,&g,x,y,yaw);ops_packet(out,&p);
}
''', encoding='utf-8')
        txdll = out/'ops_transmitter.dll'
        subprocess.run(['gcc', '-std=c99', '-shared', '-O0', '-I'+str(txroot),
                        str(txsource), str(txroot/'ops_core.c'),
                        str(txroot/'vendor/witmotion/wit_c_sdk.c'), '-o', str(txdll), '-lm'], check=True)
        cls.tx = C.CDLL(str(txdll))
        cls.tx.test_emit.argtypes = [C.c_int32, C.c_int32, C.c_float, C.POINTER(C.c_uint8)]

    def setUp(self):
        self.c.test_reset()
        self.pose = Pose.in_dll(self.c, 'g_ops_pose')
        self.goal = Goal.in_dll(self.c, 'g_ops_goal')
        self.debug = Debug.in_dll(self.c, 'g_ops_nav')

    def feed(self, data, tick):
        for b in data:
            self.c.ops_nav_rx_byte_isr(b, tick & 0xffffffff)

    def step(self, tick, ready=1):
        out = [C.c_float() for _ in range(3)]
        self.c.ops_nav_step(tick & 0xffffffff, ready, *[C.byref(x) for x in out])
        return tuple(x.value for x in out)

    def prime(self, x=0, y=0, yaw=0, tick=0):
        self.feed(packet(x, y, yaw), tick); self.step(tick)
        self.feed(packet(x, y, yaw), tick+10); self.step(tick+10)
        self.assertTrue(self.pose.valid)

    def start(self, x, y, yaw_deg=0):
        self.goal.x, self.goal.y, self.goal.yaw_deg = x, y, yaw_deg
        self.goal.command = 1
        self.goal.request += 1  # Commit mailbox LAST.

    def test_debug_absolute_y10cm_is_one_shot_and_holds_heading(self):
        trigger = C.c_uint32.in_dll(self.c, 'g_ops_debug_y10cm_trigger')
        result = C.c_uint32.in_dll(self.c, 'g_ops_debug_y10cm_request_id')
        self.c.ops_nav_debug_poll()
        self.assertEqual(self.goal.request, 0)  # No boot motion.
        trigger.value=1; self.c.ops_nav_debug_poll()
        self.assertEqual((trigger.value,result.value), (0,0))  # No pose, no deferred retry.
        self.prime(.03, -.02, math.radians(10))
        self.c.ops_nav_debug_poll(); self.assertEqual(self.goal.request, 0)
        trigger.value=1; self.c.ops_nav_debug_poll()
        self.assertGreater(result.value, 0)
        self.assertAlmostEqual(self.goal.x, 0)
        self.assertAlmostEqual(self.goal.y, .10)
        self.assertAlmostEqual(self.goal.yaw_deg, 10, places=4)
        self.assertAlmostEqual(self.goal.speed, 1.0)
        self.assertEqual(self.goal.timeout, 10000)
        req=self.goal.request
        self.c.ops_nav_debug_poll(); self.assertEqual(self.goal.request, req)
        self.step(10)
        self.assertEqual(self.debug.state, 2)
        self.assertAlmostEqual(self.debug.target_y, .10)  # Absolute, not start_y + .10.
        self.feed(packet(.015,.04,math.radians(10)),80); self.step(80)
        self.feed(packet(0,.10,math.radians(10)),140); self.step(140)
        self.feed(packet(0,.10,math.radians(10)),240); self.step(240)
        self.feed(packet(0,.10,math.radians(10)),340)
        self.assertEqual(self.step(340), (0,0,0))
        self.assertEqual(self.debug.state, 11)

    def test_absolute_api_busy_invalid_and_rx_fault_stop(self):
        self.assertEqual(self.c.ops_nav_move_to(0,.1,0), 0)
        self.prime()
        for args in ((float('nan'),.1,0),(0,float('inf'),0),(101,0,0),(0,0,float('nan'))):
            self.assertEqual(self.c.ops_nav_move_to(*args), 0)
        req=self.c.ops_nav_move_to(0,.1,0)
        self.assertGreater(req,0)
        self.assertEqual(self.c.ops_nav_move_to(1,1,0),0)  # Pending.
        self.assertGreater(self.step(10)[0], 0)
        self.assertEqual(self.c.ops_nav_move_to(1,1,0),0)  # Running.
        self.c.ops_nav_rx_error_isr()
        self.assertEqual(self.step(20), (0,0,0))
        self.assertEqual(self.debug.state,6)
        self.feed(packet(),30);self.step(30)
        self.feed(packet(),40);self.step(40)
        self.assertEqual(self.step(50), (0,0,0))  # No automatic old-goal resume.
        self.assertEqual(self.goal.request,req)

    def test_key_waits_for_ready_and_fresh_stream_then_submits_once(self):
        state=C.c_uint32.in_dll(self.c,'g_ops_debug_key_state')
        self.c.ops_nav_debug_key_poll(0,1)
        self.assertEqual(self.goal.request,0)  # No physical KEY/start call.
        self.c.ops_nav_debug_key_start(0)
        self.c.ops_nav_debug_key_poll(10,1);self.assertEqual(self.goal.request,0)
        self.prime(yaw=math.radians(5),tick=100)
        self.c.ops_nav_debug_key_poll(110,0);self.assertEqual(self.goal.request,0)
        for t in (120,220):
            self.feed(packet(yaw=math.radians(5)),t);self.step(t)
            self.c.ops_nav_debug_key_poll(t,1)
            self.assertEqual(self.goal.request,0)
        self.feed(packet(yaw=math.radians(5)),320);self.step(320)
        self.c.ops_nav_debug_key_poll(320,1)
        self.assertEqual(state.value,2);req=self.goal.request
        self.assertGreater(req,0);self.assertAlmostEqual(self.goal.y,.10)
        self.assertAlmostEqual(self.goal.x,0);self.assertAlmostEqual(self.goal.yaw_deg,5,places=4)
        self.assertGreater(self.step(330)[0],0)
        self.c.ops_nav_rx_error_isr();self.assertEqual(self.step(340),(0,0,0))
        for t in (400,500,600,700):
            self.feed(packet(),t);self.step(t);self.c.ops_nav_debug_key_poll(t,1)
        self.assertEqual(self.goal.request,req)
        self.assertEqual(self.step(710),(0,0,0))  # Fault recovery never replays KEY move.

    def test_key_wait_times_out_and_explicit_stop_cancels(self):
        state=C.c_uint32.in_dll(self.c,'g_ops_debug_key_state')
        self.c.ops_nav_debug_key_start(0)
        self.c.ops_nav_debug_key_poll(5000,1)
        self.assertEqual(state.value,3);self.prime(tick=5100)
        self.c.ops_nav_debug_key_poll(5400,1);self.assertEqual(self.goal.request,0)
        self.c.test_reset();self.c.ops_nav_debug_key_start(0)
        self.goal.command=2;self.goal.request=1;self.step(10)
        self.c.ops_nav_debug_key_poll(10,1)
        self.assertEqual(state.value,4)
        self.prime(tick=100);self.c.ops_nav_debug_key_poll(400,1)
        self.assertEqual(self.goal.request,1)

    def test_key_stability_resets_on_rx_error_and_stale_pose(self):
        self.c.ops_nav_debug_key_start(0);self.prime(tick=0)
        self.c.ops_nav_debug_key_poll(10,1)
        self.c.ops_nav_rx_error_isr();self.step(100)
        self.c.ops_nav_debug_key_poll(100,1)
        self.prime(tick=110);self.c.ops_nav_debug_key_poll(120,1)
        self.feed(packet(),220);self.step(220);self.c.ops_nav_debug_key_poll(220,1)
        self.assertEqual(self.goal.request,0)
        self.step(400);self.c.ops_nav_debug_key_poll(400,1)
        self.assertEqual(self.goal.request,0)
        self.prime(tick=410);self.c.ops_nav_debug_key_poll(420,1)
        for t in (520,620):
            self.feed(packet(),t);self.step(t);self.c.ops_nav_debug_key_poll(t,1)
        self.assertGreater(self.goal.request,0)

    def reach_hold(self):
        self.prime(y=.1)
        self.assertGreater(self.c.ops_nav_hold_at(0,.1,0),0)
        self.step(10)
        for t in (110,210):
            self.feed(packet(y=.1),t);self.step(t)
        self.assertEqual(self.debug.state,11)
        self.assertTrue(self.c.ops_nav_motion_permitted(210))

    def test_hold_indefinitely_and_corrects_displaced_xy_and_yaw(self):
        self.reach_hold();req=self.goal.request
        for t in range(310,20211,100):
            self.feed(packet(y=.1),t)
            self.assertEqual(self.step(t),(0,0,0))
        self.assertEqual(self.debug.state,11)
        self.feed(packet(.02,.08,math.radians(5)),20310)
        vx,vy,wz=self.step(20310)
        self.assertGreater(vx,0);self.assertLess(vy,0);self.assertLess(wz,0)
        self.assertLessEqual(math.hypot(vx,vy),1.000001)
        self.assertEqual(self.debug.state,2)
        self.assertEqual(self.goal.request,req)
        self.assertAlmostEqual(self.debug.target_x,0);self.assertAlmostEqual(self.debug.target_y,.1)
        for t in (20410,20510,20610):
            self.feed(packet(y=.1),t);self.step(t)
        self.assertEqual(self.debug.state,11)

    def test_hold_explicit_stop_and_link_recovery_never_resume(self):
        for failure in ('stop','gap','rx','jump','ready'):
            self.c.test_reset();self.reach_hold()
            if failure=='stop':self.goal.command=2;self.goal.request+=1
            elif failure=='rx':self.c.ops_nav_rx_error_isr()
            elif failure=='jump':self.feed(packet(1,.1),220)
            t=400 if failure=='gap' else 220
            self.assertEqual(self.step(t,0 if failure=='ready' else 1),(0,0,0))
            self.assertFalse(self.c.ops_nav_motion_permitted(t))
            for tick in (t+10,t+20,t+100):
                self.feed(packet(.02,.08),tick)
                self.assertEqual(self.step(tick),(0,0,0))
            self.assertNotEqual(self.debug.state,11)

    def test_hold_disturbance_correction_has_its_own_timeout(self):
        self.reach_hold()
        for t in range(310,12211,100):
            self.feed(packet(y=.1),t);self.step(t)
        self.feed(packet(y=.08),12310);self.assertGreater(self.step(12310)[0],0)
        for t in range(12410,22311,100):
            self.feed(packet(y=.08),t);result=self.step(t)
        self.assertEqual(result,(0,0,0));self.assertEqual(self.debug.state,8)
        self.feed(packet(y=.08),22410);self.assertEqual(self.step(22410),(0,0,0))

    def test_hold_one_metre_with_one_mps_and_new_limits(self):
        self.prime()
        req=self.c.ops_nav_hold_at(0,1,0)
        self.assertGreater(req,0)
        vx,vy,wz=self.step(10)
        self.assertEqual(self.debug.state,2)
        self.assertAlmostEqual(vx,1.0);self.assertAlmostEqual(vy,0)
        self.assertEqual(self.goal.hold,1)
        self.assertAlmostEqual(self.goal.speed,1);self.assertAlmostEqual(self.goal.wz,1)
        self.goal.speed=2.;self.goal.wz=1.;self.goal.request+=1
        self.step(20);self.assertNotEqual(self.debug.state,9)
        self.goal.speed=2.01;self.goal.request+=1
        self.step(30);self.assertEqual(self.debug.state,9)
        self.goal.speed=2.;self.goal.wz=1.01;self.goal.request+=1
        self.step(40);self.assertEqual(self.debug.state,9)

    def test_startup_and_complete_frames_required(self):
        self.assertEqual(self.step(0), (0, 0, 0))
        self.start(0, .2)
        self.assertEqual(self.step(1), (0, 0, 0))
        f = packet()
        self.feed(f[:7], 2); self.step(2); self.assertEqual(self.pose.frames, 0)
        self.feed(f[7:], 3); self.step(3); self.assertFalse(self.pose.valid)
        self.feed(f, 4); self.step(4); self.assertTrue(self.pose.valid)
        self.assertEqual(self.step(5), (0, 0, 0))  # Rejected goal never auto-arms.

    def test_actual_c8_transmitter_to_cboard_receiver(self):
        for nx, ny, yaw in ((0, 1024, 0), (-1024, 0, 0), (0, 1024, math.pi/2)):
            self.c.test_reset()
            out = (C.c_uint8*14)()
            self.tx.test_emit(nx, ny, yaw, out)
            for t in (0, 10):
                self.feed(bytes(out), t); self.step(t)
            self.assertTrue(self.pose.valid)
            if ny == 1024 and yaw == 0:
                self.assertAlmostEqual(self.pose.y, math.pi*.058, places=6)
                self.start(self.pose.x, self.pose.y+.2)
            elif nx < 0:
                self.assertLess(self.pose.x, 0)
                self.start(self.pose.x-.2, self.pose.y)
            else:
                self.assertGreater(self.pose.x, 0)
                self.assertGreater(self.pose.y, 0)
                self.start(self.pose.x+.2, self.pose.y, 90)
            vx, vy, _ = self.step(10)
            if nx < 0:
                self.assertLess(vy, 0)
            else:
                self.assertGreater(vx, 0)

    def test_crc_resync_nan_inf_and_partial_timeout(self):
        f = bytearray(packet()); f[-1] ^= 1
        self.feed(b'noise'+f+packet()+packet(), 0); self.step(0)
        self.assertTrue(self.pose.valid)
        frames = self.pose.frames
        for bad in (packet(float('nan')), packet(float('inf')), packet(101)):
            self.feed(bad, 10); self.step(10)
        self.assertEqual(self.pose.frames, frames)
        self.feed(packet()[:5], 20); self.step(20)
        self.feed(packet(), 60); self.step(60)
        self.assertGreater(self.debug.bad, 0)

    def test_measured_axes_and_rotated_body_transform(self):
        self.prime(); self.start(.2, 0)
        vx, vy, wz = self.step(10)
        self.assertGreater(vx, 0); self.assertAlmostEqual(vy, 0); self.assertAlmostEqual(wz, 0)
        self.start(0, .2)
        vx, vy, _ = self.step(11)
        self.assertAlmostEqual(vx, 0); self.assertLess(vy, 0)
        self.c.test_reset(); self.prime(yaw=math.pi/2)
        self.start(0, -.2, 90)
        vx, vy, wz = self.step(10)
        self.assertGreater(vx, 0); self.assertAlmostEqual(vy, 0, places=6)
        self.assertAlmostEqual(wz, 0, places=6)

    def test_yaw_wrap_and_align_before_translation(self):
        self.prime(yaw=math.radians(170)); self.start(0, .2, -170)
        vx, vy, wz = self.step(10)
        self.assertEqual((vx, vy), (0, 0)); self.assertGreater(wz, 0)
        self.assertAlmostEqual(self.debug.eyaw, 20, places=4)

    def test_link_gap_and_fresh_recovery_do_not_resume(self):
        self.prime(); self.start(0, .2); self.assertGreater(self.step(10)[0], 0)
        self.assertEqual(self.step(161), (0, 0, 0))
        self.assertEqual(self.debug.state, 5)
        self.feed(packet(), 170); self.step(170)
        self.feed(packet(), 180); self.assertEqual(self.step(180), (0, 0, 0))
        self.start(0, .2); self.assertGreater(self.step(180)[0], 0)
        # Gap first noticed by arrival of a new frame, without intermediate task call.
        self.feed(packet(), 400); self.assertEqual(self.step(400), (0, 0, 0))
        self.assertEqual(self.debug.state, 5)

    def test_uart_error_overflow_and_controller_lease(self):
        self.prime(); self.start(0, .2); self.step(10)
        self.assertTrue(self.c.ops_nav_motion_permitted(20))
        self.assertFalse(self.c.ops_nav_motion_permitted(51))
        self.step(30); self.c.ops_nav_rx_error_isr()
        self.assertFalse(self.c.ops_nav_motion_permitted(31))
        self.assertEqual(self.step(31), (0, 0, 0)); self.assertEqual(self.debug.state, 6)
        self.feed(bytes(300), 32)
        self.assertEqual(self.step(32), (0, 0, 0)); self.assertGreater(self.debug.rxerr, 1)

    def test_pose_jump_timeout_and_explicit_stop(self):
        self.prime(); self.start(0, .2); self.step(10)
        self.feed(packet(1, 0), 20)
        self.assertEqual(self.step(20), (0, 0, 0)); self.assertEqual(self.debug.state, 7)
        self.c.test_reset(); self.prime(); self.goal.timeout = 500
        self.start(0, .2); self.step(10)
        for tick in range(20, 511, 10):
            self.feed(packet(), tick); result = self.step(tick)
        self.assertEqual(result, (0, 0, 0)); self.assertEqual(self.debug.state, 8)
        self.start(0, .2); self.step(510)
        self.goal.command = 2; self.goal.request += 1
        self.assertEqual(self.step(511), (0, 0, 0)); self.assertEqual(self.debug.state, 4)

    def test_wraparound_and_invalid_mailbox(self):
        self.prime(tick=0xfffffff0); self.start(0, .2)
        self.assertGreater(self.step(0)[0], 0)
        self.goal.speed = float('nan'); self.goal.request += 1
        self.assertEqual(self.step(1), (0, 0, 0)); self.assertEqual(self.debug.state, 9)

    def test_reached_requires_fresh_feedback_and_latches_stop(self):
        self.prime(); self.start(0, 0); self.step(10)
        for t in range(20, 221, 10):
            self.feed(packet(), t); self.assertEqual(self.step(t), (0, 0, 0))
        self.assertEqual(self.debug.state, 3)
        self.feed(packet(.1, .1), 230)
        self.assertEqual(self.step(230), (0, 0, 0))

    def test_debugger_resume_arming_is_bounded_and_does_not_resume_after_motion_fault(self):
        self.start(0, .2); self.goal.command = 3
        self.assertEqual(self.step(0), (0, 0, 0)); self.assertEqual(self.debug.state, 10)
        self.c.ops_nav_rx_error_isr()  # Expected possible overrun while debugger paused CPU.
        self.step(10)
        for t in range(20, 241, 10):
            self.feed(packet(), t); result = self.step(t)
        self.assertGreater(result[0], 0)
        self.assertEqual(self.step(400), (0, 0, 0)); self.assertEqual(self.debug.state, 5)
        for t in range(410, 701, 10):
            self.feed(packet(), t); self.assertEqual(self.step(t), (0, 0, 0))
        self.c.test_reset(); self.start(0, .2); self.goal.command = 3; self.step(0)
        self.assertEqual(self.step(2000), (0, 0, 0)); self.assertEqual(self.debug.state, 5)

    def test_ideal_closed_loop_forward_right_and_turning(self):
        for target in ((0, .25, 0), (-.2, .1, 0), (.15, .15, 45)):
            self.c.test_reset(); self.prime(); self.start(*target)
            x = y = yaw = 0.
            for t in range(20, 10001, 10):
                self.feed(packet(x, y, yaw), t)
                vx, vy, wz = self.step(t)
                self.assertLessEqual(math.hypot(vx, vy), .150001)
                self.assertLessEqual(abs(wz), .400001)
                # Ideal body -> measured competition frame, plus a small yaw disturbance.
                x += (math.cos(yaw)*vx-math.sin(yaw)*vy)*.01
                y += (-math.sin(yaw)*vx-math.cos(yaw)*vy)*.01
                yaw += (wz+.01)*.01
                if self.debug.state == 3:
                    break
            self.assertEqual(self.debug.state, 3, (target, x, y, yaw))
            self.assertLess(math.hypot(x-target[0], y-target[1]), .0051)
            self.assertLess(abs(yaw-math.radians(target[2])), math.radians(2.1))

    def test_processing_to_storage_via_wn(self):
        rotate = self.c.ops_nav_rotate_in_place
        rotate.argtypes = [C.c_float]
        rotate.restype = C.c_uint32
        x, y, yaw, tick = -.20, .95, -math.pi/2, 10
        self.prime(x, y, yaw)
        for phase in ('WN', 'turn', 'N'):
            tx, ty = (-1.05 if phase == 'N' else -.20), 1.90
            heading = -90 if phase == 'WN' else 0
            req = (rotate(-math.degrees(yaw)) if phase == 'turn'
                   else self.c.ops_nav_move_to(tx, ty, 270 if phase == 'WN' else 0))
            self.assertTrue(req)
            for i in range(2000):
                tick += 10
                self.feed(packet(x, y, yaw), tick)
                vx, vy, wz = self.step(tick)
                if i == 0:
                    if phase == 'turn':
                        self.assertGreater(wz, 0)
                    else:
                        self.assertGreater(vx if phase == 'WN' else -vx, 0)
                x += (math.cos(yaw)*vx-math.sin(yaw)*vy)*.01
                y += (-math.sin(yaw)*vx-math.cos(yaw)*vy)*.01
                yaw += wz*.01
                if phase == 'turn':
                    self.assertLessEqual(math.hypot(x-tx, y-ty), .0051)
                if self.debug.state == 3:
                    break
            self.assertEqual((self.debug.ack, self.debug.state), (req, 3))
            self.assertLessEqual(math.hypot(x-tx, y-ty), .0051)
            self.assertLessEqual(abs(math.degrees(yaw)-heading), 2.01)

    def test_raw_to_processing_two_ccw_turns(self):
        rotate = self.c.ops_nav_rotate_in_place
        rotate.argtypes = [C.c_float]
        rotate.restype = C.c_uint32
        for x, y in ((-1.90, 1.05), (-1.87, 1.12)):
            self.c.test_reset()
            yaw, t = math.pi/2, 10
            self.prime(x, y, yaw)
            for phase, angle in (("R", 180), ("lane", None), ("W", None), ("turn", 270)):
                tx, ty = (x, y) if angle else (x if phase == "lane" else -.20, .95)
                req = (rotate(math.remainder(angle-math.degrees(yaw), 360))
                       if angle else self.c.ops_nav_move_to(tx, ty, 180))
                self.assertTrue(req)
                for i in range(2000):
                    t += 10
                    self.feed(packet(x, y, yaw), t)
                    vx, vy, wz = self.step(t)
                    if i == 0:
                        if angle:
                            self.assertGreater(wz, 0)
                        elif phase == "lane":
                            self.assertLess(vy, 0)
                        else:
                            self.assertLess(vx, 0)
                    x += (math.cos(yaw)*vx-math.sin(yaw)*vy)*.01
                    y += (-math.sin(yaw)*vx-math.cos(yaw)*vy)*.01
                    yaw += wz*.01
                    if self.debug.state == 3:
                        break
                self.assertEqual((self.debug.ack, self.debug.state), (req, 3))
                self.assertLessEqual(math.hypot(x-tx, y-ty), .0051)
                self.assertLessEqual(abs(math.degrees(yaw)-(angle or 180)), 2.01)

    def test_relative_forward_ten_cm_nonzero_start_and_heading(self):
        for x, y, yaw in ((.4, .7, 0), (.2, -.4, math.pi/2), (-.3, .6, -math.pi/4)):
            self.c.test_reset(); self.prime(x, y, yaw)
            request = self.c.ops_nav_forward(.10)
            self.assertGreater(request, 0)
            self.assertEqual(self.c.ops_nav_forward(.10), 0)  # Pending mailbox not overwritten.
            self.step(10)
            tx = x+math.sin(yaw)*.10; ty = y+math.cos(yaw)*.10
            self.assertAlmostEqual(self.debug.target_x, tx, places=6)
            self.assertAlmostEqual(self.debug.target_y, ty, places=6)
            self.assertAlmostEqual(self.debug.target_yaw, math.degrees(yaw), places=4)
            self.assertEqual(self.c.ops_nav_forward(.10), 0)  # Running move not replaced.
            for tick in range(20, 10001, 10):
                self.feed(packet(x, y, yaw), tick)
                vx, vy, wz = self.step(tick)
                x += (math.sin(yaw)*vx+math.cos(yaw)*vy)*.01
                y += (math.cos(yaw)*vx-math.sin(yaw)*vy)*.01
                yaw += wz*.01
                # Target must remain locked, not follow the current pose.
                self.assertAlmostEqual(self.debug.target_x, tx, places=6)
                self.assertAlmostEqual(self.debug.target_y, ty, places=6)
                if self.debug.state == 3:
                    break
            self.assertEqual(self.debug.state, 3)
            self.assertLess(math.hypot(x-tx, y-ty), .0051)
            self.assertEqual(self.step(tick+1), (0, 0, 0))

    def test_relative_left_yaw_and_deferred_capture(self):
        self.prime(.3, .4, math.pi/2)
        self.assertGreater(self.c.ops_nav_move_relative(0, .1, 10), 0)
        self.step(10)
        self.assertAlmostEqual(self.debug.target_x, .3, places=6)
        self.assertAlmostEqual(self.debug.target_y, .3, places=6)
        self.assertAlmostEqual(self.debug.target_yaw, 100, places=4)
        self.c.test_reset()
        self.goal.forward=.1; self.goal.command=5; self.goal.request=1
        self.step(0)
        for t in range(10, 241, 10):
            self.feed(packet(.8, .9, 0), t); self.step(t)
        self.assertAlmostEqual(self.debug.target_x, .8, places=6)
        self.assertAlmostEqual(self.debug.target_y, 1, places=6)
        self.assertEqual(self.debug.state, 2)

    def test_relative_rejects_bad_input_and_stops_on_link_loss(self):
        self.assertEqual(self.c.ops_nav_forward(.1), 0)
        self.prime()
        for args in ((float('nan'), 0, 0), (6, 0, 0), (0, 0, 181)):
            self.assertEqual(self.c.ops_nav_move_relative(*args), 0)
        self.assertGreater(self.c.ops_nav_forward(.1), 0)
        self.step(10)
        self.assertEqual(self.step(161), (0, 0, 0))
        self.feed(packet(0, .02), 170); self.step(170)
        self.feed(packet(0, .02), 180); self.assertEqual(self.step(180), (0, 0, 0))


if __name__ == '__main__':
    unittest.main()
