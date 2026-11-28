"""Actual C kinematics/CAN direction packing, synthetic motor speed feedback.
The -forward physical observation comes from the user; vehicle retest is required.
"""
import ctypes as C
from pathlib import Path
import re
import shutil
import subprocess
import unittest

ROOT=Path(__file__).resolve().parents[2]


class ChassisDirectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not shutil.which('gcc'):
            raise unittest.SkipTest('GCC needed for host tests')
        source=(ROOT/'firmware/Lib/chassis/Src/chassis.c').read_text(encoding='utf-8')
        def function(name):
            start=source.index(name)
            start=source.rfind('\n',0,start)+1
            opening=source.index('{',start); depth=1; end=opening+1
            while depth:
                if source[end]=='{': depth+=1
                elif source[end]=='}': depth-=1
                end+=1
            return source[start:end]+'\n'
        names=('CHASSIS_WHEEL_RADIUS_M','CHASSIS_HALF_LENGTH_M','CHASSIS_HALF_WIDTH_M',
               'CHASSIS_GEAR_RATIO','CHASSIS_MOTOR_ACC_RPMPS','CHASSIS_XV2_MAX_RPM',
               'CHASSIS_PI','CHASSIS_FORWARD_AXIS_SIGN')
        code='#include <stdint.h>\n#include <stdbool.h>\n#include <math.h>\n'
        for name in names:
            code+=re.search(r'^#define\s+'+name+r'\s+[^\n]+',source,re.M).group()+'\n'
        for name in ('k_motor_ids','k_motor_cmd_dir_sign','k_motor_feedback_dir_sign','k_motor_rpm_scale'):
            code+=re.search(r'^static const [^\n]+\b'+name+r'\[4\][^;]+;',source,re.M).group()+'\n'
        code+='''
static float g_last_cmd_wheel_rpm[4],motor_rpm[4];
static uint8_t ids[4],dirs[4],sent;
static struct {uint32_t can_id; int16_t rotor_speed;}g_chassis_motors[4];
static float absf(float v){return fabsf(v);}
static float clampf(float v,float a,float b){return v<a?a:v>b?b:v;}
static void X_V2_MMCL_Vel_Control(uint8_t id,uint8_t dir,uint16_t acc,float rpm,bool sync){
 (void)acc;(void)sync;ids[sent]=id;dirs[sent]=dir;motor_rpm[sent++]=dir?-rpm:rpm;
}
static void X_V2_Multi_Motor_Cmd(uint8_t id){(void)id;}
'''
        code+=function('read_feedback_body_velocity(')
        code+=function('body_to_wheel_omega(')
        code+=function('send_wheel_rpm_broadcast(')
        code+='''
void test_command(float x,float y,float z,float *rpm,uint8_t *outids,uint8_t *outdirs){
 float w[4];sent=0;body_to_wheel_omega(x,y,z,w);send_wheel_rpm_broadcast(w);
 for(int i=0;i<4;i++){rpm[i]=motor_rpm[i];outids[i]=ids[i];outdirs[i]=dirs[i];}
}
int test_roundtrip(float x,float y,float z,float *out){
 float w[4];sent=0;body_to_wheel_omega(x,y,z,w);send_wheel_rpm_broadcast(w);
 for(int i=0;i<4;i++){
  g_chassis_motors[i].can_id=ids[i];g_chassis_motors[i].rotor_speed=(int16_t)lroundf(-motor_rpm[i]);
 }
 return read_feedback_body_velocity(out,out+1,out+2);
}
'''
        out=ROOT/'.local/chassis-direction-tests';out.mkdir(exist_ok=True)
        harness=out/'harness.c';harness.write_text(code,encoding='utf-8')
        dll=out/'chassis_direction.dll'
        subprocess.run(['gcc','-std=c99','-shared','-Wall','-Wextra','-Werror',str(harness),'-o',str(dll),'-lm'],check=True)
        cls.c=C.CDLL(str(dll))
        cls.c.test_command.argtypes=[C.c_float]*3+[C.POINTER(C.c_float),C.POINTER(C.c_uint8),C.POINTER(C.c_uint8)]
        cls.c.test_roundtrip.argtypes=[C.c_float]*3+[C.POINTER(C.c_float)]

    def command(self,x,y,z):
        rpm=(C.c_float*4)();ids=(C.c_uint8*4)();dirs=(C.c_uint8*4)()
        self.c.test_command(x,y,z,rpm,ids,dirs)
        self.assertEqual(list(ids),[1,2,3,4])
        return list(rpm),list(dirs)

    def test_forward_and_backward_reverse_only_longitudinal_direction(self):
        rpm,dirs=self.command(.1,0,0)
        self.assertEqual(dirs,[1,0,1,0])
        reverse,dirs=self.command(-.1,0,0)
        self.assertEqual(dirs,[0,1,0,1])
        for a,b in zip(rpm,reverse): self.assertAlmostEqual(a,-b)

    def test_lateral_and_yaw_mapping_preserved(self):
        self.assertEqual(self.command(0,.1,0)[1],[1,1,0,0])
        self.assertEqual(self.command(0,0,.3)[1],[1,1,1,1])

    def test_actual_inverse_feedback_matches_positive_forward_and_combined_commands(self):
        for target in ((.1,0,0),(-.1,0,0),(0,.1,0),(0,0,.3),(.12,-.08,.25)):
            out=(C.c_float*3)()
            self.assertEqual(self.c.test_roundtrip(*target,out),1)
            # +/-0.5RPM gives <=0.00197m/s per translation component;
            # yaw divides by half-length+half-width, giving <=0.01043rad/s.
            for actual,expected,tolerance in zip(out,target,(.0021,.0021,.011)):
                self.assertAlmostEqual(actual,expected,delta=tolerance)


if __name__=='__main__':
    unittest.main()
