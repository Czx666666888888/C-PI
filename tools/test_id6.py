"""Isolated ID5/ID6 boot and real X_V2 command checks. No hardware I/O."""
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[1]
out = root/'.local/id6-tests'
out.mkdir(parents=True, exist_ok=True)
core = root/'firmware/Core'
xv = root/'firmware/Lib/X_V2'
def source(name):
    return (core/'Src'/name).read_text(encoding='utf-8-sig')

# Preprocess production boot branches, including tasks and KEY gate.
main = source('main.c').split('/* USER CODE BEGIN 2 */')[1].split('/* Call init function')[0]
rt = source('freertos.c')
tasks = rt[rt.index('void StartTask02(void const * argument)\n{'):rt.index('/* Private application code')]
cmd = ['gcc', '-I', str(out), '-I', str(core/'Inc')]
servo = subprocess.run(cmd+['-E','-P','-x','c','-'],check=True,encoding='utf-8',capture_output=True,
    input='#include "robot_control_config.h"\n'+main+'\n'+tasks).stdout
assert 'HAL_GPIO_ReadPin(' in servo and servo.count('SG90_StartAtAngle((+80))')==1
for name in ('SG90_Init','SG90_SetAngle','axis_test_poll','chassis_init','chassis_update','chassis_set_target',
             'competition_arm_poll','visual_y_align_step','visual_y_chassis_hold','set_GM6020_motor_voltage'):
    assert name+'(' not in servo, name
print('PASS: default KEY selects only SG90 at +80 degrees')
cmd+=['-DCPI_SG90_POSITION_TEST=0']
for axis, flags in [(5, ['-DCPI_ID5_POSITION_TEST=1']), (6, ['-DCPI_ID5_POSITION_TEST=0','-DCPI_ID6_POSITION_TEST=1'])]:
    text = subprocess.run(cmd+flags+['-E','-P','-x','c','-'],check=True,encoding='utf-8',capture_output=True,
        input='#include "robot_control_config.h"\n'+main+'\n'+tasks).stdout
    assert 'HAL_CAN_Start(' in text and 'axis_test_poll(' in text and 'HAL_GPIO_ReadPin(' in text
    for name in ('chassis_init','chassis_update','chassis_set_target','ops_nav_test_route','SG90_Init',
                 'competition_arm_poll','visual_y_align_step','pi_link_key_poll'):
        assert name+'(' not in text, name
    assert ('visual_y_chassis_hold(' in text)==(axis==5)
    assert ('set_GM6020_motor_voltage(' in text)==(axis==5)

for mode, entry in [('-DCPI_ID5_POSITION_TEST=0','visual_xy_test_poll('),
                    ('-DCPI_COMPETITION_ENABLE=1','competition_arm_poll(')]:
    restored = subprocess.run(cmd+[mode,'-E','-P','-x','c','-'],check=True,encoding='utf-8',
                              capture_output=True,input='#include "robot_control_config.h"\n'+tasks).stdout
    assert entry in restored and 'axis_test_poll(' not in restored

port = source('competition_port.c')
actual = port[port.index('typedef struct {'):port.index('static volatile mission_request_t')]
actual += port[port.index('void competition_can_feedback'):port.index('static uint8_t task_active')]
(out/'id6.inc').write_text(actual, encoding='utf-8')
(out/'can.h').write_text('#include <stdint.h>\n#define __IO volatile\n')
for axis, flags in [(5, ['-DCPI_ID5_POSITION_TEST=1']), (6, ['-DCPI_ID5_POSITION_TEST=0','-DCPI_ID6_POSITION_TEST=1'])]:
    exe = out/f'id{axis}.exe'
    subprocess.run(cmd+flags+['-include','id6_relative.h','-I',str(xv/'Inc'),'-std=c99',str(root/'tools/tests/id6_host.c'),
                        str(xv/'Src/X_V2.c'),str(core/'Src/competition_config.c'),'-lm','-o',str(exe)],check=True)
    for mode in ('hold','gm_wait','gm_loss','gm_timeout','wrong_axis','reject','no_rx','loss','negative','positive','absolute','rpm','both','after_enable','tx_drop','timeout','stop','drift','wrap'):
        subprocess.run([str(exe),mode],check=True)
    if axis==5:
        for mode in ('offset','grip_loss','return_loss','return_timeout'):
            subprocess.run([str(exe),mode],check=True)
print('PASS: ID5 close once, dwell, measured return to zero, loss and timeout; ID6 unchanged; hardware UNVERIFIED')

# Confirm the match table consumes signed offsets, independent of the encoder reading.
sheet = (core/'Inc/id5_teach.h').read_text(encoding='utf-8')
values = {'RAW_REL':'-360.0f','CAR_REL':'-90.0f',
          'GROUND_REL':'-720.0f','STACK_REL':'-540.0f','SAFE_REL':'0.0f'}
import re
for field, value in values.items():
    sheet = re.sub(r'(#define ID5_'+field+r' +)\S+',r'\g<1>'+value,sheet)
fixture = out/'teach.c'
fixture.write_text(sheet + """
#include "competition_config.c"
#include <assert.h>
int main(void) {
    const competition_pose_t *p=g_competition_config.poses;
    assert(fabsf(p[AP_RAW].contact_lift_deg+360.0f)<0.01f);
    assert(fabsf(p[AP_CAR].contact_lift_deg+90.0f)<0.01f);
    assert(fabsf(p[AP_GROUND].contact_lift_deg+720.0f)<0.01f);
    assert(fabsf(p[AP_STACK].contact_lift_deg+540.0f)<0.01f);
    assert(fabsf(p[AP_STACK].carry_lift_deg+0.0f)<0.01f);
    assert(p[AP_HOME].contact_lift_deg==0 && p[AP_QR].contact_lift_deg==0);
    return 0;
}
""", encoding='utf-8')
subprocess.run(cmd+['-I',str(core/'Src'),str(fixture),'-lm','-o',str(out/'teach.exe')],check=True)
subprocess.run([str(out/'teach.exe')],check=True)
print('PASS: ID5 match table uses REL with folded HOME and QR')
