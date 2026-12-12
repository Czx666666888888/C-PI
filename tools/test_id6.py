"""Isolated ID6 boot and real X_V2 command checks. No hardware I/O."""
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
text = subprocess.run(cmd+['-DCPI_ID6_POSITION_TEST=1','-E','-P','-x','c','-'],check=True,encoding='utf-8',capture_output=True,
    input='#include "robot_control_config.h"\n'+main+'\n'+tasks).stdout
assert 'HAL_CAN_Start(' in text and 'id6_test_poll();' in text and 'HAL_GPIO_ReadPin(' in text
for name in ('chassis_init','chassis_update','chassis_set_target','ops_nav_test_route','SG90_Init',
             'competition_arm_poll','visual_y_align_step','set_GM6020_motor_voltage','pi_link_key_poll'):
    assert name+'(' not in text, name

for mode, entry in [('-DCPI_ID6_POSITION_TEST=0','visual_xy_test_poll('),
                    ('-DCPI_COMPETITION_ENABLE=1','competition_arm_poll(')]:
    restored = subprocess.run(cmd+[mode,'-E','-P','-x','c','-'],check=True,encoding='utf-8',
                              capture_output=True,input='#include "robot_control_config.h"\n'+tasks).stdout
    assert entry in restored and 'id6_test_poll(' not in restored

port = source('competition_port.c')
actual = port[port.index('typedef struct {'):port.index('static volatile mission_request_t')]
actual += port[port.index('void competition_can_feedback'):port.index('static uint8_t task_active')]
(out/'id6.inc').write_text(actual, encoding='utf-8')
(out/'can.h').write_text('#include <stdint.h>\n#define __IO volatile\n')
exe = out/'id6.exe'
subprocess.run(cmd+['-DCPI_ID6_POSITION_TEST=1','-include','id6_relative.h','-I',str(xv/'Inc'),'-std=c99',str(root/'tools/tests/id6_host.c'),
                    str(xv/'Src/X_V2.c'),'-lm','-o',str(exe)],check=True)
for mode in ('hold','no_rx','loss','negative','positive','absolute','rpm','both','after_enable','tx_drop','timeout','stop','drift','wrap'):
    subprocess.run([str(exe),mode],check=True)
print('PASS: ID6 isolated boot, configured X_V2 frame, OLED fault snapshots, hold and fault latches; hardware UNVERIFIED')
