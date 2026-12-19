"""Joint test with real Pi frames/ACK, OPS CRC, motor feedback, controllers and CAN encoder."""
from pathlib import Path
import shutil
import subprocess

root = Path(__file__).resolve().parents[1]
out = root / '.local/visual-xy-tests'
out.mkdir(parents=True,exist_ok=True)
gcc = shutil.which('gcc')
assert gcc
includes = [root / 'tools/tests/visual_y_host',root / 'tools/tests/gm6020_host',
            root / 'tools/tests/vision_ops_host',root / 'firmware/Core/Inc']
includes += [root / 'firmware/Lib' / n / 'Inc' for n in ('6020','6020_pid','chassis_can','Lift','X_V2')]
sources = [root / 'tools/tests/visual_xy_host/harness.c']
sources += [root / 'firmware/Core/Src' / f for f in ('pi_link.c','ops_navigation.c','visual_y_align.c','visual_xy_test.c')]
sources += [root / 'firmware/Lib' / n / 'Src' / f for n,f in (('6020','bsp_can.c'),('6020_pid','6020_pid.c'),('chassis_can','chassis_can.c'),('X_V2','X_V2.c'))]
cmd = [gcc, '-DCPI_COMPETITION_ENABLE=0', '-DCPI_ID5_POSITION_TEST=0', '-DCPI_PI_UART6_ENABLE=0','-include','main.h','-std=c99','-Wall','-Wextra','-Wno-unused-function','-Wno-unused-parameter','-Wno-old-style-declaration']
for p in includes:cmd+=['-I',str(p)]
exe = out / 'chassis_xy.exe'
subprocess.run(cmd+list(map(str,sources))+['-lm','-o',str(exe)],check=True)
base_cases=('stack_first','station_gap','c_ring_single','c_ring_first','raw_first','raw_aligned','auto_blocks','auto_ring','hold_first','wait_hold','arm_timeout','chassis_xy','base_can_loss','base_pause','gimbal_loss','ops_loss','usb_loss','stop','target_loss','color',
            'wait_disconnect','wait_ops_loss','crc','sequence','age','y_watchdog')
for case in base_cases:
    subprocess.run([str(exe),case],check=True)
cmd+=['-DCPI_KEY_CHASSIS_XY=0']
exe = out / 'visual_xy.exe'
subprocess.run(cmd+list(map(str,sources))+['-lm','-o',str(exe)],check=True)
cases = ('late_start','no_motion','flat_dy','wrong_way','overshoot','step_wait','step_stall','step_limit','step_cancel','id6_ack','recover_x','recover_y','wait_disconnect','wait_ops_loss','wait_wrap','wait_hold','prior_disconnect','pending_disconnect','hold_first','y_loss','limited_goal','selection','ring_order','ring_station','stack_station','runtime_repeat','pi_reject1','pi_reject2','pi_ack_timeout','pi_disconnect','pi_heartbeat_loss',
             'wait_ops','complete','x_first','y_first','speed_loss','moving_start','y_negative','gimbal_pause','travel','travel_positive','motor_loss','gimbal_loss','ops_loss',
             'usb_loss','target_loss','color','task','stop','long_xy','long_loss','runtime_timeout','crc','sequence','age','y_watchdog','x_watchdog','arm_timeout','tick_wrap',
             'id6_no_pos','id6_no_vel','id6_no_rx','id6_no_matching_id','gripper','hold_repeat','hold_fault','hold_loss')
for case in cases:
    subprocess.run([str(exe),case],check=True)
# Real boot selection: the joint test suppresses the two full workflows and timed moves.
text=(root/'firmware/Core/Src/main.c').read_text(encoding='utf-8-sig')
selection=text.split('/* USER CODE END 2 */',1)[1].split('/* Call init function',1)[0]
for gm,straight in ((0,0),(0,1),(1,0),(1,1)):
    p=subprocess.run([gcc, '-DCPI_COMPETITION_ENABLE=0', '-DCPI_ID5_POSITION_TEST=0', '-E','-P','-x','c','-I',str(root/'firmware/Core/Inc'),
                      '-DCPI_VISUAL_XY_TEST=1',f'-DCPI_GM6020_POSITION_TEST={gm}',f'-DCPI_CHASSIS_STRAIGHT_TEST={straight}','-'],
                     input='#include "robot_control_config.h"\n'+selection,text=True,capture_output=True,check=True)
    assert 'ops_nav_test_route()' not in p.stdout and 'chassis_forward_for(' not in p.stdout
print(f'PASS: {len(base_cases)} chassis + {len(cases)} combined scenarios + 4 boot combinations; hardware UNVERIFIED')
