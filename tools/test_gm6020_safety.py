"""Host checks of real GM6020 RX/TX, PID and FIFO1 fallback; no hardware I/O."""
from pathlib import Path
import shutil
import subprocess
import sys

root = Path(__file__).resolve().parents[1]
stub = root / 'tools/tests/gm6020_host'
out = root / '.local/gm6020-tests'
out.mkdir(parents=True, exist_ok=True)
gcc = shutil.which('gcc')
if not gcc:
    sys.exit('gcc required for host checks; not a firmware toolchain migration')
exe = out / ('gm6020.exe' if sys.platform == 'win32' else 'gm6020')
includes = [stub] + [root / 'firmware/Lib' / name / 'Inc'
                     for name in ('6020', '6020_pid', 'chassis_can', 'Lift')]
includes += [root / 'firmware/Core/Inc']
sources = [stub / 'harness.c'] + [root / 'firmware/Lib' / name / 'Src' / file
           for name, file in [('6020', 'bsp_can.c'), ('6020_pid', '6020_pid.c'), ('chassis_can', 'chassis_can.c')]]
command = [gcc, '-DCPI_ID5_POSITION_TEST=0', '-DCPI_ID6_POSITION_TEST=0', '-DCPI_VISUAL_XY_TEST=0', '-DCPI_VISUAL_Y_ALIGN_ENABLE=0', '-std=c99', '-Wall', '-Wextra', '-Wno-unused-function', '-DCPI_GM6020_POSITION_TEST=0']
for include in includes:
    command += ['-I', str(include)]
# The default OPS build excludes the legacy tower branch. Compile and exercise
# that exact task separately, without changing any project configuration.
text = (root / 'firmware/Core/Src/freertos.c').read_text(encoding='utf-8-sig')
params = text[:text.index('/* USER CODE BEGIN Header */')]
start = text.index('void StartTask06(void const * argument)\n{')
end = text.index('/* Private application code', start)
(out / 'tower_actual.inc').write_text(params + text[start:end], encoding='utf-8')
task_command = command + ['-I', str(out), '-I', str(root / 'firmware/Core/Inc'),
                          '-DHOST_TASK_TEST', '-Wno-unused-parameter']
if '--can-only' in sys.argv:
    subprocess.run(command + ['-DHOST_CAN_TX','-DCPI_COMPETITION_ENABLE=0','-DCPI_ID5_CHECKED_TX=1'] +
                   list(map(str, sources)) + ['-o',str(exe)],check=True)
    for scenario in ('id5_frames','shared','exhaust','stuck','stale_retry','tx_error','clamp','deadline','mailbox','retry','resume','gap','fifo1','invalid','wrap','irq'):
        subprocess.run([str(exe),scenario],check=True)
    sys.exit(0)
if '--route-only' not in sys.argv:
    subprocess.run(command + list(map(str, sources)) + ['-o', str(exe)], check=True)
    for scenario in ('brake', 'soft_band', 'speed_cap', 'arrival_speed', 'clamp', 'deadline', 'mailbox', 'retry', 'resume', 'gap', 'fifo1', 'invalid', 'wrap', 'irq'):
        subprocess.run([str(exe), scenario], check=True)
    print('PASS: GM6020 host checks; hardware UNVERIFIED')

    for ops in (0, 1):
        task_exe = out / f'tower_{ops}.exe'
        subprocess.run(task_command + [f'-DCPI_OPS_NAV_ENABLE={ops}'] + list(map(str, sources))
                       + ['-o', str(task_exe)], check=True)
        subprocess.run([str(task_exe)], check=True)
        if ops == 0:
            subprocess.run([str(task_exe), 'gap-before-poll'], check=True)

    for enabled in (0, 1):
        test_exe = out / f'position_{enabled}.exe'
        subprocess.run(command + ['-DHOST_POSITION_TEST', '-UCPI_GM6020_POSITION_TEST', f'-DCPI_GM6020_POSITION_TEST={enabled}']
                       + list(map(str, sources)) + ['-o', str(test_exe)], check=True)
        for scenario in (('pose0', 'pose1', 'pose2', 'pose3', 'move', 'hold_brake', 'hold_stop', 'hold_loss', 'hold_timeout', 'invalid', 'prekey', 'stop_pending', 'stale', 'gap', 'timeout', 'wrap', 'stop')
                         if enabled else ('disabled',)):
            subprocess.run([str(test_exe), scenario], check=True)

test_task_exe = out / 'tower_position.exe'
subprocess.run(task_command + ['-DCPI_OPS_NAV_ENABLE=1', '-UCPI_GM6020_POSITION_TEST', '-DCPI_GM6020_POSITION_TEST=1', '-DHOST_KEY_TEST']
               + list(map(str, sources)) + ['-o', str(test_task_exe)], check=True)
for scenario in ('reverse_return', 'reverse_gap', 'reverse_stop', 'tolerance_pos16', 'tolerance_neg16', 'tolerance_pos22', 'tolerance_neg22', 'outside_pos24', 'outside_neg24', 'route', 'at_initial', 'disturb_dwell', 'disturb_final', 'gap_move', 'gap_dwell', 'gap_final', 'stop_before', 'stop_dwell', 'stop_final', 'timeout_move', 'timeout_final', 'manual_takeover', 'wait_timeout', 'delayed', 'arming_loss', 'tick_wrap', 'id_wrap'):
    subprocess.run([str(test_task_exe), scenario], check=True)

# Check the actual boot selection: switch=0 retains the original OPS route;
# switch=1 queues neither that route nor a timed chassis move.
boot = (root / 'firmware/Core/Src/main.c').read_text(encoding='utf-8-sig')
selection = boot.split('/* USER CODE END 2 */', 1)[1].split('/* Call init function', 1)[0]
for enabled, straight in ((0, 0), (0, 1), (1, 0), (1, 1)):
    result = subprocess.run([gcc, '-DCPI_ID5_POSITION_TEST=0', '-DCPI_ID6_POSITION_TEST=0', '-DCPI_VISUAL_XY_TEST=0', '-E', '-P', '-x', 'c', '-I', str(root / 'firmware/Core/Inc'),
                             f'-DCPI_GM6020_POSITION_TEST={enabled}', f'-DCPI_CHASSIS_STRAIGHT_TEST={straight}', '-'],
                            input='#include "robot_control_config.h"\n' + selection,
                            text=True, capture_output=True, check=True).stdout
    assert result.count('ops_nav_test_route()') == (1 if not enabled and not straight else 0), result
    assert result.count('chassis_forward_for(') == (1 if not enabled and straight else 0), result
print('PASS: both boot selections preserve exclusive motion ownership')
