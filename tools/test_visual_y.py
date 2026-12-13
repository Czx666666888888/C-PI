"""Real visual-Y controller, GM PID, X_V2 encoding and CAN FIFO under host HAL stubs."""
from pathlib import Path
import shutil
import subprocess

root = Path(__file__).resolve().parents[1]
base = root / 'tools/tests/gm6020_host'
stub = root / 'tools/tests/visual_y_host'
out = root / '.local/visual-y-tests'
out.mkdir(parents=True, exist_ok=True)
gcc = shutil.which('gcc')
assert gcc, 'gcc needed for host tests; firmware stays Keil'
includes = [stub, base, out, root / 'firmware/Core/Inc']
includes += [root / 'firmware/Lib' / name / 'Inc' for name in ('6020', '6020_pid', 'chassis_can', 'Lift', 'X_V2')]
sources = [stub / 'harness.c', root / 'firmware/Core/Src/visual_y_align.c']
sources += [root / 'firmware/Lib' / name / 'Src' / filename for name, filename in (
    ('6020','bsp_can.c'),('6020_pid','6020_pid.c'),('chassis_can','chassis_can.c'),('X_V2','X_V2.c'))]
command = [gcc, '-DCPI_SG90_POSITION_TEST=0', '-DCPI_ID5_POSITION_TEST=0', '-DCPI_ID6_POSITION_TEST=0', '-DCPI_VISUAL_XY_TEST=0', '-include', 'main.h', '-std=c99', '-Wall', '-Wextra', '-Wno-unused-function', '-Wno-unused-parameter', '-Wno-old-style-declaration']
for include in includes:
    command += ['-I',str(include)]
scenarios = ('prepare_hold','prepare_gap','prepare_wait','prepare_timeout','idle','busy','invalid_source','wait_gimbal','missing_motor','positive','negative',
 'boundary_pos','boundary_neg','arrive','single_frame','gimbal_disturb','motor_gap','motor_timeout',
 'gimbal_gap','stop','release','travel_pos','travel_neg','travel_inside_pos','travel_inside_neg','travel_total','reference','timeout','malformed',
 'can_drop','gimbal_tx_drop','motor_reject','base_busy','offline','color','task','rx_error','stale','tick_wrap')
exe = out / 'visual_y.exe'
subprocess.run(command + list(map(str,sources)) + ['-lm','-o',str(exe)],check=True)
for scenario in scenarios:
    subprocess.run([str(exe),scenario],check=True)
# Compile and exercise actual owner task in current test mode and original OPS mode.
text = (root / 'firmware/Core/Src/freertos.c').read_text(encoding='utf-8-sig')
params = text[:text.index('/* USER CODE BEGIN Header */')]
start = text.index('void StartTask06(void const * argument)\n{')
end = text.index('/* Private application code',start)
(out / 'tower_actual.inc').write_text(params+text[start:end],encoding='utf-8')
for enabled, cases in ((1,('task_test','task_manual')),(0,('task_ops','task_busy'))):
    task_exe = out / f'owner_{enabled}.exe'
    subprocess.run(command + [f'-DCPI_GM6020_POSITION_TEST={enabled}', '-DCPI_CHASSIS_STRAIGHT_TEST=0', '-DTASK_TEST']
                   + list(map(str,sources)) + ['-lm','-o',str(task_exe)],check=True)
    for scenario in cases:
        subprocess.run([str(task_exe),scenario],check=True)
subprocess.run(command + ['-DCPI_VISUAL_Y_ALIGN_ENABLE=0'] + list(map(str,sources)) + ['-lm','-o',str(exe)],check=True)
subprocess.run([str(exe),'disabled'],check=True)
print('PASS: 44 visual-Y host scenarios; hardware UNVERIFIED')
