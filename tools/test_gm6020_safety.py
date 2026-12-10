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
sources = [stub / 'harness.c'] + [root / 'firmware/Lib' / name / 'Src' / file
           for name, file in [('6020', 'bsp_can.c'), ('6020_pid', '6020_pid.c'), ('chassis_can', 'chassis_can.c')]]
command = [gcc, '-std=c99', '-Wall', '-Wextra', '-Wno-unused-function']
for include in includes:
    command += ['-I', str(include)]
subprocess.run(command + list(map(str, sources)) + ['-o', str(exe)], check=True)
for scenario in ('clamp', 'deadline', 'mailbox', 'retry', 'resume', 'gap', 'fifo1', 'invalid', 'wrap', 'irq'):
    subprocess.run([str(exe), scenario], check=True)
print('PASS: GM6020 host checks; hardware UNVERIFIED')

# The default OPS build excludes the legacy tower branch. Compile and exercise
# that exact task separately, without changing any project configuration.
text = (root / 'firmware/Core/Src/freertos.c').read_text(encoding='utf-8-sig')
params = text[:text.index('/* USER CODE BEGIN Header */')]
start = text.index('void StartTask06(void const * argument)\n{')
end = text.index('/* Private application code', start)
(out / 'tower_actual.inc').write_text(params + text[start:end], encoding='utf-8')
task_command = command + ['-I', str(out), '-I', str(root / 'firmware/Core/Inc'),
                          '-DHOST_TASK_TEST', '-Wno-unused-parameter']
for ops in (0, 1):
    task_exe = out / f'tower_{ops}.exe'
    subprocess.run(task_command + [f'-DCPI_OPS_NAV_ENABLE={ops}'] + list(map(str, sources))
                   + ['-o', str(task_exe)], check=True)
    subprocess.run([str(task_exe)], check=True)
    if ops == 0:
        subprocess.run([str(task_exe), 'gap-before-poll'], check=True)
