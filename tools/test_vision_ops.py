"""Build real Pi protocol + OPS navigation with host-only clock/USB/RTOS stubs."""
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
STUB = ROOT / 'tools/tests/vision_ops_host'
OUT = ROOT / '.local/vision-ops-tests'
OUT.mkdir(parents=True, exist_ok=True)
compiler = shutil.which('gcc')
if not compiler:
    sys.exit('gcc is required for host checks; this does not replace the Keil build')
exe = OUT / ('vision_ops.exe' if sys.platform == 'win32' else 'vision_ops')
subprocess.run([compiler, '-DCPI_COMPETITION_ENABLE=0', '-DCPI_PI_UART6_ENABLE=0', '-std=c99', '-Wall', '-Wextra', '-Werror',
                '-I', str(STUB), '-I', str(ROOT / 'firmware/Core/Inc'),
                str(STUB / 'harness.c'), str(ROOT / 'firmware/Core/Src/pi_link.c'),
                str(ROOT / 'firmware/Core/Src/ops_navigation.c'), '-lm', '-o', str(exe)], check=True)
for scenario in ('forward', 'reverse', 'boundary', 'arrive', 'rotated', 'lateral', 'yaw', 'vision_timeout', 'ops_timeout',
                 'missing', 'color_change', 'task_change', 'disconnect', 'ops_error',
                 'crc', 'sequence', 'age', 'white', 'length', 'ack', 'heartbeat', 'deadline', 'rings'):
    subprocess.run([str(exe), scenario], check=True)
print('PASS: protocol/navigation host checks; hardware UNVERIFIED')
