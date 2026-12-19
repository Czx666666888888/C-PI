"""Exercise recovery with production FSM fragments, no board or serial I/O."""
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[1]
subprocess.run([sys.executable, str(root/'tools/test_competition.py')], cwd=root, check=True)
out = root/'.local/competition-tests'
port = (root/'firmware/Core/Src/competition_port.c').read_text(encoding='utf8')
(out/'route_actual.inc').write_text(port[port.index('static uint8_t station_goal('):
                                        port.index('static uint32_t station_hold(')] +
                                    port[port.index('static uint8_t leaving_stop('):
                                         port.index('static uint8_t action_window(')], encoding='utf8')
exe = out/'recovery.exe'
subprocess.run(['gcc', '-std=c99', '-I', str(out), '-I', str(root/'firmware/Core/Inc'),
                str(root/'tools/tests/competition_host/recovery.c'),
                str(root/'firmware/Core/Src/competition_config.c'), '-lm', '-o', str(exe)], check=True)
subprocess.run([str(exe)], cwd=root, check=True)
