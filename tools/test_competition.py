"""Minimal complete-round C scheduler check; no serial connection or motor I/O."""
from pathlib import Path
import re
import shutil
import subprocess

root = Path(__file__).resolve().parents[1]
out = root / '.local/competition-tests'
out.mkdir(parents=True, exist_ok=True)
gcc = shutil.which('gcc')
assert gcc, 'Host gcc required for software-only checks'
port = (root/'firmware/Core/Src/competition_port.c').read_text(encoding='utf-8')
# Exercise the production frame conversion and body bounds using synthetic OPS poses.
geo = port[port.index('/* Station alignment: search'):port.index('static volatile mission_request_t arm_box')]
geo += port[port.index('/* Captured once at the boundary'):port.index('volatile uint32_t g_competition_stop')]
geo += port[port.index('static float start_x,'):port.index('static uint8_t station_goal(')]
geo += port[port.index('static void field_pose('):port.index('void competition_init(')]
(out/'field_actual.inc').write_text(geo, encoding='utf-8')
exe = out / 'core.exe'
command = [gcc, '-I', str(out), '-std=c99', '-Wall', '-Wextra', '-Werror',
                '-I', str(root/'firmware/Core/Inc'),
                str(root/'tools/tests/competition_host/core.c'),
                str(root/'firmware/Core/Src/competition.c')]
config = root/'firmware/Core/Src/competition_config.c'
fixture = out/'common_heading.c'
text = config.read_text(encoding='utf-8')
# Cover road enforcement in the alternate fixture even during field tuning.
text = text.replace('.enforce_road=0U', '.enforce_road=1U')
for field in ('raw_yaw_deg', 'c_yaw_deg', 't_yaw_deg'):
    text, count = re.subn(r'\.'+field+r'=[^,]+,', '.'+field+'=0,', text)
    assert count == 1
fixture.write_text(text, encoding='utf-8')
heading_exe = out/'headings.exe'
subprocess.run(command+[str(fixture), '-lm', '-o', str(heading_exe)], check=True)
subprocess.run([str(heading_exe)], cwd=root, check=True)
subprocess.run(command+[str(config), '-lm', '-o', str(exe)], check=True)
subprocess.run([str(exe)], cwd=root, check=True)
# Preprocess the real boot path with conflicting legacy flags; competition wins.
text = (root/'firmware/Core/Src/main.c').read_text(encoding='utf-8-sig')
selection = text.split('/* USER CODE END 2 */', 1)[1].split('/* Call init function', 1)[0]
args = [gcc, '-E', '-P', '-x', 'c', '-I', str(root/'firmware/Core/Inc'),
        '-DCPI_COMPETITION_ENABLE=1', '-DCPI_VISUAL_XY_TEST=1',
        '-DCPI_GM6020_POSITION_TEST=1', '-DCPI_CHASSIS_STRAIGHT_TEST=1', '-']
result = subprocess.run(args, input='#include "robot_control_config.h"\n'+selection,
                        capture_output=True, text=True, check=True)
assert 'SG90_Init()' not in result.stdout
assert 'ops_nav_test_route()' not in result.stdout and 'chassis_forward_for(' not in result.stdout
print('PASS competition exclusive boot; trace .local/competition-sequence.csv; hardware UNVERIFIED')

# Exercise the real competition GM6020 arrival gate, separately from the arm FSM stubs.
gm_exe = out/'gm_arrival.exe'
subprocess.run([gcc, '-std=c99', '-DCPI_COMPETITION_ENABLE=1',
                '-I', str(root/'tools/tests/gm6020_host'), '-I', str(root/'firmware/Core/Inc'),
                '-I', str(root/'firmware/Lib/6020/Inc'), '-I', str(root/'firmware/Lib/6020_pid/Inc'),
                str(root/'tools/tests/competition_host/gm_arrival.c'),
                str(root/'firmware/Lib/6020_pid/Src/6020_pid.c'), '-lm', '-o', str(gm_exe)], check=True)
subprocess.run([str(gm_exe)], check=True)

# Exercise the production Task06 arm FSM without HAL, CAN, UART or motors.
arm = port[port.index('typedef struct {'):port.index('volatile uint32_t g_competition_stop')]
arm += 'static volatile uint8_t arm_last_stage;\n'
arm += port[port.index('static uint8_t fresh_axis'):port.index('/* Exclusive KEY test:')].rsplit('#if CPI_AXIS_POSITION_TEST', 1)[0]
arm += port[port.index('typedef enum { A_IDLE'):]
(out/'arm_actual.inc').write_text(arm, encoding='utf-8')
arm_exe = out/'arm.exe'
subprocess.run([gcc, '-std=c99', '-I', str(out), '-I', str(root/'firmware/Core/Inc'),
                str(root/'tools/tests/competition_host/arm.c'), str(config),
                '-lm', '-o', str(arm_exe)], check=True)
subprocess.run([str(arm_exe)], check=True)

# Use the same row geometry and observation checks as the firmware.
link = (root/'firmware/Core/Src/pi_link.c').read_text(encoding='utf-8')
check = link[link.index('uint8_t pi_link_order_row'):link.index('/* The Pi orders observations')]
qr = port[port.index('static uint32_t qr_stop;'):port.index('static void reset_selector')]
# The two slow legs belong to QR search and recentering. Route dispatch,
# including R and RLINE in both batches, uses the normal OPS controller.
dispatch = port[port.index('void competition_poll('):port.index('uint8_t competition_drive_permitted(')]
assert qr.count('move_field_slow(') == 2 and 'move_field_slow(' not in dispatch
assert 'nav_id=move_field(q.x,q.y,q.yaw_deg)' in dispatch
assert dispatch.index('q.phase==P_SCAN && q.slot==CP_E2 && !qr_prewarm(now)') < dispatch.index('nav_id=move_field(q.x,q.y,q.yaw_deg)')
(out/'scan_actual.inc').write_text(qr, encoding='utf-8')
check += port[port.index('static float field_heading('):port.index('static void competition_field_to_ops(')]
check += port[port.index('/* Raw OLED snapshot'):port.index('static volatile mission_request_t arm_box')]
check += port[port.index('static uint8_t peer_late('):port.index('/* Only cyclic traffic')]
check += port[port.index('uint8_t competition_drive_permitted('):port.index('/* Arm action child FSM')]
check += port[port.index('static uint8_t station_goal('):port.index('static void field_pose(')].replace('nav_done(', 'station_nav_done(')
check += port[port.index('/* Task04 only. Compare observations'):port.index('static inline uint8_t arm_window(')]
(out/'observe_actual.inc').write_text(check, encoding='utf-8')
observe_exe = out/'observe.exe'
subprocess.run([gcc, '-std=c99', '-Wall', '-Wextra', '-Werror', '-I', str(out),
                '-I', str(root/'firmware/Core/Inc'), str(root/'tools/tests/competition_host/observe.c'),
                str(root/'firmware/Core/Src/competition.c'), str(config), '-lm', '-o', str(observe_exe)], check=True)
subprocess.run([str(observe_exe)], check=True)
