"""Real UART6 backend, USART callbacks and V1 parser under a host UART HAL."""
from pathlib import Path
import shutil
import subprocess
root=Path(__file__).resolve().parents[1]
out=root/'.local/pi-uart6-tests';out.mkdir(parents=True,exist_ok=True)
gcc=shutil.which('gcc');assert gcc
stub=root/'tools/tests/pi_uart6_host'
text=(root/'firmware/Core/Src/usart.c').read_text(encoding='utf-8-sig')
a=text.index('void HAL_UART_RxCpltCallback(');b=text.index('void OPS_UART_ServiceReceive(',a)
(out/'uart_dispatch_actual.inc').write_text(text[a:b],encoding='utf-8')
usb=(root/'firmware/USB_DEVICE/App/usb_cpi.c').read_text(encoding='utf-8-sig')
a=usb.index('static int8_t cdc_deinit(');b=usb.index('static int8_t cdc_control(',a)
c=usb.index('static int8_t cdc_receive(');d=usb.index('static int8_t cdc_transmit_done(',c)
(out/'usb_route_actual.inc').write_text(usb[a:b]+usb[c:d],encoding='utf-8')
cmd=[gcc,'-std=c99','-Wall','-Wextra','-Werror']
for p in (stub,root/'tools/tests/vision_ops_host',out,root/'firmware/Core/Inc'):cmd+=['-I',str(p)]
exe=out/'uart6.exe'
subprocess.run(cmd+[str(stub/'harness.c'),str(root/'firmware/Core/Src/pi_uart6.c'),
 str(root/'firmware/Core/Src/pi_link.c'),'-o',str(exe)],check=True)
for case in ('protocol','timeout','rx_error','rx_rearm','rx_start','tx_copy','tx_status','crc','sequence','age','ops_separate'):
 subprocess.run([str(exe),case],check=True)
for uart in (0,1):
 exe=out/f'usb_route_{uart}.exe'
 subprocess.run(cmd+[f'-DCPI_COMPETITION_ENABLE={uart}',f'-DCPI_PI_UART6_ENABLE={uart}',str(stub/'usb_route.c'),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
# Check all reset/suspend/disconnect IRQ notifications in the actual USB target.
import re
usb_target=(root/'firmware/USB_DEVICE/Target/usbd_conf.c').read_text(encoding='utf-8-sig')
usb_target=re.sub(r'^\s*#include[^\n]*', '', usb_target, flags=re.MULTILINE)
for uart in (0,1):
 result=subprocess.run([gcc,'-E','-P','-x','c','-I',str(root/'firmware/Core/Inc'),
                        f'-DCPI_COMPETITION_ENABLE={uart}',f'-DCPI_PI_UART6_ENABLE={uart}','-'],
                       input='#include "robot_control_config.h"\n'+usb_target,
                       text=True,capture_output=True,check=True).stdout
 assert result.count('pi_link_disconnect_isr();')==(0 if uart else 3)
print('PASS: 11 UART6 protocol/backend cases + 2 USB input modes + 2 USB IRQ modes; hardware UNVERIFIED')
