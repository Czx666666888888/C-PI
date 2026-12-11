"""Audit the pinned user V1.0 archive and round-trip its Pi task logic with real C UART/V1 code.

Runs only its inspected pure framing module and selected SerialTasks class,
never bundled services, camera workers, setup, deployment or flashing instructions.
"""
import argparse
import ast
import hashlib
import importlib.util
from pathlib import Path
import shutil
import struct
import subprocess
import threading
import time
import types
import zipfile

ROOT=Path(__file__).resolve().parents[1]
EXPECTED_SHA='4641f1fab894370a96b29feb909a3f9195a9be43d97b64694f5aa1ea015be093'

def main():
 parser=argparse.ArgumentParser(description=__doc__)
 parser.add_argument('archive',type=Path)
 args=parser.parse_args()
 assert hashlib.sha256(args.archive.read_bytes()).hexdigest()==EXPECTED_SHA, 'Archive differs from inspected reference; audit it before executing any extracted test logic'
 with zipfile.ZipFile(args.archive) as z:
  def read(suffix):
   matches=[n for n in z.namelist() if n.endswith('/'+suffix)]
   assert len(matches)==1,suffix
   return z.read(matches[0]).decode('utf-8-sig').replace('\r\n','\n')
  main_source=read('cpi-vision/main.py')
  assert main_source==(ROOT/'PI/main.py').read_text(encoding='utf-8-sig'), 'Pi main differs from archive'
  same=0
  for n in z.namelist():
   if '/cpi-vision/' not in n or n.endswith('/'):continue
   rel=n.split('/cpi-vision/',1)[1]
   if (rel.startswith('vision/') and rel.endswith('.py')) or rel in ('recognize.py','config/default.json','systemd/cpi-vision.service','systemd/cpi-preview.service','systemd/cpi-block-debug.service','scripts/mock_uart_test.py','scripts/preview_server.py'):
    assert z.read(n).decode('utf-8-sig').replace('\r\n','\n')==(ROOT/'PI'/rel).read_text(encoding='utf-8-sig'), rel
    same+=1
  zip_protocol=types.ModuleType('reference_protocol')
  exec(compile(read('cpi-vision/communication/protocol.py'),'reference_protocol.py','exec'),zip_protocol.__dict__)
  selected=next(node for node in ast.parse(main_source).body if isinstance(node,ast.ClassDef) and node.name=='SerialTasks')
  namespace={'threading':threading,'time':time,'TaskCode':zip_protocol.TaskCode}
  exec(compile(ast.Module(body=[selected],type_ignores=[]),'reference_SerialTasks.py','exec'),namespace)
 spec=importlib.util.spec_from_file_location('local_protocol',ROOT/'PI/communication/protocol.py')
 local=importlib.util.module_from_spec(spec);spec.loader.exec_module(local)
 examples=[(1,struct.pack('<I',123)),(2,struct.pack('<BBhhH',1,1,50,-40,0)),(3,struct.pack('<HB',42,0)),
           (4,struct.pack('<BHH',0,0,0)),(6,b'\1\0\0'+'123+321'.encode()),
           (7,struct.pack('<HBBBhh',0,1,0,1,50,40))]
 examples += [(5,bytes([code])) for code in range(4)]
 examples += [(8,struct.pack('<HBBB',42,code,code,0)) for code in range(4)]
 for kind,payload in examples:
  assert local.encode(kind,42,payload)==zip_protocol.encode(kind,42,payload)
 print(f'PASS: identical Pi main plus {same} runtime files; {len(examples)} wire-format comparisons')
 out=ROOT/'.local/package-alignment-test';out.mkdir(parents=True,exist_ok=True)
 source=(ROOT/'firmware/Core/Src/usart.c').read_text(encoding='utf-8-sig')
 a=source.index('void HAL_UART_RxCpltCallback(');b=source.index('void OPS_UART_ServiceReceive(',a)
 (out/'uart_dispatch_actual.inc').write_text(source[a:b],encoding='utf-8')
 gcc=shutil.which('gcc');assert gcc
 cmd=[gcc,'-std=c99','-Wall','-Wextra','-Werror']
 for p in (ROOT/'tools/tests/pi_uart6_host',ROOT/'tools/tests/vision_ops_host',out,ROOT/'firmware/Core/Inc'):cmd+=['-I',str(p)]
 exe=out/'handshake.exe'
 subprocess.run(cmd+[str(ROOT/'tools/tests/package_alignment_host/harness.c'),str(ROOT/'firmware/Core/Src/pi_uart6.c'),str(ROOT/'firmware/Core/Src/pi_link.c'),'-o',str(exe)],check=True)
 # Binary pipes on Windows, no serial/camera/target access.
 child=subprocess.Popen([str(exe)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
 timer=threading.Timer(10,child.kill);timer.daemon=True;timer.start()
 tasks=namespace['SerialTasks']()
 def exact(n):
  data=child.stdout.read(n)
  assert len(data)==n,child.stderr.read().decode(errors='replace')
  return data
 try:
  for code in range(4):
   size=struct.unpack('<H',exact(2))[0]
   frames=zip_protocol.Parser().feed(exact(size))
   controls=[f for f in frames if f[0]==zip_protocol.Type.TASK_CONTROL]
   assert len(controls)==1
   _,request_seq,payload=controls[0]
   assert payload==bytes([code])
   status=tasks.command(payload[0],set(zip_protocol.TaskCode),lambda:None)
   active,_,_=tasks.snapshot()
   ack=zip_protocol.encode(zip_protocol.Type.TASK_ACK,100+code,struct.pack('<HBBB',request_seq,payload[0],active,status))
   child.stdin.write(struct.pack('<H',len(ack))+ack);child.stdin.flush()
   print(f'TASK {code}: current C frame -> archive Pi parser/SerialTasks -> archive ACK -> C acceptance')
  child.stdin.close();assert child.wait(timeout=5)==0,child.stderr.read().decode(errors='replace')
 finally:
  timer.cancel()
  if child.poll() is None:child.kill();child.wait()
 print('PASS: all four task requests/ACKs accepted byte-for-byte; deployed Pi and physical UART UNVERIFIED')

if __name__=='__main__':main()
