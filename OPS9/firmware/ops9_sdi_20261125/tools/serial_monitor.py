"""Manual serial helper. Never flashes or automatically selects a serial port.
pip install pyserial
python tools/serial_monitor.py --port COM5 --mode text
python tools/serial_monitor.py --port COM5 --send "!TEST X"
"""
import argparse,struct,time,math
def crc8(data):
    crc=255
    for b in data:
        crc^=b
        for _ in range(8):crc=(crc>>1)^0x8c if crc&1 else crc>>1
    return crc
def main():
    import serial
    from serial.tools import list_ports
    p=argparse.ArgumentParser();p.add_argument('--port');p.add_argument('--mode',choices=['text','binary'],default='text');p.add_argument('--send');p.add_argument('--zero',action='store_true');a=p.parse_args()
    if not a.port:
        print('Specify --port explicitly. Available ports:')
        for port in list_ports.comports():print(port.device,port.description)
        return
    with serial.Serial(a.port,115200,timeout=.2) as s:
        s.write(b'!TEXT\n' if a.mode=='text' else b'!BIN\n')
        if a.zero:s.write(b'!ZERO\n')
        if a.send:
            if not a.send.startswith('!'):p.error('--send must start with !')
            s.write((a.send.rstrip()+'\n').encode('ascii'))
        buf=bytearray();last=0
        print('Connected 115200 8N1. Ctrl+C to stop.')
        while True:
            data=s.read(256)
            if a.mode=='text':
                if data:print(data.decode('ascii','replace'),end='',flush=True)
                continue
            buf.extend(data)
            while len(buf)>=14:
                start=buf.find(0x5c)
                if start<0:buf.clear();break
                if start:del buf[:start]
                if len(buf)<14:break
                if crc8(buf[:13])!=buf[13]:del buf[0];continue
                x,y,yaw=struct.unpack('<fff',buf[1:13]);del buf[:14]
                if time.monotonic()-last>=.1:
                    print(f'x={x:.6f} m  y={y:.6f} m  yaw={yaw:.6f} rad ({math.degrees(yaw):.3f} deg)',flush=True);last=time.monotonic()
if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:pass
