#!/usr/bin/env python3
"""Exercise the command-driven serial service through a Linux PTY."""
from collections import deque
import errno
import json
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from communication.protocol import Parser, TaskCode, Type, encode


class Controller:
    def __init__(self, device):
        self.device = device
        self.request_seq = 99
        self.open_link()

    def open_link(self):
        self.master, self.slave = pty.openpty()
        self.device.symlink_to(os.ttyname(self.slave))
        self.parser = Parser()
        self.pending = deque()

    def close_link(self):
        if self.master is not None:
            os.close(self.master)
            os.close(self.slave)
            self.master = self.slave = None
            self.device.unlink()

    def read(self, deadline):
        while time.monotonic() < deadline:
            if self.pending:
                return self.pending.popleft()
            if not select.select([self.master], [], [], max(0, deadline-time.monotonic()))[0]:
                break
            try:
                self.pending.extend(self.parser.feed(os.read(self.master, 4096)))
            except OSError as error:
                if error.errno != errno.EIO:
                    raise
                time.sleep(.02)
        return self.pending.popleft() if self.pending else None

    def send(self, kind, payload):
        self.request_seq += 1
        os.write(self.master, encode(kind, self.request_seq, payload))
        return self.request_seq

    def command(self, task, active=None, status=0):
        seq = self.send(Type.TASK_CONTROL, bytes([task]))
        deadline = time.monotonic() + 2
        while (frame := self.read(deadline)) is not None:
            kind, _, payload = frame
            if kind == Type.TASK_ACK:
                assert struct.unpack('<HBBB', payload) == (seq, task, task if active is None else active, status)
                return
        raise AssertionError(f'Missing task ACK for {task}')

    def observe(self, required=(), seconds=.65):
        deadline = time.monotonic() + seconds
        frames = {}
        counts = {}
        while (frame := self.read(deadline)) is not None:
            kind, seq, payload = frame
            if kind != Type.HEARTBEAT:
                assert kind in required, (kind, required)
            frames[kind] = seq, payload
            counts[kind] = counts.get(kind, 0) + 1
        if Type.TARGET in required:
            for kind in required:
                rate = counts.get(kind, 0) / seconds
                print(f'{kind.name}: {rate:.1f} Hz')
                assert 25 <= rate <= 32, counts
            assert self.parser.errors == 0
        assert set(required) <= frames.keys(), frames
        return frames


def main():
    with tempfile.TemporaryDirectory(prefix='cpi-pty-') as temp:
        folder = Path(temp)
        controller = Controller(folder / 'uart')
        config = json.loads((ROOT/'config/default.json').read_text())
        config.update(serial_device=str(controller.device), retry_seconds=.2, log_seconds=1,
                      qr_enabled=True, localization_serial_enabled=True)
        config_file = folder/'config.json'
        config_file.write_text(json.dumps(config))
        log = folder/'run.log'
        with log.open('w') as output:
            process = subprocess.Popen([sys.executable, str(ROOT/'main.py'), '--mode', 'simulate',
                                        '--config', str(config_file), '--duration', '15'],
                                       stdout=output, stderr=output)
            try:
                assert Type.HEARTBEAT in controller.observe(seconds=.9)
                controller.command(TaskCode.QR)
                qr = controller.observe((Type.QR_RESULT,), seconds=1.15)[Type.QR_RESULT][1]
                assert qr[0] == 1 and qr[3:] == b'123+321', qr
                controller.command(TaskCode.BLOCK)
                block = controller.observe((Type.TARGET, Type.LOCALIZATION), seconds=2)
                seq, payload = block[Type.TARGET]
                assert struct.unpack('<BBhhH', payload)[:4] == (1, 1, 30, -15)
                assert struct.unpack('<HBBBhhBhh', block[Type.LOCALIZATION][1])[1:] == (2, 0, 3, -44, 26, 6, 65, -31)
                controller.send(Type.TARGET_ACK, struct.pack('<HB', seq, 0))
                controller.send(Type.STATUS, struct.pack('<BHH', 1, 2, 0))
                controller.command(TaskCode.RING)
                ring = controller.observe((Type.LOCALIZATION,))[Type.LOCALIZATION][1]
                assert struct.unpack('<HBBhh', ring)[1:] == (0, 1, 17, -82)
                controller.command(99, active=TaskCode.RING, status=1)
                controller.observe((Type.LOCALIZATION,))
                controller.command(TaskCode.STOP)
                assert Type.HEARTBEAT in controller.observe()
                controller.command(TaskCode.BLOCK)
                controller.close_link()
                time.sleep(.5)
                controller.open_link()
                assert Type.HEARTBEAT in controller.observe(seconds=1)
                controller.command(TaskCode.QR)
                controller.observe((Type.QR_RESULT,))
                text = log.read_text()
                assert 'serial lost' in text and text.count('serial connected') >= 2, text
                assert 'TARGET_ACK' in text and 'STATUS' in text, text
                print('Idle, QR, blocks, rings, stop, command ACK, and reconnect PASS')
            finally:
                if process.poll() is None:
                    process.terminate()
                    process.wait(timeout=5)
                controller.close_link()


if __name__ == '__main__':
    main()
