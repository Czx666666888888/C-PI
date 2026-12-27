import csv
import queue
import tempfile
import threading
import unittest
from collections import deque
from pathlib import Path
from unittest.mock import patch

from app import Monitor
from model import Pose, demo_packet


class AppTests(unittest.TestCase):
    def test_receive_worker_decodes_and_closes_without_writing(self):
        import serial
        data = demo_packet(1)
        chunks = [b'noise', data[:5], data[5:]]
        handles = []

        class Port:
            def __init__(self, **kwargs):
                self.closed = False
                handles.append(self)

            def __enter__(self):
                return self

            def __exit__(self, *args):
                self.closed = True

            def open(self):
                pass

            @property
            def in_waiting(self):
                if not chunks:
                    raise OSError('simulated unplug')
                return len(chunks[0])

            def read(self, size):
                return chunks.pop(0)

            def write(self, data):
                raise AssertionError('monitor must never transmit')

        monitor = Monitor.__new__(Monitor)
        monitor.events = queue.Queue(maxsize=512)
        monitor.stop = threading.Event()
        monitor.dropped = 0
        with patch.object(serial, 'Serial', Port):
            monitor.read_serial('TEST_ONLY', 'binary')
        events = list(monitor.events.queue)
        poses = [p for e in events if e[0] == 'data' for p in e[1]]
        self.assertEqual(len(poses), 1)
        self.assertTrue(handles[0].closed)
        self.assertFalse(handles[0].dtr)
        self.assertFalse(handles[0].rts)
        self.assertEqual(events[-2][0], 'error')
        self.assertEqual(events[-1], ('closed',))

    def test_export_keeps_source_and_device_coordinates(self):
        monitor = Monitor.__new__(Monitor)
        monitor.history = deque([Pose(11, .125, -.25, .5)])
        monitor.started = 10
        monitor.session_source = 'demo'
        monitor.demo = False  # 断开演示后导出，仍不能标成实测数据。
        monitor.origin = (.125, -.25, 0)
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / 'test.csv'
            with patch('app.filedialog.asksaveasfilename', return_value=str(target)):
                monitor.export()
            with target.open(encoding='utf-8-sig', newline='') as f:
                row, = list(csv.DictReader(f))
            self.assertEqual(row['source'], 'demo')
            self.assertEqual(float(row['x_m']), .125)
            self.assertEqual(float(row['y_m']), -.25)
            self.assertEqual(row['device_valid'], '')
            self.assertEqual(row['pc_elapsed_s'], '1')


if __name__ == '__main__':
    unittest.main()
