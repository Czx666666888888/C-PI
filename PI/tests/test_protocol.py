import struct
import unittest
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from communication.protocol import Parser, TaskCode, Type, crc16, encode
from main import LocalizationObservation, Observation, SerialTasks


class ProtocolTests(unittest.TestCase):
    def test_numbered_rings(self):
        pos = LocalizationObservation()
        pos.set([], [(-110, -18), (-265, -21)], 1., [3, 2])
        data = pos.payload(1., 400)
        self.assertEqual(data, struct.pack('<HBBhhhhB', 0, 0, 130, -110, -18, -265, -21, 11))
        frame = encode(Type.LOCALIZATION, 123, data)
        self.assertEqual(len(list(Parser().feed(frame))), 1)
        for invalid in (data[:-1], data[:-1]+bytes([16]), data[:-1]+bytes([0])):
            with self.assertRaises(ValueError):
                encode(Type.LOCALIZATION, 123, invalid)
        self.assertEqual(pos.payload(2., 400)[2:], bytes(2))
        pos.set([], [(0, 0)], 1., [0])
        self.assertEqual(pos.payload(1., 400)[3], 1)

    def test_known_crc(self):
        self.assertEqual(crc16(b'123456789'), 0x29B1)

    def test_stream(self):
        payload = struct.pack('<BBhhH', 1, 1, -32768, 32767, 65535)
        frame = encode(Type.TARGET, 65535, payload)
        parser = Parser()
        self.assertEqual(parser.feed(b'noise' + frame[:5]), [])
        self.assertEqual(parser.feed(frame[5:] + frame), [(2, 65535, payload)] * 2)
        bad = bytearray(frame)
        bad[8] ^= 1
        self.assertEqual(parser.feed(bad + frame), [(2, 65535, payload)])
        self.assertGreater(parser.errors, 0)

    def test_header_recovery(self):
        frame = encode(1, 0, bytes(4))
        p = Parser()
        self.assertEqual(p.feed(b'\xa5\x5a\x02\x02\x00\x00\xff' + frame), [(1, 0, bytes(4))])
        with self.assertRaises(ValueError):
            encode(2, 0, bytes(7))

    def test_stale_and_missing(self):
        obs = Observation()
        obs.set((1, 1, 30, -15), 10)
        self.assertEqual(struct.unpack('<BBhhH', obs.payload(10.1, 500))[:4], (1, 1, 30, -15))
        self.assertEqual(struct.unpack('<BBhhH', obs.payload(11, 500))[:4], (0, 0, 0, 0))
        obs.set((0, 0, 0, 0), 11)
        self.assertEqual(struct.unpack('<BBhhH', obs.payload(11.1, 500))[:4], (0, 0, 0, 0))

    def test_localization_frame_and_stale_coordinates(self):
        observation = LocalizationObservation()
        observation.set(((3, -44, 26), (7, 65, -31)), ((17, -82),), 10)
        payload = observation.payload(10.125, 500)
        expected = struct.pack('<HBB', 125, 2, 1) + bytes.fromhex('03 d4 ff 1a 00 07 41 00 e1 ff 11 00 ae ff')
        self.assertEqual(payload, expected)
        frame = encode(Type.LOCALIZATION, 31, payload)
        parser = Parser()
        self.assertEqual(parser.feed(frame[:9]), [])
        self.assertEqual(parser.feed(frame[9:]), [(7, 31, expected)])
        self.assertEqual(observation.payload(11, 500), struct.pack('<HBB', 1000, 0, 0))
        observation.clear()
        self.assertEqual(observation.payload(11, 500), b'\xff\xff\0\0')

    def test_impossible_localization_counts_are_rejected(self):
        for payload in (b'\0\0\x09\0' + bytes(45), b'\0\0\x01\0', b'\0\0\x01\0\x08' + bytes(4)):
            with self.assertRaises(ValueError):
                encode(Type.LOCALIZATION, 0, payload)

    def test_bad_variable_headers_do_not_block_following_frames(self):
        good = encode(Type.HEARTBEAT, 12, bytes(4))
        for kind, length in ((6, 255), (6, 2), (7, 77), (7, 3)):
            parser = Parser()
            header = struct.pack('<2sBBHB', b'\xa5\x5a', 1, kind, 11, length)
            self.assertEqual(parser.feed(header + good), [(1, 12, bytes(4))])

    def test_maximum_localization_and_unknown_colors(self):
        payload = struct.pack('<HBB', 0, 8, 8) + b''.join(
            struct.pack('<Bhh', color, 10, -10) for color in range(8)) + bytes(32)
        frame = encode(Type.LOCALIZATION, 0, payload)
        self.assertEqual(len(payload), 76)
        self.assertEqual(Parser().feed(frame), [(7, 0, payload)])

    def test_block_rescan_starts_new_tracking_revision(self):
        tasks = SerialTasks()
        cleared = []
        for revision in (1, 2):
            status = tasks.command(TaskCode.BLOCK, {TaskCode.BLOCK},
                                   lambda: cleared.append(True), restart_block=True)
            self.assertEqual(status, 0)
            self.assertEqual(tasks.snapshot()[:2], (TaskCode.BLOCK, revision))
            self.assertEqual(len(cleared), revision)

    def test_task_switch_clears_results_but_retry_keeps_confirmation(self):
        tasks = SerialTasks()
        allowed = {TaskCode.STOP, TaskCode.QR, TaskCode.BLOCK}
        cleared = []
        reset = lambda: cleared.append(True)
        self.assertEqual(tasks.snapshot()[:2], (TaskCode.STOP, 0))
        self.assertEqual(tasks.command(TaskCode.QR, allowed, reset), 0)
        self.assertEqual(tasks.command(TaskCode.QR, allowed, reset), 0)
        self.assertEqual(tasks.command(TaskCode.RING, allowed, reset), 2)
        self.assertEqual(tasks.command(99, allowed, reset), 1)
        self.assertEqual(tasks.snapshot()[:2], (TaskCode.QR, 1))
        self.assertEqual(tasks.command(TaskCode.STOP, allowed, reset), 0)
        self.assertEqual(tasks.snapshot()[:2], (TaskCode.STOP, 2))
        self.assertEqual(len(cleared), 2)


if __name__ == '__main__':
    unittest.main()
