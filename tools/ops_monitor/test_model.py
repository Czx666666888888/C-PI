import math
import struct
import unittest

from model import Decoder, Pose, crc8, map_point, state


def packet(x=.125, y=-.25, yaw=math.pi/2):
    body = b'\x5c' + struct.pack('<fff', x, y, yaw)
    return body + bytes([crc8(body)])


REPORT = ('t=1234 X S/D/I=0/1/0 C=-1024 RAW=2048 HW=2048 Z=2 DIRchg=3 '
          'Y S/D/I=1/0/0 C=90 RAW=90 HW=90 Z=0 DIRchg=1 '
          'IMU=OK baud=115200 good=120 bad=2 Uerr=0/1 TXdrop=0 '
          'F=0x0 VALID=1 CLK=72000000 POS_mm=125.00,-250.00 YAW_deg=90.00\r\n')


class DecoderTests(unittest.TestCase):
    def test_crc_matches_existing_firmware_helper(self):
        # 从已有串口工具独立加载，检查当前协议互操作性。
        import importlib.util
        from pathlib import Path
        source = Path(__file__).resolve().parents[2] / 'OPS9/firmware/ops9_sdi_20261125/tools/serial_monitor.py'
        spec = importlib.util.spec_from_file_location('original_monitor', source)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.assertEqual(crc8(b'123456789'), module.crc8(b'123456789'))
        self.assertEqual(crc8(packet()[:13]), module.crc8(packet()[:13]))

    def test_fragmented_and_concatenated_binary(self):
        d = Decoder()
        data = packet() + packet(-.3, .4, -.2)
        poses = []
        for byte in data:
            poses += d.feed(bytes([byte]), 1)
        self.assertEqual(len(poses), 2)
        self.assertAlmostEqual(poses[0].x_m, .125)
        self.assertAlmostEqual(poses[0].y_m, -.25)
        self.assertAlmostEqual(poses[0].yaw_rad, math.pi/2, places=6)
        self.assertIsNone(poses[0].valid)
        self.assertEqual(poses[0].details, {})

    def test_noise_corruption_and_nonfinite_recover(self):
        d = Decoder()
        broken = bytearray(packet())
        broken[-1] ^= 1
        poses = d.feed(b'noise' + broken + packet(float('nan')) + packet(), 1)
        self.assertEqual(len(poses), 1)
        self.assertGreaterEqual(d.errors, 2)
        self.assertEqual(len(d.buffer), 0)
        self.assertEqual(d.frames, 1)

    def test_text_units_signed_counters_and_status(self):
        d = Decoder('text')
        self.assertEqual(d.feed(REPORT[:25].encode(), 1), [])
        p, = d.feed(REPORT[25:].encode(), 2)
        self.assertAlmostEqual(p.x_m, .125)
        self.assertAlmostEqual(p.y_m, -.25)
        self.assertAlmostEqual(p.yaw_rad, math.pi/2)
        self.assertEqual(p.details['X']['count'], -1024)
        self.assertEqual(p.details['Y']['index'], 0)
        self.assertTrue(p.valid)

    def test_invalid_text_never_becomes_good_pose(self):
        d = Decoder('text')
        self.assertEqual(d.feed(REPORT.replace('125.00', 'nan').encode(), 1), [])
        p, = d.feed(REPORT.replace('VALID=1', 'VALID=0').encode(), 2)
        self.assertFalse(p.valid)
        self.assertEqual(state(p, 2, True), 'INVALID')
        self.assertEqual(d.errors, 1)

    def test_unbounded_noise_is_bounded(self):
        d = Decoder('text')
        d.feed(b'x' * 100000, 1)
        self.assertEqual(len(d.buffer), 0)
        self.assertEqual(len(d.feed(REPORT.encode(), 2)), 1)

    def test_freshness_does_not_treat_open_port_as_valid(self):
        self.assertEqual(state(None, 1, True), 'WAITING')
        p = Pose(1, 0, 0, 0)
        self.assertEqual(state(p, 1.1, True), 'RECEIVING')
        self.assertEqual(state(p, 1.6, True), 'STALE')
        self.assertEqual(state(p, 1.1, False), 'DISCONNECTED')
        p.details['fault'] = 0x100
        self.assertEqual(state(p, 1.1, True), 'FAULT')

    def test_current_coordinate_mapping(self):
        self.assertEqual(map_point(1, 0), (0, -1000))
        self.assertEqual(map_point(0, 1), (1000, 0))


if __name__ == '__main__':
    unittest.main()
