"""Read-only decoders for the existing OPS9 binary and debug-text outputs."""
import math
import re
import struct
from dataclasses import dataclass, field


@dataclass
class Pose:
    stamp: float
    x_m: float
    y_m: float
    yaw_rad: float
    valid: object = None  # 二进制没有VALID/故障字段，不能伪造传感器状态。
    details: dict = field(default_factory=dict)


def crc8(data):
    crc = 255
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8c if crc & 1 else crc >> 1
    return crc


class Decoder:
    def __init__(self, mode='binary'):
        if mode not in ('binary', 'text'):
            raise ValueError('mode must be binary or text')
        self.mode = mode
        self.buffer = bytearray()
        self.bytes = self.frames = self.errors = self.discarded = 0

    def feed(self, data, stamp):
        self.bytes += len(data)
        self.buffer.extend(data)
        poses = []
        if self.mode == 'binary':
            while self.buffer:
                start = self.buffer.find(b'\x5c')
                if start < 0:
                    self.discarded += len(self.buffer)
                    self.buffer.clear()
                    break
                self.discarded += start
                del self.buffer[:start]
                if len(self.buffer) < 14:
                    break
                if crc8(self.buffer[:13]) != self.buffer[13]:
                    self.errors += 1
                    del self.buffer[0]
                    continue
                xyz = struct.unpack('<fff', self.buffer[1:13])
                del self.buffer[:14]
                if not all(math.isfinite(v) for v in xyz):
                    self.errors += 1
                    continue
                poses.append(Pose(stamp, *xyz))
        else:
            while b'\n' in self.buffer:
                line, _, rest = self.buffer.partition(b'\n')
                self.buffer = bytearray(rest)
                if len(line) > 2048:
                    self.errors += 1
                    continue
                try:
                    poses.append(self._text(line.decode('ascii').strip(), stamp))
                except (ValueError, KeyError, UnicodeError):
                    self.errors += 1
            if len(self.buffer) > 2048:
                self.errors += 1
                self.buffer.clear()
        self.frames += len(poses)
        return poses

    @staticmethod
    def _text(line, stamp):
        if not line.startswith('t='):
            raise ValueError('Not an OPS report')
        fields = dict(re.findall(r'\b([A-Za-z_]+)=([^\s]+)', line))
        xy = [float(v) / 1000 for v in fields['POS_mm'].split(',')]
        yaw = math.radians(float(fields['YAW_deg']))
        if len(xy) != 2 or not all(math.isfinite(v) for v in (*xy, yaw)):
            raise ValueError('Invalid pose')
        if fields['VALID'] not in ('0', '1') or fields['IMU'] not in ('OK', 'WAIT'):
            raise ValueError('Invalid status')
        details = {'imu': fields['IMU'], 'fault': int(fields['F'], 0),
                   'uptime_ms': int(fields['t']), 'imu_good': int(fields['good']),
                   'imu_bad': int(fields['bad']), 'uart_errors': fields['Uerr'],
                   'tx_drops': int(fields['TXdrop'])}
        for axis in ('X', 'Y'):
            match = re.search(r'\b'+axis+r' S/D/I=(\d+/\d+/\d+) C=(-?\d+) RAW=(\d+) HW=(\d+) Z=(\d+) DIRchg=(\d+)', line)
            if not match:
                raise ValueError('Missing encoder report')
            details[axis] = dict(zip(('pins', 'count', 'raw', 'hardware', 'index', 'dir_changes'),
                                    (match[1], *map(int, match.groups()[1:]))))
        return Pose(stamp, *xy, yaw, fields['VALID'] == '1', details)


def state(pose, now, connected, timeout=.5):
    if not connected:
        return 'DISCONNECTED'
    if pose is None:
        return 'WAITING'
    if now - pose.stamp > timeout:
        return 'STALE'
    if pose.details.get('fault', 0):
        return 'FAULT'
    if pose.valid is False:
        return 'INVALID'
    return 'RECEIVING'


def map_point(x_m, y_m):
    # +X朝上、+Y朝右；CCW yaw箭头为(-sin(yaw), -cos(yaw))。
    return y_m * 1000, -x_m * 1000


def demo_packet(t):
    x, y = .55 * math.sin(t*.3), .4 * (1-math.cos(t*.3))
    yaw = math.atan2(-.12*math.sin(t*.3), .165*math.cos(t*.3))
    data = b'\x5c' + struct.pack('<fff', x, y, yaw)
    return data + bytes([crc8(data)])
