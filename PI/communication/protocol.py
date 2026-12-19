"""C-PI V1 framing. No hardware imports."""
import struct
from enum import IntEnum


class Type(IntEnum):
    HEARTBEAT = 1
    TARGET = 2
    TARGET_ACK = 3
    STATUS = 4
    TASK_CONTROL = 5
    DETECT_REQUEST = 5  # Alias for callers that used the old reserved name.
    QR_RESULT = 6
    LOCALIZATION = 7
    TASK_ACK = 8


class TaskCode(IntEnum):
    STOP = 0
    QR = 1
    BLOCK = 2
    RING = 3


LENGTHS = {1: 4, 2: 8, 3: 3, 4: 5, 5: 1, 8: 5}
SUPPORTED_TYPES = frozenset(Type)
RING_IDS_FLAG = 0x80
MAX_LOCALIZATION_TARGETS = 8  # Per kind (round blocks and rings).
LOCALIZATION_AGE = struct.Struct('<H')
LOCALIZATION_BLOCK = struct.Struct('<Bhh')
LOCALIZATION_RING = struct.Struct('<hh')
MAX_LOCALIZATION_PAYLOAD = 4 + MAX_LOCALIZATION_TARGETS * (LOCALIZATION_BLOCK.size + LOCALIZATION_RING.size)


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
    return crc


def valid_payload(kind, payload):
    if kind not in SUPPORTED_TYPES:
        return False
    if kind in LENGTHS:
        return len(payload) == LENGTHS[kind]
    if kind == Type.QR_RESULT:
        if not 3 <= len(payload) <= 243 or payload[0] not in (0, 1):
            return False
        if payload[0] == 0:
            return len(payload) == 3
        try:
            return bool(payload[3:].decode('utf-8'))
        except UnicodeDecodeError:
            return False
    if kind == Type.LOCALIZATION:
        if len(payload) < 4:
            return False
        blocks, rings = payload[2:4]
        if rings & RING_IDS_FLAG:
            rings &= ~RING_IDS_FLAG
            if blocks or rings not in (1, 2) or not 0 < payload[-1] < (1 << (2*rings)):
                return False
            payload = payload[:-1]
        end = 4 + blocks * LOCALIZATION_BLOCK.size
        return (max(blocks, rings) <= MAX_LOCALIZATION_TARGETS
                and len(payload) == end + rings * LOCALIZATION_RING.size
                and all(color <= 7 for color in payload[4:end:LOCALIZATION_BLOCK.size]))
    return False


def encode(kind, seq, payload):
    if len(payload) > 255 or not valid_payload(kind, payload):
        raise ValueError('Invalid payload length')
    data = struct.pack('<2sBBHB', b'\xa5\x5a', 1, kind, seq, len(payload)) + payload
    return data + struct.pack('<H', crc16(data))


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.errors = 0

    def feed(self, data):
        self.buffer.extend(data)
        result = []
        while len(self.buffer) >= 2:
            if self.buffer[:2] != b'\xa5\x5a':
                del self.buffer[0]
                continue
            if len(self.buffer) < 7:
                break
            _, version, kind, seq, length = struct.unpack('<2sBBHB', self.buffer[:7])
            if (version != 1 or kind not in SUPPORTED_TYPES
                    or (kind in LENGTHS and length != LENGTHS[kind])
                    or (kind == Type.QR_RESULT and not 3 <= length <= 243)
                    or (kind == Type.LOCALIZATION and not 4 <= length <= MAX_LOCALIZATION_PAYLOAD)):
                self.errors += 1
                del self.buffer[0]
                continue
            size = 9 + length
            if len(self.buffer) < size:
                break
            frame = self.buffer[:size]
            if crc16(frame[:-2]) != struct.unpack('<H', frame[-2:])[0]:
                self.errors += 1
                del self.buffer[0]
                continue
            if not valid_payload(kind, bytes(frame[7:-2])):
                self.errors += 1
                del self.buffer[:size]
                continue
            result.append((kind, seq, bytes(frame[7:-2])))
            del self.buffer[:size]
        return result
