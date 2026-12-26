"""Classic CAN frame and motor protocol helpers; no hardware access."""
import struct
from collections import namedtuple

_FRAME = struct.Struct('=IB3x8s')


def _integer(value, name, minimum, maximum):
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError('{} must be an integer'.format(name))
    if not minimum <= value <= maximum:
        raise ValueError('{} out of range'.format(name))
    return value


class Frame(namedtuple('FrameBase', 'can_id data')):
    """Immutable 11-bit standard data frame."""
    __slots__ = ()

    def __new__(cls, can_id, data):
        _integer(can_id, 'can_id', 0, 0x7ff)
        if not isinstance(data, (bytes, bytearray)):
            raise ValueError('data must be bytes or bytearray')
        data = bytes(data)
        if len(data) > 8:
            raise ValueError('DLC must be at most 8')
        return super(Frame, cls).__new__(cls, can_id, data)

    def pack(self):
        return _FRAME.pack(self.can_id, len(self.data), self.data)

    @classmethod
    def unpack(cls, raw):
        if not isinstance(raw, (bytes, bytearray)) or len(raw) != _FRAME.size:
            raise ValueError('a CAN frame must contain exactly 16 bytes')
        can_id, dlc, data = _FRAME.unpack(raw)
        if dlc > 8:
            raise ValueError('invalid CAN DLC')
        return cls(can_id, data[:dlc])


def _axis(axis):
    if axis not in ('A', 'B'):
        raise ValueError("axis must be 'A' or 'B'")
    return 0 if axis == 'A' else 1


def broadcast(action=0):
    return Frame(0x100, bytes([_integer(action, 'action', 0, 2)]))


def wake_heartbeat():
    return Frame(0x107, b"\x01")


def velocity(axis, mode, speed, duration_ms=0):
    index = _axis(axis)
    _integer(mode, 'mode', 0, 3)
    _integer(speed, 'speed', 0, 1000)
    _integer(duration_ms, 'duration_ms', 0, 65535)
    return Frame(0x101 + index, struct.pack('<BHH', mode, speed, duration_ms))


def position(axis, target):
    index = _axis(axis)
    _integer(target, 'target', -2147483648, 2147483647)
    return Frame(0x103 + index, struct.pack('<i', target))


def atomic_position(target_a, target_b):
    _integer(target_a, 'target_a', -2147483648, 2147483647)
    _integer(target_b, 'target_b', -2147483648, 2147483647)
    return Frame(0x105, struct.pack('<ii', target_a, target_b))


def decode(frame):
    """Decode a protocol frame into a validated command dictionary."""
    if not isinstance(frame, Frame):
        raise ValueError('expected Frame')
    data = frame.data
    if frame.can_id == 0x105:
        if len(data) != 8:
            raise ValueError('invalid atomic position frame')
        a, b = struct.unpack('<ii', data)
        return {'type': 'atomic_position', 'target_a': a, 'target_b': b}
    if frame.can_id == 0x107:
        if data != b"\x01":
            raise ValueError('invalid wake heartbeat')
        return {'type': 'wake_heartbeat'}
    if frame.can_id == 0x100:
        if len(data) != 1 or data[0] > 2:
            raise ValueError('invalid broadcast')
        return {'type': 'broadcast', 'action': data[0]}
    if frame.can_id in (0x101, 0x102):
        if len(data) == 1 and data[0] in (0, 3):
            mode, speed, duration = data[0], 0, 0
        elif len(data) in (3, 5):
            mode, speed = struct.unpack('<BH', data[:3])
            duration = struct.unpack('<H', data[3:])[0] if len(data) == 5 else 0
            _integer(mode, 'mode', 0, 3)
            _integer(speed, 'speed', 0, 1000)
        else:
            raise ValueError('invalid velocity frame')
        return {'type': 'velocity', 'axis': 'A' if frame.can_id == 0x101 else 'B',
                'mode': mode, 'speed': speed, 'duration_ms': duration}
    if frame.can_id in (0x103, 0x104):
        if len(data) != 4:
            raise ValueError('invalid position frame')
        return {'type': 'position', 'axis': 'A' if frame.can_id == 0x103 else 'B',
                'target': struct.unpack('<i', data)[0]}
    raise ValueError('unknown protocol CAN ID')
