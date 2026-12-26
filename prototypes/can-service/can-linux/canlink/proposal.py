"""PROPOSAL v0.1 compatibility codecs; 0x106 remains a proposal.

No device access or capability auto-detection. Formal 0x105 is in frames.
"""

import struct

from .frames import Frame

ATOMIC_POSITION_ID = 0x105
ZERO_ID = 0x106
POSITION_TELEMETRY_ID = 0x201
STATUS_ID = 0x202
FIRMWARE_VERSION = 0x01

FAULT_WATCHDOG_STOPPED = 0x01
FAULT_ZERO_REJECTED = 0x02
FAULT_CAN_TX_ERROR = 0x04
FAULT_SOFTWARE_PWM_B = 0x08


def _integer(value, name, minimum, maximum):
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError('{0} must be an integer'.format(name))
    if not minimum <= value <= maximum:
        raise ValueError('{0} out of range'.format(name))
    return value


def _int32(value, name):
    return _integer(value, name, -2147483648, 2147483647)


def decode_faults(fault):
    """Bits 0..2 are sticky events; bit 3 reports the current PWM backend."""
    _integer(fault, 'fault', 0, 0x0f)
    return {
        'watchdog_stopped': bool(fault & FAULT_WATCHDOG_STOPPED),
        'zero_rejected': bool(fault & FAULT_ZERO_REJECTED),
        'can_tx_error': bool(fault & FAULT_CAN_TX_ERROR),
        'software_pwm_b': bool(fault & FAULT_SOFTWARE_PWM_B),
    }


def atomic_position(target_a, target_b):
    """Encode int32 wire values; actuator limits must be checked separately."""
    return Frame(ATOMIC_POSITION_ID, struct.pack(
        '<ii', _int32(target_a, 'target_a'), _int32(target_b, 'target_b')))


def zero():
    """Request only: this cannot establish or verify the firmware interlock."""
    return Frame(ZERO_ID, b'\x01')


def position_telemetry(enc_a, enc_b):
    return Frame(POSITION_TELEMETRY_ID, struct.pack(
        '<ii', _int32(enc_a, 'enc_a'), _int32(enc_b, 'enc_b')))


def status(mode_a, mode_b, fault, duty_a, duty_b, version=FIRMWARE_VERSION):
    _integer(mode_a, 'mode_a', 0, 3)
    _integer(mode_b, 'mode_b', 0, 3)
    decode_faults(fault)
    _integer(version, 'version', FIRMWARE_VERSION, FIRMWARE_VERSION)
    _integer(duty_a, 'duty_a', 0, 65535)
    _integer(duty_b, 'duty_b', 0, 65535)
    return Frame(STATUS_ID, struct.pack('<BBBBHH', mode_a, mode_b, fault,
                                      version, duty_a, duty_b))


def decode(frame):
    """Strictly decode only this proposal, including exact DLC and version."""
    if not isinstance(frame, Frame):
        raise ValueError('proposal.decode expects Frame')
    lengths = {ATOMIC_POSITION_ID: 8, ZERO_ID: 1,
               POSITION_TELEMETRY_ID: 8, STATUS_ID: 8}
    if frame.can_id not in lengths:
        raise ValueError('unknown proposal CAN ID: 0x{0:X}'.format(frame.can_id))
    if len(frame.data) != lengths[frame.can_id]:
        raise ValueError('invalid proposal DLC for 0x{0:X}'.format(frame.can_id))
    result = {'namespace': 'proposal', 'proposal_version': '0.1'}
    if frame.can_id == ATOMIC_POSITION_ID:
        a, b = struct.unpack('<ii', frame.data)
        result.update(type='atomic_position', target_a=a, target_b=b)
    elif frame.can_id == ZERO_ID:
        if frame.data != b'\x01':
            raise ValueError('invalid proposal zero command')
        result.update(type='zero', action=1)
    elif frame.can_id == POSITION_TELEMETRY_ID:
        a, b = struct.unpack('<ii', frame.data)
        result.update(type='position_telemetry', enc_a=a, enc_b=b)
    else:
        a, b, fault, version, duty_a, duty_b = struct.unpack('<BBBBHH', frame.data)
        # Reuse encoder validation: reserved bits and unknown versions fail.
        status(a, b, fault, duty_a, duty_b, version)
        result.update(type='status', mode_a=a, mode_b=b, fault=fault,
                      faults=decode_faults(fault), version=version,
                      duty_a=duty_a, duty_b=duty_b)
    return result
