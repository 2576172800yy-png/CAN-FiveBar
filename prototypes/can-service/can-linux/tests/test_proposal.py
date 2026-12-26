import struct
import unittest

from canlink import frames, proposal
from canlink.frames import Frame


class ProposalTests(unittest.TestCase):
    def test_exact_bytes(self):
        examples = (
            (proposal.atomic_position(95, -95), 0x105, '5f000000a1ffffff'),
            (proposal.zero(), 0x106, '01'),
            (proposal.position_telemetry(-123456, 654321), 0x201, 'c01dfefff1fb0900'),
            (proposal.status(1, 2, 0x0d, 300, 500), 0x202, '01020d012c01f401'),
        )
        for frame, can_id, payload in examples:
            self.assertEqual(frame, Frame(can_id, bytes.fromhex(payload)))
            self.assertEqual(frame.pack(), struct.pack('=IB3x8s', can_id, len(frame.data), frame.data))
            self.assertEqual(Frame.unpack(frame.pack()), frame)

    def test_roundtrip_atomic_zero_position(self):
        for a, b in ((95, -95), (-2147483648, 2147483647), (0, 0)):
            decoded = proposal.decode(Frame.unpack(proposal.atomic_position(a, b).pack()))
            self.assertEqual((decoded['target_a'], decoded['target_b']), (a, b))
            self.assertEqual(decoded['namespace'], 'proposal')
            self.assertEqual(decoded['proposal_version'], '0.1')
            decoded = proposal.decode(proposal.position_telemetry(a, b))
            self.assertEqual((decoded['enc_a'], decoded['enc_b']), (a, b))
        self.assertEqual(proposal.decode(proposal.zero())['action'], 1)

    def test_status_roundtrip_and_fault_bits(self):
        names = ('watchdog_stopped', 'zero_rejected', 'can_tx_error', 'software_pwm_b')
        for mask in range(16):
            decoded = proposal.decode(proposal.status(0, 3, mask, 0, 65535))
            self.assertEqual(decoded['type'], 'status')
            self.assertEqual(decoded['version'], 1)
            self.assertEqual(decoded['fault'], mask)
            self.assertEqual((decoded['mode_a'], decoded['mode_b']), (0, 3))
            self.assertEqual((decoded['duty_a'], decoded['duty_b']), (0, 65535))
            for bit, name in enumerate(names):
                self.assertIs(decoded['faults'][name], bool(mask & (1 << bit)))

    def test_dlc_rejected_for_every_id(self):
        for can_id, expected in ((0x105, 8), (0x106, 1), (0x201, 8), (0x202, 8)):
            for length in range(9):
                if length != expected:
                    with self.assertRaisesRegex(ValueError, 'DLC'):
                        proposal.decode(Frame(can_id, b'\x00' * length))

    def test_unknown_ids_and_namespace_separation(self):
        for can_id in (0x100, 0x104, 0x107, 0x203):
            with self.assertRaisesRegex(ValueError, 'unknown proposal'):
                proposal.decode(Frame(can_id, b'\x00'))
        self.assertEqual(frames.decode(proposal.atomic_position(0, 0))['type'], 'atomic_position')
        for frame in (proposal.zero(),
                      proposal.position_telemetry(0, 0), proposal.status(0, 0, 0, 0, 0)):
            with self.assertRaisesRegex(ValueError, 'unknown protocol'):
                frames.decode(frame)
        with self.assertRaises(ValueError):
            proposal.decode(b'not a Frame')

    def test_invalid_inputs(self):
        for invalid in (-2147483649, 2147483648, 0.5, True, '95'):
            for encoder in (proposal.atomic_position, proposal.position_telemetry):
                for pair in ((invalid, 0), (0, invalid)):
                    with self.assertRaises(ValueError):
                        encoder(*pair)
        for mask in (-1, 0x10, 255, True):
            with self.assertRaises(ValueError):
                proposal.decode_faults(mask)
        invalid_states = ((4, 0, 0, 0, 0, 1), (0, -1, 0, 0, 0, 1),
                          (0, 0, 16, 0, 0, 1), (0, 0, 0, -1, 0, 1),
                          (0, 0, 0, 0, 65536, 1), (0, 0, 0, 0, 0, 2),
                          (True, 0, 0, 0, 0, 1))
        for state in invalid_states:
            with self.assertRaises(ValueError):
                proposal.status(*state)
        for value in (0, 2, 255):
            with self.assertRaises(ValueError):
                proposal.decode(Frame(0x106, bytes([value])))
        for data in ('0400000100000000', '0000100100000000', '0000000200000000'):
            with self.assertRaises(ValueError):
                proposal.decode(Frame(0x202, bytes.fromhex(data)))


if __name__ == '__main__':
    unittest.main()
