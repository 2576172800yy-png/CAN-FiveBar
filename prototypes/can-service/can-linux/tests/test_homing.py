import unittest
from unittest import mock
from canlink.__main__ import main
from canlink.homing import run_zero
from canlink.transport import MockTransport
from canlink import proposal
from canlink.frames import Frame


class HomingTests(unittest.TestCase):
    def test_zero_wire_and_compatibility_decode(self):
        frame = proposal.zero()
        self.assertEqual((frame.can_id, frame.data), (0x106, b'\x01'))
        decoded = proposal.decode(Frame.unpack(frame.pack()))
        self.assertEqual((decoded['type'], decoded['action'],
                          decoded['proposal_version']), ('zero', 1, '0.1'))

    def test_zero_rejects_all_other_byte_values_and_dlc(self):
        for length in (0, 2, 3, 4, 5, 6, 7, 8):
            with self.assertRaises(ValueError):
                proposal.decode(Frame(0x106, b'\x01' * length))
        for value in range(256):
            if value != 1:
                with self.assertRaises(ValueError):
                    proposal.decode(Frame(0x106, bytes([value])))

    def test_short_wait_rechecks_deadline_and_send_failure_never_resumes(self):
        now, waits = [0.0], []
        def short_sleep(delay):
            waits.append(delay)
            now[0] += min(delay, 0.1)
        resume = mock.Mock()
        transport = MockTransport(clock=lambda: now[0])
        transport.send = mock.Mock(side_effect=OSError('fake transport failure'))
        with self.assertRaises(OSError):
            run_zero(transport, lambda: True, lambda: True, resume,
                     dry_run=False, clock=lambda: now[0], sleep=short_sleep,
                     report=lambda text: None)
        self.assertGreaterEqual(now[0], 0.3)
        self.assertGreaterEqual(len(waits), 3)
        transport.send.assert_called_once_with(proposal.zero())
        resume.assert_not_called()

    def test_dry_run_order_and_no_callbacks(self):
        events, callback = [], mock.Mock()
        run_zero(None, callback, callback, callback, report=events.append)
        self.assertEqual(len(events), 5)
        for text, expected in zip(events, ('stop periodic', 'stop heartbeat',
                                          '300 ms', '106#01', 'resume heartbeat')):
            self.assertIn(expected, text)
        callback.assert_not_called()

    def test_live_barriers_wait_and_one_frame_with_fake_transport(self):
        now, events = [1.0], []
        transport = MockTransport(clock=lambda: now[0])
        def periodic():
            events.append('periodic')
            return True
        def heartbeat():
            events.append('heartbeat')
            return True
        def sleep(delay):
            events.append('wait')
            now[0] += delay
        def resume():
            events.append('resume')
            return True
        run_zero(transport, periodic, heartbeat, resume, dry_run=False,
                 clock=lambda: now[0], sleep=sleep, report=lambda text: None)
        self.assertEqual(events, ['periodic', 'heartbeat', 'wait', 'resume'])
        self.assertGreaterEqual(transport.events[0][0] - 1.0, 0.3)
        self.assertEqual([(f.can_id, f.data) for f in transport.frames], [(0x106, b'\x01')])

    def test_barrier_failure_aborts_without_send_or_resume(self):
        for first, second in ((False, True), (True, False)):
            transport, resume = MockTransport(), mock.Mock()
            with self.assertRaises(RuntimeError):
                run_zero(transport, lambda: first, lambda: second, resume,
                         dry_run=False, report=lambda text: None)
            self.assertEqual(transport.frames, [])
            resume.assert_not_called()
        with self.assertRaises(ValueError):
            run_zero(MockTransport(), dry_run=False)

    def test_live_cli_refused_before_socket_and_invalid_option(self):
        with mock.patch('canlink.__main__.SocketCanTransport') as real:
            self.assertEqual(main(['zero', '--live']), 2)
            self.assertEqual(main(['zero', '--seconds', '1']), 2)
            real.assert_not_called()
