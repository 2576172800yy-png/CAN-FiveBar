import contextlib
import io
import struct
import unittest
from unittest import mock
from canlink.__main__ import main
from canlink.frames import Frame, decode, wake_heartbeat
from canlink.heartbeat import run_heartbeat
from canlink.transport import MockTransport


class Clock(object):
    def __init__(self):
        self.now = 0.0
    def read(self):
        return self.now
    def sleep(self, seconds):
        self.now += seconds


class HeartbeatTests(unittest.TestCase):
    def test_golden_and_decode(self):
        frame = wake_heartbeat()
        self.assertEqual(frame.pack(), bytes.fromhex('07010000010000000100000000000000'))
        self.assertEqual(decode(Frame.unpack(frame.pack())), {'type': 'wake_heartbeat'})

    def test_invalid_dlc_and_value(self):
        for payload in (b'', b'\x01\x00', b'\x00', b'\x02'):
            with self.assertRaises(ValueError):
                decode(Frame(0x107, payload))
        with self.assertRaises(ValueError):
            Frame.unpack(struct.pack('=IB3x8s', 0x107, 9, b'\x01'))

    def test_finite_schedule_only_heartbeat(self):
        clock = Clock()
        transport = MockTransport(clock=clock.read)
        run_heartbeat(transport, count=4, clock=clock.read, sleep=clock.sleep)
        for observed, expected in zip([event[0] for event in transport.events], [0, .1, .2, .3]):
            self.assertAlmostEqual(observed, expected)
        self.assertEqual(transport.frames, [wake_heartbeat()] * 4)

    def test_delays_do_not_catch_up_and_loop_interrupts(self):
        clock = Clock()
        class Slow(MockTransport):
            def send(self, frame):
                if len(self.frames) == 3:
                    raise KeyboardInterrupt()
                super(Slow, self).send(frame)
                clock.now += .25
        transport = Slow(clock=clock.read)
        with self.assertRaises(KeyboardInterrupt):
            run_heartbeat(transport, count=None, clock=clock.read, sleep=clock.sleep)
        self.assertEqual(len(transport.frames), 3)
        self.assertAlmostEqual(transport.events[1][0], .35)
        self.assertAlmostEqual(transport.events[2][0], .70)

    def test_cli_default_no_socket_and_reject_invalid_period(self):
        with mock.patch('canlink.__main__.SocketCanTransport') as socket, contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(main(['heartbeat']), 0)
            self.assertEqual(out.getvalue().strip(), '107#01')
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(main(['heartbeat', '--live', '--period-ms', '200']), 2)
            socket.assert_not_called()

    def test_live_send_failure_and_interrupt_close_without_stop(self):
        for error, expected in ((OSError('failure'), 2), (KeyboardInterrupt(), 130)):
            transport = MockTransport()
            transport.send = mock.Mock(side_effect=error)
            with mock.patch('canlink.__main__.SocketCanTransport', return_value=transport), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(main(['heartbeat', '--live', '--loop']), expected)
            self.assertTrue(transport.closed)
            transport.send.assert_called_once_with(wake_heartbeat())

    def test_invalid_schedule(self):
        for period in (0, .2, float('nan'), -1, True):
            with self.assertRaises(ValueError):
                run_heartbeat(MockTransport(), period=period)
        for count in (0, -1, True, 1.5):
            with self.assertRaises(ValueError):
                run_heartbeat(MockTransport(), count=count)
