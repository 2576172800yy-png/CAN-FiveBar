import errno
import threading
import time
import unittest
from unittest import mock

from canlink import frames, proposal
from canlink.transport import SocketCanTransport
from canlink.ui_service import (DRIVER_SEND_TRACE_SIZE, LiveTelemetry, POSITION_FEEDBACK_GRACE,
                                RequestError)


START = (-180, 110)
PATH = {'start': list(START), 'targets': [[-177, 138], [-162, 166]]}
STOP = frames.broadcast(0)


def open_fake_transport(sock, nonblocking=True):
    with mock.patch('canlink.transport.sys.platform', 'linux'), mock.patch.multiple(
        'canlink.transport.socket', AF_CAN=29, CAN_RAW=1,
        socket=mock.Mock(return_value=sock), create=True
    ):
        return SocketCanTransport('can0', nonblocking=nonblocking)


class DriverPositionTrialTests(unittest.TestCase):
    def setUp(self):
        self.sock = mock.Mock()
        self.sock.send.side_effect = len
        self.transport = open_fake_transport(self.sock)
        self.addCleanup(self.transport.close)
        self.live = LiveTelemetry(self.transport, period=.025, position_driver_trial=True)

    def start_runtime(self):
        def no_receive_ready(read, write, errors, timeout):
            time.sleep(min(.01, timeout))
            return [], [], []

        readiness = mock.patch('canlink.transport.select.select', side_effect=no_receive_ready)
        readiness.start()
        self.addCleanup(readiness.stop)
        self.live.start()
        self.addCleanup(self.live.close)
        self.live.service.update_feedback(proposal.status(0, 0, 8, 0, 0))
        self.live.service.update_feedback(proposal.position_telemetry(*START))
        self.wait_for(self.live.heartbeat_active)

    def wait_for(self, predicate):
        deadline = time.monotonic() + 1
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for trial state')
            time.sleep(.002)

    def start_path(self):
        with self.live.condition:
            self.first_seq = self.live.driver_send_trace()['attempted']
            self.assertEqual(self.live.start_position_path(PATH), {'accepted': True, 'groups': 2})

    def attempts(self):
        return [attempt for attempt in self.live.driver_send_trace()['attempts']
                if attempt['seq'] > self.first_seq]

    def assert_prefix(self, expected):
        actual = [(item['can_id'], item['accepted'], item['errno']) for item in self.attempts()]
        self.assertEqual(actual[:len(expected)], expected)
        self.assertTrue(all(row == (0x100, True, None) for row in actual[len(expected):]))

    def pause_before_position(self, can_id):
        at_send = threading.Event()
        resume = threading.Event()
        send = self.live._send

        def paused(frame, *args, **kwargs):
            if frame.can_id == can_id:
                at_send.set()
                if not resume.wait(1):
                    raise AssertionError('test did not release position send')
            return send(frame, *args, **kwargs)

        self.live._send = paused
        self.addCleanup(resume.set)
        return at_send, resume

    def test_only_explicit_nonblocking_trial_can_admit_the_local_path(self):
        self.sock.setblocking.assert_called_once_with(False)
        self.sock.settimeout.assert_not_called()
        with self.assertRaisesRegex(ValueError, 'must be a boolean'):
            LiveTelemetry(self.transport, position_driver_trial='false')
        with open_fake_transport(mock.Mock(), nonblocking=False) as timed:
            with self.assertRaisesRegex(ValueError, 'nonblocking SocketCanTransport'):
                LiveTelemetry(timed, position_driver_trial=True)
        with self.assertRaises(RequestError) as disabled:
            LiveTelemetry(self.transport).start_position_path(PATH)
        self.assertEqual(disabled.exception.code, 'E_NOT_READY')
        self.start_runtime()
        with self.assertRaises(RequestError) as not_public:
            self.live.service.dispatch('position_path', PATH)
        self.assertEqual(not_public.exception.code, 'E_NOT_READY')
        self.assertTrue(all(frames.Frame.unpack(call[0][0]) == STOP
                            for call in self.sock.send.call_args_list))

    def test_stop_cancels_a_before_socket_send(self):
        self.start_runtime()
        at_send, resume = self.pause_before_position(0x103)
        self.start_path()
        replies = []
        stopper = threading.Thread(target=lambda: replies.append(self.live.service.dispatch('estop', {})))
        try:
            self.assertTrue(at_send.wait(1))
            stopper.start()
            self.wait_for(lambda: self.live.position_path_status()['result'] == 'stopped')
            self.assertEqual(self.attempts(), [])
            self.assertEqual(replies, [])
        finally:
            resume.set()
            if stopper.ident is not None:
                stopper.join(1)
        self.assertEqual(replies, [{'stopped': True}])
        self.assert_prefix([(0x100, True, None)] * 3)

    def test_stale_feedback_cancels_selected_a_before_socket_send(self):
        self.start_runtime()
        at_send, resume = self.pause_before_position(0x103)
        self.start_path()
        self.assertTrue(at_send.wait(1))
        # b32-c03：计划内存活期间回传容忍放宽到 POSITION_FEEDBACK_GRACE(2.0 s)，
        # 原来给「1 s 前」的回传时间戳（旧 0.3 s 判据下算过期）已不再过期；
        # 用例要测的仍是「选中 A 后、真正写 socket 前按 stale 撤销」，故把时间戳推到容忍之外。
        self.live.service.update_feedback(proposal.position_telemetry(*START),
                                          received_at=self.live.clock() - (POSITION_FEEDBACK_GRACE + .5))
        resume.set()
        self.wait_for(lambda: len(self.attempts()) >= 3)
        self.assertEqual(self.live.position_path_status()['result'], 'feedback_stale')
        self.assert_prefix([(0x100, True, None)] * 3)

    def test_busy_b_then_three_busy_stops_retry_without_target_resubmission(self):
        busy_stops = [errno.EAGAIN] * 3
        rejected_b = threading.Event()

        def send(raw):
            frame = frames.Frame.unpack(raw)
            if frame.can_id == 0x104:
                rejected_b.set()
                raise OSError(105, 'simulated Linux ENOBUFS')
            if frame == STOP and rejected_b.is_set() and busy_stops:
                raise BlockingIOError(busy_stops.pop(), 'simulated busy stop')
            return len(raw)

        self.sock.send.side_effect = send
        self.start_runtime()
        self.start_path()
        self.wait_for(lambda: len(self.attempts()) >= 6)
        self.assertEqual(self.live.position_path_status(),
                         {'active': False, 'result': 'position_send_rejected'})
        self.assert_prefix([(0x103, True, None), (0x104, False, 105)] +
                           [(0x100, False, errno.EAGAIN)] * 3 + [(0x100, True, None)])
        self.assertEqual(self.attempts()[0]['data'], frames.position('A', PATH['targets'][0][0]).data.hex())
        self.assertTrue(all(row['send_return'] >= row['send_enter'] for row in self.attempts()))

    def test_explicit_stop_reports_unconfirmed_until_a_stop_is_accepted(self):
        self.start_runtime()
        at_send, resume = self.pause_before_position(0x104)
        allow_stop = threading.Event()
        replies = []

        def send(raw):
            if frames.Frame.unpack(raw) == STOP and not allow_stop.is_set():
                raise BlockingIOError(errno.EAGAIN, 'simulated busy stop')
            return len(raw)

        def request_stop():
            try:
                replies.append(self.live.service.dispatch('estop', {}))
            except RequestError as exc:
                replies.append(exc)

        self.start_path()
        stopper = threading.Thread(target=request_stop)
        try:
            self.assertTrue(at_send.wait(1))
            self.sock.send.side_effect = send
            stopper.start()
            self.wait_for(lambda: self.live.position_path_status()['result'] == 'stopped')
            resume.set()
            stopper.join(1)
            self.assertEqual(len(replies), 1)
            self.assertIsInstance(replies[0], RequestError)
            self.assertEqual(replies[0].code, 'E_NOT_READY')
            self.assertTrue(self.live.stop_unconfirmed)
            self.assertFalse(self.live.heartbeat_active())
        finally:
            allow_stop.set()
            resume.set()
            if stopper.ident is not None:
                stopper.join(1)
        self.wait_for(self.live.heartbeat_active)
        attempts = self.attempts()
        self.assertEqual(attempts[0]['can_id'], 0x103)
        self.assertTrue(attempts[0]['accepted'])
        self.assertTrue(all(item['can_id'] == 0x100 for item in attempts[1:]))
        self.assertEqual([item['errno'] for item in attempts[1:4]], [errno.EAGAIN] * 3)
        self.assertTrue(any(item['accepted'] for item in attempts[4:]))

    def test_hard_error_keeps_errno_and_only_attempts_stops_afterward(self):
        def send(raw):
            if frames.Frame.unpack(raw).can_id == 0x104:
                raise OSError(errno.EIO, 'simulated driver error')
            return len(raw)

        self.sock.send.side_effect = send
        self.start_runtime()
        with self.assertLogs('canlink.ui_service', level='ERROR'):
            self.start_path()
            self.wait_for(lambda: len(self.attempts()) >= 5)
        self.assertTrue(self.live.failed)
        self.assertEqual(self.live.position_path_status()['result'], 'transport_failed')
        self.assert_prefix([(0x103, True, None), (0x104, False, errno.EIO)] +
                           [(0x100, True, None)] * 3)

    def test_nonblocking_recv_handles_empty_socket_after_readiness(self):
        sample = proposal.position_telemetry(*START)
        self.sock.recv.side_effect = [BlockingIOError(errno.EAGAIN, 'empty'), sample.pack()]
        with mock.patch('canlink.transport.select.select', return_value=([self.sock], [], [])):
            self.assertIsNone(self.transport.recv(timeout=0))
            self.assertEqual(self.transport.recv(timeout=0), sample)

    def test_trace_ring_reports_drops_and_returns_an_independent_snapshot(self):
        for _ in range(DRIVER_SEND_TRACE_SIZE + 1):
            self.assertTrue(self.live._send(STOP))
        trace = self.live.driver_send_trace()
        self.assertEqual(trace['attempted'], DRIVER_SEND_TRACE_SIZE + 1)
        self.assertEqual(trace['dropped'], 1)
        self.assertEqual(len(trace['attempts']), DRIVER_SEND_TRACE_SIZE)
        self.assertEqual(trace['attempts'][0]['seq'], 2)
        trace['attempts'][0]['accepted'] = False
        self.assertTrue(self.live.driver_send_trace()['attempts'][0]['accepted'])


if __name__ == '__main__':
    unittest.main()
