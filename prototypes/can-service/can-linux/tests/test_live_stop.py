import threading
import time
import unittest

from canlink import frames, proposal
from canlink.ui_service import LiveTelemetry, RequestError
from tests.test_live_telemetry import FakeTransport


class LiveStopTests(unittest.TestCase):
    def test_stop_and_estop_send_exactly_three_stop_frames(self):
        transport = FakeTransport()
        live = LiveTelemetry(transport)
        for kind in ('stop', 'estop'):
            transport.sent[:] = []
            self.assertTrue(live.service.dispatch(kind, {})['stopped'])
            self.assertEqual([frame for _, frame in transport.sent], [frames.broadcast(0)] * 3)
            print('ASSERT_{}: 100#00 x3; no other CAN ID'.format(kind))
        for kind in ('speed', 'position', 'atomic-position', 'zero', 'confirm'):
            with self.assertRaises(RequestError):
                live.service.dispatch(kind, {})


class LiveStopFailureTests(unittest.TestCase):
    """A stop may only be reported when the driver accepted at least one frame."""

    def wait(self, pred, limit=2):
        deadline = time.monotonic() + limit
        while not pred() and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertTrue(pred())

    def ready(self, transport):
        live = LiveTelemetry(transport, period=0.02)
        live.service.feedback_timeout = 2
        live.service.api.heartbeat = lambda: True
        live.service.update_feedback([proposal.position_telemetry(0, 0), proposal.status(0, 0, 0, 0, 0)])
        live.start()
        self.addCleanup(live.close)
        self.wait(lambda: live.heartbeat_active(), 1)
        return live

    def test_real_stop_send_failure_fails_closed(self):
        class BrokenStops(FakeTransport):
            def __init__(self):
                FakeTransport.__init__(self)
                self.broken = False

            def send(self, frame):
                if self.broken and frame == frames.broadcast(0):
                    raise OSError('injected')  # no errno: a real, non-busy failure
                FakeTransport.send(self, frame)

        transport = BrokenStops()
        live = self.ready(transport)
        self.assertTrue(live.service.dispatch('jog_hold', dict(axis='A', direction=1, level=15))['accepted'])
        self.wait(lambda: any(f.can_id == 0x101 for _, f in transport.sent))
        transport.broken = True
        with self.assertLogs('canlink.ui_service', level='ERROR'):
            with self.assertRaises(RequestError) as error:
                live.service.dispatch('stop', {})
            self.wait(lambda: live.failed and live.stop_event.is_set())
        self.assertEqual('E_NOT_READY', error.exception.code)
        self.assertIn('发送通道故障', error.exception.message)
        self.assertFalse(live.holds)
        self.assertFalse(live.heartbeat_active())
        for kind in ('stop', 'estop', 'jog_hold'):
            with self.assertRaises(RequestError) as again:
                live.service.dispatch(kind, dict(axis='A', direction=1, level=15) if kind == 'jog_hold' else {})
            self.assertEqual('E_NOT_READY', again.exception.code)

    def test_global_stop_covers_queued_axis_stop_waiter(self):
        # A jog_release already waiting when a global stop arrives: the global
        # broadcast supersedes its per-axis frame, so the waiter must be
        # released at once with a covered result instead of waiting out the
        # 0.5 s confirmation and then reporting "stop not confirmed".
        done = threading.Event()
        outcome = {}
        live = LiveTelemetry(FakeTransport())
        with live.condition:
            live.pending.append(('axis', 'A', done, outcome))
        started = time.monotonic()
        live.send_stops()
        self.assertTrue(done.is_set())
        self.assertTrue(outcome.get('covered'))
        self.assertLess(time.monotonic() - started, .3)

    def test_non_oserror_send_failure_in_no_pump_path_fails_closed(self):
        # A transport closed under a one-shot worker may raise RuntimeError or
        # ValueError, not OSError. That must still fail closed: ERROR log,
        # failed/stop_event set, E_NOT_READY, no unhandled worker exception.
        class ClosedTransport(FakeTransport):
            def send(self, frame):
                raise RuntimeError('transport closed')

        transport = ClosedTransport()
        live = LiveTelemetry(transport)
        with self.assertLogs('canlink.ui_service', level='ERROR'):
            with self.assertRaises(RequestError) as error:
                live.service.dispatch('stop', {})
        self.assertEqual('E_NOT_READY', error.exception.code)
        self.assertIn('发送通道故障', error.exception.message)
        self.assertTrue(live.failed)
        self.assertTrue(live.stop_event.is_set())
        self.assertEqual([], transport.sent)


if __name__ == '__main__':
    unittest.main()
