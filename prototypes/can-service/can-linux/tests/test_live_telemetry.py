import queue
import time
import unittest

from canlink import frames, proposal
from canlink.ui_service import LiveTelemetry, RequestError


class FakeTransport(object):
    def __init__(self):
        self.sent = []
        self.incoming = queue.Queue()
        self.closed = False

    def send(self, frame):
        self.sent.append((time.monotonic(), frame))

    def recv(self, timeout=0.1):
        try:
            return self.incoming.get(timeout=timeout)
        except queue.Empty:
            return None

    def close(self):
        self.closed = True


class LiveTelemetryTests(unittest.TestCase):
    def test_periodic_feedback_and_read_only_gate(self):
        transport = FakeTransport()
        live = LiveTelemetry(transport, period=0.04)
        live.start()
        try:
            transport.incoming.put(proposal.position_telemetry(12, 34))
            transport.incoming.put(proposal.status(0, 0, 8, 0, 0))
            deadline = time.monotonic() + 1
            while time.monotonic() < deadline:
                status = live.service.dispatch('status', {})
                if status['feedback_fresh'] and len(transport.sent) >= 3:
                    break
                time.sleep(0.01)
            self.assertTrue(status['heartbeat_active'])
            self.assertTrue(status['feedback_fresh'])
            self.assertLess(status['feedback_age_ms'], 300)
            self.assertEqual(status['axes']['B']['counts'], 34)
            for kind in ('plan', 'home', 'confirm', 'zero', 'config_set'):
                with self.assertRaises(RequestError):
                    live.service.dispatch(kind, {})
        finally:
            live.close()
        self.assertTrue(transport.closed)
        self.assertGreaterEqual(len(transport.sent), 6)
        self.assertTrue(all(frame == frames.broadcast(0) for _, frame in transport.sent))
        self.assertEqual([frame for _, frame in transport.sent[-3:]], [frames.broadcast(0)] * 3)

    def test_heartbeat_failure_fails_closed(self):
        class Broken(FakeTransport):
            def send(self, frame):
                raise OSError('injected')
        live = LiveTelemetry(Broken())
        with self.assertLogs('canlink.ui_service', level='ERROR'):
            live.start()
            live.stop_event.wait(1)
            self.assertFalse(live.heartbeat_active())
            live.close()


if __name__ == '__main__':
    unittest.main()
