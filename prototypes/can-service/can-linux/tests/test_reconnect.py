import json
import socket
import threading
import time
import unittest

from canlink import frames, proposal
from canlink.ui_service import LiveTelemetry, RequestError, make_server
from tests.test_live_telemetry import FakeTransport


class ReconnectTests(unittest.TestCase):
    """Actual -> simulated -> actual switching must not kill readback or resume motion."""

    def setUp(self):
        self.transport = FakeTransport()
        self.live = LiveTelemetry(self.transport, period=0.02)
        self.live.service.feedback_timeout = 2
        self.live.service.api.heartbeat = lambda: True
        self.live.start()
        self.server = make_server(port=0, service=self.live.service)
        self.serve = threading.Thread(target=self.server.serve_forever, kwargs={'poll_interval': 0.02})
        self.serve.daemon = True
        self.serve.start()
        self.addCleanup(self._stop)
        self._feed(11, 22)
        self.wait(lambda: self.live.heartbeat_active() and self.live.service.feedback_at is not None)

    def _stop(self):
        self.live.close()
        self.server.shutdown()
        self.server.server_close()
        self.serve.join()

    def wait(self, pred, limit=2):
        deadline = time.monotonic() + limit
        while not pred() and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertTrue(pred())

    def _feed(self, a, b):
        self.transport.incoming.put(proposal.position_telemetry(a, b))
        self.transport.incoming.put(proposal.status(0, 0, 0, 0, 0))
        self.wait(lambda: self.live.counts['A'] == a and self.live.counts['B'] == b)

    def connect(self):
        sock = socket.create_connection(self.server.server_address, timeout=2)
        sock.settimeout(2)
        stream = sock.makefile('rb')
        serial = [0]

        def request(kind, payload=None):
            serial[0] += 1
            sock.sendall(json.dumps(dict(id=serial[0], type=kind, payload=payload or {})).encode('utf-8') + b'\n')
            return json.loads(stream.readline().decode('utf-8'))

        return sock, stream, request

    def _tight_stop_burst(self, sent, before, size=3, max_span=0.015):
        """Index of size back-to-back broadcast stops, or None.

        A hardware stop burst is written back-to-back (<1 ms apart). Idle
        heartbeat broadcasts run at the pump period (20 ms here), so three idle
        frames can never fall inside max_span. This distinguishes a real
        disconnect-triggered burst from routine heartbeats.
        """
        block = sent[before:]
        for index in range(len(block) - size + 1):
            window = block[index:index + size]
            if all(f == frames.broadcast(0) for _, f in window) and window[-1][0] - window[0][0] <= max_span:
                return before + index
        return None

    def test_01_readback_continues_while_client_absent_and_after_reconnect(self):
        sock, stream, request = self.connect()
        try:
            self.assertTrue(request('hello')['ok'])
            status = request('status')['payload']
            self.assertTrue(status['feedback_fresh'])
            self.assertTrue(status['heartbeat_active'])
            self.assertEqual(status['axes']['A']['counts'], 11)

            # Qt aborts its socket when it switches to the simulated mode.
            sock.shutdown(socket.SHUT_WR)
            self.wait(lambda: self.server.current_session is None)
            self.assertTrue(self.live.threads[0].is_alive())
            self.assertFalse(self.live.stop_event.is_set())

            # Readback must keep flowing with no client attached.
            self._feed(33, 44)
            self.wait(lambda: self.live.service.dispatch('status', {})['feedback_fresh'])
            self.assertTrue(self.live.heartbeat_active())

            # Reconnect: status is usable at once, no start() needed.
            again, again_stream, again_request = self.connect()
            try:
                self.assertTrue(again_request('hello')['ok'])
                status = again_request('status')['payload']
                self.assertTrue(status['feedback_fresh'])
                self.assertTrue(status['heartbeat_active'])
                self.assertEqual(status['axes']['A']['counts'], 33)
                self.assertEqual(status['axes']['B']['counts'], 44)
            finally:
                again_stream.close()
                again.close()
        finally:
            stream.close()
            sock.close()

    def test_02_disconnect_clears_pending_hold_and_sends_three_stop_frames(self):
        # Guard against a nominal assertion: three idle broadcasts at the 20 ms
        # pump period span >=40 ms and must not count as a stop burst.
        idle = [(0.0, frames.broadcast(0)), (0.02, frames.broadcast(0)), (0.04, frames.broadcast(0))]
        self.assertIsNone(self._tight_stop_burst(idle, 0))
        sock, stream, request = self.connect()
        try:
            self.assertTrue(request('jog_hold', dict(axis='A', direction=1, level=15))['ok'])
            self.wait(lambda: 'A' in self.live.holds)
            self.wait(lambda: any(f == frames.velocity('A', 1, 150, 100) for _, f in self.transport.sent))
            before = len(self.transport.sent)
            sock.shutdown(socket.SHUT_WR)
            self.wait(lambda: self.server.current_session is None)
            self.wait(lambda: not self.live.holds)
            self.wait(lambda: self._tight_stop_burst(self.transport.sent, before) is not None)
            burst_at = self._tight_stop_burst(self.transport.sent, before)
            self.assertIsNotNone(burst_at)
            tail = self.transport.sent[burst_at + 3:]
            self.assertFalse(any(f.can_id in (0x101, 0x102) and f.data[0] != 0 for _, f in tail))
            mark = len(self.transport.sent)
            time.sleep(0.15)
            self.assertFalse(any(f.can_id in (0x101, 0x102) and f.data[0] != 0 for _, f in self.transport.sent[mark:]))
            self.assertFalse(self.live.stop_event.is_set())
            self.assertTrue(self.live.heartbeat_active())
        finally:
            stream.close()
            sock.close()

    def test_03_new_client_preempts_parked_handler_and_old_motion_never_resumes(self):
        sock, stream, request = self.connect()
        other = None
        other_stream = None
        try:
            self.assertTrue(request('hello')['ok'])
            self.assertTrue(request('jog_hold', dict(axis='A', direction=1, level=15))['ok'])
            self.wait(lambda: 'A' in self.live.holds)
            old_token = self.server.current_session[0]

            # The old Handler is parked in its 2 s recv window; the newcomer
            # still must get immediate service (Qt only connects once).
            other, other_stream, other_request = self.connect()
            self.assertTrue(other_request('hello')['ok'])
            self.assertTrue(self.server.current_session[0] > old_token)
            status = other_request('status')['payload']
            self.assertTrue(status['feedback_fresh'])
            self.assertTrue(status['heartbeat_active'])
            self.wait(lambda: not self.live.holds)
            # Buffered lines from the retired connection must not slip motion
            # in after the takeover stop.
            with self.assertRaises(RequestError) as stale:
                self.server.dispatch_for(old_token, 'jog_hold', dict(axis='B', direction=1, level=25))
            self.assertEqual('E_NOT_READY', stale.exception.code)
            self.assertEqual({}, self.live.holds)
            mark = len(self.transport.sent)
            time.sleep(0.15)
            self.assertFalse(any(f.can_id in (0x101, 0x102) and f.data[0] != 0 for _, f in self.transport.sent[mark:]))
            # The superseded connection is closed instead of being rejected.
            try:
                self.assertEqual(b'', stream.readline())
            except (ConnectionError, OSError):
                pass
        finally:
            if other_stream is not None:
                other_stream.close()
            if other is not None:
                other.close()
            stream.close()
            sock.close()

    def test_04_stop_that_never_reaches_the_bus_is_not_reported_as_stopped(self):
        class BusyStops(FakeTransport):
            def __init__(self):
                FakeTransport.__init__(self)
                self.reject_stops = False

            def send(self, frame):
                if self.reject_stops and frame == frames.broadcast(0):
                    raise OSError(105, 'No buffer space available')  # ENOBUFS
                FakeTransport.send(self, frame)

        transport = BusyStops()
        live = LiveTelemetry(transport, period=0.02)
        live.service.feedback_timeout = 2
        live.service.api.heartbeat = lambda: True
        live.service.update_feedback([proposal.position_telemetry(0, 0), proposal.status(0, 0, 0, 0, 0)])
        live.start()
        self.addCleanup(live.close)
        self.wait(lambda: live.heartbeat_active(), 1)
        transport.reject_stops = True

        with self.assertRaises(RequestError) as error:
            live.service.dispatch('stop', {})
        self.assertEqual(error.exception.code, 'E_NOT_READY')
        self.assertIn('停止未能送到总线', error.exception.message)
        self.assertTrue(live.stop_unconfirmed)
        self.assertFalse(live.heartbeat_active())
        self.assertFalse(live.failed)

        # Background retry: as soon as one stop frame is accepted the service
        # returns to normal and a repeated stop is truthfully acknowledged.
        transport.reject_stops = False
        self.wait(lambda: not live.stop_unconfirmed and live.heartbeat_active(), 2)
        self.assertTrue(any(f == frames.broadcast(0) for _, f in transport.sent))
        self.assertTrue(live.service.dispatch('stop', {})['stopped'])
        self.assertTrue(live.service.dispatch('status', {})['heartbeat_active'])


if __name__ == '__main__':
    unittest.main()