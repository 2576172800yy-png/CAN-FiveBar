import time
import unittest

from canlink import frames, proposal
from canlink.ui_service import LiveTelemetry
from tests.test_live_telemetry import FakeTransport


class LiveReadinessTests(unittest.TestCase):
    def test_continuous_heartbeat_and_not_ready_until_both_frames(self):
        transport = FakeTransport()
        live = LiveTelemetry(transport)
        live.start()
        try:
            before = live.service.dispatch('status', {})
            self.assertFalse(before['ready'])
            self.assertIsNone(before['axes']['A']['counts'])
            live.service.update_feedback(proposal.position_telemetry(4, 5))
            partial = live.service.dispatch('status', {})
            self.assertFalse(partial['ready'])
            self.assertIsNone(partial['axes']['B']['counts'])
            live.service.update_feedback(proposal.status(0, 0, 8, 0, 0))
            self.assertTrue(live.service.dispatch('status', {})['ready'])
            time.sleep(1.15)
            self.assertTrue(live.heartbeat_active())
            self.assertGreaterEqual(len(transport.sent), 10)
            self.assertTrue(all(frame == frames.broadcast(0) for _, frame in transport.sent))
        finally:
            live.close()
        self.assertFalse(live.heartbeat_active())


if __name__ == '__main__':
    unittest.main()
