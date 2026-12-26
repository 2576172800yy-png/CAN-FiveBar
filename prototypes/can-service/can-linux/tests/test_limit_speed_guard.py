"""b42-c01: B 轴低速起步补偿 + 堵转/软限位提示的离线验收。

不接硬件，只验证服务侧帧与判定；上板真机另见 working/b42-limit-speed。
"""
import threading
import time
import unittest

from canlink import frames, proposal
from canlink.ui_service import LiveTelemetry, RequestError
from tests.test_live_telemetry import FakeTransport


class GuardCase(unittest.TestCase):
    def setUp(self):
        self.transport = FakeTransport()
        self.live = LiveTelemetry(self.transport, period=0.04, max_hold_ms=3000)
        self.live.start()
        self.counts = [0, 0]
        self.run_feed = threading.Event()
        self.run_feed.set()
        self.feeder = threading.Thread(target=self._feed, daemon=True)
        self.feeder.start()
        self.wait(lambda: self.live.heartbeat_active()
                  and self.live.service.feedback_at is not None
                  and self.live.service.status_at is not None)

    def tearDown(self):
        self.run_feed.clear()
        self.feeder.join()
        self.live.close()

    def _feed(self):
        while self.run_feed.is_set():
            a, b = self.counts
            self.live.service.update_feedback(
                [proposal.position_telemetry(a, b), proposal.status(0, 0, 0, 0, 0)])
            time.sleep(0.04)

    def wait(self, predicate, timeout=2.0):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertTrue(predicate())

    def hold(self, axis='A', direction=1, level=15):
        return self.live.service.dispatch(
            'jog_hold', dict(axis=axis, direction=direction, level=level))

    def velocities(self, axis=None):
        return [(ts, frame) for ts, frame in self.transport.sent
                if frame.can_id in (0x101, 0x102)]

    def test_b_low_gear_gets_breakaway_boost_then_returns_to_gear(self):
        # B 轴 10%：开头必须先给 250（25%）的短脉冲，300 ms 后回到 170（实测维持门槛之上）。
        self.counts = [0, 0]
        self.hold('B', 1, 10)
        self.wait(lambda: any(f == frames.velocity('B', 1, 250, 100)
                              for _, f in self.velocities()))
        time.sleep(0.45)
        duties = [f.data[1] | (f.data[2] << 8) for _, f in self.velocities('B')]
        self.assertIn(250, duties)
        self.assertIn(170, duties)
        # 10% 档的维持段确实不是 250，档位没有被永久抬成 25%。
        self.assertEqual(170, duties[-1])
        self.live.service.dispatch('jog_release', dict(axis='B'))

    def test_stall_stops_axis_blocks_same_direction_allows_reverse(self):
        # 计数 600 ms 不动 => 停 A（三帧 0），同向拒绝、反向立即放行。
        self.hold('A', 1)
        self.wait(lambda: 'A' not in self.live.holds, 1.6)
        self.assertEqual(1, self.live.stall['A']['direction'])
        self.assertTrue(any(f == frames.velocity('A', 0, 0, 0)
                            for _, f in self.velocities()))
        status = self.live.service.dispatch('status', {})
        self.assertIsNotNone(status['limits']['A']['stall'])
        self.assertIn('A 轴', status['limit_hint'])
        with self.assertRaises(RequestError) as ctx:
            self.hold('A', 1)
        self.assertEqual('E_LIMIT', ctx.exception.code)
        # 反向是解套动作：不套 1 s 点动间隔，立即受理并解除封锁。
        reply = self.hold('A', -1)
        self.assertTrue(reply['accepted'])
        self.assertNotIn('A', self.live.stall)

    def test_soft_limit_warning_band_is_reported_without_blocking(self):
        self.counts = [-1500, 0]
        self.wait(lambda: self.live.counts['A'] == -1500)
        status = self.live.service.dispatch('status', {})
        self.assertEqual('near', status['limits']['A']['state'])
        self.assertIn('接近软限位', status['limit_hint'])
        # 告警带不阻止向内回收（A 轴 direction_a=-1，-1 才是向 0/内侧走）。
        self.assertTrue(self.hold('A', -1)['accepted'])

    def test_stall_does_not_trip_while_axis_is_moving_slowly(self):
        # 慢速但持续在动（每 40 ms 1 count，约 25 counts/s）不能误判堵转。
        self.hold('B', 1, 10)
        for _ in range(20):
            self.counts[1] += 1
            time.sleep(0.04)
        self.assertIn('B', self.live.holds)
        self.assertNotIn('B', self.live.stall)
        self.live.service.dispatch('jog_release', dict(axis='B'))


if __name__ == '__main__':
    unittest.main()