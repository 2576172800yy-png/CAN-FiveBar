"""b34-c02 点按间隔 1000 ms（环境变量可覆盖）的离线验收。

卡片 `_治理/卡片/b34-c02.card.md` 第 4 节要求：
- 两处门限（单次 jog 与按住 jog_hold）同源、默认 1000 ms；
- 间隔内拒绝、间隔外放行、999/1000 ms 边界；
- 停止与急停不受间隔限制；
- 环境变量 600/2000 生效，越界（500/2500）回默认并记 WARN；
- 错误消息带剩余毫秒。

全部走 `UIService`/`LiveTelemetry` 的真实入口，内存替身，不发真帧、不接板。
"""
import math
import os
import unittest
from unittest import mock

from canlink import proposal
from canlink.ui_service import (JOG_INTERVAL_ENV, JOG_INTERVAL_MS, LiveTelemetry,
                                RequestError, read_jog_interval_ms)
from tests.test_live_telemetry import FakeTransport


class Clock(object):
    def __init__(self, now=100.0):
        self.now = float(now)

    def __call__(self):
        return self.now

    def set(self, now):
        self.now = float(now)


class IntervalConfigTests(unittest.TestCase):
    """环境变量解析：默认 1000、600/2000 生效、越界/非整数回默认并 WARN。"""

    def test_default_is_one_second(self):
        environ = {}
        print('[CFG] default=%r' % (read_jog_interval_ms(environ),))
        self.assertEqual(read_jog_interval_ms(environ), 1000)
        self.assertEqual(JOG_INTERVAL_MS, 1000)
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop(JOG_INTERVAL_ENV, None)
            self.assertEqual(read_jog_interval_ms(), 1000)

    def test_environment_600_and_2000_are_accepted(self):
        low = read_jog_interval_ms({JOG_INTERVAL_ENV: '600'})
        high = read_jog_interval_ms({JOG_INTERVAL_ENV: '2000'})
        print('[CFG] env 600 -> %d ms, env 2000 -> %d ms' % (low, high))
        self.assertEqual(low, 600)
        self.assertEqual(high, 2000)

    def test_out_of_range_falls_back_to_default_with_warning(self):
        for value in ('500', '2500', '599', '2001', '0', '-1'):
            with self.subTest(value=value):
                with self.assertLogs('canlink.ui_service', level='WARNING') as logs:
                    resolved = read_jog_interval_ms({JOG_INTERVAL_ENV: value})
                text = '\n'.join(logs.output)
                print('[CFG] env %s -> %d ms | %s' % (value, resolved, logs.output[-1]))
                self.assertEqual(resolved, 1000)
                self.assertIn('超出', text)
                self.assertIn(value, text)

    def test_non_integer_falls_back_to_default_with_warning(self):
        with self.assertLogs('canlink.ui_service', level='WARNING') as logs:
            resolved = read_jog_interval_ms({JOG_INTERVAL_ENV: 'fast'})
        print('[CFG] env fast -> %d ms | %s' % (resolved, logs.output[-1]))
        self.assertEqual(resolved, 1000)
        self.assertIn('不是整数', '\n'.join(logs.output))


class JogIntervalServiceTests(unittest.TestCase):
    """服务层：两处门限共用 UIService.jog_interval，边界与停止放行。"""

    def ready(self):
        self.clock = Clock()
        self.transport = FakeTransport()
        live = LiveTelemetry(self.transport, period=.02, clock=self.clock)
        live.service.feedback_timeout = 5
        live.service.api.heartbeat = lambda: True
        # 不启动发送泵（本组只验证门限判定）：按住入口直接查 runtime.heartbeat_active，
        # 泵未启动时它恒为 False，用替身放行即可，帧发送走 FakeTransport/one_shot。
        live.heartbeat_active = lambda: True
        live.service.jog_sender = lambda axis, direction: None
        self.feed(live)
        self.addCleanup(live.close)
        return live

    def feed(self, live, a=0, b=0):
        live.service.update_feedback([proposal.position_telemetry(a, b),
                                      proposal.status(0, 0, 0, 0, 0)], self.clock.now)

    def jog(self, live):
        return live.service.dispatch('jog', {'axis': 'A', 'direction': 1})

    def hold(self, live, axis='A', level=15):
        return live.service.dispatch('jog_hold', {'axis': axis, 'direction': 1, 'level': level})

    def test_single_jog_default_is_1000_ms(self):
        live = self.ready()
        self.assertEqual(live.service.jog_interval_ms, 1000)
        self.assertEqual(live.service.jog_interval, 1.0)
        self.assertTrue(self.jog(live)['accepted'])
        print('[JOG] default interval=%d ms, first jog accepted at t=%.3f' % (
            live.service.jog_interval_ms, self.clock.now))

    def test_single_jog_boundary_at_999_and_1000(self):
        live = self.ready()
        self.assertTrue(self.jog(live)['accepted'])
        self.clock.set(100.999)
        self.feed(live)
        with self.assertRaises(RequestError) as error:
            self.jog(live)
        print('[JOG] +0.999 s -> %r' % error.exception.message)
        self.assertIn('还需 1 ms', error.exception.message)
        self.clock.set(101.0)
        self.feed(live)
        self.assertTrue(self.jog(live)['accepted'])
        print('[JOG] +1.000 s -> accepted（旧 2 s 门限在这一刻会拒绝）')

    def test_stop_and_estop_are_not_blocked_by_the_interval(self):
        live = self.ready()
        self.assertTrue(self.jog(live)['accepted'])
        self.clock.set(100.1)
        self.feed(live)
        stopped = live.service.dispatch('stop', {})
        estop = live.service.dispatch('estop', {})
        print('[JOG] inside interval: stop=%r estop=%r' % (stopped, estop))
        self.assertTrue(stopped['stopped'])
        self.assertTrue(estop['stopped'])

    def test_hold_rejects_inside_and_allows_at_the_boundary(self):
        live = self.ready()
        self.assertTrue(self.hold(live)['accepted'])
        live.service.dispatch('jog_release', {'axis': 'A'})
        released_at = self.clock.now
        self.clock.set(released_at + 0.5)
        self.feed(live)
        with self.assertRaises(RequestError) as error:
            self.hold(live)
        self.assertEqual(error.exception.code, 'E_JOG_INTERVAL')
        print('[HOLD] +0.500 s -> %r' % error.exception.message)
        self.assertEqual(error.exception.message, '两次按住至少间隔 1.0 秒，还需 500 ms')
        self.clock.set(released_at + 1.0)
        self.feed(live)
        self.assertTrue(self.hold(live)['accepted'])
        print('[HOLD] +1.000 s -> accepted')

    def test_environment_600_is_used_by_both_gates(self):
        with mock.patch.dict(os.environ, {JOG_INTERVAL_ENV: '600'}):
            live = self.ready()
        self.assertEqual(live.service.jog_interval_ms, 600)
        self.assertTrue(self.jog(live)['accepted'])
        self.clock.set(100.5)
        self.feed(live)
        with self.assertRaises(RequestError) as error:
            self.jog(live)
        print('[ENV-600] +0.500 s -> %r' % error.exception.message)
        self.assertIn('还需 100 ms', error.exception.message)
        self.clock.set(100.65)
        self.feed(live)
        self.assertTrue(self.jog(live)['accepted'])
        self.assertTrue(self.hold(live)['accepted'])
        live.service.dispatch('jog_release', {'axis': 'A'})
        self.clock.set(self.clock.now + 0.5)
        self.feed(live)
        with self.assertRaises(RequestError) as error:
            self.hold(live)
        print('[ENV-600] hold +0.500 s -> %r' % error.exception.message)
        self.assertIn('至少间隔 0.6 秒', error.exception.message)
        self.assertIn('还需 100 ms', error.exception.message)

    def test_environment_2000_is_used_by_both_gates(self):
        with mock.patch.dict(os.environ, {JOG_INTERVAL_ENV: '2000'}):
            live = self.ready()
        self.assertEqual(live.service.jog_interval_ms, 2000)
        self.assertTrue(self.jog(live)['accepted'])
        self.clock.set(101.999)
        self.feed(live)
        with self.assertRaises(RequestError) as error:
            self.jog(live)
        print('[ENV-2000] +1.999 s -> %r' % error.exception.message)
        self.assertIn('还需 1 ms', error.exception.message)
        self.clock.set(102.0)
        self.feed(live)
        self.assertTrue(self.jog(live)['accepted'])

    def test_out_of_range_environment_keeps_one_second(self):
        with mock.patch.dict(os.environ, {JOG_INTERVAL_ENV: '500'}):
            with self.assertLogs('canlink.ui_service', level='WARNING') as logs:
                live = self.ready()
        print('[ENV-500] resolved=%d ms | %s' % (live.service.jog_interval_ms, logs.output[-1]))
        self.assertEqual(live.service.jog_interval_ms, 1000)
        self.assertTrue(self.jog(live)['accepted'])
        self.clock.set(100.6)
        self.feed(live)
        with self.assertRaises(RequestError) as error:
            self.jog(live)
        print('[ENV-500] +0.600 s -> %r（若真按 500 ms 会放行）' % error.exception.message)
        self.assertIn('还需 400 ms', error.exception.message)

    def test_remaining_ms_is_rounded_up_and_never_zero(self):
        for elapsed in (0.0, 0.9999, 0.999, 0.5):
            with self.subTest(elapsed=elapsed):
                from canlink.ui_service import _remaining_ms
                remaining = _remaining_ms(1000, elapsed)
                print('[ROUND] elapsed=%.4f -> %d ms' % (elapsed, remaining))
                self.assertGreaterEqual(remaining, 1)
                self.assertEqual(remaining, int(math.ceil(1000 - elapsed * 1000)))


if __name__ == '__main__':
    unittest.main()