import unittest

from canlink.controller import Controller
from canlink.frames import broadcast, decode
from canlink.transport import MockTransport


class Clock(object):
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class ControllerTests(unittest.TestCase):
    def create(self):
        clock = Clock()
        transport = MockTransport(clock=clock)
        controller = Controller(transport, clock=clock, sleep=clock.sleep)
        return controller, transport, clock

    def assert_stops(self, transport):
        self.assertEqual(transport.frames[-3:], [broadcast(0)] * 3)
        self.assertEqual(sum(frame.can_id == 0x100 for frame in transport.frames), 3)

    def test_speed_period_and_normal_shutdown(self):
        controller, transport, clock = self.create()
        controller.speed(1, 300, 2, 500, seconds=0.61)
        for can_id in (0x101, 0x102):
            times = [t for t, f in transport.events if f.can_id == can_id]
            self.assertEqual(len(times), 4)
            for actual, expected in zip(times, (0, .2, .4, .6)):
                self.assertAlmostEqual(actual, expected)
        self.assert_stops(transport)
        controller.close()
        self.assertEqual(len(transport.frames), 11)

    def test_position_period_and_hold(self):
        controller, transport, clock = self.create()
        controller.positions([(0, 0), (40, -40)], seconds=.13, initial=(0, 0))
        events = [(t, decode(f)['target']) for t, f in transport.events if f.can_id == 0x103]
        self.assertEqual([v for t, v in events], [0, 40, 40, 40])
        for (actual, unused), expected in zip(events, (0, .04, .08, .12)):
            self.assertAlmostEqual(actual, expected)
        self.assert_stops(transport)

    def test_atomic_position_period_and_hold(self):
        controller, transport, clock = self.create()
        controller.atomic_positions([(10, -10), (40, -40)], seconds=.13, initial=(0, 0))
        events = [(t, decode(frame)) for t, frame in transport.events if frame.can_id == 0x105]
        self.assertEqual([(item['target_a'], item['target_b']) for t, item in events],
                         [(10, -10), (40, -40), (40, -40), (40, -40)])
        self.assertEqual([frame.can_id for frame in transport.frames], [0x105] * 4 + [0x100] * 3)
        for (actual, unused), expected in zip(events, (0, .04, .08, .12)):
            self.assertAlmostEqual(actual, expected)
        self.assert_stops(transport)

    def test_atomic_entire_path_checked_before_first_target(self):
        cases = (([(0, 0), (0, 41)], (0, 0)),
                 ([(0, 1710), (0, 1717)], (0, 1680)),
                 ([(0, 0), (41, 0)], (0, 0)),
                 ([(1710, 0), (1717, 0)], (1680, 0)))
        for points, initial in cases:
            controller, transport, clock = self.create()
            with self.assertRaises(ValueError):
                controller.atomic_positions(points, initial=initial)
            self.assertEqual(transport.frames, [broadcast(0)] * 3)

    def test_entire_path_checked_before_first_target(self):
        for points in ([(0, 0), (41, 0)], [(0, 0), (1717, 0)]):
            controller, transport, clock = self.create()
            with self.assertRaises(ValueError):
                controller.positions(points)
            self.assertEqual(transport.frames, [broadcast(0)] * 3)

    def test_initial_jump_rejected(self):
        controller, transport, clock = self.create()
        with self.assertRaises(ValueError):
            controller.positions([(50, 0)], initial=(0, 0))
        self.assert_stops(transport)

    def test_ctrl_c_attempts_three_stops(self):
        controller, transport, clock = self.create()
        def interrupt(seconds):
            raise KeyboardInterrupt()
        controller.sleep = interrupt
        with self.assertRaises(KeyboardInterrupt):
            controller.speed(1, 300, 0, 0)
        self.assert_stops(transport)

    def test_send_error_preserved_and_all_stop_attempts(self):
        class Broken(MockTransport):
            def __init__(self):
                super(Broken, self).__init__()
                self.attempts = []

            def send(self, frame):
                self.attempts.append(frame)
                raise OSError('offline injected failure')
        transport = Broken()
        controller = Controller(transport)
        with self.assertRaisesRegex(OSError, 'offline injected failure'):
            controller.speed(1, 300)
        self.assertEqual(transport.attempts[-3:], [broadcast(0)] * 3)
        self.assertEqual(len(controller.stop_errors), 3)

    def test_default_is_mock_and_bad_duration_closes(self):
        self.assertIsInstance(Controller().transport, MockTransport)
        for seconds in (0, -1, float('inf'), float('nan'), True):
            controller, transport, clock = self.create()
            with self.assertRaises(ValueError):
                controller.speed(seconds=seconds)
            self.assert_stops(transport)

    def test_too_short_path_duration(self):
        controller, transport, clock = self.create()
        with self.assertRaises(ValueError):
            controller.positions([(0, 0), (1, 1)], seconds=.04)
        self.assert_stops(transport)

    def test_brake_held_then_three_coast_stops(self):
        controller, transport, clock = self.create()
        controller.brake(seconds=.41)
        self.assertEqual(transport.frames[:3], [broadcast(1)] * 3)
        for (actual, frame), expected in zip(transport.events[:3], (0, .2, .4)):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(transport.frames[-3:], [broadcast(0)] * 3)

    def test_delayed_path_reports_incomplete_and_stops(self):
        controller, transport, clock = self.create()
        def delayed_sleep(seconds):
            clock.now += seconds + 1.0
        controller.sleep = delayed_sleep
        with self.assertRaisesRegex(RuntimeError, 'path incomplete'):
            controller.positions([(0, 0), (1, 1), (2, 2)])
        self.assert_stops(transport)

    def test_shutdown_failure_reported(self):
        class StopFailure(MockTransport):
            def send(self, frame):
                super(StopFailure, self).send(frame)
                raise OSError('stop failed')
        transport = StopFailure()
        controller = Controller(transport)
        with self.assertRaisesRegex(RuntimeError, 'shutdown failed'):
            controller.close()
        self.assert_stops(transport)


if __name__ == '__main__':
    unittest.main()
