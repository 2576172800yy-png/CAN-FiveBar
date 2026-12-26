import unittest
from unittest.mock import patch

from canlink import frames
from canlink.jog_api import JogAPI
from canlink.transport import MockTransport


class JogTests(unittest.TestCase):
    def test_sequence_and_duration(self):
        transport = MockTransport()
        api = JogAPI(transport=transport, dry_run=False)
        with patch('canlink.jog_api.time.sleep') as sleep:
            result = api.jog('B', 2, 150, 500)
        self.assertEqual(result, frames.velocity('B', 2, 150, 500))
        self.assertEqual(result.data, b'\x02\x96\x00\xf4\x01')
        self.assertEqual(transport.frames, [frames.broadcast(0), result] + [frames.broadcast(0)] * 3)
        sleep.assert_called_once_with(0.5)

    def test_zero_and_stop(self):
        transport = MockTransport()
        api = JogAPI(transport=transport, dry_run=False)
        api.jog('A', 0, 0, 0)
        api.stop()
        self.assertEqual(transport.frames, [frames.broadcast(0), frames.velocity('A', 0, 0, 0)] + [frames.broadcast(0)] * 6)
        self.assertEqual(transport.frames[1].data, b'\0' * 5)

    def test_invalid_input_never_sends(self):
        transport = MockTransport()
        api = JogAPI(transport=transport, dry_run=False)
        for args in [('B', 1, 151, 1), ('B', 1, 1, 1001), ('B', 1, 1, 0),
                     ('B', 1, 1, None), ('C', 1, 1, 1), ('B', 4, 0, 0),
                     ('B', True, 0, 0)]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                api.jog(*args)
        self.assertEqual(transport.frames, [])
        for kwargs in ({'max_duty': 151}, {'max_duration_ms': 1001}):
            with self.assertRaises(ValueError):
                JogAPI(**kwargs)

    def test_dry_run_never_sends_or_waits(self):
        transport = MockTransport()
        api = JogAPI(transport=transport)
        with patch('canlink.jog_api.time.sleep') as sleep, patch('builtins.print'):
            api.jog('B', 1, 150, 1000)
            api.stop()
        self.assertEqual(transport.frames, [])
        sleep.assert_not_called()

    def test_send_failure_attempts_three_stops(self):
        calls = []
        class Broken(object):
            def send(self, frame):
                calls.append(frame)
                if frame.can_id == 0x102:
                    raise OSError('send failed')
        with self.assertRaisesRegex(OSError, 'send failed'):
            JogAPI(transport=Broken(), dry_run=False).jog('B', 1, 20, 1)
        self.assertEqual(calls[-3:], [frames.broadcast(0)] * 3)


if __name__ == '__main__':
    unittest.main()
