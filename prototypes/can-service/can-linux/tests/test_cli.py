import contextlib
import io
import json
import os
import tempfile
import unittest
from unittest import mock

from canlink.__main__ import main


class CliTests(unittest.TestCase):
    def invoke(self, argv):
        output, error = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(output), contextlib.redirect_stderr(error):
            code = main(argv)
        return code, output.getvalue(), error.getvalue()

    def test_default_stop_never_constructs_socket(self):
        with mock.patch('canlink.__main__.SocketCanTransport') as real:
            code, output, error = self.invoke(['stop'])
        self.assertEqual(code, 0)
        self.assertEqual(output.count('100#00'), 3)
        self.assertIn('no CAN socket opened', output)
        real.assert_not_called()

    def test_invalid_live_path_validated_before_socket(self):
        with mock.patch('canlink.__main__.SocketCanTransport') as real:
            code, output, error = self.invoke(['position', '--live', '--target-a', '1717'])
        self.assertEqual(code, 2)
        self.assertIn('limit', error)
        real.assert_not_called()

    def test_live_position_requires_external_start(self):
        with mock.patch('canlink.__main__.SocketCanTransport') as real:
            code, output, error = self.invoke(['position', '--live'])
        self.assertEqual(code, 2)
        self.assertIn('initial', error)
        real.assert_not_called()

    def test_xy_calibration_end_to_end_dry_run(self):
        with tempfile.TemporaryDirectory() as directory:
            filename = os.path.join(directory, 'vertices.json')
            with open(filename, 'w') as handle:
                json.dump([[0, 5], [0.15, 5]], handle)
            with mock.patch('canlink.__main__.SocketCanTransport') as real:
                code, output, error = self.invoke([
                    'xy', '--xy-json', filename, '--zero-a', '90', '--zero-b', '90'])
        self.assertEqual(code, 0, error)
        self.assertEqual(output.count('103#'), 2)
        self.assertEqual(output.count('104#'), 2)
        self.assertEqual(output.count('100#00'), 3)
        real.assert_not_called()

    def test_atomic_position_preflight_and_dry_run(self):
        with mock.patch('canlink.__main__.SocketCanTransport') as real:
            code, output, error = self.invoke(['atomic-position', '--target-a', '40',
                '--target-b', '-40', '--initial-a', '0', '--initial-b', '0'])
            self.assertEqual(code, 0, error)
            self.assertIn('105#28000000D8FFFFFF', output)
            self.assertNotIn('103#', output)
            for args in (['--target-a', '41', '--initial-a', '0', '--initial-b', '0'],
                         ['--target-a', '1717', '--initial-a', '1716', '--initial-b', '0'], []):
                code, output, error = self.invoke(['atomic-position', '--live'] + args)
                self.assertEqual(code, 2)
            real.assert_not_called()

    def test_speed_and_position_dry_run(self):
        with mock.patch('canlink.__main__.SocketCanTransport') as real:
            code, output, error = self.invoke(['speed', '--mode-a', '1', '--speed-a', '300', '--seconds', '0.01'])
            self.assertEqual(code, 0, error)
            self.assertIn('101#012C010000', output)
            code, output, error = self.invoke(['position', '--target-a', '20', '--target-b', '-20'])
            self.assertEqual(code, 0, error)
            self.assertIn('103#14000000', output)
            self.assertIn('104#ECFFFFFF', output)
        real.assert_not_called()


if __name__ == '__main__':
    unittest.main()
