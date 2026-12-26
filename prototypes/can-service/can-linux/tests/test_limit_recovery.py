"""C-137 挽回链的离线回归：越界后仍可自救、姿态不消失、起窗外位置被明确拒绝。"""
import time
import unittest

from canlink import proposal
from canlink.transport import MockTelemetryTransport
from canlink.ui_service import LiveTelemetry, RequestError
from tests.test_live_telemetry import FakeTransport


class PoseOutOfRangeTests(unittest.TestCase):
    def test_pose_keeps_link_angles_when_counts_exceed_limit(self):
        transport = FakeTransport()
        live = LiveTelemetry(transport)
        live.start()
        self.addCleanup(live.close)
        live.service.update_feedback([proposal.position_telemetry(-2000, 600),
                                      proposal.status(0, 0, 8, 0, 0)])
        pose = live.service.dispatch('status', {})['pose']
        self.assertIsNotNone(pose)
        self.assertEqual(len(pose['link_deg']), 2)
        self.assertTrue(pose['counts_out_of_range'])
        # 线性角度映射在越界时仍有定义；能否画出末端由几何决定，但「臂形不消失」
        # 是本用例的核心（旧实现 return None，界面整块黑）。

    def test_pose_marks_in_range_pose_normally(self):
        transport = FakeTransport()
        live = LiveTelemetry(transport)
        live.start()
        self.addCleanup(live.close)
        live.service.update_feedback([proposal.position_telemetry(-120, 503),
                                      proposal.status(0, 0, 8, 0, 0)])
        pose = live.service.dispatch('status', {})['pose']
        self.assertIsNotNone(pose)
        self.assertFalse(pose['counts_out_of_range'])
        self.assertTrue(pose['reachable'])


class StartOutsidePositionRangeTests(unittest.TestCase):
    def setUp(self):
        self.transport = MockTelemetryTransport()
        self.live = LiveTelemetry(self.transport, period=.02, position_rehearsal=True)
        self.live.start()
        self.addCleanup(self.live.close)
        self.transport.incoming.put(proposal.status(0, 0, 8, 0, 0))
        self.transport.incoming.put(proposal.position_telemetry(-1900, 110))
        self.wait_for(lambda: self.live.counts == {'A': -1900, 'B': 110})

    def wait_for(self, predicate, timeout=2):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for readback')
            time.sleep(.002)

    def test_start_whose_raw_target_is_out_of_range_is_rejected_fast(self):
        # 起点 raw 越界时位置帧会被驱动器静默忽略，旧行为是整条路径等到
        # group_timeout；现在立刻 E_LIMIT 并提示先点动回收（C-137）。
        with self.assertRaises(RequestError) as caught:
            self.live.start_position_path({'start': [-1900, 110], 'targets': [[-1800, 110]]})
        self.assertEqual(caught.exception.code, 'E_LIMIT')