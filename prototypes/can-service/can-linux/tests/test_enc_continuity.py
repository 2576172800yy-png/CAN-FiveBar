"""b33-c02 编码器坐标续接的离线验收（内存替身，不接板、不发真帧）。

覆盖卡片验收 3/4/5：
- 从站复位后首帧续接 offset、阈值边界、缺文件/坏文件回退；
- 节流持久化（变化且 ≥2 s）与重新标定后的重锚；
- 服务 status 的 ``enc_offset``/``continuity`` 与两种日志样例；
- 基准失效时 ``set_base`` 无已知角度必须拒绝（堵洞），有角度则照旧恢复；
- 位置帧出口把 virtual 目标减回原始计数（点动/停止不受影响）；
- 三轮「复位 + 回默认姿态」的漂移模型：修复前每轮 +12.8°/−52.0°，修复后 0。

映射：``K=360/3432``，两轴 sign=−1；当前基准锚点 (−454,73)↔(154.8245°,104.3713°)，
默认姿态 (120.00°,60.00°) 对应当前基准下计数 ``HOME=(−122,496)``。
"""
import json
import os
import shutil
import struct
import tempfile
import time
import unittest
from unittest import mock

from canlink import calib_base, enc_continuity, proposal, shape_plan
from canlink.enc_continuity import EncContinuity
from canlink.motion_api import MotionAPI
from canlink.transport import MockTelemetryTransport
from canlink.ui_service import LiveTelemetry, RequestError, _lead_target

K = 360.0 / 3432
ANCHOR = (-454, 73)
ANCHOR_ANGLES = (154.82448200972027, 104.37132218611188)
HOME = (-122, 496)
HOME_ANGLES = (120.00, 60.00)


class Clock(object):
    def __init__(self, now=100.0):
        self.now = now

    def __call__(self):
        return self.now


class EncContinuityUnitTests(unittest.TestCase):
    """纯模块：判定、换算、持久化。"""

    def setUp(self):
        self.directory = tempfile.mkdtemp(prefix='enc-continuity-')
        self.path = os.path.join(self.directory, 'last-enc.json')
        self.clock = Clock()
        self.continuity = EncContinuity(path=self.path, clock=self.clock)

    def tearDown(self):
        shutil.rmtree(self.directory, ignore_errors=True)

    def write(self, counts, set_at='2026-11-21T01:00:00+08:00'):
        payload = dict(version=1, counts_a=counts[0], counts_b=counts[1], set_at=set_at)
        with open(self.path, 'w', encoding='utf-8') as handle:
            handle.write(json.dumps(payload) + '\n')

    def test_restores_the_previous_counts_when_raw_returns_zero(self):
        self.write(HOME)
        with self.assertLogs('canlink.enc_continuity', level='INFO') as logs:
            virtual = self.continuity.decide((0, 0), 100.0)
        self.assertEqual(virtual, HOME)
        self.assertEqual(self.continuity.offset, (-122, 496))
        self.assertTrue(self.continuity.restored)
        self.assertIn('enc continuity: restored offset=(-122,+496) last=(-122,496) raw=(0,0)',
                      '\n'.join(logs.output))
        # 第二帧不再重复判定，只做加性换算。
        self.assertEqual(self.continuity.decide((1, 2), 100.1), (-121, 498))

    def test_small_difference_keeps_zero_offset(self):
        self.write((40, -30))
        virtual = self.continuity.decide((10, -10), 100.0)
        self.assertEqual(virtual, (10, -10))
        self.assertEqual(self.continuity.offset, (0, 0))
        self.assertFalse(self.continuity.restored)

    def test_missing_reference_is_compatible_with_old_behaviour(self):
        self.assertEqual(self.continuity.decide((1500, -1500), 100.0), (1500, -1500))
        self.assertEqual(self.continuity.offset, (0, 0))
        self.assertIsInstance(self.continuity.status()['at'], str)

    def test_corrupt_reference_falls_back_to_zero(self):
        with open(self.path, 'w', encoding='utf-8') as handle:
            handle.write('{not json')
        self.assertEqual(self.continuity.decide((7, -9), 100.0), (7, -9))
        self.assertEqual(self.continuity.offset, (0, 0))
        self.assertTrue(os.path.isfile(self.path), '坏文件不删除，留给现场查')

    def test_persistence_is_throttled_to_two_seconds_and_changes(self):
        self.assertTrue(self.continuity.maybe_save((1, 2), 100.0))
        self.assertFalse(self.continuity.maybe_save((3, 4), 101.0), '2 s 内不写')
        self.assertFalse(self.continuity.maybe_save((1, 2), 105.0), '计数没变不写')
        self.assertTrue(self.continuity.maybe_save((3, 4), 102.5))
        with open(self.path, encoding='utf-8') as handle:
            saved = json.load(handle)
        self.assertEqual((saved['counts_a'], saved['counts_b']), (3, 4))
        self.assertEqual(saved['version'], 1)
        self.assertIn('+08:00', saved['set_at'])

    def test_rebase_writes_immediately_and_keeps_offset(self):
        self.write(HOME)
        self.continuity.decide((0, 0), 100.0)
        self.assertTrue(self.continuity.rebase(self.continuity.last_seen, 100.5))
        with open(self.path, encoding='utf-8') as handle:
            saved = json.load(handle)
        self.assertEqual((saved['counts_a'], saved['counts_b']), HOME)

    def test_to_raw_is_the_inverse_of_to_virtual(self):
        self.write(HOME)
        self.continuity.decide((0, 0), 100.0)
        self.assertEqual(self.continuity.to_virtual((300, -200)), (178, 296))
        self.assertEqual(self.continuity.to_raw((178, 296)), (300, -200))

    def test_status_reports_restored_and_reference_time(self):
        status = self.continuity.status()
        self.assertEqual(status, dict(restored=False, at=None))
        self.write(HOME)
        self.continuity.decide((0, 0), 100.0)
        status = self.continuity.status()
        self.assertTrue(status['restored'])
        self.assertIn('+08:00', status['at'])


class LiveEncContinuityTests(unittest.TestCase):
    """走 ``UIService`` 的真实入口：回读入口、status、set_base 堵洞、位置帧出口。"""

    def setUp(self):
        self.default = shape_plan.KINEMATICS
        self.directory = tempfile.mkdtemp(prefix='enc-continuity-live-')
        self.calib_path = os.path.join(self.directory, 'calib-base.json')
        self.last_path = os.path.join(self.directory, 'last-enc.json')
        with open(self.calib_path, 'w', encoding='utf-8') as handle:
            handle.write(json.dumps(dict(version=1, counts_a=ANCHOR[0], counts_b=ANCHOR[1],
                                         angle_a=ANCHOR_ANGLES[0], angle_b=ANCHOR_ANGLES[1],
                                         set_at='2026-11-20T18:00:00+08:00')) + '\n')
        environment = mock.patch.dict(os.environ, {'S16_CALIB_BASE': self.calib_path,
                                                   'S16_LAST_ENC': self.last_path})
        environment.start()
        self.addCleanup(environment.stop)
        self.addCleanup(shutil.rmtree, self.directory, True)
        self.addCleanup(lambda: setattr(shape_plan, 'KINEMATICS', self.default))

    def write_last(self, counts):
        with open(self.last_path, 'w', encoding='utf-8') as handle:
            handle.write(json.dumps(dict(version=1, counts_a=counts[0], counts_b=counts[1],
                                         set_at='2026-11-21T01:00:00+08:00')) + '\n')

    def make_live(self, start=False):
        store = calib_base.BaseStore(path=self.calib_path)
        store.load()
        live = LiveTelemetry(MockTelemetryTransport(), period=.02, position_rehearsal=True, calib=store)
        self.addCleanup(live.close)
        if start:
            live.start()
        return live

    def feed(self, live, counts_a, counts_b, status=True):
        if status:
            live.service.update_feedback(proposal.status(0, 0, 8, 0, 0))
        live.service.update_feedback(proposal.position_telemetry(counts_a, counts_b))

    def test_service_shows_previous_pose_after_a_slave_reset(self):
        self.write_last(HOME)
        live = self.make_live()
        with self.assertLogs(level='INFO') as logs:
            self.feed(live, 0, 0)
        text = '\n'.join(logs.output)
        self.assertIn('enc continuity: restored offset=(-122,+496) last=(-122,496) raw=(0,0)', text)
        self.assertEqual(live.counts, {'A': HOME[0], 'B': HOME[1]})
        status = live.service.dispatch('status', {})
        self.assertEqual(status['axes']['A']['counts'], HOME[0])
        self.assertEqual(status['axes']['B']['counts'], HOME[1])
        self.assertEqual(status['enc_offset'], [-122, 496])
        self.assertTrue(status['continuity']['restored'])
        self.assertIn('+08:00', status['continuity']['at'])
        self.assertAlmostEqual(status['pose']['link_deg'][0], HOME_ANGLES[0], places=2)
        self.assertAlmostEqual(status['pose']['link_deg'][1], HOME_ANGLES[1], places=2)
        self.assertFalse(status['base_stale'], '续接后复位不应再误报基准失效')
        with open(self.last_path, encoding='utf-8') as handle:
            saved = json.load(handle)
        self.assertEqual((saved['counts_a'], saved['counts_b']), HOME)

    def test_service_logs_offset_zero_without_a_reference(self):
        live = self.make_live()
        with self.assertLogs(level='INFO') as logs:
            self.feed(live, 0, 0)
        self.assertIn('enc continuity: offset=0', '\n'.join(logs.output))
        status = live.service.dispatch('status', {})
        self.assertEqual(status['enc_offset'], [0, 0])
        self.assertFalse(status['continuity']['restored'])
        self.assertTrue(status['base_stale'], '没有续接参照时仍按复位签名判失效')

    def test_settled_counts_are_flushed_without_waiting_the_two_second_window(self):
        """运动刚停稳时补一次强制写；否则 last-enc 会落后最后一段运动最多 2 s。"""
        self.write_last(HOME)
        live = self.make_live()
        self.feed(live, 0, 0)            # 续接，首帧立即写 HOME
        self.feed(live, 30, 40)          # 计数变了但距上次写不足 2 s：节流
        with open(self.last_path, encoding='utf-8') as handle:
            self.assertEqual(json.load(handle)['counts_a'], HOME[0])
        live.service.update_feedback(proposal.position_telemetry(30, 40))  # 停稳
        with open(self.last_path, encoding='utf-8') as handle:
            saved = json.load(handle)
        self.assertEqual((saved['counts_a'], saved['counts_b']), (-92, 536))

    def test_set_base_without_known_angles_is_rejected_when_stale(self):
        live = self.make_live()
        self.feed(live, 0, 0)
        with open(self.calib_path, 'rb') as handle:
            before = handle.read()
        with self.assertRaises(RequestError) as failure:
            live.service.dispatch('set_base', {})
        self.assertEqual(failure.exception.code, 'E_BASE_STALE')
        self.assertIn('已知角度', failure.exception.message)
        with open(self.calib_path, 'rb') as handle:
            self.assertEqual(handle.read(), before, '拒绝时不得写坏基准文件')

    def test_set_base_with_known_angles_clears_stale_and_rebases_reference(self):
        live = self.make_live()
        self.feed(live, 0, 0)
        self.assertTrue(live.service.dispatch('status', {})['base_stale'])
        reply = live.service.dispatch('set_base', {'angle_a': 100.0, 'angle_b': 80.0})
        self.assertTrue(reply['ok'])
        status = live.service.dispatch('status', {})
        self.assertFalse(status['base_stale'])
        self.assertEqual(status['base']['angles'], [100.0, 80.0])
        with open(self.last_path, encoding='utf-8') as handle:
            saved = json.load(handle)
        self.assertEqual((saved['counts_a'], saved['counts_b']), (0, 0),
                         '重新标定后参照应立即改成当前 virtual 计数')

    def test_position_frames_are_shifted_back_to_raw_counts(self):
        self.write_last(HOME)
        live = self.make_live(start=True)
        self.feed(live, 0, 0)
        self.wait_for(lambda: live.counts == {'A': HOME[0], 'B': HOME[1]} and live.heartbeat_active())
        offset = live.service.continuity.offset
        plan = (HOME[0] + 60, HOME[1] + 60)
        reply = live.service.dispatch('position_path', {'start': [HOME[0], HOME[1]],
                                                        'targets': [[plan[0], plan[1]]]})
        self.assertTrue(reply['accepted'])
        self.wait_for(lambda: len([f for f in live.transport.frames if f.can_id in (0x103, 0x104)]) >= 2)
        sent = dict((frame.can_id, struct.unpack('<i', frame.data)[0])
                    for frame in live.transport.frames if frame.can_id in (0x103, 0x104))
        expected_a = _lead_target('A', HOME[0], plan[0]) - offset[0]
        expected_b = _lead_target('B', HOME[1], plan[1]) - offset[1]
        self.assertEqual(sent[0x103], expected_a)
        self.assertEqual(sent[0x104], expected_b)
        # 出口减偏移后，帧里的原始目标必须落在「virtual 目标 − offset」上，而不是 virtual 本身。
        self.assertEqual(sent[0x103] + offset[0], _lead_target('A', HOME[0], plan[0]))
        self.assertEqual(sent[0x104] + offset[1], _lead_target('B', HOME[1], plan[1]))
        # 点动与停止帧是速度/广播帧，不带计数，不受偏移影响。
        self.assertTrue(all(frame.can_id in (0x103, 0x104, 0x100) for frame in live.transport.frames))

    def wait_for(self, predicate, timeout=1.5):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for telemetry / send-pump state')
            time.sleep(.002)


class DriftSimulationTests(unittest.TestCase):
    """三轮「从站复位（raw 归零）+ 回默认姿态」的落点漂移模型。

    修复前（无续接）：命令 = virtual 目标，物位移到 ``目标 + 复位原点``；每轮相对默认
    姿态正好多走一个默认落点 ``HOME``，即 A +122 counts（+12.80°）、B −496（−52.03°）。
    修复后（续接 offset=复位原点）：命令 = 目标 − offset，物位移到目标本身，漂移 0。
    """

    def setUp(self):
        self.default = shape_plan.KINEMATICS
        self.addCleanup(lambda: setattr(shape_plan, 'KINEMATICS', self.default))
        self.directory = tempfile.mkdtemp(prefix='enc-drift-')
        self.addCleanup(shutil.rmtree, self.directory, True)
        self.path = os.path.join(self.directory, 'calib-base.json')
        with open(self.path, 'w', encoding='utf-8') as handle:
            handle.write(json.dumps(dict(version=1, counts_a=ANCHOR[0], counts_b=ANCHOR[1],
                                         angle_a=ANCHOR_ANGLES[0], angle_b=ANCHOR_ANGLES[1],
                                         set_at='2026-11-20T18:00:00+08:00')) + '\n')
        self.store = calib_base.BaseStore(path=self.path)
        self.store.load()
        self.api = MotionAPI()
        self.target = tuple(self.api.home_counts())

    def test_home_target_matches_the_known_default_counts(self):
        self.assertEqual(self.target, HOME)

    def test_before_fix_each_round_adds_12_8_and_52_degrees(self):
        physical = self.target
        drifts = []
        for unused in range(3):
            # 复位：raw=0，复位原点＝当前物位移；无续接时命中目标直接下发。
            physical = (self.target[0] + physical[0], self.target[1] + physical[1])
            # 等效姿态角按标定斜率线性折算（两轴 sign=-1）；不用 counts_to_angles 是因为
            # 第三轮累计已越过 B 轴 ±1516 的行程硬限位，真机上会先被固件限位截断。
            angles = (HOME_ANGLES[0] - K * (physical[0] - HOME[0]),
                      HOME_ANGLES[1] - K * (physical[1] - HOME[1]))
            drifts.append((angles[0] - HOME_ANGLES[0], angles[1] - HOME_ANGLES[1]))
        self.assertEqual(len(drifts), 3)
        self.assertAlmostEqual(drifts[0][0], 12.7972, places=3)
        self.assertAlmostEqual(drifts[0][1], -52.0280, places=3)
        # 每轮增量相同（常数级偏移），累计随轮次线性增长。
        for index in (1, 2):
            self.assertAlmostEqual(drifts[index][0] - drifts[index - 1][0],
                                   drifts[0][0], places=3)
            self.assertAlmostEqual(drifts[index][1] - drifts[index - 1][1],
                                   drifts[0][1], places=3)

    def test_after_fix_three_rounds_hold_within_one_count(self):
        physical = self.target
        for unused in range(3):
            # 续接：offset = 上次真实计数 − raw(0)；命令 = 目标 − offset；物位移到目标。
            offset = physical
            raw_command = (self.target[0] - offset[0], self.target[1] - offset[1])
            physical = (raw_command[0] + offset[0], raw_command[1] + offset[1])
            drift = (physical[0] - self.target[0], physical[1] - self.target[1])
            self.assertLessEqual(max(abs(drift[0]), abs(drift[1])), 1)
        angles = self.store.angles_at(physical)
        self.assertAlmostEqual(angles[0], HOME_ANGLES[0], places=2)
        self.assertAlmostEqual(angles[1], HOME_ANGLES[1], places=2)


if __name__ == '__main__':
    unittest.main()