"""b34-c01 续接判定加固的离线验收（内存替身，不接板、不发真帧）。

覆盖卡片 `_治理/卡片/b34-c01.card.md` 第 4 节的四场景与刷新要求：

1. 运动途中杀服务重启：``last-enc.json`` 落后一段位移、从站计数继续增长（``|raw| > 50``）
   ⇒ 必须沿用已存 offset，virtual 与重启前连续，漂移 ≤1 count；
2. 连续两次重启：第二次不再重复接、offset 不被重算；
3. 真从站复位：``raw ≈ (0,0)``（``|raw| ≤ 50``）且与 last 差 >50 ⇒ ``offset = last − raw``，
   virtual 回到关机前坐标；
4. 断电期间手搬动：``|raw| > 50`` 且差 >50 ⇒ 不判复位、沿用已存 offset。

另外验证：``set_base`` 成功与运动停稳时 ``last-enc.json`` 的 offset 与 last 同时刷新；
b33 旧格式文件（无 offset 字段）仍走旧差值判定、行为逐项一致；坏 offset 字段按坏文件回退。

映射沿用 b33 验收：``K=360/3432``，基准锚点 ``(-454,73) ↔ (154.8245°,104.3713°)``，
默认姿态 (120.00°,60.00°) 对应当前基准下计数 ``HOME=(-122,496)``。
"""
import json
import os
import shutil
import tempfile
import unittest
from unittest import mock

from canlink import calib_base, proposal, shape_plan
from canlink.enc_continuity import EncContinuity
from canlink.transport import MockTelemetryTransport
from canlink.ui_service import LiveTelemetry

ANCHOR = (-454, 73)
ANCHOR_ANGLES = (154.82448200972027, 104.37132218611188)
HOME = (-122, 496)


class Clock(object):
    def __init__(self, now=100.0):
        self.now = now

    def __call__(self):
        return self.now


class ReferenceFile(object):
    """``last-enc.json`` 的最小构造器：offset 为空表示 b33 旧格式（无字段）。"""

    def __init__(self, directory):
        self.path = os.path.join(directory, 'last-enc.json')

    def write(self, counts, offset=None, set_at='2026-11-21T04:00:00+08:00', extra=None):
        payload = dict(version=1, counts_a=counts[0], counts_b=counts[1], set_at=set_at)
        if offset is not None:
            payload['offset_a'], payload['offset_b'] = offset
        if extra:
            payload.update(extra)
        with open(self.path, 'w', encoding='utf-8') as handle:
            handle.write(json.dumps(payload) + '\n')
        return payload

    def read(self):
        with open(self.path, encoding='utf-8') as handle:
            return json.load(handle)


class ResumeScenarioTests(unittest.TestCase):
    """四场景：服务重启 vs 从站复位必须分开。"""

    def setUp(self):
        self.directory = tempfile.mkdtemp(prefix='enc-resume-')
        self.addCleanup(shutil.rmtree, self.directory, True)
        self.file = ReferenceFile(self.directory)
        self.clock = Clock()

    def continuity(self):
        return EncContinuity(path=self.file.path, clock=self.clock)

    def test_running_crash_keeps_the_saved_offset(self):
        """场景 1：运动中杀服务。last 落后 200 counts，raw 继续增长（|raw|=2100）。"""
        self.file.write((1000, 2000), offset=(100, 200))
        truth = (1300, 2300)          # 重启后真实 virtual（物理连续）
        raw_now = (1200, 2100)        # 原始计数继续增长
        continuity = self.continuity()
        with self.assertLogs('canlink.enc_continuity', level='INFO') as logs:
            virtual = continuity.decide(raw_now, 100.0)
        text = '\n'.join(logs.output)
        print('[SCENARIO-1] saved_offset=(100,200) last=(1000,2000) raw=%r -> virtual=%r '
              'truth=%r drift=%r log=%r' % (
                  raw_now, virtual, truth,
                  (virtual[0] - truth[0], virtual[1] - truth[1]),
                  [line for line in logs.output if 'enc continuity:' in line and '已加载' not in line]))
        self.assertEqual(continuity.offset, (100, 200), '必须沿用已存 offset，不得按差值重接')
        self.assertTrue(continuity.restored)
        self.assertTrue(continuity.resumed, '本次是沿用（resumed），不是重算')
        self.assertEqual(virtual, truth)
        self.assertLessEqual(max(abs(virtual[0] - truth[0]), abs(virtual[1] - truth[1])), 1)
        self.assertIn('enc continuity: resumed offset=(+100,+200) last=(1000,2000) '
                      'raw=(1200,2100)', text)
        self.assertNotIn('enc continuity: restored offset=', text,
                         '不得把服务重启误判成从站复位')
        # 旧判据在这里会算出 offset=last−raw=(−200,−100)，把 200/100 counts 位移丢掉；
        # 用同一组数字复算一次，证明新判定确实避开了那个结果。
        old_offset = (1000 - 1200, 2000 - 2100)
        print('[SCENARIO-1] old-rule offset=%r would put virtual at %r (drift %r)' % (
            old_offset, (1000, 2000), (1000 - truth[0], 2000 - truth[1])))
        self.assertNotEqual(old_offset, continuity.offset)

    def test_second_restart_does_not_recompute_the_offset(self):
        """场景 2：连续两次重启。第一次写盘后，第二次只沿用，offset 不变。"""
        self.file.write((1000, 2000), offset=(100, 200))
        first = self.continuity()
        first.decide((1200, 2100), 100.0)
        self.assertTrue(first.maybe_save(first.last_seen, 100.0))
        saved = self.file.read()
        self.assertEqual((saved['counts_a'], saved['counts_b']), (1300, 2300))
        self.assertEqual((saved['offset_a'], saved['offset_b']), (100, 200))
        second = self.continuity()
        with self.assertLogs('canlink.enc_continuity', level='INFO') as logs:
            virtual = second.decide((1200, 2100), 200.0)
        text = '\n'.join(logs.output)
        print('[SCENARIO-2] restart#1 offset=%r saved=(%r,%r) | restart#2 offset=%r virtual=%r' % (
            first.offset, saved['offset_a'], saved['offset_b'], second.offset, virtual))
        self.assertEqual(second.offset, (100, 200), '第二次不得重算 offset')
        self.assertTrue(second.resumed)
        self.assertEqual(virtual, (1300, 2300))
        self.assertIn('enc continuity: resumed offset=(+100,+200)', text)
        self.assertNotIn('enc continuity: restored offset=', text)
        after = self.file.read()
        self.assertEqual((after['offset_a'], after['offset_b']), (100, 200))

    def test_real_slave_reset_rebuilds_the_offset_from_last_minus_raw(self):
        """场景 3：真从站复位。raw≈(0,0)，last 离零位 100/200 counts。"""
        self.file.write((100, 200), offset=(0, 0))
        continuity = self.continuity()
        with self.assertLogs('canlink.enc_continuity', level='INFO') as logs:
            virtual = continuity.decide((0, 0), 100.0)
        text = '\n'.join(logs.output)
        print('[SCENARIO-3] last=(100,200) raw=(0,0) -> offset=%r virtual=%r log=%r' % (
            continuity.offset, virtual,
            [line for line in logs.output if 'restored' in line]))
        self.assertEqual(continuity.offset, (100, 200))
        self.assertTrue(continuity.restored)
        self.assertFalse(continuity.resumed)
        self.assertEqual(virtual, (100, 200), 'virtual 必须回到关机前坐标')
        self.assertIn('enc continuity: restored offset=(+100,+200) last=(100,200) raw=(0,0)', text)

    def test_real_slave_reset_after_a_previous_resume(self):
        """场景 3 变体：之前续接过（offset 非零），从站再次复位仍按 last−raw 重接。"""
        self.file.write((1300, 2300), offset=(100, 200))
        continuity = self.continuity()
        virtual = continuity.decide((0, 0), 100.0)
        print('[SCENARIO-3b] saved_offset=(100,200) last=(1300,2300) raw=(0,0) '
              '-> offset=%r virtual=%r' % (continuity.offset, virtual))
        self.assertEqual(continuity.offset, (1300, 2300))
        self.assertEqual(virtual, (1300, 2300))
        self.assertTrue(continuity.restored)

    def test_manual_move_during_outage_keeps_the_offset(self):
        """场景 4：断电期间手搬动。|raw|>50 且差值 >50，不判复位。"""
        self.file.write((1000, 2000), offset=(100, 200))
        continuity = self.continuity()
        with self.assertLogs('canlink.enc_continuity', level='INFO') as logs:
            virtual = continuity.decide((400, 600), 100.0)
        text = '\n'.join(logs.output)
        print('[SCENARIO-4] last=(1000,2000) raw=(400,600) -> offset=%r virtual=%r '
              '(差 600/1400 counts 不接回)' % (continuity.offset, virtual))
        self.assertEqual(continuity.offset, (100, 200), '手搬动不得改写已存 offset')
        self.assertTrue(continuity.resumed)
        self.assertEqual(virtual, (500, 800))
        self.assertIn('enc continuity: resumed offset=(+100,+200) last=(1000,2000) '
                      'raw=(400,600)', text)


class LegacyFormatTests(unittest.TestCase):
    """b33 旧格式（无 offset 字段）必须逐项保持旧行为。"""

    def setUp(self):
        self.directory = tempfile.mkdtemp(prefix='enc-legacy-')
        self.addCleanup(shutil.rmtree, self.directory, True)
        self.file = ReferenceFile(self.directory)
        self.clock = Clock()

    def continuity(self):
        return EncContinuity(path=self.file.path, clock=self.clock)

    def test_legacy_reference_still_restores_on_a_zero_reading(self):
        self.file.write(HOME)
        continuity = self.continuity()
        with self.assertLogs('canlink.enc_continuity', level='INFO') as logs:
            virtual = continuity.decide((0, 0), 100.0)
        print('[LEGACY-a] old file last=(-122,496) raw=(0,0) -> offset=%r virtual=%r' % (
            continuity.offset, virtual))
        self.assertEqual(continuity.offset, (-122, 496))
        self.assertEqual(virtual, HOME)
        self.assertIn('enc continuity: restored offset=(-122,+496) last=(-122,496) raw=(0,0)',
                      '\n'.join(logs.output))

    def test_legacy_small_difference_keeps_zero_offset(self):
        self.file.write((40, -30))
        continuity = self.continuity()
        virtual = continuity.decide((10, -10), 100.0)
        print('[LEGACY-b] old file last=(40,-30) raw=(10,-10) gap=30 -> offset=%r virtual=%r' % (
            continuity.offset, virtual))
        self.assertEqual(continuity.offset, (0, 0))
        self.assertFalse(continuity.restored)

    def test_legacy_large_difference_still_adjusts_the_old_way(self):
        """旧文件 + raw 不在零点带：旧行为按差值接回，新服务对旧文件保持不变。"""
        self.file.write((1000, 2000))
        continuity = self.continuity()
        with self.assertLogs('canlink.enc_continuity', level='INFO') as logs:
            virtual = continuity.decide((400, 600), 100.0)
        print('[LEGACY-c] old file last=(1000,2000) raw=(400,600) -> offset=%r virtual=%r '
              '(旧行为：差值接回)' % (continuity.offset, virtual))
        self.assertEqual(continuity.offset, (600, 1400))
        self.assertEqual(virtual, (1000, 2000))
        self.assertIn('enc continuity: restored offset=(+600,+1400)', '\n'.join(logs.output))

    def test_half_written_offset_fields_are_a_bad_file(self):
        self.file.write((100, 200), extra=dict(offset_a=5))
        continuity = self.continuity()
        with self.assertLogs('canlink.enc_continuity', level='WARNING') as logs:
            virtual = continuity.decide((7, -9), 100.0)
        print('[LEGACY-d] 只有 offset_a -> 坏文件；offset=%r virtual=%r log=%r' % (
            continuity.offset, virtual, logs.output[-1]))
        self.assertEqual(continuity.offset, (0, 0))
        self.assertFalse(continuity.restored)
        self.assertTrue(os.path.isfile(self.file.path), '坏文件不删除，留给现场查')

    def test_out_of_range_offset_is_a_bad_file(self):
        self.file.write((100, 200), extra=dict(offset_a=2000001, offset_b=0))
        continuity = self.continuity()
        with self.assertLogs('canlink.enc_continuity', level='WARNING'):
            continuity.decide((7, -9), 100.0)
        print('[LEGACY-e] offset_a 越界 -> 坏文件；offset=%r' % (continuity.offset,))
        self.assertEqual(continuity.offset, (0, 0))

    def test_saved_file_carries_the_offset_alongside_the_counts(self):
        self.file.write((100, 200), offset=(100, 200))
        continuity = self.continuity()
        continuity.decide((0, 0), 100.0)
        self.assertTrue(continuity.maybe_save(continuity.last_seen, 100.0))
        saved = self.file.read()
        print('[FORMAT] saved=%r' % (saved,))
        self.assertEqual(saved['version'], 1)
        self.assertEqual((saved['counts_a'], saved['counts_b']), (100, 200),
                         'last 是 virtual（raw+offset），不是原始计数')
        self.assertEqual((saved['offset_a'], saved['offset_b']), (100, 200))
        self.assertTrue(saved['set_at'])


class LiveResumeTests(unittest.TestCase):
    """走 ``UIService`` 的真实入口：回读入口、status、set_base 与停稳刷新。"""

    def setUp(self):
        self.default = shape_plan.KINEMATICS
        self.directory = tempfile.mkdtemp(prefix='enc-resume-live-')
        self.addCleanup(shutil.rmtree, self.directory, True)
        self.addCleanup(lambda: setattr(shape_plan, 'KINEMATICS', self.default))
        self.calib_path = os.path.join(self.directory, 'calib-base.json')
        self.file = ReferenceFile(self.directory)
        with open(self.calib_path, 'w', encoding='utf-8') as handle:
            handle.write(json.dumps(dict(version=1, counts_a=ANCHOR[0], counts_b=ANCHOR[1],
                                         angle_a=ANCHOR_ANGLES[0], angle_b=ANCHOR_ANGLES[1],
                                         set_at='2026-11-20T18:00:00+08:00')) + '\n')
        environment = mock.patch.dict(os.environ, {'S16_CALIB_BASE': self.calib_path,
                                                   'S16_LAST_ENC': self.file.path})
        environment.start()
        self.addCleanup(environment.stop)

    def make_live(self):
        store = calib_base.BaseStore(path=self.calib_path)
        store.load()
        live = LiveTelemetry(MockTelemetryTransport(), period=.02,
                             position_rehearsal=True, calib=store)
        self.addCleanup(live.close)
        return live

    def feed_raw(self, live, raw):
        """喂一帧 0x202 状态 + 一帧 0x201 位置：set_base 要求两条回传都新鲜。"""
        live.service.update_feedback(proposal.status(0, 0, 8, 0, 0))
        live.service.update_feedback(proposal.position_telemetry(raw[0], raw[1]))

    def test_service_continues_the_pose_after_a_crash(self):
        """服务层场景 1：raw 增长（|raw|>50）时沿用 offset，status 与文件都连续。"""
        self.file.write((-300, 200), offset=(100, 200))
        live = self.make_live()
        self.feed_raw(live, (-350, 50))       # 重启后 raw 继续长 50/150 counts
        self.wait_for(lambda: live.counts not in (None, {}))
        status = live.service.dispatch('status', {})
        print('[LIVE-1] raw=(-350,50) counts=%r enc_offset=%r restored=%r base_stale=%r' % (
            live.counts, status['enc_offset'], status['continuity']['restored'],
            status['base_stale']))
        self.assertEqual(live.counts, {'A': -250, 'B': 250}, 'virtual 必须连续（raw+offset）')
        self.assertEqual(status['enc_offset'], [100, 200])
        self.assertTrue(status['continuity']['restored'])
        self.assertFalse(status['base_stale'], '续接后不应再误报基准失效')
        saved = self.file.read()
        self.assertEqual((saved['counts_a'], saved['counts_b']), (-250, 250))
        self.assertEqual((saved['offset_a'], saved['offset_b']), (100, 200))

    def test_set_base_refreshes_offset_and_last_together(self):
        """set_base 成功：rebase 立即把 offset 与 last 一起写盘。"""
        self.file.write((-300, 200), offset=(100, 200))
        live = self.make_live()
        self.feed_raw(live, (-400, 0))        # virtual=(-300,200)，首帧写盘
        self.feed_raw(live, (-380, 40))       # virtual=(-280,240)，节流窗口内不写
        saved = self.file.read()
        self.assertEqual((saved['counts_a'], saved['counts_b']), (-300, 200))
        reply = live.service.dispatch('set_base', {'angle_a': 100.0, 'angle_b': 80.0})
        after = self.file.read()
        print('[LIVE-2] set_base ok=%r -> file counts=(%r,%r) offset=(%r,%r)' % (
            reply['ok'], after['counts_a'], after['counts_b'],
            after['offset_a'], after['offset_b']))
        self.assertTrue(reply['ok'])
        self.assertEqual((after['counts_a'], after['counts_b']), (-280, 240),
                         'rebase 必须立即写入最新 virtual 计数')
        self.assertEqual((after['offset_a'], after['offset_b']), (100, 200),
                         'rebase 同时刷新 offset')

    def test_settled_motion_refreshes_offset_and_last_together(self):
        """运动停稳：补一次强制写，offset 与 last 同步刷新。"""
        self.file.write((-300, 200), offset=(100, 200))
        live = self.make_live()
        self.feed_raw(live, (-400, 0))        # virtual=(-300,200)，首帧写盘
        self.feed_raw(live, (-350, 50))       # virtual=(-250,250)，节流窗口内不写
        saved = self.file.read()
        self.assertEqual((saved['counts_a'], saved['counts_b']), (-300, 200))
        self.feed_raw(live, (-350, 50))       # 同一计数再来一帧 ⇒ 停稳，强制写
        after = self.file.read()
        print('[LIVE-3] settled -> file counts=(%r,%r) offset=(%r,%r)' % (
            after['counts_a'], after['counts_b'], after['offset_a'], after['offset_b']))
        self.assertEqual((after['counts_a'], after['counts_b']), (-250, 250))
        self.assertEqual((after['offset_a'], after['offset_b']), (100, 200))

    def wait_for(self, predicate, timeout=1.5):
        import time
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for telemetry state')
            time.sleep(.002)


if __name__ == '__main__':
    unittest.main()