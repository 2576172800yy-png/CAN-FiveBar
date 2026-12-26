"""b32-c05 基准失效检测与运动拒绝的离线验收（内存替身，不接板、不发真帧）。

覆盖卡片 §三 的 3/4/6：三种判据各一条正例；正常运动、点动、图形执行三条反例；
失效时四类运动请求一律 ``E_BASE_STALE`` 且一帧位置帧都不发；点动放行；``status``
透出判据名与数值；失效/恢复各一行日志。

验收 1/2（旧缺陷复现、修后三次一致）的 FK 数字由
``evidence/base-stale-20261121-001/check-base-stale.py`` 产出，本文件只做其中
一条的场景化（``test_home_after_a_reset_lands_within_five_hundredths``）。
"""
import json
import os
import shutil
import tempfile
import time
import unittest

from canlink import calib_base, proposal, shape_plan
from canlink.base_guard import BaseGuard
from canlink.transport import MockTelemetryTransport
from canlink.ui_service import LiveTelemetry, RequestError

# 每计数角度：360/3432，两轴 sign=-1 同斜率。
K = 360.0 / 3432
# 板端 calib-base.json 现役锚点（2026-11-20 保存）：-454/73 计数 → 154.8245°/104.3713°。
ANCHOR = (-454, 73)
ANCHOR_ANGLES = (154.82448200972027, 104.37132218611188)
TARGET_ANGLES = (120.00, 60.00)
# 位置帧（103/104）与原子目标（105）：判「一帧都不发」时只看这三类。
MOTION_IDS = (0x103, 0x104, 0x105)


def physical_angles(alpha, counts):
    """从站复位后的物理映射：编码器 0 处姿态 alpha，每计数 K。"""
    return (alpha[0] - K * counts[0], alpha[1] - K * counts[1])


class BaseGuardTests(unittest.TestCase):
    """三种判据与三条反例（纯判定，不碰服务）。"""

    def guard(self, anchor=ANCHOR):
        guard = BaseGuard()
        guard.attach(anchor)
        return guard

    def test_reset_signature_on_the_first_sample(self):
        """判据①：启动/锚点后首帧就在零点带内，锚点却离零位很远。"""
        state = self.guard().sample((0, 0), 10.0)
        self.assertEqual(state['reason'], 'reset')
        self.assertIn('首帧落在零点带', state['detail'])
        self.assertIn('-454', state['detail'])

    def test_reset_signature_after_a_telemetry_gap(self):
        """判据①：静默 ≥1 s 后读数又回到零点带（服务还活着时的从站重启）。"""
        guard = self.guard()
        self.assertIsNone(guard.sample((-300, 20), 1.0))
        state = guard.sample((0, 0), 2.2)
        self.assertEqual(state['reason'], 'reset')
        self.assertIn('静默 1.20 s', state['detail'])

    def test_encoder_jump_is_stale(self):
        """判据②：相邻帧单轴跳变 >600 且间隔 <0.5 s（物理上不可能）。"""
        guard = self.guard()
        self.assertIsNone(guard.sample((-100, 50), 1.0))
        state = guard.sample((800, -700), 1.12)
        self.assertEqual(state['reason'], 'enc_jump')
        self.assertIn('A=+900', state['detail'])
        self.assertIn('0.12 s', state['detail'])

    def test_startup_drift_is_stale(self):
        """判据③：首帧与锚点差超过一个整圈（机械臂断电期间转不了 360°）。"""
        state = self.guard().sample((1300, 73), 10.0)
        self.assertEqual(state['reason'], 'startup')
        self.assertIn('超过 1716 counts', state['detail'])

    def test_normal_motion_never_flags(self):
        """反例1：home/位置计划的正常步进（每帧 ≤200 counts、0.1 s 一帧）。"""
        guard = self.guard()
        stamp = 1.0
        counts = [-454, 73]
        self.assertIsNone(guard.sample(tuple(counts), stamp))
        for step in range(1, 8):
            counts = [min(-122, counts[0] + 140), min(496, counts[1] + 146)]
            stamp += 0.1
            self.assertIsNone(guard.sample(tuple(counts), stamp), '正常运动不得误报')

    def test_jog_never_flags(self):
        """反例2：点动是 3 counts 级的小步进。"""
        guard = self.guard()
        self.assertIsNone(guard.sample((-100, 50), 1.0))
        for index in range(1, 20):
            self.assertIsNone(guard.sample((-100 + index, 50), 1.0 + index * 0.1))

    def test_shape_execution_never_flags(self):
        """反例3：图形执行的加密计划（每段 ≤150 counts，还可能反向走）。"""
        guard = self.guard()
        counts = [-122, 496]
        self.assertIsNone(guard.sample(tuple(counts), 1.0))
        for index, delta in enumerate((-150, 150, -150, 150, 120, -120)):
            counts = [counts[0] + delta, counts[1] - delta]
            self.assertIsNone(guard.sample(tuple(counts), 1.1 + index * 0.1))

    def test_near_zero_anchor_does_not_flag_a_zero_reading(self):
        """锚点本身就在零位附近时，(0,0) 不再具有复位签名。"""
        guard = self.guard(anchor=(3, -2))
        self.assertIsNone(guard.sample((0, 0), 10.0))

    def test_stale_is_sticky_until_the_anchor_is_reattached(self):
        guard = self.guard()
        guard.sample((-100, 50), 1.0)
        self.assertIsNotNone(guard.sample((800, -700), 1.12))
        self.assertIsNotNone(guard.sample((0, 0), 9.0), '失效不清除')
        guard.attach((0, 0))
        self.assertIsNone(guard.sample((0, 0), 10.0))

    def test_without_a_base_there_is_nothing_to_lose(self):
        """没有基准（出厂标定）时不检测：没有绝对计数锚点可言。"""
        guard = BaseGuard()
        self.assertFalse(guard.active())
        self.assertIsNone(guard.sample((1500, -1500), 1.0))
        self.assertIsNone(guard.sample((0, 0), 9.0))


class LiveBaseStaleTests(unittest.TestCase):
    """走 ``UIService.dispatch`` 的真实入口语义（替身传输，不发真帧）。"""

    def setUp(self):
        self.default = shape_plan.KINEMATICS
        self.directory = tempfile.mkdtemp(prefix='base-stale-')
        self.path = os.path.join(self.directory, 'calib-base.json')
        with open(self.path, 'w', encoding='utf-8') as handle:
            handle.write(json.dumps(dict(version=1, counts_a=ANCHOR[0], counts_b=ANCHOR[1],
                                         angle_a=ANCHOR_ANGLES[0], angle_b=ANCHOR_ANGLES[1],
                                         set_at='2026-11-20T18:00:00+08:00')) + '\n')
        self.store = calib_base.BaseStore(path=self.path)
        self.store.load()
        self.transport = MockTelemetryTransport()
        self.live = LiveTelemetry(self.transport, period=.02, position_rehearsal=True, calib=self.store)
        self.service = self.live.service
        self.live.start()
        self.feed_status()
        self.feed(*ANCHOR)
        self.wait_for(lambda: self.live.counts == {'A': ANCHOR[0], 'B': ANCHOR[1]})

    def tearDown(self):
        self.live.close()
        shape_plan.KINEMATICS = self.default
        shutil.rmtree(self.directory, ignore_errors=True)

    def wait_for(self, predicate, timeout=1.5):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for telemetry state')
            time.sleep(.002)

    def feed_status(self):
        self.transport.incoming.put(proposal.status(0, 0, 0, 0, 0))

    def feed(self, counts_a, counts_b):
        self.transport.incoming.put(proposal.position_telemetry(counts_a, counts_b))
        self.wait_for(lambda: self.live.counts == {'A': counts_a, 'B': counts_b})

    def motion_frames(self):
        return [frame for frame in self.transport.frames if frame.can_id in MOTION_IDS]

    def make_jump_stale(self):
        """用判据②把服务置成失效态（快，不用等静默窗口）。"""
        self.feed(800, -700)
        self.wait_for(lambda: self.service.dispatch('status', {})['base_stale'])

    # ---- status 透出 ---------------------------------------------------
    def test_status_flags_the_reset_with_reason_and_numbers(self):
        self.assertFalse(self.service.dispatch('status', {})['base_stale'])
        time.sleep(1.25)
        self.feed(0, 0)
        status = self.service.dispatch('status', {})
        self.assertTrue(status['base_stale'])
        detail = status['base_stale_detail']
        self.assertEqual(detail['reason'], 'reset')
        self.assertEqual(detail['anchor'], [ANCHOR[0], ANCHOR[1]])
        self.assertEqual(detail['last'], [0, 0])
        self.assertFalse(status['base_stale_detail']['stale'] is None)

    def test_encoder_jump_flags_the_base_in_status_too(self):
        self.make_jump_stale()
        detail = self.service.dispatch('status', {})['base_stale_detail']
        self.assertEqual(detail['reason'], 'enc_jump')
        self.assertIn('+1254', detail['detail'])

    # ---- 失效即拒绝 ----------------------------------------------------
    def test_every_motion_entry_returns_e_base_stale_without_a_frame(self):
        self.make_jump_stale()
        cases = (('home', {}),
                 ('move_angle', {'angle_a': 120.0, 'angle_b': 60.0}),
                 ('shape_path', {'shape': 'line', 'size': [3, 3]}),
                 ('position_path', {'start': [800, -700], 'targets': [[700, -600]]}))
        for kind, payload in cases:
            with self.subTest(kind=kind):
                with self.assertRaises(RequestError) as failure:
                    self.service.dispatch(kind, payload)
                self.assertEqual(failure.exception.code, 'E_BASE_STALE')
                self.assertEqual(failure.exception.message, '编码器基准已失效，请先标定零点')
        self.assertEqual(self.motion_frames(), [], '失效时不得发出任何位置帧')

    def test_jog_stays_allowed_and_the_status_keeps_flagging_it(self):
        self.make_jump_stale()
        reply = self.service.dispatch('jog', {'axis': 'A', 'direction': 1})
        self.assertTrue(reply['accepted'])
        self.assertTrue(self.service.dispatch('status', {})['base_stale'])

    def test_set_base_clears_the_flag_and_motion_works_again(self):
        self.make_jump_stale()
        reply = self.service.dispatch('set_base', {'angle_a': 100.0, 'angle_b': 80.0})
        self.assertTrue(reply['ok'])
        status = self.service.dispatch('status', {})
        self.assertFalse(status['base_stale'])
        self.assertEqual(status['base']['angles'], [100.0, 80.0])
        accepted = self.service.dispatch('home', {})
        self.assertTrue(accepted['accepted'])

    # ---- 日志 ----------------------------------------------------------
    def test_stale_and_recovery_each_log_one_line(self):
        with self.assertLogs('canlink.ui_service', level='INFO') as logs:
            self.make_jump_stale()
        text = '\n'.join(logs.output)
        self.assertIn('base stale: enc_jump', text)
        self.assertIn('A=+1254', text)
        with self.assertLogs('canlink.ui_service', level='INFO') as logs:
            self.service.dispatch('set_base', {'angle_a': 100.0, 'angle_b': 80.0})
        text = '\n'.join(logs.output)
        self.assertIn('base ok:', text)
        self.assertIn('base_stale 已清除', text)
        self.assertIn('enc_jump', text)

    # ---- 修后落点 ------------------------------------------------------
    def test_home_after_a_reset_lands_within_five_hundredths(self):
        """同一场景：从站复位（读数归零）+ 声明已知姿态角 → 恢复默认姿态落回目标位形。"""
        alpha = (100.0, 80.0)
        time.sleep(1.25)
        self.feed(0, 0)
        self.assertTrue(self.service.dispatch('status', {})['base_stale'])
        self.service.dispatch('set_base', {'angle_a': alpha[0], 'angle_b': alpha[1]})
        accepted = self.service.dispatch('home', {})
        self.assertTrue(accepted['accepted'])
        self.assertGreater(accepted['groups'], 0)
        target = self.service.api.home_counts()
        self.assertEqual(tuple(target), (self.service.api.deg_to_counts(120.0, 'A'),
                                         self.service.api.deg_to_counts(60.0, 'B')))
        landed = physical_angles(alpha, target)
        tip = shape_plan.KINEMATICS.forward(landed, 'upper')
        want = shape_plan.KINEMATICS.forward(TARGET_ANGLES, 'upper')
        gap = ((tip[0] - want[0]) ** 2 + (tip[1] - want[1]) ** 2) ** 0.5
        self.assertLess(gap, 0.05, '送达的物理姿态差 %.4f cm' % gap)
        for got, expected in zip(landed, TARGET_ANGLES):
            self.assertLess(abs(got - expected), 0.05)
        # 走到计划点后 verify_home 在死区带内（±25 counts，语义未动）
        for step in range(1, accepted['groups'] + 1):
            self.feed(target[0], target[1])
        self.assertTrue(self.service.api.verify_home()['within_deadband'])

    def test_three_restarts_land_on_the_same_physical_pose(self):
        """从站重启三次（每次停在不同的物理姿态）→ 三次 set_base+home 落点一致。"""
        results = []
        for alpha in ((154.82448200972027, 104.37132218611188), (100.0, 80.0), (160.0, 40.0)):
            with self.subTest(alpha=alpha):
                self._restart_with(alpha)
                results.append(self._home_and_measure(alpha))
        self.assertEqual(len(results), 3)
        for gap, tip in results:
            self.assertLess(gap, 0.05, '每次重启后落点差 %.4f cm' % gap)
        for _, tip in results[1:]:
            for got, want in zip(tip, results[0][1]):
                # 计数是整数：反算最多差半 count = 0.052°，末端差上限约 0.01 cm。
                self.assertLess(abs(got - want), 0.01, '三次落点必须一致（一个 count 量化内）')

    # ---- 三次重启的辅助：重建一个「刚上电」的服务 ----------------------
    def _restart_with(self, alpha):
        self.live.close()
        shape_plan.KINEMATICS = self.default
        with open(self.path, 'w', encoding='utf-8') as handle:
            handle.write(json.dumps(dict(version=1, counts_a=ANCHOR[0], counts_b=ANCHOR[1],
                                         angle_a=ANCHOR_ANGLES[0], angle_b=ANCHOR_ANGLES[1],
                                         set_at='2026-11-20T18:00:00+08:00')) + '\n')
        self.store = calib_base.BaseStore(path=self.path)
        self.store.load()
        self.transport = MockTelemetryTransport()
        self.live = LiveTelemetry(self.transport, period=.02, position_rehearsal=True, calib=self.store)
        self.service = self.live.service
        self.live.start()
        self.feed_status()
        self.feed(*ANCHOR)
        self.wait_for(lambda: self.live.counts == {'A': ANCHOR[0], 'B': ANCHOR[1]})
        # 从站重启：编码器归零（物理姿态 = alpha），服务重启后首帧就是 (0,0)
        time.sleep(1.25)
        self.feed(0, 0)
        self.assertTrue(self.service.dispatch('status', {})['base_stale'])

    def _home_and_measure(self, alpha):
        self.service.dispatch('set_base', {'angle_a': alpha[0], 'angle_b': alpha[1]})
        self.assertFalse(self.service.dispatch('status', {})['base_stale'])
        accepted = self.service.dispatch('home', {})
        self.assertTrue(accepted['accepted'])
        target = self.service.api.home_counts()
        landed = physical_angles(alpha, target)
        tip = shape_plan.KINEMATICS.forward(landed, 'upper')
        want = shape_plan.KINEMATICS.forward(TARGET_ANGLES, 'upper')
        gap = ((tip[0] - want[0]) ** 2 + (tip[1] - want[1]) ** 2) ** 0.5
        return gap, tip