# -*- coding: utf-8 -*-
"""b32-c06：home 落点偏置（幅值取实测、符号取行进方向）与 home settle 日志。

卡片依据：固件死区 ±25 counts —— 目标与实际差 <25 时驱动根本不动，所以
「到点后再补一帧小修正」消灭不了 25 以内的稳定欠走，只能改**目标**。
偏置只走 home 这一条路径；shape_path / move_angle / position_path 的规划输出
必须逐项不变（本文件用同一请求在偏置 0 与偏置 40 下对比计划点来断言）。

全部是内存替身回读，不接 CAN、不发真帧。
"""
import os
import re
import time
import unittest
from unittest import mock

from canlink import proposal
from canlink.transport import MockTelemetryTransport
from canlink.ui_service import (LiveTelemetry, POSITION_ANGLE_LEG, POSITION_HOME_BIAS,
                                POSITION_HOME_BIAS_MAX, _home_biased_target,
                                _parse_home_bias, home_bias)

NOMINAL = (-122, 496)      # 出厂标定下 home_counts()：120.00°/60.00° 反算出的计数
START = (-180, 110)        # A 增、B 增：两轴都该拿正偏置（+8 / +17）
PAST = (-60, 530)          # 两轴都在目标外侧：都该拿负偏置（−8 / −17）


class HomeBiasMathTests(unittest.TestCase):
    """偏置的取值、解析与符号规则（纯函数，不起服务）。"""

    def test_default_magnitudes_come_from_the_measured_residuals(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop('S16_HOME_BIAS', None)
            self.assertEqual(home_bias(), {'A': 8, 'B': 17})
            self.assertEqual(POSITION_HOME_BIAS, {'A': 8, 'B': 17})
        self.assertEqual(POSITION_HOME_BIAS_MAX, 40)

    def test_environment_overrides_in_every_documented_form(self):
        for text in ('A=3,B=5', '3,5', '3;5', 'b=5, a=3'):
            with mock.patch.dict(os.environ, {'S16_HOME_BIAS': text}):
                self.assertEqual(home_bias(), {'A': 3, 'B': 5}, text)

    def test_environment_parsing_rejects_out_of_range_and_missing_axes(self):
        for text in ('A=41,B=0', 'A=8', 'A=8,B=8,C=1', 'A=x,B=1', '', '1,2,3'):
            with mock.patch.dict(os.environ, {'S16_HOME_BIAS': text}):
                with self.assertRaises(ValueError, msg=text):
                    _parse_home_bias(text)

    def test_an_invalid_environment_value_falls_back_to_default_with_a_warning(self):
        with mock.patch.dict(os.environ, {'S16_HOME_BIAS': 'A=999,B=0'}):
            with self.assertLogs('canlink.ui_service', level='WARNING') as logs:
                self.assertEqual(home_bias(), {'A': 8, 'B': 17})
        self.assertIn('S16_HOME_BIAS', '\n'.join(logs.output))

    def test_sign_follows_the_travel_direction(self):
        target, bias = _home_biased_target(NOMINAL, START, {'A': 8, 'B': 17})
        self.assertEqual(bias, {'A': 8, 'B': 17})
        self.assertEqual(target, (NOMINAL[0] + 8, NOMINAL[1] + 17))
        target, bias = _home_biased_target(NOMINAL, PAST, {'A': 8, 'B': 17})
        self.assertEqual(bias, {'A': -8, 'B': -17})
        self.assertEqual(target, (NOMINAL[0] - 8, NOMINAL[1] - 17))

    def test_an_axis_already_at_its_target_gets_no_bias(self):
        target, bias = _home_biased_target(NOMINAL, (NOMINAL[0], 110), {'A': 8, 'B': 17})
        self.assertEqual(bias, {'A': 0, 'B': 17})
        self.assertEqual(target, (NOMINAL[0], NOMINAL[1] + 17))


class HomeBiasServiceTests(unittest.TestCase):
    """走 ``UIService.dispatch`` 的真实入口：偏置只作用于 home，其余路径逐项不变。"""

    def setUp(self):
        self.transport = MockTelemetryTransport()
        self.live = LiveTelemetry(self.transport, period=.02, position_rehearsal=True)
        self.service = self.live.service
        self.live.start()
        self.addCleanup(self.live.close)
        self.addCleanup(self._restore_environment, dict(os.environ))
        os.environ.pop('S16_HOME_BIAS', None)
        self.feed_status()
        self.feed(*START)

    def _restore_environment(self, snapshot):
        os.environ.clear()
        os.environ.update(snapshot)

    def wait_for(self, predicate, timeout=2):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for telemetry state')
            time.sleep(.002)

    def feed_status(self):
        self.transport.incoming.put(proposal.status(0, 0, 0, 0, 0))
        time.sleep(.05)

    def feed(self, counts_a, counts_b):
        self.transport.incoming.put(proposal.position_telemetry(counts_a, counts_b))
        self.wait_for(lambda: self.live.counts == {'A': counts_a, 'B': counts_b})

    def cancel(self):
        """撤销当前计划，让下一条用例从干净状态开始。"""
        self.service.dispatch('estop', {})
        self.wait_for(lambda: self.live.position_path is None)
        self.feed_status()

    def run_path(self):
        """逐组喂回读（每点都精确到位），返回计划点列表。

        顺序要对：先等这一组两帧都发出去（``sent_after`` 落定）再喂回读——
        回读必须比发帧更新，否则会被判成「过期回传」。
        """
        path = self.live.position_path
        plans = list(path.targets)
        for index, point in enumerate(plans):
            deadline = time.monotonic() + 2.5
            while path is not None and path.sent_after is None and self.live.position_path is path:
                if time.monotonic() > deadline:
                    self.fail('plan did not send group %d' % (index + 1))
                time.sleep(.005)
            # 回读必须比「两帧都被受理」的时刻更新，否则调度泵会一直等一条更新的回读。
            time.sleep(.02)
            self.transport.incoming.put(proposal.status(0, 0, 0, 0, 0))
            self.transport.incoming.put(proposal.position_telemetry(*point))
            deadline = time.monotonic() + 2.5
            while path is not None and path.sent <= index and self.live.position_path is path:
                if time.monotonic() > deadline:
                    self.fail('plan did not advance past group %d' % (index + 1))
                time.sleep(.005)
            path = self.live.position_path
            if path is None:
                break
        self.wait_for(lambda: self.live.position_path is None, 3)
        return plans

    # ---- home 用带符号偏置 ---------------------------------------------
    def test_home_end_point_is_nominal_plus_the_signed_bias(self):
        self.assertEqual(self.service.dispatch('home', {}), {'accepted': True, 'groups': 3})
        plans = list(self.live.position_path.targets)
        self.assertEqual(plans[-1], (NOMINAL[0] + 8, NOMINAL[1] + 17),
                         '起点在目标内侧：A/B 都应加正偏置')
        for start, end in zip([START] + plans[:-1], plans):
            self.assertLessEqual(max(abs(a - b) for a, b in zip(start, end)), POSITION_ANGLE_LEG)
        self.cancel()

    def test_home_from_the_far_side_flips_the_bias_sign(self):
        self.feed(*PAST)
        self.assertEqual(self.service.dispatch('home', {}), {'accepted': True, 'groups': 1})
        plans = list(self.live.position_path.targets)
        self.assertEqual(plans[-1], (NOMINAL[0] - 8, NOMINAL[1] - 17),
                         '起点在目标外侧：A/B 都应加负偏置')
        self.cancel()

    def test_zero_bias_reproduces_the_old_nominal_target(self):
        with mock.patch.dict(os.environ, {'S16_HOME_BIAS': 'A=0,B=0'}):
            self.assertEqual(self.service.dispatch('home', {}), {'accepted': True, 'groups': 3})
            plans = list(self.live.position_path.targets)
        self.assertEqual(plans[-1], NOMINAL)
        self.cancel()

    # ---- 结算日志 -------------------------------------------------------
    def test_home_settle_line_carries_target_landed_err_and_bias(self):
        with self.assertLogs('canlink.ui_service', level='INFO') as logs:
            self.service.dispatch('home', {})
            plans = self.run_path()
        lines = [line for line in logs.output if 'home settle' in line]
        self.assertEqual(len(lines), 1, logs.output)
        self.assertRegex(lines[0], r'home settle target=\(-122,496\) landed=\(-114,513\) '
                                    r'err=\(8,17\) bias=\(8,17\)$')
        self.assertEqual(plans[-1], (-114, 513))

    def test_settle_line_reports_used_bias_from_the_environment(self):
        with mock.patch.dict(os.environ, {'S16_HOME_BIAS': 'A=0,B=0'}):
            with self.assertLogs('canlink.ui_service', level='INFO') as logs:
                self.service.dispatch('home', {})
                self.run_path()
        lines = [line for line in logs.output if 'home settle' in line]
        self.assertEqual(len(lines), 1)
        self.assertRegex(lines[0], r'home settle target=\(-122,496\) landed=\(-122,496\) '
                                    r'err=\(0,0\) bias=\(0,0\)$')

    # ---- 不影响其他路径 -------------------------------------------------
    def test_shape_move_angle_and_position_paths_ignore_the_bias(self):
        def capture(kind, payload):
            self.assertEqual(self.service.dispatch(kind, payload)['accepted'], True)
            plans = list(self.live.position_path.targets)
            self.cancel()
            self.feed(*START)
            return plans

        cases = (
            ('shape_path', {'shape': 'line', 'size_cm': [3, 3]}),
            ('move_angle', {'angle_a': 130.0, 'angle_b': 100.0}),
            ('position_path', {'start': list(START), 'targets': [[-60, 250], [40, 380]]}),
        )
        for kind, payload in cases:
            with self.subTest(kind=kind):
                with mock.patch.dict(os.environ, {'S16_HOME_BIAS': 'A=0,B=0'}):
                    without = capture(kind, payload)
                with mock.patch.dict(os.environ, {'S16_HOME_BIAS': '40,40'}):
                    with_bias = capture(kind, payload)
                self.assertEqual(without, with_bias, '%s 的计划点被 home 偏置影响了' % kind)

    def test_status_exposes_the_effective_bias(self):
        self.assertEqual(self.service.dispatch('status', {})['home_bias'], {'A': 8, 'B': 17})
        with mock.patch.dict(os.environ, {'S16_HOME_BIAS': 'A=2,B=3'}):
            status = self.service.dispatch('status', {})
        self.assertEqual(status['home_bias'], {'A': 2, 'B': 3})
        # 名义目标与参考计数都还是老口径，偏置不写进这两个字段。
        self.assertEqual(status['default_pose_target_counts'], list(NOMINAL))


if __name__ == '__main__':
    unittest.main()