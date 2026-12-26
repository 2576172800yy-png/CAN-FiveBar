"""C-139 回归：续接偏移把 virtual 坐标推到 ±1716 边界附近后，示例轨迹仍可用。

现场事实（evidence/b42-limit-speed-20261122/board-final.txt）：

    counts A=-84  B=-1705（virtual）
    enc_offset=[-98,-1695]      ⇒ raw A=14  B=-10
    base counts=[-98,-1697] angles=[120,60]

固件位置模式的 ±1716 是对 **raw** 计数说的，base 零点却按 virtual 锚定。b42-c01
之前 ``_shape_entry``/``_pose`` 直接拿 virtual 套 ±1716：默认姿态 virtual B=−1705
离边界只差 11 counts，画图形往 B 减小方向一走就被判「出界」，IK 取 ±360 等价解，
规划点跳到整圈另一侧（离线复现：right 直线首点 (1006,631)、span 2426），界面显示
「目标过远」。修复后同一个位形规划在 raw 坐标里做，首点与 span 都回到正常量级。

坐标换算：``K = 360/3432``；``zero_raw = zero_virtual + offset*K/sign``，两轴 sign=−1，
所以 B 的 raw 零点为 95.244755…、A 为 187.342657…（与 board 快照反算一致）。
"""
import json
import os
import shutil
import tempfile
import unittest
from unittest import mock

from canlink import calib_base, shape_plan
from canlink.transport import MockTelemetryTransport
from canlink.ui_service import LiveTelemetry, RequestError


class SeamOffsetTests(unittest.TestCase):
    BASE_COUNTS = (-98, -1697)
    BASE_ANGLES = (120.0, 60.0)
    LAST = (-84, -1705)          # 上次落盘的 virtual 计数
    RAW = (14, -10)              # 从站复位后的原始读数 ⇒ offset=(-98,-1695)
    OFFSET = (-98, -1695)

    def setUp(self):
        self.default = shape_plan.KINEMATICS
        self.directory = tempfile.mkdtemp(prefix='shape-seam-')
        self.calib_path = os.path.join(self.directory, 'calib-base.json')
        self.last_path = os.path.join(self.directory, 'last-enc.json')
        with open(self.calib_path, 'w', encoding='utf-8') as handle:
            handle.write(json.dumps(dict(version=1,
                                         counts_a=self.BASE_COUNTS[0],
                                         counts_b=self.BASE_COUNTS[1],
                                         angle_a=self.BASE_ANGLES[0],
                                         angle_b=self.BASE_ANGLES[1],
                                         set_at='2026-11-22T18:00:00+08:00')) + '\n')
        # b33 现役格式（无 offset 字段）：差值判定 ⇒ offset = last − raw。
        with open(self.last_path, 'w', encoding='utf-8') as handle:
            handle.write(json.dumps(dict(version=1,
                                         counts_a=self.LAST[0], counts_b=self.LAST[1],
                                         set_at='2026-11-22T18:00:00+08:00')) + '\n')
        environment = mock.patch.dict(os.environ, {'S16_CALIB_BASE': self.calib_path,
                                                   'S16_LAST_ENC': self.last_path,
                                                   'S16_HOME_BIAS': 'A=0,B=0'})
        environment.start()
        self.addCleanup(environment.stop)
        self.addCleanup(shutil.rmtree, self.directory, True)
        self.addCleanup(lambda: setattr(shape_plan, 'KINEMATICS', self.default))

    def open_live(self):
        store = calib_base.BaseStore(path=self.calib_path)
        store.load()
        live = LiveTelemetry(MockTelemetryTransport(), period=.02, position_rehearsal=True,
                             calib=store)
        self.addCleanup(live.close)
        live.start()
        live.service.update_feedback(self.status_frame())
        live.service.update_feedback(self.telemetry(*self.RAW))
        self.wait_for(lambda: live.heartbeat_active() and live.counts == dict(zip('AB', self.LAST)))
        self.assertEqual(live.service.continuity.offset, self.OFFSET)
        return live

    @staticmethod
    def status_frame():
        from canlink import proposal
        return proposal.status(0, 0, 8, 0, 0)

    @staticmethod
    def telemetry(count_a, count_b):
        from canlink import proposal
        return proposal.position_telemetry(count_a, count_b)

    def wait_for(self, predicate, timeout=1):
        import time
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for live runtime')
            time.sleep(.002)

    def raw_targets(self, live):
        self.assertIsNotNone(live.position_path)
        return [(pair[0] - self.OFFSET[0], pair[1] - self.OFFSET[1])
                for pair in live.position_path.targets]

    def test_line_and_rect_plan_inside_the_raw_position_range(self):
        for shape, size, expected_span in (('line', [3.0, 0.0], 600), ('rect', [2.5, 1.5], 600)):
            with self.subTest(shape=shape):
                live = self.open_live()
                result = live.service.dispatch('shape_path', {'shape': shape, 'size_cm': size})
                self.assertTrue(result['accepted'], '默认姿态下 %s 必须可下发' % shape)
                self.assertGreater(result['groups'], 0)
                self.assertEqual(result['direction'], 'right')
                raw = self.raw_targets(live)
                self.assertLessEqual(max(abs(value) for pair in raw for value in pair), 1716,
                                     'raw 目标必须在固件位置模式范围内（virtual 可以越界）')
                span_a = max([self.RAW[0]] + [pair[0] for pair in raw]) - \
                    min([self.RAW[0]] + [pair[0] for pair in raw])
                span_b = max([self.RAW[1]] + [pair[1] for pair in raw]) - \
                    min([self.RAW[1]] + [pair[1] for pair in raw])
                self.assertLessEqual(max(span_a, span_b), expected_span,
                                     '规划点不得跳到整圈另一侧（virtual 越界时的镜像解）')
                for start, end in zip([self.RAW] + raw[:-1], raw):
                    self.assertLessEqual(max(abs(a - b) for a, b in zip(start, end)), 200,
                                         '每段仍受 1..200 间距门禁约束')
                virtual_last = live.position_path.targets[-1]
                raw_last = (virtual_last[0] - self.OFFSET[0], virtual_last[1] - self.OFFSET[1])
                tip = shape_plan.tip_cm(raw_last,
                                        kinematics=shape_plan.kinematics_for_offset(self.OFFSET))
                self.assertIsNotNone(tip)
                if shape == 'line':
                    self.assertAlmostEqual(tip[0], 0.0258921064 - 3.0, delta=0.15)
                    self.assertAlmostEqual(tip[1], 7.2234610433, delta=0.15)
                else:
                    self.assertAlmostEqual(tip[0], 0.0258921064, delta=0.15)
                    self.assertAlmostEqual(tip[1], 7.2234610433, delta=0.15)
                live.close()

    def test_pose_judges_range_on_raw_counts_not_on_virtual(self):
        live = self.open_live()
        # raw B=-300 在范围内；virtual B=-1995 越过 ±1716，旧实现在这里误报越界。
        live.service.update_feedback(self.telemetry(14, -300))
        self.wait_for(lambda: live.counts['B'] == -1995)
        status = live.service.dispatch('status', {})
        pose = status['pose']
        self.assertTrue(pose['reachable'])
        self.assertFalse(pose['counts_out_of_range'],
                         'raw 还在 ±1716 内，不得只因 virtual 越界就报越界')
        self.assertAlmostEqual(pose['link_deg'][0], 118.5314685, places=2)
        self.assertAlmostEqual(pose['link_deg'][1], 91.2618, places=2)

    def test_move_angle_target_is_admitted_when_only_virtual_exceeds_the_limit(self):
        live = self.open_live()
        # B=175° 在当前基准下 virtual≈-2793、raw≈-1098：位置帧发的是 raw，合法。
        desired_b = shape_plan.count_from_angle(175.0, 'B')
        self.assertLess(desired_b, -1716, '该用例前提：virtual 目标在边界外')
        self.assertGreater(desired_b - self.OFFSET[1], -1716, 'raw 目标仍在位置模式范围内')
        result = live.service.dispatch('move_angle', {'angle_a': 175.0, 'angle_b': 175.0})
        self.assertTrue(result['accepted'])
        self.assertGreater(result['groups'], 0)
        self.assertLessEqual(max(abs(pair[1] - self.OFFSET[1])
                                 for pair in live.position_path.targets), 1716)

    def test_kinematics_for_offset_keeps_the_same_physical_angles(self):
        base = shape_plan.KINEMATICS
        same = shape_plan.kinematics_for_offset((0, 0))
        self.assertEqual(same.zeros, base.zeros, 'offset=0 必须是同一把尺子')
        shifted = shape_plan.kinematics_for_offset(self.OFFSET)
        for virtual in (self.LAST, (0, 0), (-300, -1200), (500, -1200)):
            raw = (virtual[0] - self.OFFSET[0], virtual[1] - self.OFFSET[1])
            angles = shifted.counts_to_angles(raw)
            expected = base.counts_to_angles(virtual)
            self.assertAlmostEqual(angles[0], expected[0], places=9)
            self.assertAlmostEqual(angles[1], expected[1], places=9)


if __name__ == '__main__':
    unittest.main()