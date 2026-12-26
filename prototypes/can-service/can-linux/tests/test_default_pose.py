"""b32-c04：默认姿态改为「上臂外张 30°」的对称姿势（counts (-122,496)）。

旧落点 (1150,-800) 由 A=-13.43°/B=195.94° 反算，两肘只差 0.31 cm：外观聚拢、左右
不对称，首段转动有互撞风险（C-107）。新落点取 A=120°/B=60°，两根上臂各向外张 30°、
两根前臂向中间上方收拢：末端落在正中线 (0.00, 7.07) cm、肘距 12.00 cm。

本文件把卡片的四条验收固定成回归：

1. counts 与参考角自洽（两位小数参考角 vs 标定反算值 <0.01°，回算仍是同一 counts）；
2. home 从现场起点 (858,-529) 与另外三个参考起点都 ≤9 组、每段单轴 ≤160、前伸后
   单帧指令 ≤200（不得触发 E_DELTA/position_step_limit）；
3. 新姿态下 3 cm 直线四向与 2.5x1.5 矩形都可规划，且过得了位形条件门禁；
4. verify_home 的 ±25 死区语义未动。

全部是离线模型，不接 CAN、不发帧。
"""
import math
import unittest

from canlink import proposal, shape_plan, ui_service
from canlink.motion_api import MotionAPI, MotionConfig

NEW = (-122, 496)
FIELD_START = (858, -529)
STARTS = (FIELD_START, (0, 0), (-199, 440), (73, 301))


def elbow_gap(counts):
    """两肘（上臂末端）之间的直线距离，cm。"""
    geometry = shape_plan.GEOMETRY
    angles = shape_plan.KINEMATICS.counts_to_angles(counts)
    elbows = [(base + geometry['upper'] * math.cos(math.radians(angle)),
               geometry['upper'] * math.sin(math.radians(angle)))
              for angle, base in zip(angles, (-geometry['spacing'] / 2.0, geometry['spacing'] / 2.0))]
    return math.hypot(elbows[0][0] - elbows[1][0], elbows[0][1] - elbows[1][1])


def legs(start, points):
    pairs = [tuple(start)] + [tuple(point) for point in points]
    return [(abs(b[0] - a[0]), abs(b[1] - a[1])) for a, b in zip(pairs, pairs[1:])]


def lead_commands(start, points):
    pairs = [tuple(start)] + [tuple(point) for point in points]
    return [tuple(ui_service._lead_delta(axis, abs(b[index] - a[index]), b[index] > a[index])
                  for index, axis in enumerate('AB'))
            for a, b in zip(pairs, pairs[1:])]


class DefaultPoseTests(unittest.TestCase):
    def test_counts_and_reference_angle_are_consistent(self):
        config = MotionConfig()
        self.assertEqual(config.default_pose_counts, NEW)
        for axis, count in zip('AB', NEW):
            exact = shape_plan.angle_from_count(count, axis)
            reference = config.default_pose_deg['AB'.index(axis)]
            self.assertLess(abs(exact - reference), .01, '参考角与反算角误差须 <0.01°')
            self.assertEqual(shape_plan.count_from_angle(reference, axis), count,
                             '参考角回算必须仍是同一个 counts')

    def test_the_pose_is_symmetric_with_a_twelve_centimetre_elbow_gap(self):
        tip = shape_plan.tip_cm(NEW)
        self.assertAlmostEqual(tip[0], 0.0, delta=1e-6, msg='末端应落在正中线')
        self.assertAlmostEqual(tip[1], 7.0697, delta=0.001)
        self.assertAlmostEqual(elbow_gap(NEW), 12.0, delta=0.001)
        # 旧落点的问题就是这个 0.31 cm 的肘距（C-107 的现象）
        self.assertLess(elbow_gap((1150, -800)), .5)
        self.assertLess(elbow_gap(FIELD_START), .5)
        # 「两上臂竖直」的候选肘距 8 cm，但末端顶到 9.74 cm、站在可达范围顶边
        self.assertAlmostEqual(elbow_gap((164, 210)), 8.0, delta=0.001)

    def test_home_plan_stays_inside_groups_legs_and_frame_limits(self):
        for start in STARTS:
            with self.subTest(start=start):
                targets = ui_service._segment_targets(start, NEW)
                self.assertTrue(targets)
                self.assertEqual(targets[-1], list(NEW), '末点必须精确等于 default_pose_counts')
                self.assertLessEqual(len(targets), 9, '组数必须 ≤9')
                worst_leg = max(max(leg) for leg in legs(start, targets))
                self.assertLessEqual(worst_leg, ui_service.POSITION_ANGLE_LEG)
                worst_lead = max(max(pair) for pair in lead_commands(start, targets))
                self.assertLessEqual(worst_lead, ui_service.POSITION_MAX_DELTA,
                                     '前伸补偿后单帧指令必须 ≤200，否则会被 E_DELTA 拒')
        # 现场起点 (858,-529) 过去是 7 组、单段最大 147、最大单帧指令 173
        field_targets = ui_service._segment_targets(FIELD_START, NEW)
        self.assertEqual(len(field_targets), 7)
        self.assertEqual(max(max(leg) for leg in legs(FIELD_START, field_targets)), 147)
        self.assertEqual(max(max(pair) for pair in
                             lead_commands(FIELD_START, field_targets)), 173)

    def test_line_and_rect_are_plannable_in_every_direction(self):
        expected_spans = {'right': (320, 388), 'left': (388, 320),
                          'up': (367, 367), 'down': (153, 153)}
        for direction, spans in expected_spans.items():
            with self.subTest(direction=direction):
                raw = shape_plan.plan_shape('line', (3.0, 3.0), direction, NEW)
                points = ui_service._densify_targets(NEW, raw, ui_service.POSITION_SHAPE_STEP)
                self.assertEqual(ui_service._plan_spans(NEW, points), spans)
                self.assertLessEqual(max(spans), ui_service.POSITION_SHAPE_MAX_SPAN,
                                     '不得被位形条件门禁拒成 E_DELTA')
                for leg in legs(NEW, points):
                    self.assertGreaterEqual(max(leg), 1)
                    self.assertLessEqual(max(leg), ui_service.POSITION_SHAPE_STEP)
        rect = shape_plan.plan_shape('rect', (2.5, 1.5), 'right', NEW)
        rect_points = ui_service._densify_targets(NEW, rect, ui_service.POSITION_SHAPE_STEP)
        self.assertEqual(ui_service._plan_spans(NEW, rect_points), (399, 487))
        self.assertEqual(tuple(rect_points[-1]), NEW, '矩形必须闭合回起点')

    def test_verify_home_keeps_the_twenty_five_count_deadband(self):
        api = MotionAPI()
        self.assertEqual(api.config.deadband_counts, 25)
        self.assertTrue(api.verify_home(proposal.position_telemetry(-97, 496))['within_deadband'],
                        'A 轴差 25 counts 仍在死区边界内')
        rejected = api.verify_home(proposal.position_telemetry(-96, 496))
        self.assertFalse(rejected['within_deadband'], 'A 轴差 26 counts 必须判不在死区')
        self.assertEqual(rejected['error_a'], -26)
        self.assertEqual(api.verify_home(proposal.position_telemetry(-122, 521))['error_b'], -25)


if __name__ == '__main__':
    unittest.main()