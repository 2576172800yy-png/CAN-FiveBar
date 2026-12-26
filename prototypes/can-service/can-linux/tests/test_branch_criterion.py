# -*- coding: utf-8 -*-
"""b31-c05：分支判据（叉积侧别）与计划连续性的回归。

C-100 的根因：旧实现按「肘部 y 大小」选 IK 分支，同一装配在不同末端位置下两解的
y 相对大小会互换，于是同一个物理装配在网格上会翻转分支、规划取到镜像解。
这里把四条性质钉死：
1. IK 侧别只由装配决定，不随末端位置变化（叉积判据）；
2. IK 永不返回「两肘同侧」的镜像模式（那要穿过奇异位形才到得了）；
3. 5 个已实机确认位形的 FK 输出逐位不变，IK 回代能原样回到该位形；
4. 计划沿装配模式连续：3 cm 直线每段约 1 cm，矩形闭合。
"""
import math
import sys
import unittest

sys.path.insert(0, __file__.rsplit('tests', 1)[0])

from canlink import shape_plan
from canlink.kinematics import circle_intersections

KINEMATICS = shape_plan.KINEMATICS
BASES = ((-KINEMATICS.spacing / 2, 0), (KINEMATICS.spacing / 2, 0))
CONFIRMED = [
    # 2026-11-20 实机确认位形的末端（cm，报告口径 5 位小数）；与旧实现的 1e-9 逐位一致性
    # 见 evidence/calib-base-20261120-001/service5/branch-check.txt 的【1】表。
    ((-199, 440), -0.56141, 6.90721),
    ((73, 301), -0.00000, 9.16515),
    ((1303, -1141), 3.93901, 3.42964),
    ((-220, 449), -0.60127, 6.68240),
    ((479, 1376), 5.09026, 4.47682),
]
REACHABLE = ((-1600, -900), (-1400, 1050), (-600, 400), (-199, 440), (-220, 449),
             (73, 301), (600, -400), (1000, -700), (1303, -1141), (479, 1376))


def cross(origin, along, point):
    return ((along[0] - origin[0]) * (point[1] - origin[1]) -
            (along[1] - origin[1]) * (point[0] - origin[0]))


def side(value):
    if value > 1e-12:
        return 1
    if value < -1e-12:
        return -1
    return 0


def knees(angles):
    return ((-KINEMATICS.spacing / 2 + KINEMATICS.upper * math.cos(math.radians(angles[0])),
             KINEMATICS.upper * math.sin(math.radians(angles[0]))),
            (KINEMATICS.spacing / 2 + KINEMATICS.upper * math.cos(math.radians(angles[1])),
             KINEMATICS.upper * math.sin(math.radians(angles[1]))))


def elbow_sides(point, branch):
    """某一 IK 分支选到的肘在「基座→末端」连线两侧的符号（A, B）。"""
    sides = []
    for index, base in enumerate(BASES):
        want = KINEMATICS.ik_sides[index] if branch == 'upper' else -KINEMATICS.ik_sides[index]
        chosen = [elbow for elbow in circle_intersections(base, KINEMATICS.upper, point, KINEMATICS.fore)
                  if side(cross(base, point, elbow)) == want]
        sides.append(side(cross(base, point, chosen[0])))
    return tuple(sides)


def physical_sides(point, angles):
    """由真实关节角得到的肘侧别。"""
    return tuple(side(cross(base, point, elbow))
                 for base, elbow in zip(BASES, knees(angles)))


class BranchCriterionTests(unittest.TestCase):
    def test_cross_product_sides_do_not_depend_on_the_tip_position(self):
        # 同一条装配分支在整片工作区里的侧别组合固定：(upper) = (+1, -1)，(lower) = (-1, +1)。
        for counts in REACHABLE:
            tip = shape_plan.tip_cm(counts)
            self.assertIsNotNone(tip, counts)
            self.assertEqual(elbow_sides(tip, 'upper'), tuple(KINEMATICS.ik_sides), counts)
            self.assertEqual(elbow_sides(tip, 'lower'), tuple(-s for s in KINEMATICS.ik_sides), counts)

    def test_inverse_never_returns_the_mirror_assembly_mode(self):
        # 两肘同侧（A、B 同号）属于要穿过奇异位形才能到达的镜像模式，IK 两个分支都不得返回它。
        for counts in REACHABLE:
            tip = shape_plan.tip_cm(counts)
            for branch in ('upper', 'lower'):
                sides = elbow_sides(tip, branch)
                self.assertEqual(sides[0], -sides[1], (counts, branch, sides))

    def test_forward_tip_side_is_fixed_by_the_assembly(self):
        # FK upper 的末端恒在「两肘连线」的 fk_side 侧（旧实现在 y 相对大小互换处会翻到镜像点）。
        for counts in REACHABLE:
            angles = KINEMATICS.counts_to_angles(counts)
            ea, eb = knees(angles)
            tip = KINEMATICS.forward(angles, 'upper')
            self.assertEqual(side(cross(ea, eb, tip)), KINEMATICS.fk_side, counts)
            self.assertEqual(side(cross(ea, eb, KINEMATICS.forward(angles, 'lower'))),
                             -KINEMATICS.fk_side, counts)

    def test_forward_near_keeps_the_nearer_intersection(self):
        # 折拢位形附近两个交点相距十几厘米；给参考末端时取更近的那个，末端才连续。
        first = shape_plan.tip_cm((1050, -700))
        second = shape_plan.tip_cm((1100, -700))
        self.assertGreater(max(abs(second[0] - first[0]), abs(second[1] - first[1])), 5.0,
                           '这组位形下记忆less 判据会跳到另一个交点')
        tracked = shape_plan.tip_cm((1100, -700), near=first)
        self.assertLess(max(abs(tracked[0] - first[0]), abs(tracked[1] - first[1])),
                        max(abs(second[0] - first[0]), abs(second[1] - first[1])))
        self.assertEqual(KINEMATICS.forward(KINEMATICS.counts_to_angles((1100, -700)), 'upper',
                                            near=first), tracked)

    def test_confirmed_poses_keep_their_forward_and_round_trip(self):
        for counts, expected_x, expected_y in CONFIRMED:
            tip = shape_plan.tip_cm(counts)
            self.assertLessEqual(abs(tip[0] - expected_x), 1e-5, counts)
            self.assertLessEqual(abs(tip[1] - expected_y), 1e-5, counts)
            back_counts = shape_plan.counts_at(tip, near=counts)
            self.assertEqual(tuple(back_counts), tuple(counts), counts)
            back_tip = shape_plan.tip_cm(back_counts)
            self.assertLessEqual(abs(back_tip[0] - tip[0]), 1e-6, counts)
            self.assertLessEqual(abs(back_tip[1] - tip[1]), 1e-6, counts)

    def test_grid_poses_round_trip_to_the_same_counts(self):
        # 网格（每轴 100 counts、|c| ≤ 1200）内，规划回代必须原样回到该格点；镜像模式格点跳过。
        step, limit = 100, 1200
        checked = 0
        for a in range(-limit, limit + 1, step):
            for b in range(-limit, limit + 1, step):
                tip = shape_plan.tip_cm((a, b))
                if tip is None:
                    continue
                angles = KINEMATICS.counts_to_angles((a, b))
                if len(set(physical_sides(tip, angles))) == 1:
                    continue                              # 镜像模式，实机到不了
                checked += 1
                self.assertEqual(tuple(shape_plan.counts_at(tip, near=(a, b))), (a, b))
        self.assertGreater(checked, 150)

    def test_line_plan_moves_one_centimetre_per_segment(self):
        start = (-220, 449)
        for direction, axis, delta in (('right', 0, -1.0), ('left', 0, 1.0),
                                       ('up', 1, 1.0), ('down', 1, -1.0)):
            targets = shape_plan.plan_shape('line', [3.0, 0.0], direction, start)
            tips = [shape_plan.tip_cm(start)] + [shape_plan.tip_cm(counts) for counts in targets]
            for index in range(1, len(tips)):
                moved = tips[index][axis] - tips[index - 1][axis]
                self.assertLessEqual(abs(moved - delta), 0.05,
                                     '%s 第 %d 段末端位移 %.4f' % (direction, index, moved))
            legs = [max(abs(a[0] - b[0]), abs(a[1] - b[1]))
                    for a, b in zip([start] + targets, targets)]
            self.assertGreaterEqual(min(legs), 1)
            self.assertLessEqual(max(legs), 200, '%s 单步 counts %d' % (direction, max(legs)))

    def test_rect_plan_is_closed_and_within_step(self):
        start = (-220, 449)
        targets = shape_plan.plan_shape('rect', [2.5, 1.5], 'right', start)
        self.assertEqual(len(targets), 12)
        tips = [shape_plan.tip_cm(start)] + [shape_plan.tip_cm(counts) for counts in targets]
        self.assertLessEqual(abs(tips[-1][0] - tips[0][0]), 0.05)
        self.assertLessEqual(abs(tips[-1][1] - tips[0][1]), 0.05)
        legs = [max(abs(a[0] - b[0]), abs(a[1] - b[1]))
                for a, b in zip([start] + targets, targets)]
        self.assertGreaterEqual(min(legs), 1)
        self.assertLessEqual(max(legs), 200)


if __name__ == '__main__':
    unittest.main()