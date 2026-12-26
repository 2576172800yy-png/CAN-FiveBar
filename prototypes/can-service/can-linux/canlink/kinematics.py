"""Offline five-bar geometry and count-path validation (centimetres/degrees)."""
import math

COUNT_LIMIT = 1716
MAX_STEP = 40
MAX_POINTS = 256


def _number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('expected a finite number')
    return value


def _pair(value):
    try:
        if len(value) != 2:
            raise ValueError('expected a pair')
        return (_number(value[0]), _number(value[1]))
    except (TypeError, KeyError, IndexError):
        raise ValueError('expected a pair')


def js_round(value):
    return int(math.floor(_number(value) + 0.5))


def circle_intersections(a, ra, b, rb):
    """Return the webpage's ordered intersections, or None when undefined."""
    ax, ay = _pair(a)
    bx, by = _pair(b)
    ra, rb = _number(ra), _number(rb)
    if ra <= 0 or rb <= 0:
        raise ValueError('radii must be positive')
    dx, dy = bx - ax, by - ay
    d = math.hypot(dx, dy)
    if d > ra + rb or d < abs(ra - rb) or d == 0:
        return None
    q = (ra * ra - rb * rb + d * d) / (2 * d)
    h = math.sqrt(max(0, ra * ra - q * q))
    x, y = ax + q * dx / d, ay + q * dy / d
    return [(x - h * dy / d, y + h * dx / d),
            (x + h * dy / d, y - h * dx / d)]


def _count_pair(value):
    a, b = _pair(value)
    if not isinstance(a, int) or not isinstance(b, int):
        raise ValueError('counts must be integers')
    return (a, b)


def clamp_counts(counts):
    """Explicitly clip an integer count pair; never used by path validation."""
    return tuple(max(-COUNT_LIMIT, min(COUNT_LIMIT, c)) for c in _count_pair(counts))


def validate_path(count_pairs, initial=None):
    """Validate the complete nonempty count path and optional starting counts."""
    previous = None
    if initial is not None:
        previous = _count_pair(initial)
        if any(abs(c) > COUNT_LIMIT for c in previous):
            raise ValueError('initial counts exceed limit')
    result = []
    for item in count_pairs:
        pair = _count_pair(item)
        if any(abs(c) > COUNT_LIMIT for c in pair):
            raise ValueError('counts exceed limit')
        if previous is not None and any(abs(a - b) > MAX_STEP for a, b in zip(pair, previous)):
            raise ValueError('count step exceeds limit')
        result.append(pair)
        if len(result) > MAX_POINTS:
            raise ValueError('path exceeds maximum point count')
        previous = pair
    if not result:
        raise ValueError('path is empty')
    return result


def _cross(origin, along, point):
    """以 origin→along 为基线，point 在基线的哪一侧：>0 逆时针侧，<0 顺时针侧，0 共线。"""
    return ((along[0] - origin[0]) * (point[1] - origin[1]) -
            (along[1] - origin[1]) * (point[0] - origin[0]))


def _side_sign(value):
    return 1 if value > 0 else (-1 if value < 0 else 0)


def _pick_by_side(choices, origin, along, side, high):
    """按叉积侧别选解；只有唯一解在指定侧时才用它。

    两解同侧或共线（切点、奇异位形）时退回旧的 y 排序，保持确定性且不改变
    旧行为在这些退化点上的输出。
    """
    sides = [_side_sign(_cross(origin, along, choice)) for choice in choices]
    matched = [choice for choice, candidate in zip(choices, sides) if candidate == side]
    if len(matched) == 1:
        return matched[0]
    return max(choices, key=lambda p: p[1]) if high else min(choices, key=lambda p: p[1])


class Kinematics(object):
    def __init__(self, spacing=8.0, upper=4.0, fore=7.0,
                 zero_a=-90.0, zero_b=-90.0, sign_a=1, sign_b=1,
                 origin_counts=(0, 0), counts_per_rev=3432,
                 fk_side=1, ik_sides=(1, -1)):
        self.spacing, self.upper, self.fore = map(_number, (spacing, upper, fore))
        if min(self.spacing, self.upper, self.fore) <= 0:
            raise ValueError('geometry must be positive')
        self.zeros = (_number(zero_a), _number(zero_b))
        self.signs = (_number(sign_a), _number(sign_b))
        if any(s not in (-1, 1) for s in self.signs):
            raise ValueError('sign must be +1 or -1')
        self.origin_counts = _count_pair(origin_counts)
        self.counts_per_rev = _number(counts_per_rev)
        if self.counts_per_rev <= 0:
            raise ValueError('counts per revolution must be positive')
        # 装配侧别（b31-c05，替代「按 y 大小选解」）：两位解总落在同一条基线的两侧，
        # 「哪一侧」由实机装配固定，而 y 的相对大小会随末端位置翻转。
        # fk_side：末端在「两肘连线」的哪一侧算 upper（正=逆时针侧）；
        # ik_sides：每个轴的肘在「基座→末端连线」的哪一侧算 upper（A 轴 +、B 轴 −，
        # 因为两基座在 x 轴两侧、装配镜像）。lower 一律取相反侧。
        self.fk_side = _number(fk_side)
        if self.fk_side not in (-1, 1):
            raise ValueError('fk_side must be +1 or -1')
        sides = _pair(ik_sides)
        if any(side not in (-1, 1) for side in sides):
            raise ValueError('ik_sides must be +1 or -1')
        self.ik_sides = sides

    def inverse(self, point, branch='upper'):
        """Return the two elbow angles, in degrees, without normalization.

        ``branch='upper'`` / ``'lower'`` 只决定「肘在基座→末端连线的哪一侧」：
        upper 取 ``ik_sides`` 指定的侧（A 轴 +、B 轴 −），lower 取相反侧（b31-c05）。
        侧别在同一台机器的任意姿态下都不变，因此跨位形不会翻转；b28/b31 已实机
        确认的位形与旧「按 y 大小」实现在 1e-9 内逐位一致。
        An unreachable or singular point raises ValueError.
        """
        point = _pair(point)
        if branch not in ('upper', 'lower'):
            raise ValueError("branch must be 'upper' or 'lower'")
        angles = []
        for index, base in enumerate(((-self.spacing / 2, 0), (self.spacing / 2, 0))):
            elbows = circle_intersections(base, self.upper, point, self.fore)
            if elbows is None:
                raise ValueError('point unreachable or inverse geometry singular')
            side = self.ik_sides[index] if branch == 'upper' else -self.ik_sides[index]
            elbow = _pick_by_side(elbows, base, point, side, branch == 'upper')
            angles.append(math.degrees(math.atan2(elbow[1] - base[1], elbow[0] - base[0])))
        return tuple(angles)

    def forward(self, angles, branch='upper', near=None):
        """Return selected distal-circle intersection: upper/lower or index 0/1.

        ``upper`` 取末端在「两肘连线」上 ``fk_side`` 侧的候选，``lower`` 取相反侧
        （b31-c05）；整数 0/1 仍是 ``circle_intersections`` 的原始顺序。
        A tangent has one physical solution; coincident circles and inaccessible
        configurations raise ValueError. Upper/lower ties retain webpage order.

        ``near`` 给参考末端（上一帧/上一个计划点的末端）时，取离它最近的交点为
        ``upper``、另一个为 ``lower``：末端也像肘解一样存在「两个电路」，跨位形
        跟踪才不会在折拢位形处跳到另一个。整数 0/1 不受 ``near`` 影响。
        """
        a, b = _pair(angles)
        ea = (-self.spacing / 2 + self.upper * math.cos(math.radians(a)),
              self.upper * math.sin(math.radians(a)))
        eb = (self.spacing / 2 + self.upper * math.cos(math.radians(b)),
              self.upper * math.sin(math.radians(b)))
        if math.hypot(eb[0] - ea[0], eb[1] - ea[1]) <= 1e-12 * max(self.spacing, self.upper, self.fore):
            raise ValueError('forward geometry singular: coincident elbows')
        choices = circle_intersections(ea, self.fore, eb, self.fore)
        if choices is None:
            raise ValueError('forward geometry unreachable or singular')
        if branch == 'upper' or branch == 'lower':
            if near is not None:
                reference = _pair(near)
                ordered = sorted(choices, key=lambda p: math.hypot(p[0] - reference[0],
                                                                   p[1] - reference[1]))
                return ordered[0] if branch == 'upper' else ordered[-1]
            side = self.fk_side if branch == 'upper' else -self.fk_side
            return _pick_by_side(choices, ea, eb, side, branch == 'upper')
        if type(branch) is int and branch in (0, 1):
            return choices[branch]
        raise ValueError('branch must be upper, lower, 0 or 1')

    def _count_from_angle(self, angle, index):
        """单轴角度 → 计数（与 angles_to_counts 同一算式，不检查限位）。"""
        return self.origin_counts[index] + js_round(
            (angle - self.zeros[index]) * self.counts_per_rev / 360 * self.signs[index])

    def angles_to_counts(self, angles):
        values = _pair(angles)
        counts = tuple(self._count_from_angle(angle, index)
                       for index, angle in enumerate(values))
        if any(abs(c) > COUNT_LIMIT for c in counts):
            raise ValueError('target counts exceed limit')
        return counts

    def angles_to_counts_fitting(self, angles):
        """Same mapping, but each axis may use the equivalent angle ±360°.

        IK returns atan2 angles in -180..180 while a calibration window need not be
        centred on 0 (b31 2026-11-20 实机标定），so a physically identical pose can
        need one whole turn added. Per axis, take the first equivalent angle whose
        count stays within ±COUNT_LIMIT; arrays still raise when none fits. The
        physical pose is unchanged because joint angles are 360°-periodic.
        """
        values = _pair(angles)
        counts = []
        for index, angle in enumerate(values):
            for turn in (0, -1, 1):
                count = self._count_from_angle(angle + 360.0 * turn, index)
                if abs(count) <= COUNT_LIMIT:
                    counts.append(count)
                    break
            else:
                raise ValueError('target counts exceed limit')
        return tuple(counts)

    def counts_to_angles(self, counts):
        counts = _count_pair(counts)
        if any(abs(c) > COUNT_LIMIT for c in counts):
            raise ValueError('counts exceed limit')
        return self.counts_to_angles_unchecked(counts)

    def counts_to_angles_unchecked(self, counts):
        """Counts -> angles without the ±COUNT_LIMIT guard.

        The linear calibration map is defined for every integer count; the ±1716
        guard only says "this reading is outside the position-mode range".  The
        service and the pose canvas need the angle anyway when an axis was jogged
        past the soft limit, otherwise the whole pose display disappears (C-131
        and the 2026-11-22 relapse).  Callers that must enforce the range keep
        using ``counts_to_angles``.
        """
        counts = _count_pair(counts)
        return tuple(zero + (count - origin) * 360.0 / self.counts_per_rev / sign
                     for count, origin, zero, sign in zip(counts, self.origin_counts, self.zeros, self.signs))

    def make_path(self, points):
        """Sample segments at <= 0.15 cm and prevalidate the whole path."""
        vertices = [_pair(p) for p in points]
        if len(vertices) < 2:
            raise ValueError('at least two vertices required')
        result = [self.angles_to_counts(self.inverse(vertices[0]))]
        for a, b in zip(vertices, vertices[1:]):
            steps = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.15)))
            if len(result) + steps > MAX_POINTS:
                raise ValueError('path exceeds maximum point count')
            for j in range(1, steps + 1):
                t = float(j) / steps
                p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
                result.append(self.angles_to_counts(self.inverse(p)))
        return validate_path(result)

