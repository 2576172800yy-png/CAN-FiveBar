"""图形轨迹规划：把 UI 的「画直线／画矩形」换算成绝对 counts 计划点。

几何常量与 b28-c03 实测脚本一致——基座 8 cm、上臂 4 cm、前臂 7 cm、
3432 counts/rev。分支按叉积侧别判（b31-c05）：FK 固定取「两肘连线」的装配侧，
IK 在两组合法肘解里取与当前位形最接近的一组，计划沿同一装配模式连续。

**零点与符号 = 2026-11-20 实机标定**（b31-c01）：由一次尺量姿态
（d=8.0、rA=rB=10.0、A 计数 73、B 计数 301 → 末端 (0, 9.1652) cm，
upper 分支真实角 A=99.545°/B=80.455°）与一次点按方向实测共同定出：
A 轴点按使计数 73→−30 时姿态图方向与实物一致（sign_a=−1 成立）；
B 轴同向点按使计数 301→477 时姿态图方向与实物相反（sign_b 由 +1 改为 −1）。
标定后同一姿态复算仍为 99.545°/80.455°，点按后姿态为 110.349°/61.994°。
标定前 C-93/C-95 的毫米级图形精度口径不适用于本组参数。
"""
import math
import os

from .kinematics import Kinematics


def _env_float(name, default):
    raw = os.environ.get(name)
    if raw is None or raw == '':
        return default
    try:
        return float(raw)
    except ValueError:
        return default


def _env_int(name, default):
    try:
        return int(_env_float(name, default))
    except (TypeError, ValueError):
        return default


# 现场调参可用环境变量覆盖（CALIB_*）；不带变量时用下面这组实机标定值。
GEOMETRY = dict(spacing=_env_float('CALIB_SPACING', 8.0),
                upper=_env_float('CALIB_UPPER', 4.0),
                fore=_env_float('CALIB_FORE', 7.0),
                zero_a=_env_float('CALIB_ZERO_A', 174.544761730),
                zero_b=_env_float('CALIB_ZERO_B', 147.483210298),
                sign_a=_env_int('CALIB_SIGN_A', -1),
                sign_b=_env_int('CALIB_SIGN_B', -1),
                origin_counts=(_env_int('CALIB_ORIGIN_A', -642), _env_int('CALIB_ORIGIN_B', -338)),
                counts_per_rev=_env_int('CALIB_CPR', 3432))
# 姿态图正算分支（末端取两肘圆的哪个交点）与图形规划反解分支，也可现场覆盖
FK_BRANCH = os.environ.get('CALIB_FK_BRANCH', 'upper')
IK_BRANCH = os.environ.get('CALIB_IK_BRANCH', 'lower')
KINEMATICS = Kinematics(**GEOMETRY)

DEFAULT_LINE_CM = 3.0
DEFAULT_RECT_CM = (2.5, 1.5)
# b28 实测切法：矩形每条边 3 段（24 帧）、3 cm 直线 3 段（6 帧）。
EDGE_SEGMENTS = 3
# plan-rect.py 的方向定义：right = -x（counts 减小），up = +y。
DIRECTIONS = {'right': (-1.0, 0.0), 'left': (1.0, 0.0), 'up': (0.0, 1.0), 'down': (0.0, -1.0)}
# 方向回退的固定顺序（b31-c03）：先按请求方向试，不可达再按 right→left→up→down。
DIRECTION_ORDER = ('right', 'left', 'up', 'down')
UNREACHABLE_MESSAGE = '当前姿态画不出该图形，先点「恢复默认姿态」再试'
UNREACHABLE_ALL_MESSAGE = ('当前姿态画不出该图形（已尝试 right/left/up/down），'
                           '请先点「恢复默认姿态」再试')


def direction_order(requested):
    """先请求方向、再其余方向（固定 right→left→up→down 顺序，去重）。"""
    return [requested] + [item for item in DIRECTION_ORDER if item != requested]


class ShapeError(Exception):
    def __init__(self, code, message):
        self.code, self.message = code, message


def _count_pair(value):
    try:
        values = tuple(value)
    except TypeError:
        raise ValueError('counts must be a pair of integers')
    if len(values) != 2 or any(isinstance(v, bool) or not isinstance(v, int) for v in values):
        raise ValueError('counts must be a pair of integers')
    return values


def axis_index(axis):
    """'A'/'B' → KINEMATICS 里的轴序号；角度坐标系的单一来源就是它。"""
    if axis == 'A':
        return 0
    if axis == 'B':
        return 1
    raise ValueError('axis must be A or B')


def count_from_angle(deg, axis):
    """单轴角度 → 绝对计数，与 ``status.pose`` 的显示走同一套标定参数。

    这是 ``MotionConfig.deg_to_counts`` 的唯一实现（b31-c03）：用 KINEMATICS 的
    零点/符号/每圈计数，不再另外维护一份 counts_per_rev/direction/zero_offset。
    不做整圈补偿（输入是操作员想表达的连续角度），越界由调用方检查 limit_counts。
    """
    return KINEMATICS._count_from_angle(float(deg), axis_index(axis))


def angle_from_count(count, axis):
    """绝对计数 → 单轴角度（``counts_to_angles`` 的单轴展开，含限位外的值）。"""
    index = axis_index(axis)
    return (KINEMATICS.zeros[index] +
            (count - KINEMATICS.origin_counts[index]) * 360.0 /
            KINEMATICS.counts_per_rev / KINEMATICS.signs[index])


def kinematics_for_offset(offset):
    """返回一套把「回读坐标」从 virtual 换到 raw 的 Kinematics 副本（C-139）。

    续接偏移只做一次加性平移（``virtual = raw + offset``，见 ``enc_continuity``），
    而固件位置模式的 ``±COUNT_LIMIT`` 是对 **raw** 计数说的；base 的零点又是按
    virtual 计数锚定的。直接拿 virtual 计数去套 ±1716，会把「raw 还在范围内、
    virtual 已越界」的合法位形判成出界，IK 于是取 ±360 等价解，规划点跳到整圈
    另一侧——板端默认姿态 virtual B=−1705 离边界只差 11 counts，直线/矩形全部
    报「目标过远」就是这条链。副本只平移 zeros：``zero_raw = zero_virtual +
    offset*k/sign``，其余几何（origin/sign/cpr）不变，所以同一物理姿态算出的
    角度逐位相同。
    """
    pair = _count_pair(offset)
    k = 360.0 / KINEMATICS.counts_per_rev
    zeros = tuple(zero + off * k / sign
                  for zero, off, sign in zip(KINEMATICS.zeros, pair, KINEMATICS.signs))
    return Kinematics(spacing=KINEMATICS.spacing,
                      upper=KINEMATICS.upper,
                      fore=KINEMATICS.fore,
                      zero_a=zeros[0],
                      zero_b=zeros[1],
                      sign_a=int(KINEMATICS.signs[0]),
                      sign_b=int(KINEMATICS.signs[1]),
                      origin_counts=KINEMATICS.origin_counts,
                      counts_per_rev=int(KINEMATICS.counts_per_rev))


def tip_cm(counts, near=None, kinematics=None):
    """当前 counts -> 末端 cm（FK upper 分支）；不可解返回 None。

    ``near`` 给参考末端时取离它最近的交点（b31-c05）：末端也有两个电路，折拢位形
    附近两条都合法，按「上一帧/上一计划点的末端」跟踪才连续；不给 ``near`` 时用
    装配侧别 ``fk_side`` 直接判。``kinematics`` 缺省用模块级 KINEMATICS；传
    ``kinematics_for_offset(offset)`` 时 ``counts`` 必须是 raw 计数（C-139）。
    """
    kin = KINEMATICS if kinematics is None else kinematics
    try:
        angles = kin.counts_to_angles(_count_pair(counts))
    except (ValueError, TypeError):
        return None
    try:
        return kin.forward(angles, 'upper', near=near)
    except ValueError:
        return None


def counts_at(point, near=None, kinematics=None):
    """末端 cm -> 绝对 counts（IK）；不可达/超限抛 ShapeError。

    b31-c05：分支不再按「肘部 y 大小」选。同一物理装配在不同末端位置下两解的 y
    相对大小会互换（C-100），按 y 选解会在位形之间翻转并取到镜像解；现在按叉积
    侧别判分支：``upper`` = 肘落在「基座→末端连线」的 ``ik_sides`` 两侧（A 轴 +、
    B 轴 −），``lower`` = 相反两侧，侧别只由装配决定，与末端位置无关。

    两组分支在数学上都能到达同一个末端点，但只有一组与机器人当前装配模式一致。
    ``near`` 给出参考 counts（当前位形或上一个计划点）时取关节空间最接近的一组，
    让整条计划沿同一模式连续；不给 ``near`` 时用 ``IK_BRANCH``（默认 lower）。

    IK 返回 −180..180 的角度，标定窗口不以 0 为中心时物理同一姿态可能差整圈，
    因此按轴取 ±360 的等价角（角度周期 360°，末端位置不变），见
    ``Kinematics.angles_to_counts_fitting``。
    """
    branches = ('upper', 'lower') if near is not None else (IK_BRANCH,)
    kin = KINEMATICS if kinematics is None else kinematics
    results = []
    failure = None
    for branch in branches:
        try:
            angles = kin.inverse(point, branch)
        except ValueError:
            failure = failure or ShapeError('E_UNREACHABLE', UNREACHABLE_MESSAGE)
            continue
        try:
            results.append(kin.angles_to_counts_fitting(angles))
        except ValueError:
            failure = ShapeError('E_LIMIT', '目标计数超出 ±1716，请恢复默认姿态或缩小图形')
    if not results:
        raise failure or ShapeError('E_UNREACHABLE', UNREACHABLE_MESSAGE)
    if len(results) == 1 or near is None:
        return results[0]
    reference = _count_pair(near)
    return min(results, key=lambda counts: max(abs(counts[0] - reference[0]),
                                               abs(counts[1] - reference[1])))


def _vertices(shape, size_cm, direction, tip):
    if shape == 'line':
        length = max(abs(size_cm[0]), abs(size_cm[1]))
        dx, dy = DIRECTIONS[direction]
        return [tip, (tip[0] + dx * length, tip[1] + dy * length)]
    width, height = size_cm
    return [tip,
            (tip[0] - width, tip[1]),
            (tip[0] - width, tip[1] + height),
            (tip[0], tip[1] + height),
            tip]


def plan_shape(shape, size_cm, direction, current_counts, kinematics=None):
    """返回绝对 counts 计划点列表（不含起点），每条边 EDGE_SEGMENTS 段。

    rect 从当前末端出发：右 w、上 h、左 w、下 h 回到起点（闭合）。
    每个目标点以上一个计划点（首段用当前位形）为 IK 参考，保证整条计划落在与
    当前位形相同的装配模式里（b31-c05），不会中途切到镜像解。

    ``current_counts`` 与返回点必须与 ``kinematics`` 同一坐标：缺省（None）用
    模块级 virtual 坐标；传 ``kinematics_for_offset(offset)`` 并给 raw 计数时，
    计划点也是 raw（C-139，固件 ±1716 只对 raw 成立）。
    """
    kin = KINEMATICS if kinematics is None else kinematics
    current = _count_pair(current_counts)
    tip = tip_cm(current, kinematics=kin)
    if tip is None:
        raise ShapeError('E_UNREACHABLE', UNREACHABLE_MESSAGE)
    vertices = _vertices(shape, size_cm, direction, tip)
    targets = []
    reference = current
    for a, b in zip(vertices, vertices[1:]):
        for step in range(1, EDGE_SEGMENTS + 1):
            fraction = step / float(EDGE_SEGMENTS)
            point = (a[0] + (b[0] - a[0]) * fraction, a[1] + (b[1] - a[1]) * fraction)
            counts = counts_at(point, near=reference, kinematics=kin)
            targets.append(counts)
            reference = counts
    return targets