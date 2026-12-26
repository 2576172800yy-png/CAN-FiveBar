"""编码器基准失效检测（b32-c05）。

从站掉电/复位后增量编码器从 0 重新起算，而机械臂并没有动；``calib-base.json`` 里记的
绝对计数锚点就失效了：同一个 counts 对应另一个物理姿态，于是「恢复默认姿态」会把臂送到
别的位形，图形跨度、每轴段长这些基于「计数↔物理」的结论也全部不成立。

本模块只做判定，不发帧、不写盘、不改映射。判据（任一成立即 ``base_stale``）：

① ``reset``：0x201 静默 ≥ ``RESET_GAP`` 后的第一帧两轴都落在零点带 ``ZERO_BAND`` 内，
   而基准锚点至少一轴离零位超过该带。这是「从站重启、计数器归零」唯一可观测的物理签名。
   0x202 没有上电/复位标志位（``01_唤醒心跳协议``：现有布局不增字段），所以不伪造该判据。
② ``enc_jump``：相邻两帧 0x201 之间单轴跳变 > ``JUMP_COUNTS`` 且间隔 < ``JUMP_WINDOW``。
   电机满速约 370 counts/s，0.5 s 最多 185 counts；>600 只可能是计数基准跳了。
   不复刻卡片里「两轴同向」的条件：真实复位 ``(a, b) → (0, 0)`` 的差值符号由 ``a/b``
   的符号决定，常常一正一负，加上「同向」反而会漏报。
③ ``startup``：服务启动后第一帧与基准锚点差 > ``STARTUP_DELTA``（1716＝一个整圈）。
   机械臂断电期间不可能转满一整圈，差这么多只可能是计数基准变了。

三条判据都只在「有基准」时生效（``anchor`` 为空说明还在出厂标定，谈不上基准失效）。
正常运动、点动、图形执行期间单帧位移最多 200 counts（``POSITION_MAX_DELTA``），
间隔 0.1 s，既不满足 ② 的跳变量也不满足 ① 的零点带，所以不会误报。

Python 3.5 兼容（板端同族解释器）：不用 f-string、dataclass、async/await。
"""

RESET_GAP = 1.0
ZERO_BAND = 8
JUMP_COUNTS = 600
JUMP_WINDOW = 0.5
STARTUP_DELTA = 1716

REASON_RESET = 'reset'
REASON_JUMP = 'enc_jump'
REASON_STARTUP = 'startup'


def _pair(values):
    if not isinstance(values, (list, tuple)) or len(values) != 2:
        raise ValueError('counts must be a pair')
    first, second = values
    if isinstance(first, bool) or isinstance(second, bool):
        raise ValueError('counts must be integers')
    if not isinstance(first, int) or not isinstance(second, int):
        raise ValueError('counts must be integers')
    return first, second


class BaseGuard(object):
    """基准失效状态机：``attach`` 建立/清除锚点，``sample`` 每帧 0x201 判定一次。"""

    def __init__(self, reset_gap=RESET_GAP, zero_band=ZERO_BAND,
                 jump_counts=JUMP_COUNTS, jump_window=JUMP_WINDOW,
                 startup_delta=STARTUP_DELTA):
        for name, value in (('reset_gap', reset_gap), ('jump_window', jump_window), ('zero_band', zero_band),
                            ('jump_counts', jump_counts), ('startup_delta', startup_delta)):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or value <= 0:
                raise ValueError('%s must be positive' % name)
        self.reset_gap = float(reset_gap)
        self.zero_band = int(zero_band)
        self.jump_counts = int(jump_counts)
        self.jump_window = float(jump_window)
        self.startup_delta = int(startup_delta)
        self.anchor = None      # (counts_a, counts_b)
        self.set_at = None      # 锚点写入时刻（ISO 由调用方拼）
        self.last = None        # (counts, stamp) 上一帧
        self.stale = None       # dict(reason, detail, at) 或 None

    # ---- 锚点 ----------------------------------------------------------
    def attach(self, counts, at=None):
        """建立锚点（加载基准 / set_base 成功）：清失效状态与上一帧。"""
        self.anchor = None if counts is None else _pair(counts)
        self.set_at = at
        self.last = None
        self.stale = None
        return self.stale

    def detach(self):
        """回到出厂标定（无基准）时停用检测。"""
        return self.attach(None)

    def active(self):
        return self.anchor is not None

    def clear(self, counts, at=None):
        """set_base 成功：重新锚定并清失效标志，返回被清掉的旧判据名。"""
        previous = self.stale['reason'] if self.stale else None
        self.attach(counts, at)
        return previous

    # ---- 判定 ----------------------------------------------------------
    def sample(self, counts, stamp):
        """吃一帧 0x201；返回当前失效字典或 None。已失效时只更新 ``last``。"""
        counts = _pair(counts)
        stamp = float(stamp)
        if self.anchor is None:
            self.last = None
            return None
        last = self.last
        self.last = (counts, stamp)
        if self.stale is not None:
            return self.stale
        if last is None:
            self._check_first(counts, stamp)
            return self.stale
        self._check_jump(counts, stamp, last)
        return self.stale

    def _check_first(self, counts, stamp):
        """启动/锚点后的第一帧：先看复位签名，再看整圈漂移。"""
        anchor = self.anchor
        in_zero = all(abs(value) <= self.zero_band for value in counts)
        anchor_far = any(abs(value) > self.zero_band for value in anchor)
        if in_zero and anchor_far:
            self._flag(REASON_RESET, 'enc=(%d,%d) 首帧落在零点带，锚点 A=%d/B=%d' % (
                counts[0], counts[1], anchor[0], anchor[1]), stamp)
            return
        deltas = (counts[0] - anchor[0], counts[1] - anchor[1])
        if max(abs(value) for value in deltas) > self.startup_delta:
            self._flag(REASON_STARTUP, 'A=%+d/B=%+d vs 锚点 A=%d/B=%d（超过 %d counts）' % (
                deltas[0], deltas[1], anchor[0], anchor[1], self.startup_delta), stamp)

    def _check_jump(self, counts, stamp, last):
        previous, previous_at = last
        gap = stamp - previous_at
        deltas = (counts[0] - previous[0], counts[1] - previous[1])
        peak = max(abs(value) for value in deltas)
        if gap >= self.reset_gap:
            # 静默一段后读数还是零点 ⇒ 复位；否则交给 ② 的跳变量判。
            in_zero = all(abs(value) <= self.zero_band for value in counts)
            anchor_far = any(abs(value) > self.zero_band for value in self.anchor)
            if in_zero and anchor_far:
                self._flag(REASON_RESET, 'enc=(%d,%d) 静默 %.2f s 后归零，锚点 A=%d/B=%d' % (
                    counts[0], counts[1], gap, self.anchor[0], self.anchor[1]), stamp)
                return
        if peak > self.jump_counts and 0 < gap < self.jump_window:
            self._flag(REASON_JUMP, 'A=%+d/B=%+d in %.2f s（锚点 A=%d/B=%d）' % (
                deltas[0], deltas[1], gap, self.anchor[0], self.anchor[1]), stamp)

    def _flag(self, reason, detail, stamp):
        self.stale = dict(reason=reason, detail=detail, at=stamp)

    # ---- 输出 ----------------------------------------------------------
    def describe(self):
        """给 status 与日志的结构：判据名 + 数值 + 锚点 + 最近一帧。"""
        stale = self.stale
        return dict(stale=stale is not None,
                    reason=None if stale is None else stale['reason'],
                    detail=None if stale is None else stale['detail'],
                    anchor=None if self.anchor is None else [self.anchor[0], self.anchor[1]],
                    last=None if self.last is None else [self.last[0][0], self.last[0][1]],
                    set_at=self.set_at)

    def message(self):
        """失效时的中文文案（与 UI 错误码同一句）。"""
        return '编码器基准已失效，请先标定零点'