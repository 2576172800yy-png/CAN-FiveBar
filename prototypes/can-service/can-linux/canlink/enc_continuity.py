"""编码器坐标续接（b33-c02 起；b34-c01 加固续接判定）。

背景：从站掉电/复位后增量编码器从 0 重新起算，而机械臂物理姿态没变。服务若仍把
原始读数当绝对坐标，界面姿态会整体偏移一个常量；用户再点「标定零点」就会把错误
显示固化成基准，之后每次「恢复默认姿态」都往同一方向再偏一截。

本模块做两件事，都只维护一个**加性偏移** ``offset``：

    virtual_counts = raw_counts + offset        （回读入口，唯一换算）
    raw_target     = virtual_target - offset    （位置指令出口，唯一换算）

持久化：把最近一次「真实（virtual）计数」与当时的 ``offset`` 一起节流写到
``last-enc.json``（与 ``calib-base.json`` 同目录，原子写）。带 ``offset_a``/``offset_b``
两个可选字段；缺这两个字段的文件是 b33 现役格式，仍按旧差值判定处理，旧行为逐项一致。

启动判定（b34-c01，文件带 offset 时）：

① 真从站复位：首帧原始计数落在零点带 ``|raw| ≤ RESTORE_THRESHOLD``，且与持久化计数
   相差超过 ``RESTORE_THRESHOLD`` ⇒ ``offset = last - raw``，virtual 回到关机前坐标；
② 服务重启（从站没有复位）：其余情况一律沿用已存 offset，不再用差值猜。

旧判据「``|last − raw| > 50`` 就接回」会把「运动途中杀服务」丢掉的那段位移（持久化
最多落后 ``SAVE_INTERVAL``）误判成从站复位、按旧参照接回（06 号记录 C-111 未验证④），
所以第二类必须以已存 offset 为准。

边界：只续接启动时的一次复位，运行中再复位仍由 ``BaseGuard`` 判失效并拒绝运动
（需要重启服务或重新标定）。没有 ``last-enc.json``、没有 offset 字段、或回传从未到达
时行为与 b33 完全一致。断电期间被手搬动（``|raw| > 50`` 且差值 > 50）不判复位、沿用
已存 offset，该位形差靠已知角度重标定兜底。换算只用整数加减，没有浮点累积误差。

Python 3.5 兼容（板端同族解释器）：不用 f-string、dataclass、async/await。
"""
import json
import logging
import math
import os
import time

from . import calib_base

LOG = logging.getLogger(__name__)

# 板端 v2 现役目录；与 calib-base.json 同目录。测试/预演可用环境变量覆盖。
DEFAULT_PATH = '/root/s16b18/ui-v2/last-enc.json'
ENV_PATH = 'S16_LAST_ENC'
VERSION = 1
FIELDS = ('version', 'counts_a', 'counts_b', 'set_at')
# b34-c01：可选的续接偏移字段。与 FIELDS 分开——缺了它只是 b33 格式，不算坏文件。
OFFSET_FIELDS = ('offset_a', 'offset_b')

# 首帧与持久化值的差距超过该值才可能判「从站复位」。50 counts ≈ 5.25°（3432 counts/rev）：
# 机械臂断电期间人工搬动一般远小于这个量；从站复位造成的差距是整段绝对计数（常为数百）。
RESTORE_THRESHOLD = 50
# 计数变化后至少隔这么久才再写盘（板端 Flash 寿命与主循环优先）。
SAVE_INTERVAL = 2.0
# 持久化计数允许的绝对值上限（int32 域，超界视为文件损坏）。
COUNT_LIMIT = 1000000
# offset 是两个计数之差，可达 ±2×COUNT_LIMIT，单独给上限。
OFFSET_LIMIT = 2 * COUNT_LIMIT


class ContinuityError(ValueError):
    """``last-enc.json`` 不可用：损坏、字段非法或写盘失败。"""


def path():
    """持久化文件路径：环境变量优先，否则板端默认位置。"""
    return os.environ.get(ENV_PATH) or DEFAULT_PATH


def _pair(values):
    if not isinstance(values, (list, tuple)) or len(values) != 2:
        raise ValueError('counts must be a pair')
    first, second = values
    if isinstance(first, bool) or isinstance(second, bool):
        raise ValueError('counts must be integers')
    if not isinstance(first, int) or not isinstance(second, int):
        raise ValueError('counts must be integers')
    return first, second


def _count(value, name, limit=COUNT_LIMIT):
    if isinstance(value, bool) or not isinstance(value, int):
        raise ContinuityError('%s 必须是整数计数' % name)
    if abs(value) > limit:
        raise ContinuityError('%s 超出 ±%d 计数范围' % (name, limit))
    return value


def parse(raw):
    """校验文件内容并返回 {counts, offset, set_at}；任何非法字段抛 ContinuityError。

    ``offset`` 为 ``None`` 表示 b33 现役格式（没有 offset 字段），调用方回退到旧判定。
    """
    if isinstance(raw, bytes):
        try:
            raw = raw.decode('utf-8')
        except UnicodeDecodeError:
            raise ContinuityError('文件不是 UTF-8')
    try:
        data = json.loads(raw)
    except ValueError:
        raise ContinuityError('不是合法 JSON')
    if not isinstance(data, dict):
        raise ContinuityError('顶层必须是对象')
    missing = [name for name in FIELDS if name not in data]
    if missing:
        raise ContinuityError('缺少字段 %s' % ', '.join(missing))
    if _count(data['version'], 'version') != VERSION:
        raise ContinuityError('版本 %r 不受支持' % data['version'])
    if not isinstance(data['set_at'], str) or not data['set_at']:
        raise ContinuityError('set_at 必须是非空字符串')
    offset = None
    present = [name for name in OFFSET_FIELDS if name in data]
    if present:
        if len(present) != len(OFFSET_FIELDS):
            raise ContinuityError('offset_a 与 offset_b 必须同时给出')
        offset = (_count(data['offset_a'], 'offset_a', OFFSET_LIMIT),
                  _count(data['offset_b'], 'offset_b', OFFSET_LIMIT))
    return dict(version=VERSION,
                counts=(_count(data['counts_a'], 'counts_a'),
                        _count(data['counts_b'], 'counts_b')),
                offset=offset,
                set_at=data['set_at'])


class EncContinuity(object):
    """进程内唯一的坐标续接状态：启动判定一次，之后只做加性换算与节流写盘。"""

    def __init__(self, path=None, clock=None, interval=SAVE_INTERVAL,
                 threshold=RESTORE_THRESHOLD):
        for name, value, minimum in (('interval', interval, 0), ('threshold', threshold, 0)):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError('%s must be a finite number' % name)
            if value <= minimum:
                raise ValueError('%s must be positive' % name)
        self.path = path if path is not None else globals()['path']()
        self.clock = clock or time.monotonic
        self.interval = float(interval)
        self.threshold = float(threshold)
        self.offset = (0, 0)
        self.restored = False
        self.resumed = False       # b34-c01：本次启动是「沿用已存 offset」而非重算
        self.restored_at = None
        self.last_seen = None       # 最近一次 virtual 计数
        self.last_saved = None      # 最近一次成功落盘的 virtual 计数
        self.last_saved_offset = None  # 最近一次落盘的 offset
        self.saved_at = None        # 最近一次落盘的 clock 读数
        self._decided = False
        self._loaded = False
        self._loaded_reference = None
        self._loaded_counts = None
        self._loaded_offset = None
        self._loaded_set_at = None
        self._dir_warned = False

    # ---- 启动加载与判定 ------------------------------------------------
    def _load(self):
        if self._loaded:
            return self._loaded_reference
        self._loaded = True
        target = self.path
        try:
            with open(target, 'rb') as handle:
                raw = handle.read()
        except (IOError, OSError) as error:
            LOG.debug('enc continuity: 未找到 %s（%s），offset=0', target, error)
            return None
        try:
            data = parse(raw)
        except ContinuityError as error:
            LOG.warning('enc continuity: %s 不可用（%s），offset=0', target, error)
            return None
        self._loaded_reference = data
        self._loaded_counts = data['counts']
        self._loaded_offset = data['offset']
        self._loaded_set_at = data['set_at']
        LOG.info('enc continuity: 已加载 %s：last=(%d,%d) offset=%s（%s）',
                 target, data['counts'][0], data['counts'][1],
                 '未存' if data['offset'] is None else '(%d,%d)' % data['offset'],
                 data['set_at'])
        return self._loaded_reference

    def decide(self, raw_counts, stamp=None):
        """第一帧有效回传：定下 offset 并各记一行日志。

        幂等：只有第一次调用生效，返回当时的 virtual 计数；之后调用只更新 ``last_seen``。
        """
        raw = _pair(raw_counts)
        if not self._decided:
            self._decided = True
            reference = self._load()
            if reference is None:
                self._zero_reference()
                LOG.info('enc continuity: offset=0')
            else:
                last = reference['counts']
                saved = reference['offset']
                delta = (last[0] - raw[0], last[1] - raw[1])
                gap = max(abs(delta[0]), abs(delta[1]))
                if saved is None:
                    # b33 格式（没有持久化 offset）：保持旧差值判定，旧行为逐项一致。
                    if gap > self.threshold:
                        self._restore(delta, last, raw)
                    else:
                        self._zero_reference()
                        LOG.info('enc continuity: offset=0 last=(%d,%d) raw=(%d,%d)',
                                 last[0], last[1], raw[0], raw[1])
                elif gap > self.threshold and max(abs(raw[0]), abs(raw[1])) <= self.threshold:
                    # 真从站复位：raw 落回零点带，而持久化计数离零位很远。
                    self._restore(delta, last, raw)
                elif saved != (0, 0):
                    # 服务重启（从站没复位）：沿用已存 offset，绝不按差值重接。
                    self._adopt(saved, last, raw)
                else:
                    self._zero_reference()
                    LOG.info('enc continuity: offset=0 last=(%d,%d) raw=(%d,%d)',
                             last[0], last[1], raw[0], raw[1])
        virtual = (raw[0] + self.offset[0], raw[1] + self.offset[1])
        self.last_seen = virtual
        return virtual

    def _restore(self, delta, last, raw):
        """判到从站复位：offset = last − raw。"""
        self.offset = delta
        self.restored = True
        self.resumed = False
        self.restored_at = calib_base.iso8601()
        LOG.info('enc continuity: restored offset=(%+d,%+d) last=(%d,%d) raw=(%d,%d)',
                 delta[0], delta[1], last[0], last[1], raw[0], raw[1])

    def _adopt(self, saved, last, raw):
        """判到服务重启：沿用文件里的 offset，不重算。"""
        self.offset = saved
        self.restored = True
        self.resumed = True
        self.restored_at = calib_base.iso8601()
        LOG.info('enc continuity: resumed offset=(%+d,%+d) last=(%d,%d) raw=(%d,%d)',
                 saved[0], saved[1], last[0], last[1], raw[0], raw[1])

    def _zero_reference(self):
        """没有参照（无文件/坏文件/差值不大且无已存偏移）：offset 归零，与 b33 一致。"""
        self.offset = (0, 0)
        self.restored = False
        self.resumed = False
        self.restored_at = calib_base.iso8601()

    # ---- 两处唯一换算 --------------------------------------------------
    def to_virtual(self, raw_counts):
        """回读入口：原始 0x201 计数 → 下游统一的 virtual 计数。"""
        raw = _pair(raw_counts)
        return (raw[0] + self.offset[0], raw[1] + self.offset[1])

    def to_raw(self, virtual_counts):
        """位置指令出口：virtual 目标 → 0x103/0x104 的原始目标。"""
        virtual = _pair(virtual_counts)
        return (virtual[0] - self.offset[0], virtual[1] - self.offset[1])

    # ---- 持久化 --------------------------------------------------------
    def maybe_save(self, virtual_counts, stamp=None, force=False):
        """节流写盘：计数（或 offset）变化且距上次 ≥ ``interval`` 才写；失败只记日志。

        b34-c01：同一次写盘把当前 ``offset`` 一起落盘，供下次启动区分「服务重启」与
        「从站复位」；``set_base`` 成功与运动停稳走的是同一入口（见 ``rebase`` 与
        ``ui_service`` 的停稳补写），所以两处都能同步刷新 offset 与 last。
        """
        pair = _pair(virtual_counts)
        now = self.clock() if stamp is None else float(stamp)
        changed = pair != self.last_saved or self.offset != self.last_saved_offset
        due = self.saved_at is None or (now - self.saved_at) >= self.interval
        if not changed or not (due or force):
            return False
        target = self.path
        directory = os.path.dirname(os.path.abspath(target))
        if not os.path.isdir(directory):
            if not self._dir_warned:
                self._dir_warned = True
                LOG.info('enc continuity: %s 目录不存在，本进程跳过计数持久化', directory)
            return False
        text = json.dumps(dict(version=VERSION, counts_a=pair[0], counts_b=pair[1],
                               offset_a=self.offset[0], offset_b=self.offset[1],
                               set_at=calib_base.iso8601()),
                          ensure_ascii=False, allow_nan=False, sort_keys=True) + '\n'
        try:
            calib_base.atomic_write(target, text)
        except calib_base.BaseError as error:
            LOG.warning('enc continuity: 写 %s 失败（%s），本次不更新', target, error)
            return False
        self.last_saved = pair
        self.last_saved_offset = self.offset
        self.saved_at = now
        return True

    def rebase(self, virtual_counts, stamp=None):
        """重新标定基准后立刻把当前 virtual 计数写成新参照（旧参照失效）。

        offset 本身不受标定影响（它是编码器原始计数 → virtual 的常量换算），
        但同一次写盘会把当前 offset 一并刷新。
        """
        self.saved_at = None
        return self.maybe_save(virtual_counts, stamp=stamp, force=True)

    # ---- 输出 ----------------------------------------------------------
    def status(self):
        """给 status 的 ``continuity`` 字段：是否续接过、判定时刻。"""
        return dict(restored=bool(self.restored), at=self.restored_at)