"""软件基准（标定零点）：把「编码器读数为 0 时的姿态角」持久化到板端文件。

从站复位后编码器从 0 重新起算，而机械臂并没有动；若仍按出厂 zero/origin 换算，
姿态角会整体偏移一个常量。基准记录一组现场锚点 ``(counts, angle)``，等价改写成
``Kinematics`` 的 zero：

    angle = zero' + (count - origin) * 360/cpr / sign
    推导：zero' = angle - (count - origin) * 360/cpr / sign

只改 zero，不动 origin_counts / sign / counts_per_rev，所以姿态图正算、
``tip_cm`` 与图形规划反解仍共用同一张映射，不会出现两套口径。

Python 3.5 兼容（板端同族解释器）：不用 f-string、dataclass、async/await。
"""
import json
import logging
import math
import os
import tempfile
import time

from .kinematics import COUNT_LIMIT, Kinematics

LOG = logging.getLogger(__name__)

# 板端 v2 现役目录；可用环境变量 S16_CALIB_BASE 覆盖（测试与预演用）。
DEFAULT_PATH = '/root/s16b18/ui-v2/calib-base.json'
ENV_PATH = 'S16_CALIB_BASE'
VERSION = 1
# 文件字段固定六项；缺一项即视为损坏，回退默认标定值。
FIELDS = ('version', 'counts_a', 'counts_b', 'angle_a', 'angle_b', 'set_at')


class BaseError(ValueError):
    """基准不可用：文件损坏、字段非法或写盘失败。"""


def path():
    """基准文件路径：环境变量优先，否则板端默认位置。"""
    return os.environ.get(ENV_PATH) or DEFAULT_PATH


def _count(value, name):
    if isinstance(value, bool) or not isinstance(value, int):
        raise BaseError('%s 必须是整数计数' % name)
    if abs(value) > COUNT_LIMIT:
        raise BaseError('%s 超出 ±%d 计数范围' % (name, COUNT_LIMIT))
    return value


def _angle(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise BaseError('%s 必须是数字' % name)
    if not math.isfinite(float(value)):
        raise BaseError('%s 必须是有限数字' % name)
    return float(value)


def iso8601(when=None):
    """带时区偏移的 ISO8601 时间戳（板端无第三方库，手拼偏移）。"""
    stamp = time.time() if when is None else when
    local = time.localtime(stamp)
    offset = -time.altzone if local.tm_isdst > 0 else -time.timezone
    sign = '+' if offset >= 0 else '-'
    hours, minutes = divmod(abs(offset) // 60, 60)
    return '%s%s%02d:%02d' % (time.strftime('%Y-%m-%dT%H:%M:%S', local), sign, hours, minutes)


def parse(raw):
    """校验原始文件内容并返回基准字典；任何非法字段抛 BaseError。"""
    if isinstance(raw, bytes):
        try:
            raw = raw.decode('utf-8')
        except UnicodeDecodeError:
            raise BaseError('文件不是 UTF-8')
    try:
        data = json.loads(raw)
    except ValueError:
        raise BaseError('不是合法 JSON')
    if not isinstance(data, dict):
        raise BaseError('顶层必须是对象')
    missing = [name for name in FIELDS if name not in data]
    if missing:
        raise BaseError('缺少字段 %s' % ', '.join(missing))
    if _count(data['version'], 'version') != VERSION:
        raise BaseError('版本 %r 不受支持' % data['version'])
    if not isinstance(data['set_at'], str) or not data['set_at']:
        raise BaseError('set_at 必须是非空字符串')
    return dict(version=VERSION,
                counts_a=_count(data['counts_a'], 'counts_a'),
                counts_b=_count(data['counts_b'], 'counts_b'),
                angle_a=_angle(data['angle_a'], 'angle_a'),
                angle_b=_angle(data['angle_b'], 'angle_b'),
                set_at=data['set_at'])


def slopes(kinematics):
    """每个轴的每计数角度斜率（含符号），与 counts_to_angles 同式。"""
    return tuple(360.0 / kinematics.counts_per_rev / sign for sign in kinematics.signs)


def anchor_angles(base, kinematics):
    """基准锚点换算到「编码器=0」时的姿态角：angle_at_zero = angle - sign*count*k。"""
    k = 360.0 / kinematics.counts_per_rev
    counts = (base['counts_a'], base['counts_b'])
    angles = (base['angle_a'], base['angle_b'])
    return tuple(angle - sign * count * k
                 for angle, count, sign in zip(angles, counts, kinematics.signs))


def zeros_for(counts, angles, kinematics):
    """由锚点反推等价 zero 值（保持 origin_counts / sign / k 不变）。"""
    return tuple(angle - (count - origin) * slope
                 for count, angle, origin, slope
                 in zip(counts, angles, kinematics.origin_counts, slopes(kinematics)))


def kinematics_for(kinematics, base):
    """以默认（或不设基准时）的几何为底，只替换 zero 得到带基准的映射。"""
    zeros = zeros_for((base['counts_a'], base['counts_b']),
                      (base['angle_a'], base['angle_b']), kinematics)
    return Kinematics(spacing=kinematics.spacing,
                      upper=kinematics.upper,
                      fore=kinematics.fore,
                      zero_a=zeros[0],
                      zero_b=zeros[1],
                      sign_a=int(kinematics.signs[0]),
                      sign_b=int(kinematics.signs[1]),
                      origin_counts=kinematics.origin_counts,
                      counts_per_rev=int(kinematics.counts_per_rev))


def _sync_directory(directory):
    """尽力把目录项也刷盘；平台不支持时忽略（写到这一步文件已完成 replace）。"""
    try:
        handle = os.open(directory, os.O_RDONLY)
    except OSError:
        return
    try:
        os.fsync(handle)
    except OSError:
        pass
    finally:
        os.close(handle)


def atomic_write(target, text):
    """临时文件 + os.replace 原子写；失败抛 BaseError，调用方不得改内存。"""
    directory = os.path.dirname(os.path.abspath(target))
    temporary = None
    try:
        descriptor, temporary = tempfile.mkstemp(prefix='.calib-base-',
                                                 suffix='.tmp', dir=directory)
        try:
            handle = os.fdopen(descriptor, 'w')
        except Exception:
            os.close(descriptor)
            raise
        try:
            handle.write(text)
            handle.flush()
            os.fsync(handle.fileno())
        finally:
            handle.close()
        os.replace(temporary, target)
        temporary = None
        _sync_directory(directory)
    except Exception as error:
        raise BaseError('基准文件写入失败：%s' % error)
    finally:
        if temporary is not None:
            try:
                os.unlink(temporary)
            except OSError:
                pass


class BaseStore(object):
    """进程内唯一的基准状态：默认映射 + 当前生效的（文件）基准。

    ``_default`` 是构造时（未设基准）的映射，作为推导底稿：多次 activate 同一份
    基准结果一致，不会在已偏移的映射上二次叠加。
    """

    def __init__(self, path=None, kinematics=None):
        from . import shape_plan
        self._shape_plan = shape_plan
        self._default = kinematics if kinematics is not None else shape_plan.KINEMATICS
        self.path = path if path is not None else globals()['path']()
        self.base = None
        self.source = 'default'

    def reset(self):
        """回到默认标定值（未设基准）。"""
        self._shape_plan.KINEMATICS = self._default
        self.base = None
        self.source = 'default'

    def angles_at(self, counts):
        """按当前生效映射把 counts 换算成角度。"""
        return self._shape_plan.KINEMATICS.counts_to_angles(counts)

    def activate(self, base):
        """让基准生效：只改 shape_plan.KINEMATICS 的 zero，其余映射参数不变。"""
        self._shape_plan.KINEMATICS = kinematics_for(self._default, base)
        self.base = dict(base)
        self.source = 'file'

    def build(self, counts, angles, when=None):
        """当前锚点 → 基准字典；取整计数、浮点角度、带时区时间戳。"""
        return dict(version=VERSION,
                    counts_a=int(counts[0]),
                    counts_b=int(counts[1]),
                    angle_a=float(angles[0]),
                    angle_b=float(angles[1]),
                    set_at=iso8601(when))

    def save(self, base):
        """原子写盘（失败抛 BaseError，不改变内存）。"""
        text = json.dumps(base, ensure_ascii=False, allow_nan=False, sort_keys=True) + '\n'
        atomic_write(self.path, text)

    def load(self):
        """启动时加载：存在且合法则生效；不存在/损坏/字段非法则回退默认并记一条日志。"""
        target = self.path
        try:
            with open(target, 'rb') as handle:
                raw = handle.read()
        except (IOError, OSError) as error:
            LOG.info('未找到基准文件 %s（%s），使用默认标定值', target, error)
            self.reset()
            return None
        try:
            base = parse(raw)
        except BaseError as error:
            LOG.warning('基准文件 %s 不可用：%s；回退默认标定值', target, error)
            self.reset()
            return None
        self.activate(base)
        LOG.info('已加载基准 %s：A=%d/B=%d 计数 → %.4f°/%.4f°（%s）',
                 target, base['counts_a'], base['counts_b'],
                 base['angle_a'], base['angle_b'], base['set_at'])
        return base

    def describe(self):
        """给 status 的 base 字段：当前锚点、来源与设置时间。"""
        if self.base is None:
            angles = self._default.counts_to_angles((0, 0))
            return dict(angles=[angles[0], angles[1]], counts=[0, 0],
                        set_at=None, source='default')
        return dict(angles=[self.base['angle_a'], self.base['angle_b']],
                    counts=[self.base['counts_a'], self.base['counts_b']],
                    set_at=self.base['set_at'], source='file')