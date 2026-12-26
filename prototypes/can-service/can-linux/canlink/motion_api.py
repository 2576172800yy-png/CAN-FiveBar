import json
import math
import time
import uuid
from collections import namedtuple

from . import frames, proposal, homing, shape_plan


class NotSupported(RuntimeError):
    pass


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(name + ' must be a finite number')
    return value


def _integer(value, name):
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(name + ' must be an integer')
    return value


class MotionConfig(object):
    """运动配置。

    角度↔计数只有一个来源：``shape_plan.KINEMATICS``（2026-11-20 实机标定）。
    ``zero_offset_*``/``direction_*``/``counts_per_rev`` 仍保留可读，但自 b31-c03
    起**不参与角度换算**，只作为历史配置兼容。

    b32-c05 起 ``default_pose_deg`` 是 ``home`` 的**权威目标**：运行时用当前生效的
    基准把它反算成 counts（``MotionAPI.home_counts``）；``default_pose_counts`` 退成
    「按当前基准的参考值」，只用于自检与显示（``home_reference_counts``），不再直接
    作为运动目标。这样从站复位、基准被重设之后，「恢复默认姿态」仍然回到同一个物理
    姿态（120.00°/60.00°），而不是被一个写死的 counts 带到别处（见 C-108）。

    ``default_pose_counts`` b32-c04 起为 ``(-122, 496)``（上臂外张 30° 的对称姿态，
    参考角 120.00°/60.00°，末端 (0.00, 7.07) cm，两肘相距 12.00 cm）：
    旧落点 ``(1150,-800)`` 由 A=-13.42°/B=195.94° 反算，两肘只差 0.31 cm，两根上臂
    几乎贴在一起（外观聚拢、左右不对称，首段转动有互撞风险，见 C-107）。新落点在
    同一标定下 3 cm 直线四向、2.5x1.5 矩形都可规划（单轴跨度 153–487 counts），
    比「两上臂竖直」的版本（counts (164,210)，末端顶到 9.74 cm）可用方向更多。
    换落点会让「恢复默认姿态」从现位形走一段行程，仍由 ``_segment_targets``
    按每轴 ≤160 counts 分段下发，不是一次跳变。

    ``default_pose_deg`` 的两位小数是「反算值再取两位」的参考角：
    ``angle_from_count(-122, 'A') = 119.999307184…``、``angle_from_count(496, 'B') =
    60.000692815…``，与 120.00/60.00 相差 <0.001°，且 ``deg_to_counts`` 回算仍是
    ``(-122, 496)``。b32-c05 起角度是运动目标的来源，所以这一对必须自洽：改
    ``default_pose_deg`` 会改变 home 的 counts，``default_pose_counts`` 只是参考值。
    """
    _defaults = dict(counts_per_rev=3432, direction_a=-1, direction_b=1,
                     zero_offset_a=0, zero_offset_b=0, residual_a=18,
                     residual_b=-15, limit_counts=1716, deadband_counts=25,
                     max_delta_per_axis=400, default_pose_deg=(120.00, 60.00),
                     default_pose_counts=(-122, 496),
                     zero_supported=False)

    def __init__(self, **fields):
        unknown = set(fields) - set(self._defaults)
        if unknown:
            raise ValueError('unknown configuration fields: ' + ', '.join(sorted(unknown)))
        values = dict(self._defaults)
        values.update(fields)
        for name in ('counts_per_rev', 'direction_a', 'direction_b', 'zero_offset_a',
                     'zero_offset_b', 'residual_a', 'residual_b', 'limit_counts',
                     'deadband_counts', 'max_delta_per_axis'):
            _integer(values[name], name)
        for name in ('direction_a', 'direction_b'):
            if values[name] not in (-1, 1):
                raise ValueError(name + ' must be +1 or -1')
        for name in ('counts_per_rev', 'limit_counts', 'max_delta_per_axis'):
            if values[name] <= 0:
                raise ValueError(name + ' must be positive')
        if values['deadband_counts'] < 0:
            raise ValueError('deadband_counts must be nonnegative')
        if values['limit_counts'] > 1716:
            raise ValueError('limit_counts must not exceed firmware limit 1716')
        if not isinstance(values['zero_supported'], bool):
            raise ValueError('zero_supported must be bool')
        pose = values['default_pose_deg']
        if not isinstance(pose, (list, tuple)) or len(pose) != 2:
            raise ValueError('default_pose_deg must contain two numbers')
        values['default_pose_deg'] = tuple(_number(x, 'default_pose_deg') for x in pose)
        counts = values['default_pose_counts']
        if not isinstance(counts, (list, tuple)) or len(counts) != 2:
            raise ValueError('default_pose_counts must contain two integers')
        values['default_pose_counts'] = tuple(_integer(x, 'default_pose_counts') for x in counts)
        if any(abs(value) > 1716 for value in values['default_pose_counts']):
            raise ValueError('default_pose_counts must stay within ±1716')
        self.__dict__.update(values)
        self.__dict__['_generation'] = 0

    def __setattr__(self, name, value):
        if name == '_generation':
            raise AttributeError('generation is internal')
        self.__dict__[name] = value
        self.__dict__['_generation'] = self.__dict__.get('_generation', 0) + 1

    def to_json(self):
        # Revalidate even if attributes were changed after construction.
        fields = dict((key, value) for key, value in self.__dict__.items() if key != '_generation')
        validated = MotionConfig(**fields)
        return json.dumps(dict((key, value) for key, value in validated.__dict__.items()
                               if key != '_generation'), sort_keys=True, allow_nan=False)

    @classmethod
    def from_json(cls, text):
        def pairs(items):
            result = {}
            for key, value in items:
                if key in result:
                    raise ValueError('duplicate configuration field: ' + key)
                result[key] = value
            return result
        values = json.loads(text, object_pairs_hook=pairs)
        if not isinstance(values, dict):
            raise ValueError('configuration must be an object')
        return cls(**values)


Plan = namedtuple('Plan', 'command_id target_a target_b warnings')
AxisStatus = namedtuple('AxisStatus', 'angle_deg counts mode duty fault fault_messages')


class MotionAPI(object):
    def __init__(self, config=None, transport=None, dry_run=True, clock=None,
                 heartbeat=None, stop_periodic=None, stop_heartbeat=None,
                 resume_heartbeat=None, report=print, sleep=None, plan_ttl=5.0):
        if not isinstance(dry_run, bool):
            raise ValueError('dry_run must be bool')
        _number(plan_ttl, 'plan_ttl')
        if plan_ttl <= 0:
            raise ValueError('plan_ttl must be positive')
        if config is not None and not isinstance(config, MotionConfig):
            raise ValueError('config must be MotionConfig')
        if not dry_run and transport is None:
            raise ValueError('live mode requires an explicit transport')
        for name, callback in [('clock', clock), ('heartbeat', heartbeat),
                               ('stop_periodic', stop_periodic), ('stop_heartbeat', stop_heartbeat),
                               ('resume_heartbeat', resume_heartbeat), ('report', report), ('sleep', sleep)]:
            if callback is not None and not callable(callback):
                raise ValueError(name + ' must be callable')
        self.config = config or MotionConfig()
        self.config.to_json()
        self.transport, self.dry_run = transport, dry_run
        self.clock, self.heartbeat = clock or time.monotonic, heartbeat
        self.stop_periodic, self.stop_heartbeat = stop_periodic, stop_heartbeat
        self.resume_heartbeat, self.report, self.sleep = resume_heartbeat, report, sleep
        self.plan_ttl = plan_ttl
        self._plan, self._plan_time, self._plan_config = None, None, None
        self._position = (0, 0) if dry_run else None
        self._status = None
        self._home_target = None
        self._home_config = None
        self._last_commanded = None
        self.closed = False
        self.stop_errors = []

    def _open(self):
        if self.closed:
            raise RuntimeError('motion API is closed')

    def _config(self):
        return self.config.to_json()

    def deg_to_counts(self, deg, axis):
        """单轴角度 → 绝对计数（委托 ``shape_plan``，与姿态显示同一坐标系）。"""
        _number(deg, 'deg')
        self._config()
        return shape_plan.count_from_angle(deg, axis)

    def counts_to_deg(self, counts, axis):
        """绝对计数 → 单轴角度（委托 ``shape_plan``，与姿态显示同一坐标系）。"""
        _integer(counts, 'counts')
        self._config()
        return shape_plan.angle_from_count(counts, axis)

    def home_counts(self):
        """``home`` 的落点（绝对计数）：由 ``default_pose_deg`` 经当前生效基准反算（b32-c05）。

        角度是权威值：只要 base 有效，无论从站重启多少次，「恢复默认姿态」都回到同一个
        物理姿态（120.00°/60.00°，末端 (0.00, 7.07) cm、两肘相距 12.00 cm）。旧做法把
        counts 写死成 ``default_pose_counts``，从站复位或 base 一换，同一个 counts 就
        指向另一个物理姿态（见 C-108）。
        """
        angles = self.config.default_pose_deg
        return (self.deg_to_counts(angles[0], 'A'), self.deg_to_counts(angles[1], 'B'))

    def home_reference_counts(self):
        """``default_pose_counts``：按当前 base 的参考计数，只用于自检与显示。

        b32-c05 起它不再是运动目标（运动目标由 ``home_counts`` 从角度反算）。
        """
        return tuple(self.config.default_pose_counts)

    def _require_position(self):
        if self._position is None:
            raise RuntimeError('live motion requires explicit 0x201 feedback')

    def _check_targets(self, targets):
        for len_checked, (target, current) in enumerate(zip(targets, self._position)):
            if abs(target) > self.config.limit_counts:
                raise ValueError('target exceeds count limit')
            if abs(target - current) > self.config.max_delta_per_axis:
                raise ValueError('delta exceeds limit; segment the motion')
            if self._last_commanded is not None and abs(target - self._last_commanded[len_checked]) > self.config.max_delta_per_axis:
                raise ValueError('delta from last command exceeds limit; segment the motion')
            if not -2147483648 <= target <= 2147483647:
                raise ValueError('target outside int32')

    def plan_angles(self, deg_a, deg_b):
        self._open()
        self.cancel()
        self._require_position()
        snapshot = (id(self.config), self.config._generation, self._config())
        desired = (self.deg_to_counts(deg_a, 'A'), self.deg_to_counts(deg_b, 'B'))
        targets = []
        for value, current, residual in zip(desired, self._position,
                                             (self.config.residual_a, self.config.residual_b)):
            if abs(value) > self.config.limit_counts:
                raise ValueError('desired target exceeds count limit')
            sign = (value > current) - (value < current)
            targets.append(value - residual * sign)
        self._check_targets(targets)
        warnings = ('方向、默认姿态与残差补偿须现场标定',)
        if self.dry_run:
            warnings += ('dry-run：确认仅打印帧，不操作Transport',)
        plan = Plan(uuid.uuid4().hex, targets[0], targets[1], warnings)
        self._plan, self._plan_time, self._plan_config = plan, self.clock(), snapshot
        return plan

    def cancel(self):
        self._plan, self._plan_time, self._plan_config = None, None, None

    def confirm_move(self, plan_id):
        self._open()
        plan = self._plan
        if plan is None or plan_id != plan.command_id:
            raise ValueError('invalid or cancelled plan')
        if (id(self.config), self.config._generation, self._config()) != self._plan_config:
            self.cancel()
            raise RuntimeError('configuration changed; plan invalidated')
        if self.clock() - self._plan_time >= self.plan_ttl or self.clock() < self._plan_time:
            self.cancel()
            raise RuntimeError('plan expired')
        self._require_position()
        self._check_targets((plan.target_a, plan.target_b))
        if self.heartbeat is None or self.heartbeat() is not True:
            raise RuntimeError('先开 107 心跳')
        frame = frames.atomic_position(plan.target_a, plan.target_b)
        self.cancel()  # consume even if transport raises; retry needs a new plan
        if self.dry_run:
            self.report('dry-run: 105#{0}'.format(frame.data.hex().upper()))
        else:
            self.transport.send(frame)
        self._last_commanded = (plan.target_a, plan.target_b)
        return frame

    def go_home(self):
        """home：目标由 ``default_pose_deg`` 经当前基准反算（b32-c05 起角度驱动）。

        非 position_path 模式下这里是一次原子目标，仍受 ``max_delta_per_axis``
        限制（过远会报「请分段」）；板上 v2 栈开 ``--enable-position-path``，
        home 走 ``ui_service._position_entry`` 的自动分段，不会一帧跳。
        """
        self._open()
        self.cancel()
        self._require_position()
        snapshot = (id(self.config), self.config._generation, self._config())
        targets = self.home_counts()
        self._check_targets(targets)
        warnings = ('home 落点由角度 %s 反算为计数 %d/%d（以 shape_plan 标定为准）'
                    % (tuple(round(value, 4) for value in self.config.default_pose_deg),
                       targets[0], targets[1]),)
        if self.dry_run:
            warnings += ('dry-run：确认仅打印帧，不操作Transport',)
        plan = Plan(uuid.uuid4().hex, targets[0], targets[1], warnings)
        self._plan, self._plan_time, self._plan_config = plan, self.clock(), snapshot
        self._home_target = targets
        self._home_config = self._config()
        return plan

    def verify_home(self, feedback=None):
        if feedback is not None:
            self.read_status(feedback)
        self._require_position()
        target = self._home_target
        if target is None or self._home_config != self._config():
            target = self.home_counts()
        a, b = (target[0] - self._position[0], target[1] - self._position[1])
        return dict(error_a=a, error_b=b, within_deadband=(abs(a) <= self.config.deadband_counts and
                                                           abs(b) <= self.config.deadband_counts))

    def read_status(self, feedback):
        entries = feedback if isinstance(feedback, (list, tuple)) and not isinstance(feedback, frames.Frame) else [feedback]
        # Validate the complete batch before changing cached state.
        position, status = self._position, self._status
        for item in entries:
            if isinstance(item, frames.Frame):
                item = proposal.decode(item)
            if not isinstance(item, dict):
                raise ValueError('feedback must be a Frame or decoded dictionary')
            kind = item.get('type')
            if kind == 'position_telemetry':
                frame = proposal.position_telemetry(item['enc_a'], item['enc_b'])
                decoded = proposal.decode(frame)
                position = (decoded['enc_a'], decoded['enc_b'])
            elif kind == 'status':
                frame = proposal.status(item['mode_a'], item['mode_b'], item['fault'],
                                        item['duty_a'], item['duty_b'], item.get('version', 1))
                status = proposal.decode(frame)
            else:
                raise ValueError('expected 0x201 or 0x202 feedback')
        self._position, self._status = position, status
        result = {}
        for index, axis in enumerate(('A', 'B')):
            count = position[index] if position is not None else None
            suffix = axis.lower()
            fault = status['fault'] if status else None
            result[axis] = AxisStatus(self.counts_to_deg(count, axis) if count is not None else None,
                                      count, status['mode_' + suffix] if status else None,
                                      status['duty_' + suffix] if status else None, fault,
                                      ('归零被拒',) if fault is not None and fault & 2 else ())
        return result

    def request_zero(self):
        self._open()
        self._config()
        self.cancel()
        if not self.config.zero_supported:
            raise NotSupported('0x106 zero is not supported by configured firmware')
        try:
            return homing.run_zero(self.transport, stop_periodic=self.stop_periodic,
                                   stop_heartbeat=self.stop_heartbeat, resume_heartbeat=self.resume_heartbeat,
                                   dry_run=self.dry_run, clock=self.clock, sleep=self.sleep, report=self.report)
        finally:
            if not self.dry_run:
                self._position = None
                self._home_target = None
                self._last_commanded = None

    def _stops(self):
        for unused in range(3):
            try:
                if self.dry_run:
                    self.report('dry-run: 100#00')
                else:
                    self.transport.send(frames.broadcast(0))
            except Exception as error:
                self.stop_errors.append(error)

    def emergency_stop(self):
        self._open()
        self.cancel()
        before = len(self.stop_errors)
        self._stop_periodic()
        self._stops()
        if len(self.stop_errors) > before:
            raise RuntimeError('one or more stop attempts failed')

    def _stop_periodic(self):
        if self.stop_periodic is not None and not self.dry_run:
            try:
                if self.stop_periodic() is not True:
                    raise RuntimeError('periodic sender stop was not confirmed')
            except Exception as error:
                self.stop_errors.append(error)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.cancel()
        before = len(self.stop_errors)
        self._stop_periodic()
        self._stops()
        if self.stop_heartbeat is not None and not self.dry_run:
            try:
                if self.stop_heartbeat() is not True:
                    raise RuntimeError('heartbeat stop was not confirmed')
            except Exception as error:
                self.stop_errors.append(error)
        if self.transport is not None and not self.dry_run:
            try:
                self.transport.close()
            except Exception as error:
                self.stop_errors.append(error)
        if len(self.stop_errors) > before:
            raise RuntimeError('shutdown had errors; all stop frames attempted')
