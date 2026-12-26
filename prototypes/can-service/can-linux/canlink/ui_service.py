import argparse
import errno
import ipaddress
import json
import logging
import math
import os
import signal
import socket
import socketserver
import subprocess
import sys
import threading
import time
from collections import deque

from . import calib_base, enc_continuity, frames, proposal, shape_plan
from .base_guard import BaseGuard
from .motion_api import MotionAPI, MotionConfig, NotSupported
from .transport import MockTelemetryTransport, SocketCanTransport

LOG = logging.getLogger(__name__)
# 进程内唯一的软件基准状态（b31-c01）。构造时只记下 shape_plan 的默认映射，
# 不读文件；加载只发生在 main() 启动阶段或收到 set_base 之后。
BASE = calib_base.BaseStore()
MAX_LINE = 8192
# Linux ENOBUFS (105) and EAGAIN/EWOULDBLOCK (11) indicate a rejected submit.
# Both are handled as transient queue pressure, without inferring bus ACK state.
BUSY_SEND_ERRNOS = frozenset((11, 105))
DRIVER_SEND_TRACE_SIZE = 512
POSITION_DEADBAND = 25
POSITION_LIMIT = 1516
# 限位单位一律是「电机原始计数」：3432 counts = 一圈，约 0.105° / count。
#   1516 ≈ 159.0°，点动在这一圈内自由，越过只放行「向内回收」；
#   1716 = 180.0°，是固件 clamp_target 的边界，也是位置模式（恢复默认/直线/图形）
#   能表达的极限，点动同样不许把它推出去，否则位置模式对该轴彻底失效（C-137）。
# 方向感知软限位的两个界（2026-11-22 15:5x 起，C-137）：
# - POSITION_LIMIT：进入此带后，点动/按住只放行「向内回收」方向，继续向外即拒；
# - POSITION_HARD_LIMIT：驱动器位置模式可表达范围的兜底（历史 1716 的权宜值 2400），
#   只用于告警与「向外」动作的兜底停止，**不再**用来拒绝向内回收或清空全部 hold。
# 旧实现把 2400 当无条件门：臂一过 2400 就连向内也按不动，断电重启也不复位，
# 只能改代码——这正是 2026-11-22 上午到下午反复出现的「已到运动限位」死锁。
POSITION_HARD_LIMIT = 1716
# 软限位前的告警带：离 1516 还有 120 counts（约 12.6°）时开始提示「接近限位」。
# 只做提示，不改变任何运动判据；真正阻止继续外推的仍是 POSITION_LIMIT。
POSITION_WARN_LIMIT = POSITION_LIMIT - 120

# --- 点动速度档与 B 轴起步补偿（b42-c01，2026-11-22）-----------------------
# 固件 0x101/102 的 speed 单位是 0.1% 占空，直接写 PWM：10%/15%/25% = 100/150/250。
# 板上实测：A 轴 15% 能起步；B 轴（主循环软件 PWM、负载侧静摩擦大）在 15% 及以下
# 只嗡不转，25% 才动。直接抬标称占空会让「10%」名不副实，所以采用「短促起步脉冲
# + 回到档位」：每次按下的前 JOG_BOOST_MS 毫秒先给 JOG_BOOST_DUTY，把静摩擦踢开，
# 再回到用户选的档位。A 轴不需要（0 ms / 0）。
# 两个 S16_* 环境变量只用于现场测量时微调，默认值就是生产值；非法值回默认并告警。
def _jog_env_int(name, default, low, high):
    raw = os.environ.get(name)
    if raw is None:
        return default
    try:
        value = int(raw)
    except (TypeError, ValueError):
        LOG.warning('ignored invalid %s=%r (use integer %d..%d)', name, raw, low, high)
        return default
    if not low <= value <= high:
        LOG.warning('ignored out-of-range %s=%d (use %d..%d)', name, value, low, high)
        return default
    return value


JOG_BOOST_DUTY = {'A': 0, 'B': _jog_env_int('S16_JOG_BOOST_DUTY_B', 250, 0, 1000)}
# 起步脉冲只负责「踢开静摩擦」，不能长到让低档按一下冲出去。b42-c01 实测：
# 250 持续 300 ms 时，B 轴 0.45 s 已走 180 counts（约 19°），低档体验变成「先冲
# 一下再停」。改为 120 ms 的短脉冲，随后立刻回到分档维持占空。
JOG_BOOST_MS = {'A': 0, 'B': _jog_env_int('S16_JOG_BOOST_MS_B', 120, 0, 2000)}
# 维持段占空表（0.1%）。b42-c01 板上实测（B 轴，向外，0.9 s 短按）：
#   档位 10% 用 100 维持：起步脉冲后约 0.45 s 停住（186 counts/0.9 s），不合格；
#   档位 15% 用 150 维持：0.45–0.9 s 仍以约 150 counts/s 前进（277 counts/0.9 s）；
#   25% 维持 250 一贯能走。因此把 B 的低/中档维持占空抬到 170/200：既高于
#   实测的 150 门槛，又保留 10%/15%/25% 三档的速度差。A 轴 100/150 本来就能走。
# 这不是把标称档位改成高占空：起步仍是 250 短脉冲，之后回到这里的分档值。
JOG_GEAR_DUTY = {
    'A': {10: 100, 15: 150, 25: 250},
    'B': {10: _jog_env_int('S16_JOG_DUTY_B10', 170, 0, 1000),
          15: _jog_env_int('S16_JOG_DUTY_B15', 200, 0, 1000),
          25: 250},
}

# 堵转（疑似机械限位）判据（b42-c01）：持续按住时，回读计数在 JOG_STALL_MS 内
# 没有变化就停这一根轴，只禁「当前方向」，反向永远放行。它不是角度硬限位，
# 而是按「转不动了」判：机械行程、线缆阻力、卡滞都能覆盖，不依赖标定原点。
JOG_STALL_MS = _jog_env_int('S16_JOG_STALL_MS', 600, 300, 5000)
JOG_STALL_GUARD_MS = 400     # 起步脉冲窗口内不判堵转
JOG_MOVE_EPS = 1             # 计数变化 >=1 就算「在动」
JOG_STALL_CLEAR_COUNTS = 20  # 反向/手动走开 20 counts 后自动解除同向封锁

# 计划点间距上限。原 40 太紧：26–40 的间距落在死区 25 附近，实测只能走几 counts
# （b26-c03 死路）。放宽到 200，死区语义仍由 POSITION_DEADBAND 决定。
POSITION_MAX_LEG = 200
# 单帧指令硬上限。前伸补偿后每帧指令必须仍 ≤200 counts，超过即拒绝/撤销。
POSITION_MAX_DELTA = 200
# 一组（一对 A/B 位置帧）判超时的「基础预算」：发帧、等下一帧回读、进死区判定。
# b32-c02 起它只算固定开销，行走时间另按下面两张表估算，见 _group_deadline。
POSITION_GROUP_TIMEOUT = .8
# 从站在执行位置指令期间会**整段静默**：b32-c03 板端总线取证（`/tmp/cap-m3.log`，
# 361 s／623 KB，candump 过滤 100/103/104/201/202）里 4 次点按各对应一个 1.311 s
# 的 201/202 缺口（1.311/1.311/1.311/1.312 s，窗口内只有 0x100 心跳 13 帧、没有别的
# 流量），缺口起点在每次第一帧 103 之后约 1.0 s。所以一组的时间预算必须留出这段静默。
POSITION_GROUP_SILENCE = 1.5
# 连续下发时每轴行走速度的下界，counts/s。b28-c03 单帧实测是 A≈370、B 190–240，
# 但那是「每帧从静止起步、帧间隔 2.3 s」的口径；home 的 9 段是背靠背下发，每段都
# 从上一段仍在运动的状态起步，现场回读显示 A 轴 0.8 s 时仍差 30 counts（见报告
# 第一节），故长计划按偏慢一侧估算。宁可多等，不许误撤。
POSITION_GROUP_SPEED = {'A': 200, 'B': 190}
# 位置计划存活期间允许的回传最大年龄（秒）。从站静默上限实测 1.311 s，加余量取 2.0。
# 只对 position_path 存活期间生效：计划外的其它请求（设基准、单点运动、状态查询、
# 点动）仍按 feedback_timeout=0.3 s 判过期，不许全局放水（b32-c03 卡片第二节）。
POSITION_FEEDBACK_GRACE = 2.0
# 单组判超时的硬上限。回读卡死（计数不动）时仍须在有界时间内撤销，不许无限等。
# 合法段距 ≤200 counts 时基础+静默+行程最大 0.8+1.5+200/190≈3.35 s，本值兜底；
# 且必须 > POSITION_FEEDBACK_GRACE，否则会「回传还算新鲜、组却已判超时」。
POSITION_GROUP_TIMEOUT_MAX = 3.5
# 组内保活间隔（b36-c04）。从站只把 101/102/103/104 当作“新命令”刷新 g_last_cmd；
# 一组位置帧（0x103+0x104）发完后服务要等回读进死区才会发下一组，这段等待一旦超过
# 固件 CMD_TIMEOUT_MS=1000（20 kHz 下 20000 周期）就会命中 all_stop()，把
# g_mode_*、g_pos_active_* 与 path_active 一起清零，位置轴从此不再驱动。b36-c03 已在
# 板上用只读 g_dbg 与 202 时间线坐实：duty_b 在 1.1 s 归零、timeout_stops 每组 +1、
# pos_flags=0、path_active=0。这里只在“本组已发、正在等回读”的窗口里按 5 Hz 重发
# 该组已受理过的 0x103/0x104，只刷 g_last_cmd：不改目标值、不改组超时与判据、
# 不改 0x100 广播时机、不改停止逻辑。
POSITION_KEEPALIVE = .2
# 单次 position_path 的计划点数上限。b31-c04 由 21 放宽到 64：shape_path 的模型计划点
# 在计数域加密后（步长 150 时大图形/近奇异位形会把每边 3 段拆成十几段）点数会涨到 20 上下，
# 21 太贴边；上限仍远小于调度泵一次能消化的量。
POSITION_MAX_POINTS = 64
# shape_path 计划点在计数域加密后的单步上限。b31-c05 修正 IK 分支后，默认位形 (-220,449)
# 的计划逐段已 ≤168 counts，加密通常不触发；保留它是给近奇异位形与大图形兜底——那里模型
# 给出的相邻计划点仍可能上千 counts，直接交给 start_position_path 会被 200/段门禁拒成 E_DELTA。
# 150 的余量是给前伸补偿留的（B 轴 150 counts 段补偿后约 176 指令量）。
POSITION_SHAPE_STEP = 150
# 若 150 步长下前伸补偿后单帧指令仍超 200，退到 120 再试一次（只在 E_DELTA 时退）。
POSITION_SHAPE_STEP_FALLBACK = 120
# 「位形条件门禁」：加密后的计划里任一轴 span（含起点，max−min）超过这个数就拒绝，
# 回 E_DELTA 让用户先回默认姿态。目的是「宁可拒，不许硬转」：近奇异/取错分支时
# 一条 3 cm 直线能要上千 counts 的单轴转动（b31-c04 现场 1260–1424），那种量级
# 既慢又不可预测；600 是良态位形（约 340–370）与「硬转」之间的粗分界。
POSITION_SHAPE_MAX_SPAN = 600
# home 落点偏置（b32-c06，单位 counts 幅值）。固件死区 ±25：误差 <25 counts 时驱动
# 根本不动，所以「到点后再补一帧小修正」不可能消灭 25 以内的残差，只能改目标。
# 板端 4 次 home 的收尾残差（C-109 统计表）显示：计数**递增**方向稳定欠走
# （B −9/−15/−19/−24），**递减**方向稳定过冲到死区上沿（A +19/+1/+14/0）。
# 幅值取各轴残差均值（A 8、B 17），符号由起始位形相对目标的行进方向决定，见
# ``_home_biased_target``。只在 home 这条路径加，不得影响 shape_path/move_angle/
# position_path（否则会把已经达标的图形推偏）。
POSITION_HOME_BIAS = {'A': 8, 'B': 17}
# 偏置幅值上限（counts）。超过这个数就不是「死区残差修正」而是重新定目标了，拒绝。
POSITION_HOME_BIAS_MAX = 40
# home / move_angle 的自动分段：每轴每段 ≤160 counts，给 B 轴前伸上限留余量
# （b29-c03 §四.3：B 段距 >172 会被前伸后的 200 counts 硬上限拒掉）。
POSITION_ANGLE_LEG = 160
# b27-c03 分轴标定（2026-11-20，正向）：每发 Δ counts，实测位移 disp = slope*Δ + intercept。
# 前伸补偿按 Δ = (d - intercept) / slope 反推指令量（d 为当前点到计划点的距离）。
# 正反向各一张表（b28-c03 实测）：计数减小（Δ<0）用递减表，计数增大（Δ>0）用递增表。
POSITION_LEAD_DEC = {'A': (1.4739, -21.25), 'B': (0.9293, -13.66)}
POSITION_LEAD_INC = {'A': (1.4205, -18.18), 'B': (0.9249, -12.92)}
# b34-c02：两次点动／两次按住的最小间隔（毫秒），两处门限共用。量测依据
# evidence/jog-latency-20261121-001/board-run/an-b34.txt：板上 5 次真实点按「触屏按下 →
# 停稳」中位 664 ms、最坏 733 ms，取 1000 ms 对最坏值留 267 ms 余量（原 2000 ms 过于迟钝）。
JOG_INTERVAL_MS = 1000
JOG_INTERVAL_MS_MIN = 600
JOG_INTERVAL_MS_MAX = 2000
JOG_INTERVAL_ENV = 'S16_JOG_INTERVAL_MS'
# b36-c05 休眠/唤醒（服务侧唯一真相）。板端心跳是独立进程（heartbeat-send.py，50 ms
# 发 0x107#01），由 heartbeat-v2.sh 起停；休眠＝服务主动停心跳，唤醒＝恢复心跳，然后
# 只靠观测 0x201 是否真的停/复推进状态，绝不「发了命令就算成功」。
# hold 文件：进入 SLEEPING 写、离开写删；看门狗见到它就跳过心跳拉起，否则「刚停就被
# 拉起来，永远睡不下去」。
SLEEP_HOLD_PATH = '/var/run/s16ui-v2/sleep.hold'
SLEEP_HEARTBEAT_CTL = '/root/s16b18/ui-v2/heartbeat-v2.sh'
# 识别「真正在发 0x107 的心跳进程」用脚本名而不是 heartbeat-v2.sh 的 --mark：
# 心跳可能被 watchdog-v2.sh 用它的默认 HB_CMD（--mark heartbeat-send.py）拉起，
# 而 heartbeat-v2.sh 自己的 MARK 默认是 'canlink heartbeat'；两者不一致时
# `heartbeat-v2.sh stop` 会误判「未运行」、不杀进程（exit 0），服务若只信 rc
# 就会以为心跳停了、实际 0x107 还在发 —— #2 唤醒固件上等于「永远睡不下去」。
SLEEP_HEARTBEAT_MARK = 'heartbeat-send.py'
# 0x201 连续静默 >= 300 ms 判 ASLEEP（卡片口径）。
SLEEP_ASLEEP_SILENCE_S = 0.3
# 观察窗口：窗口内 0x201 一直没停 => 当前固件无睡眠语义（#1 回传版即此分支）。
SLEEP_DETECT_WINDOW_S = 1.5
# 唤醒后首个 0x201 的上限（从心跳启动成功时刻算起，默认即卡片 2.0 s 口径）。
SLEEP_WAKE_FIRST_201_S = 2.0
SLEEP_POLL_S = 0.02
SLEEP_STATES = ('ONLINE', 'SLEEPING', 'ASLEEP', 'WAKING', 'FAULT')
# 休眠期间必须由服务层拦住的运动类命令（固件在睡态会直接丢帧，不能靠它自己扛）。
# stop/estop/status/hello/config_get/set_base/cancel 一律不受休眠影响。
SLEEP_MOTION_KINDS = frozenset((
    'position_path', 'home', 'move_angle', 'shape_path', 'plan', 'confirm',
    'jog', 'jog_hold', 'jog_release', 'jog_release_all', 'zero'))


def _positive_seconds(name, value):
    """校验秒数配置：有限正数（板端 Python 3.5 没有变量注解，这里手动校验）。"""
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(name + ' must be a finite positive number')
    return float(value)


def _iso_utc(stamp):
    """把 epoch 秒写成 UTC ISO8601（秒精度，带 Z）。"""
    return time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime(stamp))


def read_jog_interval_ms(environ=None):
    """读点动间隔（毫秒）：``S16_JOG_INTERVAL_MS`` 覆盖，越界或非整数回默认并记一行 WARNING。

    只接受 600–2000（含端点）：下限防止调成「连按不停机」，上限仍是体感可接受的迟钝值。
    """
    source = os.environ if environ is None else environ
    raw = source.get(JOG_INTERVAL_ENV)
    if raw is None or raw == '':
        return JOG_INTERVAL_MS
    try:
        value = int(str(raw).strip(), 10)
    except (TypeError, ValueError):
        LOG.warning('jog interval: %s=%r 不是整数，按默认 %d ms', JOG_INTERVAL_ENV, raw, JOG_INTERVAL_MS)
        return JOG_INTERVAL_MS
    if value < JOG_INTERVAL_MS_MIN or value > JOG_INTERVAL_MS_MAX:
        LOG.warning('jog interval: %s=%d 超出 %d–%d ms，按默认 %d ms',
                    JOG_INTERVAL_ENV, value, JOG_INTERVAL_MS_MIN, JOG_INTERVAL_MS_MAX, JOG_INTERVAL_MS)
        return JOG_INTERVAL_MS
    return value


def _remaining_ms(interval_ms, elapsed):
    """门限剩余毫秒：向上取整，宁可多报 1 ms 也不显示 0 ms（0 会被读成「已放行」）。

    ``elapsed`` 是两次 ``clock()`` 的浮点差，10⁻¹² 量级的表示误差会让 1 ms 变成 2 ms，
    先按微秒修约再取整，显示值才与操作员的直觉一致。
    """
    return int(math.ceil(round(max(0.0, interval_ms - elapsed * 1000.0), 6)))


class RequestError(Exception):
    def __init__(self, code, message):
        self.code, self.message = code, message


class SendFailure(RuntimeError):
    """A CAN send failed for a reason that is not transient queue pressure."""

    def __init__(self, cause):
        RuntimeError.__init__(self, 'CAN send failed: {0}'.format(cause))
        self.cause = cause


def _busy_send_error(exc):
    return isinstance(exc, BlockingIOError) or exc.errno in BUSY_SEND_ERRNOS


class SleepWake(object):
    """服务侧休眠/唤醒（b36-c05）：心跳进程起停、hold 文件、0x201 静默观测。

    五态状态机：``ONLINE -> SLEEPING -> ASLEEP -> WAKING -> ONLINE``，异常进 ``FAULT``
    （带 ``last_error``，可重试）。状态只由**真实观测**推进：SLEEPING -> ASLEEP 要求
    ``0x201`` 连续静默 ≥ ``asleep_silence``；WAKING -> ONLINE 要求出现比请求时刻更新的
    ``0x201``。心跳停/起只改变「我们请求了什么」，不直接改状态。

    持有锁的约定：``_lock`` 只保护状态字段，``_op_lock`` 只保证一次只有一个 sleep/wake
    在跑；两者都**不跨阻塞等待**，更不碰 ``UIService.lock``（否则 ``update_feedback``
    取不到锁、回传停更，会把自己误判成静默）。
    """

    def __init__(self, service, hold_path=None, heartbeat_ctl=None, clock=None,
                 asleep_silence=None, detect_window=None, wake_first_201=None,
                 poll=None, heartbeat_stop=None, heartbeat_start=None):
        self.service = service
        self.hold_path = SLEEP_HOLD_PATH if hold_path is None else hold_path
        self.heartbeat_ctl = SLEEP_HEARTBEAT_CTL if heartbeat_ctl is None else heartbeat_ctl
        self.clock = clock or time.monotonic
        self.asleep_silence = _positive_seconds(
            'asleep_silence', SLEEP_ASLEEP_SILENCE_S if asleep_silence is None else asleep_silence)
        self.detect_window = _positive_seconds(
            'detect_window', SLEEP_DETECT_WINDOW_S if detect_window is None else detect_window)
        self.wake_first_201 = _positive_seconds(
            'wake_first_201', SLEEP_WAKE_FIRST_201_S if wake_first_201 is None else wake_first_201)
        self.poll = _positive_seconds('poll', SLEEP_POLL_S if poll is None else poll)
        # 可注入：无参可调用对象，返回 True/False。默认走 heartbeat-v2.sh。
        self._heartbeat_stop = heartbeat_stop if heartbeat_stop is not None else self._ctl_stop
        self._heartbeat_start = heartbeat_start if heartbeat_start is not None else self._ctl_start
        self.uses_ctl = heartbeat_stop is None and heartbeat_start is None
        self._lock = threading.RLock()
        self._op_lock = threading.Lock()
        self._state = 'ONLINE'
        self.since_epoch = time.time()
        self.since = _iso_utc(self.since_epoch)
        self.last_error = None

    @property
    def state(self):
        with self._lock:
            return self._state

    def describe(self):
        """协议 ``sleep_state`` 的载荷；``silence_ms`` 是当前真实静默时长（无回传为 None）。"""
        with self._lock:
            state = self._state
            since = self.since
            since_epoch = self.since_epoch
            last_error = self.last_error
        return dict(state=state, since=since, since_epoch=since_epoch,
                    silence_ms=self.silence_ms(), last_error=last_error)

    def silence_ms(self):
        feedback_at = self.service.feedback_at
        if feedback_at is None:
            return None
        age = self.clock() - feedback_at
        if not math.isfinite(age) or age < 0:
            return None
        return int(round(age * 1000.0))

    def _set_state(self, state, error=None):
        if state not in SLEEP_STATES:
            raise ValueError('unknown sleep state: ' + state)
        with self._lock:
            self._state = state
            self.since_epoch = time.time()
            self.since = _iso_utc(self.since_epoch)
            self.last_error = error
            since = self.since
        LOG.info('SLEEP state=%s since=%s', state, since)

    def _run_ctl(self, action):
        """跑 heartbeat-v2.sh <action>：0/3 算成功（3 = 未运行/已在运行），超时 kill。"""
        try:
            proc = subprocess.Popen(
                ['sh', self.heartbeat_ctl, action],
                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError as exc:
            LOG.error('HEARTBEAT %s spawn failed: %s', action, exc)
            return False
        try:
            code = proc.wait(8)
        except subprocess.TimeoutExpired:
            try:
                proc.kill()
                proc.wait()
            except Exception:
                LOG.exception('HEARTBEAT %s kill failed', action)
            LOG.error('HEARTBEAT %s timeout', action)
            return False
        ok = code in (0, 3)
        LOG.info('HEARTBEAT %s rc=%d ok=%s', action, code, ok)
        return ok

    def _ctl_stop(self):
        return self._run_ctl('stop')

    def _ctl_start(self):
        return self._run_ctl('start')

    def _heartbeat_pids(self):
        """扫 /proc 找真正在跑心跳脚本的进程（按脚本名，不看 --mark 口径）。

        心跳可能由 watchdog-v2.sh 用它的默认 ``--mark heartbeat-send.py`` 拉起，
        而 heartbeat-v2.sh 的 MARK 默认是 ``canlink heartbeat``；此时
        ``heartbeat-v2.sh stop/status`` 认不出进程。服务要控得住心跳，必须自己复核。
        """
        pids = []
        try:
            entries = os.listdir('/proc')
        except OSError:
            return pids
        me = os.getpid()
        wanted = SLEEP_HEARTBEAT_MARK.encode('ascii')
        for name in entries:
            if not name.isdigit():
                continue
            pid = int(name)
            if pid == me:
                continue
            try:
                with open('/proc/%s/cmdline' % name, 'rb') as handle:
                    cmd = handle.read(4096)
            except (IOError, OSError):
                continue
            if wanted in cmd:
                pids.append(pid)
        return sorted(pids)

    def _terminate_pids(self, pids, grace=1.0):
        """SIGTERM → 等 ≤grace 秒 → SIGKILL；返回是否已全部退出。"""
        for pid in pids:
            try:
                os.kill(pid, signal.SIGTERM)
            except OSError:
                pass
        deadline = self.clock() + grace
        while self.clock() < deadline:
            if not self._heartbeat_pids():
                return True
            time.sleep(min(self.poll, .02))
        left = self._heartbeat_pids()
        for pid in left:
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass
        if left:
            time.sleep(min(.1, max(.02, self.poll * 5)))
            left = self._heartbeat_pids()
        return not left

    def _verify_started(self, ok):
        """心跳启动复核：至少一个实例在跑；多于一个就保留最新（pid 最大）的。"""
        pids = self._heartbeat_pids()
        if not pids:
            LOG.error('HEARTBEAT start verify=none rc_ok=%s', ok)
            return False
        if len(pids) > 1:
            LOG.warning('HEARTBEAT start duplicates=%s keep=%s', pids, pids[-1])
            self._terminate_pids(pids[:-1])
            pids = self._heartbeat_pids()
        return bool(pids)

    def _verify_stopped(self, ok):
        """心跳停止复核：进程必须真的没了（rc=0 不代表杀到了）。"""
        pids = self._heartbeat_pids()
        if pids:
            LOG.warning('HEARTBEAT stop leftover pids=%s rc_ok=%s', pids, ok)
            if not self._terminate_pids(pids):
                LOG.error('HEARTBEAT stop leftover survived pids=%s', pids)
                return False
            LOG.info('HEARTBEAT stop leftover killed')
        return ok and not self._heartbeat_pids()

    def _heartbeat(self, start):
        name = 'start' if start else 'stop'
        if self.uses_ctl and start:
            present = self._heartbeat_pids()
            if present:
                # 已在跑就别再 start：heartbeat-v2.sh 若认不出 --mark 会拉起第二个，
                # 两个 107 发送者 => 帧率翻倍，正是 b36-c04 记录的 107=78 现象。
                LOG.info('HEARTBEAT start already present pids=%s', present)
                return True
        func = self._heartbeat_start if start else self._heartbeat_stop
        try:
            ok = bool(func())
        except Exception:
            LOG.exception('HEARTBEAT %s raised', name)
            ok = False
        if self.uses_ctl:
            ok = self._verify_started(ok) if start else self._verify_stopped(ok)
        LOG.info('HEARTBEAT %s ok=%s', name, ok)
        return ok

    def _write_hold(self):
        path = self.hold_path
        directory = os.path.dirname(path)
        try:
            if directory:
                os.makedirs(directory, exist_ok=True)
            with open(path, 'w') as handle:
                handle.write('sleep %s\n' % _iso_utc(time.time()))
        except (IOError, OSError) as exc:
            LOG.error('HOLD write=%s fail=%s', path, exc)
            try:
                os.remove(path)
            except OSError:
                pass
            raise RequestError('E_NOT_READY', '无法写入休眠 hold 文件：%s' % exc)
        LOG.info('HOLD write=%s', path)

    def _remove_hold(self, reason=None):
        """删 hold；本来就不存在不算失败（返回 True）。"""
        path = self.hold_path
        try:
            os.remove(path)
        except OSError as exc:
            if getattr(exc, 'errno', None) == errno.ENOENT:
                return True
            LOG.error('HOLD remove=%s fail=%s', path, exc)
            return False
        LOG.info('HOLD remove=%s%s', path, '' if reason is None else ' reason=' + reason)
        return True

    def sync_from_disk(self):
        """启动清理：上次服务异常退出可能遗留 hold，不清掉看门狗会永远不拉心跳。"""
        if not os.path.exists(self.hold_path):
            return False
        return self._remove_hold('stale')

    def sleep(self):
        """进入休眠（阻塞，观测到 0x201 真停才返回）；失败抛 ``RequestError``。"""
        if not self._op_lock.acquire(False):
            LOG.warning('SLEEP fail reason=E_BUSY detail=operation_in_progress')
            raise RequestError('E_BUSY', '休眠/唤醒操作进行中')
        try:
            return self._sleep()
        finally:
            self._op_lock.release()

    def _sleep(self):
        state = self.state
        LOG.info('SLEEP request state=%s', state)
        if state != 'ONLINE':
            LOG.warning('SLEEP fail reason=E_BUSY state=%s', state)
            raise RequestError('E_BUSY', '从站状态 %s，不能休眠' % state)
        runtime = getattr(self.service, 'runtime', None)
        if runtime is None or getattr(runtime, 'failed', False):
            LOG.warning('SLEEP fail reason=E_NOT_READY detail=runtime')
            raise RequestError('E_NOT_READY', '发送通道未就绪，不能休眠')
        # 位置任务或点动占用时物理上不该睡（也不能把用户正在做的动作清掉）。
        if (getattr(runtime, 'position_path', None) is not None
                or getattr(runtime, 'holds', None)
                or getattr(runtime, 'pending', None)):
            LOG.warning('SLEEP fail reason=E_BUSY detail=motion_active')
            raise RequestError('E_BUSY', '位置任务或点动占用中，不能休眠')
        # 安全前置：先发三条 0x100#00，再确认位置路径/按住确实已清。
        try:
            runtime.send_stops()
        except RequestError:
            LOG.warning('SLEEP fail reason=E_NOT_READY detail=send_stops')
            raise
        if (getattr(runtime, 'position_path', None) is not None
                or getattr(runtime, 'holds', None)):
            LOG.warning('SLEEP fail reason=E_BUSY detail=stop_not_cleared')
            raise RequestError('E_BUSY', '运动未能清空，不能休眠')
        # 先写 hold 再停心跳：看门狗见到 hold 才不会立刻把心跳拉起来。
        self._write_hold()
        self._set_state('SLEEPING')
        if not self._heartbeat(False):
            # 停不下来就恢复现场：先删 hold 再恢复心跳，避免看门狗重复拉起。
            self._remove_hold('heartbeat_stop_failed')
            if self._heartbeat(True):
                self._set_state('ONLINE', 'heartbeat_stop_failed')
            else:
                self._set_state('FAULT', 'heartbeat_restore_failed')
            LOG.warning('SLEEP fail reason=heartbeat_stop_failed')
            raise RequestError('E_TIMEOUT', '心跳停止失败，已恢复现场')
        # 观测：不持 service.lock，只看 feedback_at 是否真的静默下来。
        started = self.clock()
        deadline = started + self.detect_window
        while True:
            now = self.clock()
            feedback_at = self.service.feedback_at
            if feedback_at is not None:
                age = now - feedback_at
                if math.isfinite(age) and age >= self.asleep_silence:
                    silence_ms = int(round(age * 1000.0))
                    self._set_state('ASLEEP')
                    LOG.info('SLEEP ok silence=%d', silence_ms)
                    return dict(state='slept', silence_ms=silence_ms)
            remaining = deadline - self.clock()
            if remaining <= 0:
                # #1 固件：心跳停了但 0x201 照发 => 无睡眠语义。清理必须先删 hold
                # 再恢复心跳，否则看门狗/顺序反了会重复拉起。
                self._remove_hold('no_sleep_semantics')
                if self._heartbeat(True):
                    self._set_state('ONLINE', 'no_sleep_semantics')
                else:
                    self._set_state('FAULT', 'heartbeat_restore_failed')
                LOG.warning('SLEEP fail reason=E_NO_SLEEP_SEMANTICS')
                raise RequestError(
                    'E_NO_SLEEP_SEMANTICS',
                    '当前固件无睡眠语义：观察 %.1f s 内 0x201 未停发' % self.detect_window)
            time.sleep(min(self.poll, max(.001, remaining)))

    def wake(self):
        """唤醒（阻塞，观测到新的 0x201 才返回）；失败抛 ``RequestError``。"""
        if not self._op_lock.acquire(False):
            LOG.warning('WAKE fail reason=E_BUSY detail=operation_in_progress')
            raise RequestError('E_BUSY', '休眠/唤醒操作进行中')
        try:
            return self._wake()
        finally:
            self._op_lock.release()

    def _wake(self):
        state = self.state
        LOG.info('WAKE request state=%s', state)
        if state not in ('ASLEEP', 'SLEEPING', 'FAULT'):
            LOG.warning('WAKE fail reason=E_BUSY state=%s', state)
            raise RequestError('E_BUSY', '状态 %s 无需唤醒' % state)
        requested = self.clock()
        self._set_state('WAKING')
        # 顺序固定：先起心跳（hold 还在，防看门狗重复拉起），再删 hold。
        if not self._heartbeat(True):
            self._remove_hold('heartbeat_start_failed')
            self._set_state('FAULT', 'heartbeat_start_failed')
            LOG.warning('WAKE fail reason=heartbeat_start_failed')
            raise RequestError('E_TIMEOUT', '心跳恢复失败，唤醒失败')
        started = self.clock()
        self._remove_hold()
        # 判据用「请求时刻之后的新帧」；超时窗口从心跳启动成功时刻算起，由于
        # started >= requested，总窗口天然不小于 wake_first_201（默认 2.0 s，卡片口径）。
        # 测试可注入更短值。
        deadline = started + self.wake_first_201
        while True:
            now = self.clock()
            feedback_at = self.service.feedback_at
            if feedback_at is not None and feedback_at > requested:
                first_201_ms = int(round((feedback_at - requested) * 1000.0))
                self._set_state('ONLINE')
                LOG.info('WAKE ok first_201=%d', first_201_ms)
                return dict(state='online', first_201_ms=first_201_ms)
            remaining = deadline - now
            if remaining <= 0:
                self._set_state('FAULT', 'wake_timeout')
                LOG.warning('WAKE fail reason=wake_timeout')
                raise RequestError(
                    'E_TIMEOUT', '%.1f s 内没有收到新的 0x201，唤醒超时' % self.wake_first_201)
            time.sleep(min(self.poll, max(.001, remaining)))


class UIService(object):
    def __init__(self, api=None, clock=None, feedback_timeout=0.3, read_only=False, stop_sender=None, jog_sender=None, calib=None, continuity=None, jog_interval_ms=None,
                 sleep_hold=None, heartbeat_ctl=None, heartbeat_stop=None, heartbeat_start=None,
                 sleep_asleep_silence=None, sleep_detect_window=None, sleep_wake_first_201=None):
        self.api = api or MotionAPI()
        self.clock = clock or self.api.clock
        if isinstance(feedback_timeout, bool) or not isinstance(feedback_timeout, (int, float)) or not math.isfinite(feedback_timeout) or feedback_timeout <= 0:
            raise ValueError('feedback_timeout must be finite and positive')
        self.feedback_timeout = feedback_timeout
        self.calib = calib if calib is not None else BASE
        self.continuity = continuity if continuity is not None else enc_continuity.EncContinuity()
        # b34-c02：单次 jog（L589 附近）与按住 hold（runtime 那条）共用的唯一间隔来源。
        if jog_interval_ms is None:
            self.jog_interval_ms = read_jog_interval_ms()
        else:
            if isinstance(jog_interval_ms, bool) or not isinstance(jog_interval_ms, int) or jog_interval_ms <= 0:
                raise ValueError('jog_interval_ms must be a positive integer')
            self.jog_interval_ms = jog_interval_ms
        self.jog_interval = self.jog_interval_ms / 1000.0
        self._last_feedback_counts = None
        self._settled_flushed = None
        self.feedback_at = None
        self.status_received = False
        self.status_at = None
        self.telemetry_locked = None
        self.change_log = []
        self.lock = threading.RLock()
        self.read_only = read_only
        self.stop_sender = stop_sender
        self.jog_sender = jog_sender
        self.runtime = None
        self.last_jog_at = None
        # 编码器基准失效检测（b32-c05）：从站复位后增量编码器归零，calib-base.json
        # 里的绝对计数锚点失效；判定成立后运动类请求一律拒绝，点动仍放行。
        self.base_guard = BaseGuard()
        self.refresh_base_guard()
        # b36-c05：休眠/唤醒状态机（sleep/wake/sleep_state）。默认值取模块常量；
        # 可注入 hold 路径、心跳控制与各超时，测试用短时长，板端用默认。
        self.sleep_wake = SleepWake(
            self, hold_path=sleep_hold, heartbeat_ctl=heartbeat_ctl,
            clock=self.clock,
            asleep_silence=sleep_asleep_silence, detect_window=sleep_detect_window,
            wake_first_201=sleep_wake_first_201,
            heartbeat_stop=heartbeat_stop, heartbeat_start=heartbeat_start)

    def refresh_base_guard(self):
        """把当前基准锚点同步给失效检测（启动加载基准、set_base 成功之后调用）。

        没有基准（出厂标定）时不检测：那时没有「绝对计数锚点」可言。
        """
        base = getattr(self.calib, 'base', None)
        if base is None:
            self.base_guard.detach()
            return None
        self.base_guard.attach((base['counts_a'], base['counts_b']))
        self.base_guard.set_at = base['set_at']
        return self.base_guard.describe()

    def _watch_base(self, counts, stamp):
        """每帧 0x201 判一次基准是否失效；首次失效记一行 WARNING（判据名 + 数值）。"""
        if not self.base_guard.active():
            return None
        if counts.get('A') is None or counts.get('B') is None:
            return None
        before = self.base_guard.stale
        state = self.base_guard.sample((int(counts['A']), int(counts['B'])), stamp)
        if state is not None and before is None:
            LOG.warning('base stale: %s %s', state['reason'], state['detail'])
        return state

    def _reject_if_base_stale(self):
        """运动类请求的前置闸门：基准失效即拒绝，一帧都不发（点动不走这里）。"""
        state = self.base_guard.describe()
        if state['stale']:
            raise RequestError('E_BASE_STALE', self.base_guard.message())

    def update_feedback(self, incoming, received_at=None, telemetry_locked=None):
        with self.lock:
            now = self.clock()
            stamp = now if received_at is None else received_at
            if isinstance(stamp, bool) or not isinstance(stamp, (int, float)) or not math.isfinite(stamp) or stamp > now:
                raise ValueError('invalid feedback timestamp')
            if telemetry_locked is not None and not isinstance(telemetry_locked, bool):
                raise ValueError('telemetry_locked must be bool or None')
            entries = incoming if isinstance(incoming, (list, tuple)) and not isinstance(incoming, frames.Frame) else [incoming]
            decoded = [proposal.decode(x) if isinstance(x, frames.Frame) else x for x in entries]
            if not decoded:
                raise ValueError('empty feedback')
            # b33-c02：回读计数入口（唯一一处）把原始 0x201 计数加上续接偏移，
            # 之后所有下游（姿态显示、位置目标、基准锚点、边界与故障判定）只见 virtual 计数。
            virtual_counts = None
            for index, item in enumerate(decoded):
                if item.get('type') == 'position_telemetry':
                    virtual = self.continuity.decide((item['enc_a'], item['enc_b']), stamp)
                    if virtual != (item['enc_a'], item['enc_b']):
                        converted = dict(item)
                        converted['enc_a'], converted['enc_b'] = virtual
                        decoded[index] = converted
                    virtual_counts = virtual
            self.api.read_status(decoded)
            if any(x.get('type') == 'position_telemetry' for x in decoded):
                self.feedback_at = stamp
            if any(x.get('type') == 'status' for x in decoded):
                self.status_received = True
                self.status_at = stamp
            if telemetry_locked is not None:
                self.telemetry_locked = telemetry_locked
            if self.runtime is not None:
                self.runtime.feedback_updated()
                if any(x.get('type') == 'position_telemetry' for x in decoded):
                    # b32-c05：每帧 0x201 判一次基准是否失效（复位签名 / 计数跳变）。
                    self._watch_base(self.runtime.counts, stamp)
            # b33-c02：节流持久化最近一次真实计数（变化且距上次 ≥2 s 才写）；
            # 写盘失败只记日志，绝不影响回传处理与主循环。另外，当一条运动刚停稳
            # （连读两帧计数相同且帧泵空闲）而节流窗口还没到时，补一次强制写：
            # 否则 last-enc 会落后最后一段运动最多 2 s，续接本身就带残差。
            if virtual_counts is not None:
                if virtual_counts != self._last_feedback_counts:
                    self._settled_flushed = None
                settled = (virtual_counts == self._last_feedback_counts
                           and self.continuity.last_saved != virtual_counts
                           and virtual_counts != self._settled_flushed
                           and getattr(self.runtime, 'position_path', None) is None
                           and not getattr(self.runtime, 'holds', None))
                if settled:
                    self._settled_flushed = virtual_counts
                self._last_feedback_counts = virtual_counts
                try:
                    self.continuity.maybe_save(virtual_counts, stamp, force=settled)
                except Exception:
                    LOG.warning('enc continuity: 持久化失败', exc_info=True)

    def _heartbeat(self):
        return self.api.heartbeat is not None and self.api.heartbeat() is True

    def _age(self):
        if self.feedback_at is None:
            return None
        age = self.clock() - self.feedback_at
        return age if math.isfinite(age) and age >= 0 else None

    def _fresh_limit(self):
        """回传「新鲜」的上限秒数：位置计划存活期间用 ``POSITION_FEEDBACK_GRACE``。

        从站在执行位置指令时整段静默（b32-c03：1.311 s，窗口内 201/202 一帧都没有），
        若仍按 0.3 s 报 ``feedback_fresh:false``，界面会在每次长计划中途闪「回读未就绪」。
        计划一结束就回到 0.3 s 的敏感度；计划外的请求另有各自的判据（见 ``_stale_feedback``）。
        """
        if self.runtime is not None and self.runtime.position_path is not None:
            return POSITION_FEEDBACK_GRACE
        return self.feedback_timeout

    def _status(self):
        age = self._age()
        fresh_limit = self._fresh_limit()
        continuity = self.continuity.status()
        enc_offset = [self.continuity.offset[0], self.continuity.offset[1]]
        if self.read_only and (self.feedback_at is None or not self.status_received):
            unknown = dict(angle_deg=None, counts=None, mode=None, duty=None,
                           fault=None, fault_messages=[])
            return dict(ready=False, heartbeat_active=self._heartbeat(),
                        feedback_fresh=False, feedback_age_ms=None,
                        telemetry_locked=None, lock_message=None,
                        enc_offset=enc_offset, continuity=continuity,
                        axes={'A': dict(unknown), 'B': dict(unknown)})
        axes = self.api.read_status([])
        result = dict(heartbeat_active=self._heartbeat(), feedback_fresh=age is not None and age <= fresh_limit,
                    feedback_age_ms=None if age is None else age * 1000,
                    telemetry_locked=self.telemetry_locked, lock_message='回传锁止，需复位' if self.telemetry_locked is True else None,
                    enc_offset=enc_offset, continuity=continuity,
                    axes=self._axis_entries(axes))
        if self.runtime is not None:
            # 限位/堵转快照：界面据此显示「接近限位 / 已到限位 / 疑似卡住」，
            # 不再只靠按下去被拒后弹一条错误。字段只读，不影响运动判据。
            result['limits'] = self.runtime.limit_status()
            hint = self.runtime.limit_hint()
            if hint:
                result['limit_hint'] = hint
        if self.read_only:
            result['ready'] = True
        return result

    @staticmethod
    def _axis_entries(axes):
        """Add plain-language fault text; only bit2 (telemetry locked) blocks jog."""
        entries = {}
        for key, value in axes.items():
            entry = value._asdict()
            messages = list(entry['fault_messages'])
            fault = entry['fault']
            if fault is not None:
                if fault & 1 and not any('自停' in message for message in messages):
                    messages.append('上次点动到点自停，属正常')
                if fault & 4 and not any('锁止' in message for message in messages):
                    messages.append('回传锁止，需复位')
            entry['fault_messages'] = messages
            entries[key] = entry
        return entries

    def _plan(self, plan):
        return dict(plan_id=plan.command_id, target_a=plan.target_a, target_b=plan.target_b, warnings=list(plan.warnings))

    def _position_entry(self, kind, payload):
        """home / move_angle：换算成 counts 后一律转成一次 position_path 提交。

        不新增「停栈直发位置帧」的路径：前伸补偿、死区、间距门禁、停止/急停/断连/
        故障抢占都仍由 start_position_path 与发送泵决定。角度到 counts 的换算只在
        服务端做一次（b31-c03 起统一走 ``shape_plan.KINEMATICS``，与 ``status.pose``
        同源），避免 UI 复制标定参数后两端漂移。b32-c05 起 home 的目标也走角度：
        ``default_pose_deg`` 经当前基准反算成 counts（``home_counts``），固定计数
        ``default_pose_counts`` 只是自检/显示用的参考值。b32-c06 起 home 的换算目标
        再加一个按行进方向定符号的偏置（``POSITION_HOME_BIAS``，见 ``_home_biased_target``），
        用来吃掉「固件死区 ±25 内的稳定欠走」；该偏置只作用于这条路径。
        """
        runtime = self.runtime
        now = self.clock()
        self._reject_if_base_stale()
        if runtime._stale_feedback(now) or runtime.counts['A'] is None or runtime.counts['B'] is None:
            raise RequestError('E_STALE_FEEDBACK', '回传过期')
        settle = None
        if kind == 'home':
            if payload:
                raise RequestError('E_INVALID_POSITION', 'home 不接受参数')
            nominal = self.api.home_counts()
            start = (runtime.counts['A'], runtime.counts['B'])
            desired, bias = _home_biased_target(nominal, start, home_bias())
            settle = dict(target=nominal, bias=bias)
        else:
            if set(payload) != {'angle_a', 'angle_b'}:
                raise RequestError('E_INVALID_POSITION', '需要 angle_a 与 angle_b 两个角度')
            angles = (payload['angle_a'], payload['angle_b'])
            for value in angles:
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise RequestError('E_INVALID_POSITION', '角度必须是有限实数')
                if not -360 <= value <= 360:
                    raise RequestError('E_INVALID_POSITION', '角度须在 -360 至 360 度之间')
            # 角度输入与姿态显示同一套标定（shape_plan）；不叠 residual——那是给
            # confirm_move 的旧环残差，position_path 自己已有前伸补偿，两套叠加会偏移。
            desired = (self.api.deg_to_counts(angles[0], 'A'), self.api.deg_to_counts(angles[1], 'B'))
        # 边界判在 raw 计数上（C-139）：desired 是 virtual，续接偏移大时
        # 「virtual 超 ±1716、raw 仍在范围内」的目标是合法的（位置帧发的是 raw）。
        offset = self.continuity.offset
        if any(abs(desired[index] - offset[index]) > self.api.config.limit_counts
               for index in (0, 1)):
            raise RequestError('E_LIMIT', '目标超出允许范围')
        start = (runtime.counts['A'], runtime.counts['B'])
        targets = _segment_targets(start, desired)
        if not targets:
            return dict(accepted=True, groups=0, already_in_band=True)
        if len(targets) > POSITION_MAX_POINTS:
            raise RequestError('E_DELTA', '目标过远，请分次下发')
        return runtime.start_position_path(dict(start=[start[0], start[1]], targets=targets),
                                           settle=settle)

    def _shape_entry(self, payload):
        """shape_path：服务端用五连杆模型算计划点，再交给 start_position_path。

        几何全是模型反算（低肘 IK + upper FK），不是板上量测。请求带 direction 时
        先按请求方向规划；只有 ``E_UNREACHABLE`` 才按 right→left→up→down 依次换向
        重试，第一个可达的方向即执行，回包带上实际使用的 ``direction``（b31-c03：
        默认姿态下 UI 固定发 right 会一点就失败）。``E_LIMIT`` 这类错误不换向。
        基准失效（b32-c05）时整条请求被 ``E_BASE_STALE`` 拒掉，一帧不发。
        """
        runtime = self.runtime
        now = self.clock()
        self._reject_if_base_stale()
        if runtime._stale_feedback(now) or runtime.counts['A'] is None or runtime.counts['B'] is None:
            raise RequestError('E_STALE_FEEDBACK', '回传过期')
        shape, size, direction = _shape_request(payload)
        start = (runtime.counts['A'], runtime.counts['B'])
        # 几何规划换到 raw 坐标（C-139）：位置模式的 ±limit_counts 是固件对 **raw**
        # 计数说的，而 start 是 virtual（raw + 续接偏移）。C-137 之后 B 轴显示坐标在
        # −1697、离 ±1716 只差 19 counts，继续拿 virtual 套边界会把「raw 还在范围内」
        # 的合法图形判成出界，IK 取 ±360 等价解、计划点跳到整圈另一侧，界面就看到
        # 「目标过远」。规划完再平移回 virtual，交给同一个 position_path 调度器。
        offset = self.continuity.offset
        raw_start = (start[0] - offset[0], start[1] - offset[1])
        kinematics = shape_plan.kinematics_for_offset(offset)
        raw_targets, used = None, direction
        for candidate in shape_plan.direction_order(direction):
            try:
                raw_targets = shape_plan.plan_shape(shape, size, candidate, raw_start,
                                                    kinematics=kinematics)
            except shape_plan.ShapeError as error:
                if error.code != 'E_UNREACHABLE':
                    raise RequestError(error.code, error.message)
                continue
            used = candidate
            break
        if raw_targets is None:
            raise RequestError('E_UNREACHABLE', shape_plan.UNREACHABLE_ALL_MESSAGE)
        targets = [(pair[0] + offset[0], pair[1] + offset[1]) for pair in raw_targets]
        if not targets:
            return dict(accepted=True, groups=0, already_in_band=True, direction=used)
        # 几何计划点 → 计数域加密（每段 ≤POSITION_SHAPE_STEP）。不加密的话近奇异位形
        # 的单段上千 counts 会被 start_position_path 的 1..200 门禁拒成 E_DELTA。
        points = _densify_targets(start, targets, POSITION_SHAPE_STEP)
        if len(points) > POSITION_MAX_POINTS:
            raise RequestError('E_DELTA', '计划点过多，请缩小图形')
        # 位形条件门禁（b31-c06）：加密后的计划若把某一轴拉开超过 POSITION_SHAPE_MAX_SPAN，
        # 说明当前位形下这个图形要机器人硬转（近奇异/取错分支的典型量级是 1200–1500 counts），
        # 直接拒掉，不发任何位置帧。span 含起点：用户关心的是「从现在这台姿态要转多少」。
        spans = _plan_spans(start, points)
        if max(spans) > POSITION_SHAPE_MAX_SPAN:
            raise RequestError('E_DELTA', '当前位形接近奇异：画这个图形需要单轴关节转动 %d counts'
                                          '（上限 %d），请先点「恢复默认姿态」再试'
                                          % (max(spans), POSITION_SHAPE_MAX_SPAN))
        try:
            result = runtime.start_position_path(dict(start=[start[0], start[1]], targets=points))
        except RequestError as error:
            # 只有「前伸补偿后单帧指令超过 200」还有救：把步长降一档重排一次；
            # 别的 E_DELTA（越界、点数、间距）缩小步长只会更糟，原样抛出。
            if error.code != 'E_DELTA' or '前伸补偿' not in error.message:
                raise
            points = _densify_targets(start, targets, POSITION_SHAPE_STEP_FALLBACK)
            if len(points) > POSITION_MAX_POINTS:
                raise
            result = runtime.start_position_path(dict(start=[start[0], start[1]], targets=points))
        result['direction'] = used
        return result

    def _pose(self):
        """实时姿态：link_deg 与 tip_cm；无回读返回 None，不可解时 tip_cm=None。"""
        if self.runtime is None:
            return None
        counts = (self.runtime.counts['A'], self.runtime.counts['B'])
        if counts[0] is None or counts[1] is None:
            return None
        # 姿态与图形同一把尺子（C-139）：角度在 raw 坐标里算，续接偏移只平移坐标、
        # 不改变同一物理姿态的角度；这样 ±1716 判的是固件真正的位置范围，
        # 「virtual 越界但 raw 正常」不会再被误报成越界。
        offset = self.continuity.offset
        raw = (counts[0] - offset[0], counts[1] - offset[1])
        kinematics = shape_plan.kinematics_for_offset(offset)
        try:
            angles = kinematics.counts_to_angles(raw)
            out_of_range = False
        except (ValueError, TypeError):
            # 轴被点动推出 ±COUNT_LIMIT 后旧实现直接返回 None，界面姿态画布整块消失，
            # 业主看到的「实时姿态没了」即此（C-131 副作用 + 2026-11-22 复发）。
            # 线性标定对任意整数计数都有定义，故仍给角度与臂形，只把可解性判为 false。
            try:
                angles = kinematics.counts_to_angles_unchecked(raw)
            except (ValueError, TypeError):
                return None
            out_of_range = True
        try:
            tip = kinematics.forward(angles, shape_plan.FK_BRANCH)
        except ValueError:
            return dict(link_deg=list(angles), tip_cm=None, reachable=False,
                        counts_out_of_range=out_of_range)
        return dict(link_deg=list(angles), tip_cm=list(tip), reachable=True,
                    counts_out_of_range=out_of_range)

    def raw_target(self, axis, value):
        """位置指令出口（唯一一处）：virtual 目标 → 0x103/0x104 的原始目标。

        续接偏移生效时，服务内部一切目标都在 virtual 坐标；只有真正组帧前才减偏移，
        所以点动（速度帧）不受影响，位置帧的走向/间距/前伸补偿也全部保持 virtual 语义。
        """
        index = 0 if axis == 'A' else 1
        return int(value - self.continuity.offset[index])

    def _set_base(self, payload=None):
        """set_base：把当前「计数 + 姿态角」写成基准并存到板端文件。

        先写盘、成功后才切换内存映射：写失败时既不改内存也不改回包语义，
        UI 看到的就是真实结果。重复调用幂等（同一锚点推导出同一组 zero）。

        b32-c05 起接受**可选**的 ``angle_a``/``angle_b``：操作员把臂摆到已知姿态
        （例如默认姿态）时直接声明该姿态的角度，比「按当前显示角度反推」更可靠——
        从站复位后显示本身就是错的，此时只有已知角度能把基准重新锚到物理真值上。
        b33-c02 起把这条从「可选」收紧为「失效时必需」：基准已失效而没给已知角度时
        直接拒绝（``E_BASE_STALE``），避免把错显示固化成基准（卡片描述的累积漂移洞）。
        基准正常时仍可不带角度，行为与旧版一致；成功即清除 ``base_stale`` 并重锚
        ``last-enc.json`` 的参照（旧参照随新坐标作废）。
        """
        runtime = self.runtime
        if runtime is None:
            raise RequestError('E_NOT_READY', '没有实时回传，不能设基准')
        if runtime._stale_feedback(self.clock()) or runtime.counts['A'] is None or runtime.counts['B'] is None:
            raise RequestError('E_STALE_FEEDBACK', '回传未就绪，不能设基准')
        payload = {} if payload is None else payload
        if not isinstance(payload, dict):
            raise RequestError('E_NOT_READY', 'set_base 的 payload 必须是对象')
        if set(payload) - {'angle_a', 'angle_b'}:
            raise RequestError('E_NOT_READY', 'set_base 只接受可选的 angle_a/angle_b')
        counts = (runtime.counts['A'], runtime.counts['B'])
        declared = None
        if 'angle_a' in payload or 'angle_b' in payload:
            if set(payload) != {'angle_a', 'angle_b'}:
                raise RequestError('E_INVALID_POSITION', '已知角度需要 angle_a 与 angle_b 一起给')
            declared = (payload['angle_a'], payload['angle_b'])
            for value in declared:
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise RequestError('E_INVALID_POSITION', '角度必须是有限实数')
                if not -360 <= value <= 360:
                    raise RequestError('E_INVALID_POSITION', '角度须在 -360 至 360 度之间')
        if self.base_guard.describe()['stale'] and declared is None:
            # b33-c02 堵洞：失效时的「当前显示角度」本身就是错的，拿它反推基准会把
            # 错显示固化。必须由操作员声明物理已知角度；Qt 现有按钮不传角度，因此
            # 失效期间点「标定零点」会看到这条拒绝，而不是静默写坏基准。
            raise RequestError('E_BASE_STALE', '编码器基准已失效：请把臂摆到已知姿态，'
                                               '并用已知角度标定（需同时给出 angle_a/angle_b）')
        try:
            angles = declared if declared is not None else self.calib.angles_at(counts)
            base = self.calib.build(counts, angles)
            self.calib.save(base)
        except ValueError as error:
            raise RequestError('E_NOT_READY', str(error))
        was_stale = self.base_guard.describe()
        self.calib.activate(base)
        self.refresh_base_guard()
        # 基准锚点变了 ⇒ 坐标续接的旧参照失效；把当前 virtual 计数立即写成新参照。
        self.continuity.rebase(counts, self.clock())
        LOG.info('基准已保存到 %s：A=%d/B=%d 计数 → %.4f°/%.4f°%s',
                 self.calib.path, base['counts_a'], base['counts_b'],
                 base['angle_a'], base['angle_b'],
                 '（已知角度）' if declared is not None else '')
        if was_stale['stale']:
            LOG.info('base ok: 锚点 A=%d/B=%d（%s），base_stale 已清除（原判据 %s：%s）',
                     base['counts_a'], base['counts_b'], base['set_at'],
                     was_stale['reason'], was_stale['detail'])
        return dict(ok=True, base=self.calib.describe())

    def dispatch(self, kind, payload):
        # b36-c05：休眠/唤醒在 with self.lock 之外处理。sleep/wake 会阻塞等待 0x201
        # 观测（最长 detect_window / wake_first_201），持 service.lock 会让
        # update_feedback 取不到锁、回传停更，把自己误判成静默。sleep_state 只读状态。
        if kind in ('sleep', 'wake', 'sleep_state'):
            return self._sleep_dispatch(kind, payload)
        with self.lock:
            try:
                # 休眠闸门：非 ONLINE 时运动命令一律拒（固件睡态会丢帧，必须在服务层拦住）。
                # stop/estop/status/hello/config_get/set_base/cancel 不受影响。
                if self.sleep_wake.state != 'ONLINE' and kind in SLEEP_MOTION_KINDS:
                    raise RequestError('E_BUSY', '从站休眠中，运动命令会被丢弃')
                # b32-c05：基准失效时，位置/图形/默认姿态/底层位置目标一律拒绝，一帧都不发；
                # 点动仍放行（用户要靠它把臂摆到可标定的姿态），停止/急停/设基准也不拦。
                if kind in ('position_path', 'home', 'move_angle', 'shape_path', 'plan', 'confirm'):
                    self._reject_if_base_stale()
                if kind == 'position_path' and self.runtime and (
                        self.runtime.position_rehearsal or self.runtime.position_path_enabled):
                    return self.runtime.start_position_path(payload)
                if kind in ('home', 'move_angle') and self.runtime and (
                        self.runtime.position_rehearsal or self.runtime.position_path_enabled):
                    return self._position_entry(kind, payload)
                if kind == 'shape_path' and self.runtime and (
                        self.runtime.position_rehearsal or self.runtime.position_path_enabled):
                    return self._shape_entry(payload)
                if self.read_only and kind not in ('hello', 'status', 'config_get', 'set_base', 'stop', 'estop', 'jog', 'jog_hold', 'jog_release', 'jog_release_all'):
                    raise RequestError('E_NOT_READY', '实时模式不支持此请求')
                if self.read_only and kind in ('jog', 'jog_hold', 'jog_release', 'jog_release_all', 'stop', 'estop') and self.runtime is not None and self.runtime.failed:
                    raise RequestError('E_NOT_READY', '发送通道故障，已进入故障态')
                if self.read_only and kind in ('jog_hold', 'jog_release', 'jog_release_all'):
                    if self.runtime is None:
                        raise RequestError('E_NOT_READY', '连续操控通道不可用')
                    if kind == 'jog_hold':
                        return self.runtime.hold(payload)
                    if kind == 'jog_release':
                        return self.runtime.release(payload)
                    return self.runtime.release_all(payload)
                if self.read_only and kind in ('stop', 'estop'):
                    if self.stop_sender is None:
                        raise RequestError('E_NOT_READY', '停止通道不可用')
                    self.stop_sender()
                    return dict(stopped=True)
                if self.read_only and kind == 'jog':
                    if set(payload) - {'axis', 'direction'} or 'direction' not in payload or type(payload['direction']) is not int or payload['direction'] not in (-1, 1):
                        raise RequestError('E_INVALID_JOG', '仅接受 direction=1 或 -1，不接受占空比或时长')
                    axis_name = payload.get('axis', 'A')
                    if axis_name not in ('A', 'B'):
                        raise RequestError('E_INVALID_JOG', '轴必须是 A 或 B')
                    direction = payload['direction']
                    if self.jog_sender is None:
                        raise RequestError('E_NOT_READY', '点动通道不可用')
                    if self.last_jog_at is not None:
                        elapsed = self.clock() - self.last_jog_at
                        if elapsed < self.jog_interval:
                            raise RequestError(
                                'E_JOG_INTERVAL',
                                '两次点动须间隔至少 %.1f 秒，还需 %d ms' % (
                                    self.jog_interval, _remaining_ms(self.jog_interval_ms, elapsed)))
                    if not self._heartbeat():
                        raise RequestError('E_NO_HEARTBEAT', '停止帧心跳未就绪')
                    status = self._status()
                    if (not status['feedback_fresh'] or self.status_at is None or
                            not 0 <= self.clock() - self.status_at <= 1.5):
                        raise RequestError('E_STALE_FEEDBACK', '回传未就绪或已过期')
                    axis = status['axes'][axis_name]
                    if axis['fault'] is None:
                        raise RequestError('E_AXIS_FAULT', axis_name + ' 轴故障状态未知')
                    if axis['fault'] & 4:
                        raise RequestError('E_AXIS_FAULT', axis_name + ' 轴回传锁止，需复位')
                    counts = axis['counts']
                    sign = self.api.config.direction_a if axis_name == 'A' else self.api.config.direction_b
                    raw = None if counts is None else counts - self.continuity.offset[0 if axis_name == 'A' else 1]
                    if raw is None or (abs(raw) >= POSITION_LIMIT and raw * sign * direction >= 0):
                        raise RequestError('E_LIMIT', axis_name + ' 轴已到软限位，请向回收方向点动')
                    self.jog_sender(axis_name, direction)
                    self.last_jog_at = self.clock()
                    return dict(accepted=True, axis=axis_name, direction=direction)
                if kind == 'set_base':
                    return self._set_base(payload)
                if kind == 'hello':
                    if self.read_only:
                        return dict(version='0.1', firmware_requirement='#1 telemetry 0x201/0x202',
                                    firmware_verified=False, zero_supported=False, dry_run=False,
                                    telemetry_live=True, motion_enabled=True)
                    return dict(version='0.1', firmware_requirement='magic=0x43414E31; 0x105 atomic targets, 0x107 heartbeat, 0x201/0x202 v1; 0x106 capability configured locally',
                                firmware_verified=False, zero_supported=self.api.config.zero_supported, dry_run=self.api.dry_run)
                if kind == 'status':
                    status = self._status()
                    # 软件基准（b31-c01）：界面用它显示「当前锚点/来源/设置时间」；
                    # 恒存在，不动既有字段。
                    status['base'] = self.calib.describe()
                    # b32-c05：基准失效状态（判据名 + 数值）。界面据此提示
                    # 「编码器基准已失效，请先标定零点」；点动允许但默认姿态等被拒。
                    guard = self.base_guard.describe()
                    status['base_stale'] = guard['stale']
                    status['base_stale_detail'] = guard
                    if self.runtime is not None:
                        status['pose'] = self._pose()
                    if self.runtime and (self.runtime.position_rehearsal or self.runtime.position_path_enabled):
                        status['position_path'] = self.runtime.position_path_status()
                        # b32-c05：default_pose_counts 是「按当前 base 的参考计数」，
                        # 运动目标由角度反算，另给字段，界面/自检都不必再猜。
                        status['default_pose_counts'] = list(self.api.home_reference_counts())
                        status['default_pose_target_counts'] = list(self.api.home_counts())
                        # b32-c06：home 落点偏置幅值（只对 home 生效，符号由行进方向定）。
                        status['home_bias'] = dict(home_bias())
                        status['default_pose_deg'] = list(self.api.config.default_pose_deg)
                        status['counts_per_rev'] = self.api.config.counts_per_rev
                    return status
                if kind == 'config_get':
                    return dict(config=json.loads(self.api.config.to_json()), change_log=list(self.change_log))
                if kind == 'config_set':
                    changes = payload.get('config')
                    if not isinstance(changes, dict):
                        raise RequestError('E_NOT_READY', 'config 必须是对象')
                    allowed = {'direction_a', 'direction_b', 'residual_a', 'residual_b', 'zero_offset_a',
                               'zero_offset_b', 'default_pose_deg', 'default_pose_counts'}
                    if set(changes) - allowed:
                        raise RequestError('E_NOT_READY', '该配置项只能在本机启动时配置')
                    old = json.loads(self.api.config.to_json())
                    new = dict(old)
                    new.update(changes)
                    config = MotionConfig(**new)
                    if any(old[k] != new[k] for k in ('direction_a', 'direction_b')) and payload.get('confirm_direction') is not True:
                        raise RequestError('E_NOT_READY', '修改方向需要明确确认')
                    self.api.cancel()
                    self.api.config = config
                    self.change_log.append(dict(before=old, after=json.loads(config.to_json())))
                    return dict(config=json.loads(config.to_json()), change_log=list(self.change_log))
                if kind == 'plan':
                    return self._plan(self.api.plan_angles(payload['angle_a'], payload['angle_b']))
                if kind == 'home':
                    return self._plan(self.api.go_home())
                if kind == 'confirm':
                    if self.continuity.offset != (0, 0):
                        # 0x105 的目标由 MotionAPI 直接组帧，不经过 raw_target 出口；
                        # 续接偏移生效时继续下发会把 virtual 目标当原始计数，明确拒绝。
                        raise RequestError('E_NOT_READY', '编码器坐标已续接，plan/confirm（0x105）暂不支持；请用 home / move_angle')
                    plan = self.api._plan
                    if plan is None or payload.get('plan_id') != plan.command_id:
                        raise RequestError('E_PLAN_UNKNOWN', '计划不存在或已失效')
                    now = self.api.clock()
                    if now < self.api._plan_time or now - self.api._plan_time >= self.api.plan_ttl:
                        self.api.cancel()
                        raise RequestError('E_PLAN_EXPIRED', '计划已过期，请重新规划')
                    if self.telemetry_locked is True:
                        raise RequestError('E_NOT_READY', '回传锁止，需复位')
                    if not self._heartbeat():
                        raise RequestError('E_NO_HEARTBEAT', '心跳未开启，不能确认运动')
                    age = self._age()
                    if age is None or age > self.feedback_timeout:
                        raise RequestError('E_STALE_FEEDBACK', '位置回传不新鲜，不能确认运动')
                    self.api.confirm_move(payload.get('plan_id'))
                    return dict(confirmed=True)
                if kind == 'cancel':
                    self.api.cancel()
                    return dict(cancelled=True)
                if kind == 'zero':
                    self.api.request_zero()
                    return dict(requested=True)
                if kind == 'estop':
                    self.api.emergency_stop()
                    return dict(stopped=True)
                raise RequestError('E_NOT_READY', '未知命令')
            except NotSupported:
                raise RequestError('E_ZERO_UNSUPPORTED', '当前固件未启用校零能力')
            except (ValueError, KeyError, TypeError) as exc:
                msg = str(exc)
                if 'delta' in msg:
                    raise RequestError('E_DELTA', '目标过远，请分段')
                if 'limit' in msg or 'int32' in msg:
                    raise RequestError('E_LIMIT', '目标超出允许范围')
                raise RequestError('E_NOT_READY', '请求参数无效：' + msg)
            except RuntimeError as exc:
                if '心跳' in str(exc):
                    raise RequestError('E_NO_HEARTBEAT', '心跳未开启，不能确认运动')
                if 'expired' in str(exc):
                    raise RequestError('E_PLAN_EXPIRED', '计划已过期，请重新规划')
                LOG.exception('service runtime error')
                raise RequestError('E_INTERNAL', '服务内部错误，请查看日志')

    def _sleep_dispatch(self, kind, payload):
        """三条休眠协议的入口；payload 必须为空 dict（不接受任何参数）。"""
        if payload:
            raise RequestError('E_NOT_READY', '休眠命令不接受参数')
        if kind == 'sleep_state':
            return self.sleep_wake.describe()
        if kind == 'sleep':
            return self.sleep_wake.sleep()
        return self.sleep_wake.wake()

    def client_joined(self, session=None):
        """New UI client owns the shared pump; readback does not need a restart."""
        if self.read_only and self.runtime is not None:
            self.runtime.client_joined(session)

    def disconnect(self, session=None):
        """A UI client left: stop motion, clear pending motion, keep the pump alive.

        Only LiveTelemetry.close() is the whole-process stop path. The session
        token lets a superseded connection leave without touching the new one.
        """
        with self.lock:
            self.api.cancel()
            if self.read_only:
                if self.runtime is not None:
                    self.runtime.client_disconnect(session)
                return
            try:
                self.api.emergency_stop()
            except Exception:
                LOG.exception('disconnect stop failed')


def response(request_id, kind, payload=None, error=None):
    if error is not None:
        return dict(id=request_id, type=kind, ok=False, error=dict(code=error.code, message=error.message))
    return dict(id=request_id, type=kind, ok=True, payload=payload)


def encode(obj):
    return (json.dumps(obj, ensure_ascii=False, allow_nan=False) + '\n').encode('utf-8')


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        self.request.settimeout(2.0)
        buf = b''
        self.last_id = -1
        token = self.server.open_session(self.request)
        try:
            while True:
                try:
                    chunk = self.request.recv(4096)
                except socket.timeout:
                    break
                if not chunk:
                    break
                buf += chunk
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    if len(line) > MAX_LINE:
                        self.request.sendall(encode(response(None, None, error=RequestError('E_NOT_READY', '请求行过长'))))
                        return
                    self._handle_line(line, token)
                if len(buf) > MAX_LINE:
                    self.request.sendall(encode(response(None, None, error=RequestError('E_NOT_READY', '请求行过长'))))
                    return
        except (ConnectionError, OSError):
            LOG.info('client disconnected during response', exc_info=True)
        finally:
            # A superseded connection cleans nothing: the new session already
            # owns the stop/motion state. Only the current session may leave.
            self.server.close_session(token)

    def _handle_line(self, line, token):
        request_id, kind = None, None
        try:
            def unique(items):
                result = {}
                for key, value in items:
                    if key in result:
                        raise ValueError('duplicate JSON key: ' + key)
                    result[key] = value
                return result
            def finite_float(text):
                value = float(text)
                if not math.isfinite(value):
                    raise ValueError('non-finite JSON number')
                return value
            req = json.loads(line.decode('utf-8'), object_pairs_hook=unique,
                             parse_float=finite_float,
                             parse_constant=lambda x: (_ for _ in ()).throw(ValueError('non-finite JSON')))
            if not isinstance(req, dict):
                raise ValueError('request must be an object')
            request_id, kind = req.get('id'), req.get('type')
            if isinstance(request_id, bool) or not isinstance(request_id, int) or request_id < 0 or not isinstance(kind, str) or not isinstance(req.get('payload'), dict):
                raise ValueError('id must be a nonnegative integer; type and payload are required')
            if request_id <= self.last_id:
                raise ValueError('id must increase strictly within the connection')
            self.last_id = request_id
            if kind == 'jog':
                LOG.info('jog request id=%s payload=%s', request_id, req['payload'])
            result = response(request_id, kind, self.server.dispatch_for(token, kind, req['payload']))
            if kind == 'jog':
                LOG.info('jog accepted id=%s direction=%s', request_id, req['payload']['direction'])
        except (UnicodeDecodeError, ValueError) as exc:
            result = response(request_id, kind, error=RequestError('E_NOT_READY', '无效的 UTF-8 或 JSON 请求：' + str(exc)))
        except RequestError as exc:
            result = response(request_id, kind, error=exc)
        except Exception:
            LOG.exception('unexpected request failure')
            result = response(request_id, kind, error=RequestError('E_INTERNAL', '服务内部错误，请查看日志'))
        self.request.sendall(encode(result))


class Server(socketserver.ThreadingMixIn, socketserver.TCPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, service):
        self.service = service
        self.session_lock = threading.Lock()
        self.session_counter = 0
        self.current_session = None  # (token, request)
        socketserver.TCPServer.__init__(self, address, Handler)

    def open_session(self, request):
        """Give the newest connection sole control and retire the previous one.

        The board has a single UI; a quick mode switch can reconnect while the
        old Handler is still parked in its 2 s recv window. Rejecting the
        newcomer would leave the UI unavailable until the user pressed the
        mode button again, so the newest connection preempts instead. There is
        still exactly one active client at any moment.
        """
        with self.session_lock:
            self.session_counter += 1
            token = self.session_counter
            previous = self.current_session
            self.current_session = (token, request)
        self._retire(previous)
        self.service.client_joined(token)
        return token

    def dispatch_for(self, token, kind, payload):
        """Only the current session may issue requests; stale buffered lines are refused.

        Holding session_lock across dispatch closes the race where a retired
        connection sets motion after the takeover stop already ran.
        """
        with self.session_lock:
            if self.current_session is None or self.current_session[0] != token:
                raise RequestError('E_NOT_READY', '连接已被新客户端接管')
            return self.service.dispatch(kind, payload)

    def close_session(self, token):
        with self.session_lock:
            if self.current_session is None or self.current_session[0] != token:
                return False
            self.current_session = None
        self.service.disconnect(token)
        return True

    def _retire(self, previous):
        if previous is None:
            return
        token, request = previous
        LOG.info('new client takes over; retiring session %s', token)
        try:
            self.service.disconnect(token)
        except Exception:
            LOG.exception('retired client stop failed')
        # shutdown() wakes a recv blocked in the old Handler before close().
        try:
            request.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            request.close()
        except OSError:
            pass


def make_server(host='127.0.0.1', port=47800, service=None):
    address = ipaddress.ip_address(host)
    if address.version != 4 or not address.is_loopback:
        raise ValueError('host must be a literal IPv4 loopback address')
    return Server((host, port), service or UIService())


def _position_distance(first, second):
    return max(abs(a-b) for a, b in zip(first, second))


def _segment_targets(current, target):
    """把一次角度目标拆成每轴每段 ≤POSITION_ANGLE_LEG 的线性插值计划点。

    段数按最大轴距离取整，整数插值保证末点精确等于目标、每个相邻段 ≤160 counts
    （整数分配的最大段距 = ceil(轴距/段数) ≤ 160）。返回空列表表示目标已在死区内，
    不需要再发帧；这些点随后都交给 start_position_path 统一校验与调度。
    """
    maxd = _position_distance(current, target)
    if maxd <= POSITION_DEADBAND:
        return []
    count = int(math.ceil(maxd / float(POSITION_ANGLE_LEG)))
    return [[current[0] + (target[0] - current[0]) * step // count,
             current[1] + (target[1] - current[1]) * step // count]
            for step in range(1, count + 1)]


def _parse_home_bias(text):
    """解析 ``S16_HOME_BIAS``：``A=8,B=17`` / ``8,17`` / ``8;17`` 都接受。

    必须两轴都给（带轴名时顺序任意，不带轴名时按 A,B），整数，0..``POSITION_HOME_BIAS_MAX``。
    解析失败抛 ``ValueError``，由 ``home_bias()`` 退回默认并记一行 WARNING。
    """
    tokens = [token.strip() for token in text.replace(';', ',').split(',') if token.strip()]
    if not tokens:
        raise ValueError('空值')
    if all('=' not in token for token in tokens):
        if len(tokens) != 2:
            raise ValueError('不带轴名时须给两个数（A,B）')
        values = {'A': tokens[0], 'B': tokens[1]}
    else:
        values = {}
        for token in tokens:
            axis, separator, number = token.partition('=')
            if not separator:
                raise ValueError('带轴名时必须每个都给 A=/B=：%r' % token)
            axis = axis.strip().upper()
            if axis not in ('A', 'B'):
                raise ValueError('轴名只能是 A/B：%r' % token)
            if axis in values:
                raise ValueError('轴 %s 给了两次' % axis)
            values[axis] = number.strip()
        if set(values) != set('AB'):
            raise ValueError('要同时给 A 与 B')
    bias = {}
    for axis in 'AB':
        number = int(values[axis])
        if not 0 <= number <= POSITION_HOME_BIAS_MAX:
            raise ValueError('幅值须在 0..%d counts：%r' % (POSITION_HOME_BIAS_MAX, values[axis]))
        bias[axis] = number
    return bias


def home_bias():
    """当前生效的 home 落点偏置幅值（counts，两轴都非负）。

    默认 ``POSITION_HOME_BIAS``；环境变量 ``S16_HOME_BIAS`` 可现场改数（不必重新打包，
    见 C-109）。每次调用都读环境变量，非法值退回默认并记一行 WARNING——偏置是
    精度微调，不该因为一个打错的变量让 home 报错。
    """
    text = os.environ.get('S16_HOME_BIAS')
    if not text:
        return dict(POSITION_HOME_BIAS)
    try:
        return _parse_home_bias(text)
    except (TypeError, ValueError) as error:
        LOG.warning('S16_HOME_BIAS=%r 无法解析（%s），改用默认偏置 %s', text, error, POSITION_HOME_BIAS)
        return dict(POSITION_HOME_BIAS)


def _home_biased_target(nominal, start, magnitude):
    """home 的带符号偏置：幅值取实测欠走量，符号取**行进方向**。

    板端残差规律（C-109）：计数递增时稳定欠走（回读停在目标下沿，err<0），
    递减时稳定过冲到死区上沿（err>0）。所以「目标比当前大」就命令
    ``目标 + 幅值``，「目标比当前小」就命令 ``目标 − 幅值``，让物理落点回到名义目标。
    返回 ``(带偏置目标, 带符号偏置)``；某轴起点与目标相等时不加偏置。
    """
    target, bias = [], {}
    for index, axis in enumerate('AB'):
        if nominal[index] == start[index]:
            bias[axis] = 0
        else:
            bias[axis] = magnitude[axis] if nominal[index] > start[index] else -magnitude[axis]
        target.append(int(nominal[index]) + bias[axis])
    return (target[0], target[1]), bias


def _plan_spans(start, points):
    """计划点（含起点）每轴 max−min，用来判「这一图形要机器人单轴转多少 counts」。"""
    counts_a = [start[0]] + [pair[0] for pair in points]
    counts_b = [start[1]] + [pair[1] for pair in points]
    return (max(counts_a) - min(counts_a), max(counts_b) - min(counts_b))


def _densify_targets(start, targets, step):
    """把模型给出的绝对计数计划点在计数域加密到每段 ≤step counts。

    shape_path 的计划点是几何口径（每条边 3 段），大图形或近奇异位形的相邻点仍可能差上千
    counts（b31-c05 修正分支后默认位形已落到 ≤168，但边界附近没有保证），直接交给
    start_position_path 会被「相邻目标 1..200 counts」门禁拒掉。
    这里对「起点→首点」和每对相邻计划点都做整数线性插值：段数取 ceil(轴距/step)，
    余数落在最后一段，因此

    - 每段最大单轴跨距 ≤ step（且恒 ≥1，不产生 0 跨距段）；
    - 每个原计划点都作为一个点出现，末点与计划末点逐计数相等。
    """
    points = []
    previous = (int(start[0]), int(start[1]))
    for target in targets:
        target = (int(target[0]), int(target[1]))
        maxd = _position_distance(previous, target)
        if maxd <= 0:
            continue
        count = int(math.ceil(maxd / float(step)))
        points.extend([previous[0] + (target[0] - previous[0]) * index // count,
                       previous[1] + (target[1] - previous[1]) * index // count]
                      for index in range(1, count + 1))
        previous = target
    return points


SHAPE_FIELDS = ('shape', 'size_cm', 'direction')


def _shape_request(payload):
    """校验并规范化 shape_path 的 payload；失败沿用 E_INVALID_POSITION。"""
    if not isinstance(payload, dict):
        raise RequestError('E_INVALID_POSITION', '图形请求必须是对象')
    unknown = set(payload) - set(SHAPE_FIELDS)
    if unknown:
        raise RequestError('E_INVALID_POSITION', '未知字段：' + ','.join(sorted(unknown)))
    shape = payload.get('shape')
    if shape not in ('line', 'rect'):
        raise RequestError('E_INVALID_POSITION', 'shape 只能是 line 或 rect')
    size = payload.get('size_cm')
    if size is None:
        size = list(shape_plan.DEFAULT_RECT_CM) if shape == 'rect' else [shape_plan.DEFAULT_LINE_CM, 0.0]
    if (not isinstance(size, (list, tuple)) or len(size) != 2 or
            any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
                for value in size)):
        raise RequestError('E_INVALID_POSITION', 'size_cm 必须是两个有限数字')
    if shape == 'line' and max(abs(size[0]), abs(size[1])) <= 0:
        raise RequestError('E_INVALID_POSITION', '直线长度必须为正')
    if shape == 'rect' and (size[0] <= 0 or size[1] <= 0):
        raise RequestError('E_INVALID_POSITION', '矩形宽高必须为正')
    direction = payload.get('direction', 'right')
    if direction not in shape_plan.DIRECTIONS:
        raise RequestError('E_INVALID_POSITION', 'direction 只能是 right/left/up/down')
    return shape, [float(size[0]), float(size[1])], direction


def _lead_delta(axis, distance, increasing):
    """把「要位移 distance counts」换算成「要下发 delta counts」。

    increasing 为指令方向（target-current > 0）时用递增表；否则用递减表。
    方向未知（distance 为 0）不进入本函数。
    """
    slope, intercept = (POSITION_LEAD_INC if increasing else POSITION_LEAD_DEC)[axis]
    return int(round((distance - intercept) / slope))


def _lead_target(axis, current, plan):
    """本帧目标＝计划点沿运动方向做前伸补偿的量。

    距离在死区内时不补偿，直接发计划点：死区内的补偿会把落点推出到点判据之外。
    """
    distance = plan - current
    if abs(distance) <= POSITION_DEADBAND:
        return plan
    delta = _lead_delta(axis, abs(distance), distance > 0)
    return current + delta if distance > 0 else current - delta


def _group_deadline(current, target, now):
    """一组位置帧的判超时时刻＝基础预算 + 一次从站静默 + 慢轴估的行走时间（有硬上限）。

    current 为组开始（或上一组出队）时的回读计数，target 为该组的计划点。静默项来自
    b32-c03 的总线取证（从站执行位置指令期间整段静默 1.311 s，窗口内只有心跳），行走
    时间取两轴里较大的一个，速度用 ``POSITION_GROUP_SPEED`` 的连续下发下界；死区不计入
    行程（把 25 counts 也算成要走，只会多给一点余量）。上限由
    ``POSITION_GROUP_TIMEOUT_MAX`` 保证：回读完全不动时 3.35 s 内仍会判超时撤销。

    只改「等多久」，不改到点判据：死区仍是 ±25，前伸补偿仍由 ``_lead_target`` 决定。
    """
    travel = 0.0
    for index, axis in enumerate('AB'):
        value = current[index]
        if value is None:
            return now + POSITION_GROUP_TIMEOUT_MAX
        travel = max(travel, abs(target[index] - value) / float(POSITION_GROUP_SPEED[axis]))
    budget = POSITION_GROUP_TIMEOUT + POSITION_GROUP_SILENCE + travel
    return min(now + budget, now + POSITION_GROUP_TIMEOUT_MAX)


class _PositionPath:
    def __init__(self, targets, now, current, settle=None):
        self.targets = deque(targets)
        # 已发组数（一对 A/B 都被驱动受理才算一组）与总组数：结束日志要写 groups=已发/总数
        self.total = len(self.targets)
        self.sent = 0
        # 末点留档：走到 reached 时 targets 已空，日志里的残差要回到这条末点算
        self.final = tuple(self.targets[-1])
        # b32-c06：只有 home 会带 settle（名义目标 + 带符号偏置），到点后落一行结算日志。
        self.settle = settle
        self.axis = 0
        self.sent_after = None
        self.deadline = _group_deadline(current, self.targets[0], now)
        # b36-c04 组内保活：本组已受理的 A/B 位置帧、最后重发时刻与重发计数。
        # keep_target 用来确认这些帧仍属于当前组——组一推进（targets 出队）就停发旧帧。
        self.keep_frames = {}
        self.keep_target = None
        self.keep_last_at = now
        self.keep_sent = 0


class LiveTelemetry(object):
    """#1 telemetry and bounded A jog; 0x100#00 stops motion."""
    def __init__(self, transport, period=0.1, clock=None, max_hold_ms=1000,
                 position_rehearsal=False, position_driver_trial=False,
                 position_path_enabled=False, calib=None,
                 sleep_hold=None, heartbeat_ctl=None, heartbeat_stop=None,
                 heartbeat_start=None, sleep_asleep_silence=None,
                 sleep_detect_window=None, sleep_wake_first_201=None):
        if position_rehearsal and not isinstance(transport, MockTelemetryTransport):
            raise ValueError('position rehearsal requires a mock telemetry transport')
        if type(position_driver_trial) is not bool:
            raise ValueError('position driver trial must be a boolean')
        if position_driver_trial and not (isinstance(transport, SocketCanTransport) and transport.nonblocking):
            raise ValueError('position driver trial requires nonblocking SocketCanTransport')
        # 现场 --live 的受控开关：默认关闭，只有显式打开才让 UI 的 position_path 进调度。
        if type(position_path_enabled) is not bool:
            raise ValueError('position path flag must be a boolean')
        self.transport, self.period = transport, period
        self.clock = clock or time.monotonic
        self.max_hold_ms = max_hold_ms
        self.stop_event = threading.Event()
        self.condition = threading.Condition()
        self.send_lock = threading.Lock()
        self.last_sent = None
        self.failed = False
        self.send_errors = 0
        # True while a requested stop has not yet been accepted by the driver.
        # The pump keeps retrying stop frames until one gets through; until
        # then the service must not report a normal ready state.
        self.stop_unconfirmed = False
        # Session token of the attached UI client (None = no client right now).
        self.client_token = None
        self.threads = []
        self.holds = {}
        self.hold_last = {}
        # 堵转/机械限位封锁：axis -> dict(direction, counts, at)。只封锁该方向，
        # 反向点动或手动走开 JOG_STALL_CLEAR_COUNTS 后自动解除（b42-c01）。
        self.stall = {}
        self.boundary = set()
        self.limit_alarm = set()
        self.counts = {'A': None, 'B': None}
        # 上一帧 counts：只给「越界后是否还在往外跑」判据用（_path_pushing_outward）。
        self._previous_counts = {'A': None, 'B': None}
        self.feedback_at = None
        self.status_at = None
        self.pending = []
        self.position_rehearsal = position_rehearsal
        self.position_driver_trial = position_driver_trial
        self.position_path_enabled = position_path_enabled
        self._driver_send_trace = deque(maxlen=DRIVER_SEND_TRACE_SIZE) if position_driver_trial else None
        self._driver_send_count = 0
        self.position_path = None
        self.position_result = None
        self.position_fault = True
        self.service = UIService(api=MotionAPI(heartbeat=self.heartbeat_active, clock=self.clock), read_only=True,
                                 stop_sender=self.send_stops, jog_sender=self.send_jog, calib=calib,
                                 sleep_hold=sleep_hold, heartbeat_ctl=heartbeat_ctl,
                                 heartbeat_stop=heartbeat_stop, heartbeat_start=heartbeat_start,
                                 sleep_asleep_silence=sleep_asleep_silence,
                                 sleep_detect_window=sleep_detect_window,
                                 sleep_wake_first_201=sleep_wake_first_201)
        self.service.runtime = self

    def axis_direction_sign(self, axis):
        """界面 direction=+1 在该轴上对应 counts 增大(+1)还是减小(-1)。

        与 ``UIService`` 旧 jog 门里的 ``counts * direction_* * direction >= 0``
        同一约定（A 配置 direction_a=-1、B 为 +1）。判断「是否继续向外」全靠它。
        """
        config = self.service.api.config
        return config.direction_a if axis == 'A' else config.direction_b

    def _raw(self, axis, value):
        """显示坐标 → 电机原始计数（去掉续接偏移）。

        限位与方向判断一律换到原始计数上再做：C-137 事故里续接偏移把虚拟坐标
        整体平移了 1695 counts，仍然拿显示坐标判方向时，「往回退」被算成
        「继续往外」，点动被拒、恢复默认卡死。原始计数与固件位置模式使用的是
        同一把尺子，不受偏移漂移影响，才是判断物理边界的正确基准。
        """
        if value is None:
            return None
        index = 0 if axis == 'A' else 1
        return int(value - self.service.continuity.offset[index])

    def _is_outward(self, axis, counts, direction):
        """该轴此方向是否会让原始计数继续朝同一侧变大（靠近/越过软限位）。

        ``counts`` 传显示坐标，函数内部先换成原始计数（见 ``_raw``）。
        """
        raw = self._raw(axis, counts)
        if raw is None:
            return False
        return raw * direction * self.axis_direction_sign(axis) >= 0

    def _path_pushing_outward(self, axis):
        """位置路径是否正把该轴「继续往外」推：越界后 |counts| 仍比上一帧更大。

        home 从窗外回窗内的路径 |counts| 在变小，属于回收，不能中止；只有
        「越界后还在往外跑」才中止。旧实现一越界就砍整条路径（恢复默认姿态在
        窗外起点永远起不来），只判末点又放过了中途继续外推的情况（C-133/C-137）。
        """
        if self.position_path is None or self.position_path.sent_after is None:
            return False
        current = self._raw(axis, self.counts[axis])
        previous = self._raw(axis, self._previous_counts.get(axis))
        if current is None or previous is None:
            return False
        return current * previous > 0 and abs(current) > abs(previous)

    def _hold_duty(self, axis, item, now):
        """按住时下发的占空（0.1% 单位）：起步脉冲优先，其后回到档位/维持下限。

        只对 kind='hold' 生效；一次性 jog（kind='jog'）仍按原档位直发，避免改变
        旧 ``jog`` 的帧序列与止损路径。duration 仍是 100 ms，由发送泵每拍刷新。
        """
        duty = JOG_GEAR_DUTY.get(axis, {}).get(int(item.get('level', 0)),
                                              int(item.get('level', 0)) * 10)
        started = item.get('started')
        boost_ms = JOG_BOOST_MS.get(axis, 0)
        if started is not None and boost_ms > 0 and now - started < boost_ms / 1000.0:
            duty = max(duty, JOG_BOOST_DUTY.get(axis, 0))
        return max(0, min(1000, duty))

    def _limit_state(self, axis):
        raw = self._raw(axis, self.counts.get(axis))
        if raw is None:
            return 'unknown', None
        magnitude = abs(raw)
        if magnitude >= POSITION_HARD_LIMIT:
            return 'hard', raw
        if magnitude >= POSITION_LIMIT:
            return 'soft', raw
        if magnitude >= POSITION_WARN_LIMIT:
            return 'near', raw
        return 'ok', raw

    def limit_status(self):
        """只读限位快照（给 status / 界面提示）：软限位、告警带、堵转封锁。"""
        with self.condition:
            result = {}
            for axis in ('A', 'B'):
                state, raw = self._limit_state(axis)
                blocked = self.stall.get(axis)
                result[axis] = dict(
                    raw=raw, warn=POSITION_WARN_LIMIT, soft=POSITION_LIMIT,
                    hard=POSITION_HARD_LIMIT, state=state,
                    near_limit=state in ('near', 'soft', 'hard'),
                    stall=dict(blocked) if blocked else None)
            return result

    def limit_hint(self):
        """一句人话提示；没有异常时返回空串。界面可以原样显示。"""
        with self.condition:
            for axis in ('A', 'B'):
                blocked = self.stall.get(axis)
                if blocked is not None:
                    return '%s 轴疑似已到机械限位/受阻，已停止；请向反方向点动' % axis
                state, raw = self._limit_state(axis)
                if state == 'hard':
                    return '%s 轴已超出位置模式范围（原始 %+d），请向回收方向点动' % (axis, raw)
                if state == 'soft':
                    return '%s 轴已到软限位（原始 %+d），请向回收方向点动' % (axis, raw)
                if state == 'near':
                    return '%s 轴接近软限位（原始 %+d），请留出回退空间' % (axis, raw)
            return ''

    def _stall_guard(self, axis, counts, direction):
        """同向封锁检查：被堵转封锁的方向拒绝再按，反向/走开则解除。

        必须在 ``self.condition`` 内调用。返回错误文案或 None。
        """
        blocked = self.stall.get(axis)
        if blocked is None:
            return None
        if counts is not None and abs(counts - blocked['counts']) >= JOG_STALL_CLEAR_COUNTS:
            self.stall.pop(axis, None)
            return None
        if direction != blocked['direction']:
            # 回退永远放行，并立即解除封锁（反向本身就是「退出限位」）。
            self.stall.pop(axis, None)
            return None
        return '%s 轴在该方向疑似已到机械限位，请先向反方向点动' % axis

    def _maybe_stall(self, axis, item, value, now):
        """按住期间 600 ms 计数不动 => 停这一根轴并记下堵转方向。

        只停当前轴、只封锁当前方向；另一轴与反向不受影响。必须在条件锁内调用。
        """
        if value is None:
            return False
        last = item.get('last_counts')
        if last is None or abs(value - last) >= JOG_MOVE_EPS:
            item['last_counts'] = value
            item['moved_at'] = now
            return False
        moved_at = item.get('moved_at', now)
        started = item.get('started', now)
        if now - moved_at < JOG_STALL_MS / 1000.0:
            return False
        if now - started < JOG_STALL_GUARD_MS / 1000.0:
            return False
        self.holds.pop(axis, None)
        self.hold_last[axis] = now
        self.stall[axis] = dict(direction=item['direction'], counts=value, at=now)
        self.pending.append(('axis', axis, None, None))
        LOG.warning('jog stall axis=%s direction=%+d counts=%s no_move_ms=%d; '
                    'blocked same direction until reverse/%d counts',
                    axis, item['direction'], value, int((now - moved_at) * 1000),
                    JOG_STALL_CLEAR_COUNTS)
        return True

    def feedback_updated(self):
        axes = self.service.api.read_status([])
        now = self.clock()
        with self.condition:
            for axis in ('A', 'B'):
                previous = self.counts[axis]
                value = axes[axis].counts
                self.counts[axis] = value
                self._previous_counts[axis] = previous
                blocked = self.stall.get(axis)
                if (blocked is not None and value is not None and
                        abs(value - blocked['counts']) >= JOG_STALL_CLEAR_COUNTS):
                    # 手动掰动/反向走开后自动解除同向封锁（反向其实在 hold 里就解了）。
                    self.stall.pop(axis, None)
                raw = self._raw(axis, value)
                if raw is not None:
                    if abs(raw) < POSITION_LIMIT:
                        self.boundary.discard(axis)
                        self.limit_alarm.discard(axis)
                    else:
                        self.boundary.add(axis)
                        if abs(raw) >= POSITION_HARD_LIMIT:
                            # 硬限位只作告警与「向外」兜底，不再无条件清空全部 hold：
                            # 旧实现一到 2400 就清 holds 并插全局停止，导致越界后连向内
                            # 回收也被自己打断（2026-11-22 15:3x 复发，C-137）。
                            self.limit_alarm.add(axis)
                    item = self.holds.get(axis)
                    if (item is not None and abs(raw) >= POSITION_LIMIT
                            and self._is_outward(axis, value, item['direction'])):
                        # 软限位：只停这一根正在向外的轴（三帧该轴速度 0），
                        # 另一轴与任何「向内回收」的按住都不受影响。
                        self.holds.pop(axis, None)
                        self.hold_last[axis] = self.clock()
                        self.pending.append(('axis', axis, None, None))
                    elif item is not None and item.get('kind') == 'hold':
                        # 堵转限位（b42-c01）：只在「计数不再变化」时停这一根轴，
                        # 不依赖标定原点/角度，也不锁死反向。
                        self._maybe_stall(axis, item, value, now)
            self.feedback_at = self.service.feedback_at
            self.status_at = self.service.status_at
            self.position_fault = (self.service.telemetry_locked is True or
                                   any(axis.fault is None or axis.fault & 4 for axis in axes.values()))
            if self.position_path is not None:
                if self.position_fault:
                    self._end_position_path('feedback_fault')
                elif any(axis in self.boundary and self._path_pushing_outward(axis)
                         for axis in 'AB'):
                    # 越界后只在「继续往外推」时中止；向内回收（含 home 从窗外
                    # 回来）一律放行，否则恢复默认姿态在窗外起点就永远起不来。
                    self._end_position_path('feedback_limit')
            self.condition.notify_all()

    def position_path_status(self):
        with self.condition:
            return dict(active=self.position_path is not None, result=self.position_result)

    def _stale_feedback(self, now, limit=None):
        """回传是否过期。``limit=None`` 用 ``feedback_timeout``(0.3 s)，即计划外的敏感度。

        位置计划存活期间改用 ``POSITION_FEEDBACK_GRACE``(2.0 s)：从站在执行位置指令时
        整段静默（b32-c03 实测 1.311 s，窗口内 201/202 一帧都没有），0.3 s 会在每次运动
        中途必然判过期。注意这是**计划内**的例外，不是全局放水——计划外（设基准、单点
        运动、状态查询、点动）仍走 0.3 s。
        """
        age_limit = self.service.feedback_timeout if limit is None else limit
        # 静默窗口里 201 与 202 一起停，所以状态帧的 1.5 s 上限也跟着计划内的上限走。
        status_limit = max(1.5, age_limit)
        return (self.feedback_at is None or not 0 <= now-self.feedback_at <= age_limit or
                self.status_at is None or not 0 <= now-self.status_at <= status_limit)

    def _plan_stale_feedback(self, now):
        """位置计划存活期间的过期判据（计划内放宽，见 ``_stale_feedback``）。"""
        return self._stale_feedback(now, POSITION_FEEDBACK_GRACE)

    def start_position_path(self, payload, settle=None):
        if not (self.position_rehearsal or self.position_driver_trial or self.position_path_enabled):
            raise RequestError('E_NOT_READY', '位置调度需要显式启用独立验证入口')
        if set(payload) != {'start', 'targets'} or not isinstance(payload['targets'], list) or not (
            1 <= len(payload['targets']) <= POSITION_MAX_POINTS
        ):
            raise RequestError('E_INVALID_POSITION', '需要起点和 1 至 64 组目标')
        pairs = [payload['start']] + payload['targets']
        if any(not isinstance(pair, list) or len(pair) != 2 or
               any(type(value) is not int for value in pair) for pair in pairs):
            raise RequestError('E_INVALID_POSITION', '起点和目标必须各包含两个整数计数')
        for index in (0, 1):
            axis_name = 'A' if index == 0 else 'B'
            raw_last = self._raw(axis_name, pairs[-1][index])
            raw_first = self._raw(axis_name, pairs[0][index])
            if (raw_last is not None and abs(raw_last) >= POSITION_LIMIT
                    and abs(raw_last) >= abs(raw_first or 0)):
                # 边界一律按原始计数判（与软限位同一把尺子）：C-137 标定后
                # 显示坐标整体在 1695 处的负数区，用显示坐标会把「回默认位」
                # 误判成「目标在边界外」，恢复默认直接被拒（E_LIMIT）。
                raise RequestError('E_LIMIT', '目标接近位置边界')
        if any(not 0 < _position_distance(a, b) <= POSITION_MAX_LEG
               for a, b in zip(pairs, pairs[1:])):
            raise RequestError('E_DELTA', '相邻目标的最大单轴间距须为 1 至 200 counts')
        # 前伸后的单帧指令量只取决于该段间距与方向，可在接单时静态判定（B 轴约 >172 就会被拒）。
        if any(_lead_delta(axis, abs(b[index] - a[index]), b[index] > a[index]) > POSITION_MAX_DELTA
               for a, b in zip(pairs, pairs[1:])
               for index, axis in enumerate('AB')
               if abs(b[index] - a[index]) > POSITION_DEADBAND):
            raise RequestError('E_DELTA', '前伸补偿后单帧指令超过 200 counts，请分段')
        start, *targets = (tuple(pair) for pair in pairs)
        with self.condition:
            now = self.clock()
            if self.position_path is not None or self.holds or self.pending or not self.heartbeat_active():
                raise RequestError('E_NOT_READY', '发送泵未就绪或已有动作')
            if self._stale_feedback(now):
                raise RequestError('E_STALE_FEEDBACK', '回传过期')
            if self.position_fault:
                raise RequestError('E_AXIS_FAULT', '轴故障或回传锁止')
            if start != (self.counts['A'], self.counts['B']):
                raise RequestError('E_POSITION_START', '当前计数与指定起点不符')
            # 起点本身的 raw 目标若超出驱动器位置模式范围（越界点动后常见），位置帧会被
            # 驱动器静默忽略，整条路径只能以 group_timeout 收场（C-133 的 err_b=-150）。
            # 与其让业主等十几秒以为「按了没反应」，不如立刻拒绝并给出可操作提示。
            for index, axis in enumerate('AB'):
                if abs(self.service.raw_target(axis, start[index])) > self.service.api.config.limit_counts:
                    raise RequestError(
                        'E_LIMIT',
                        '%s 轴当前位置已超出位置模式范围（raw 目标越界），请先用点动向回收方向拉回'
                        % axis)
            self.position_path = _PositionPath(targets, now, (self.counts['A'], self.counts['B']),
                                              settle=settle)
            self.position_result = None
            self.condition.notify_all()
        return dict(accepted=True, groups=len(targets))

    def _end_position_path(self, reason, queue_stop=True):
        path = self.position_path
        if path is not None:
            self.position_path = None
            self.position_result = reason
            self._log_position_end(path, reason)
            if reason == 'reached':
                self._log_home_settle(path)
            if queue_stop and not any(item[0] == 'global' for item in self.pending):
                self.pending.insert(0, ('global', None, None, None))

    def _log_position_end(self, path, reason):
        """位置计划收尾时落一行 INFO：理由码、已发/总组数、结束时两轴残差、回传年龄。

        残差＝当前回读 − 该组计划点（有符号，正值表示回读比计划点大）；已经走到
        reached 时 targets 为空，改按末点算。回读缺失写 n/a。b32-c02 就是因为服务
        不记结果，现场只能从 candump 帧反推，才要多这一行。

        ``fb_age``＝撤销时距上一帧 0x201 的秒数，``stale_limit``＝当时生效的容忍秒数。
        b32-c03 就是靠总线上的 4 个 1.311 s 缺口才分清「stale 判据」与「组超时」；
        这两个字段让下一次上板一眼看出是哪条判据先动的手（计划内 2.0 s / 计划外 0.3 s）。
        """
        reference = path.targets[0] if path.targets else path.final
        current = (self.counts['A'], self.counts['B'])
        residual = ['n/a' if current[index] is None or reference is None
                    else str(int(current[index]) - int(reference[index])) for index in (0, 1)]
        age = None if self.feedback_at is None else max(0.0, self.clock() - self.feedback_at)
        LOG.info('position_path end reason=%s groups=%d/%d err_a=%s err_b=%s '
                 'fb_age=%s stale_limit=%.1f',
                 reason, path.sent, path.total, residual[0], residual[1],
                 'n/a' if age is None else '%.3f' % age, POSITION_FEEDBACK_GRACE)
        if path.keep_sent:
            # b36-c04：组内保活只在“组已发、等回读”窗口里发生；计划一收尾即停，
            # 这行给出本次计划实际重发了几帧，供现场核对 5 Hz 保活是否生效。
            LOG.info('POS_KEEPALIVE sent=%d groups=%d/%d reason=%s',
                     path.keep_sent, path.sent, path.total, reason)

    def _log_home_settle(self, path):
        """b32-c06：home 到点后落一行结算日志，供现场反查偏置是否还合适。

        固定格式 ``home settle target=(…) landed=(…) err=(…) bias=(…)``：
        target 是名义默认姿态 counts（不含偏置）、landed 是收尾时的回读、
        err 是两者之差（物理落点相对名义目标的偏差，正=读数偏大）、
        bias 是本次实际加到换算目标上的带符号偏置（递增方向为正）。

        之所以要这一行：偏置是从历史残差拟合出来的，板上真实残差一变就得重新看；
        有这行就能直接从 `v2-service.log` 反查「偏置还在起正作用吗」。
        """
        settle = getattr(path, 'settle', None)
        if not settle:
            return
        target = settle['target']
        landed = (self.counts['A'], self.counts['B'])
        err = ['n/a' if landed[index] is None else str(int(landed[index]) - int(target[index]))
               for index in (0, 1)]
        LOG.info('home settle target=(%d,%d) landed=(%s,%s) err=(%s,%s) bias=(%d,%d)',
                 target[0], target[1],
                 'n/a' if landed[0] is None else str(int(landed[0])),
                 'n/a' if landed[1] is None else str(int(landed[1])),
                 err[0], err[1], settle['bias']['A'], settle['bias']['B'])

    def _keepalive_due(self, now):
        """b36-c04：距本组下一次保活重发还有多少秒。

        ``None`` 表示当前不该保活：没有计划、本组还没发完、或者组已推进（``targets``
        出队后 ``keep_frames`` 属于上一组，重发等于把旧目标又发一遍）。
        返回 ≤0 表示已到期。
        """
        path = self.position_path
        if path is None or path.sent_after is None or not path.keep_frames:
            return None
        if path.keep_target is None or tuple(path.targets[0]) != path.keep_target:
            return None
        return POSITION_KEEPALIVE - (now - path.keep_last_at)

    def _position_keepalive(self, now):
        """按 ``POSITION_KEEPALIVE`` 重发本组已受理的位置帧，只刷从站 ``g_last_cmd``。

        从站把它当“新命令”刷新超时计时，位置轴继续朝同一目标走；服务侧不动
        ``sent_after``／``sent``／``deadline``，所以组完成判定、组超时与结果码完全不变。
        停止/急停/组结束时 ``position_path`` 已被清空，本方法自然不再发帧。
        """
        due = self._keepalive_due(now)
        if due is None or due > 0:
            return False
        path = self.position_path
        sent = 0
        for axis in ('A', 'B'):
            frame = path.keep_frames.get(axis)
            if frame is None:
                continue
            if self._send(frame, position_path=path):
                sent += 1
        with self.condition:
            if self.position_path is not path:
                return False
            path.keep_last_at = self.clock()
            path.keep_sent += sent
        return sent > 0

    def _next_position_frame(self, now, stale):
        path = self.position_path
        if stale:
            self._end_position_path('feedback_stale')
            return None
        if now >= path.deadline:
            self._end_position_path('group_timeout')
            return None
        if path.sent_after is not None:
            current = self.counts['A'], self.counts['B']
            if (self.feedback_at <= path.sent_after or
                    _position_distance(current, path.targets[0]) > POSITION_DEADBAND):
                return None
            path.targets.popleft()
            if not path.targets:
                self._end_position_path('reached')
                return None
            if _position_distance(current, path.targets[0]) <= POSITION_DEADBAND:
                self._end_position_path('target_already_in_band')
                return None
            path.axis = 0
            path.sent_after = None
            path.deadline = _group_deadline(current, path.targets[0], now)
        elif path.axis == 0 and self.counts['A'] is not None and self.counts['B'] is not None:
            # 首组也要按死区跳过：间距 1..25 的合法请求不应再发一帧去“追”已在带内的点。
            if _position_distance((self.counts['A'], self.counts['B']), path.targets[0]) <= POSITION_DEADBAND:
                self._end_position_path('target_already_in_band')
                return None
        axis_index = path.axis
        axis_name = 'AB'[axis_index]
        current = self.counts[axis_name]
        if current is None:
            self._end_position_path('feedback_stale')
            return None
        requested = path.targets[0][axis_index]
        target = _lead_target(axis_name, current, requested)
        if abs(requested - current) > POSITION_MAX_DELTA:
            # 运行期兜底：只校验「用户组目标 vs 当前计数」的步进。前伸补偿是
            # 设计内量（接单时已单独验过 lead<=200），不能再算进 200 上限，
            # 否则段长较大时 target+lead-current 必然误超，home 会在中途
            # 以 position_step_limit 中止（C-137 恢复默认只走几组的第二个机制）。
            self._end_position_path('position_step_limit')
            return None
        return path, frames.position(axis_name, self.service.raw_target(axis_name, target))

    def _send_position_frame(self, path, frame):
        accepted = self._send(frame, position_path=path)
        accepted_at = self.last_sent
        with self.condition:
            if self.position_path is not path:
                return
            if not accepted:
                self._end_position_path('position_send_rejected')
            elif path.axis == 0:
                # 新组的第一帧（A）：重开这一组的保活记录，旧组的帧不再重发
                path.keep_frames = {'A': frame}
                path.keep_target = tuple(path.targets[0])
                path.keep_last_at = accepted_at
                path.axis = 1
            else:
                path.keep_frames['B'] = frame
                path.keep_last_at = accepted_at
                path.sent_after = accepted_at
                path.sent += 1

    def heartbeat_active(self):
        return (not self.failed and not self.stop_event.is_set() and not self.stop_unconfirmed
                and bool(self.threads) and self.threads[0].is_alive() and self.last_sent is not None
                and 0 <= self.clock() - self.last_sent < .3)

    def send_jog(self, axis, direction):
        with self.condition:
            if self.position_path is not None:
                raise RequestError('E_NOT_READY', '位置任务正在占用发送泵')
            if axis in self.holds:
                raise RequestError('E_NOT_READY', '该轴已有活动命令')
            self.holds[axis] = dict(direction=direction, level=15 if axis == 'A' else 25,
                                    deadline=self.clock()+.3, kind='jog')
            self.condition.notify_all()

    def hold(self, payload):
        if set(payload) != {'axis', 'direction', 'level'} or payload.get('axis') not in ('A', 'B') or type(payload.get('direction')) is not int or payload['direction'] not in (-1, 1):
            raise RequestError('E_INVALID_JOG', '轴或方向无效')
        axis, direction, level = payload['axis'], payload['direction'], payload.get('level')
        if type(level) is not int or level not in (10, 15, 25) or (axis == 'A' and level > 15):
            raise RequestError('E_LEVEL', '速度档无效或超过轴上限')
        if not self.heartbeat_active():
            raise RequestError('E_NO_HEARTBEAT', '发送泵未就绪')
        status = self.service._status()
        now = self.clock()
        if not status['feedback_fresh'] or self.service.status_at is None or not 0 <= now-self.service.status_at <= 1.5:
            raise RequestError('E_STALE_FEEDBACK', '回传过期')
        data = status['axes'][axis]
        if data['fault'] is None or data['fault'] & 4:
            raise RequestError('E_AXIS_FAULT', '轴故障或回传锁止')
        if data['counts'] is None:
            raise RequestError('E_LIMIT', '位置回读未知，暂不允许点动')
        counts = data['counts']
        raw = self._raw(axis, counts)
        if raw is not None and abs(raw) >= POSITION_LIMIT and self._is_outward(axis, counts, direction):
            # 方向感知软限位（C-137）：只在「继续向外」时拒绝；向内回收无论当前
            # 计数多大都放行，否则一旦越过 2400 就再也按不动（2026-11-22 复发）。
            raise RequestError(
                'E_LIMIT',
                '%s 轴已到软限位（原始 %+d counts），请向回收方向点动（%s向）'
                % (axis, raw, '反' if direction > 0 else '正'))
        with self.condition:
            if self.position_path is not None:
                raise RequestError('E_NOT_READY', '位置任务正在占用发送泵')
            # 从堵转/软限位里「回退」不套 1 s 点动间隔：停止帧已经连发三帧，
            # 回退方向正是解套动作，再让操作员等 1 s 只会像「又卡住了」。
            recovering = (axis in self.stall or
                          (raw is not None and abs(raw) >= POSITION_LIMIT and
                           not self._is_outward(axis, counts, direction)))
            message = self._stall_guard(axis, counts, direction)
            if message is not None:
                raise RequestError('E_LIMIT', message)
            current = self.holds.get(axis)
            if current and current['kind'] != 'hold':
                raise RequestError('E_NOT_READY', '该轴已有活动命令')
            if not current and axis in self.hold_last and not recovering:
                elapsed = now - self.hold_last[axis]
                limit = self.service.jog_interval
                if elapsed < limit:
                    raise RequestError(
                        'E_JOG_INTERVAL',
                        '两次按住至少间隔 %.1f 秒，还需 %d ms' % (
                            limit, _remaining_ms(self.service.jog_interval_ms, elapsed)))
            if current:
                # UI 每 300 ms 续约一次 hold；续约不能重置起步脉冲/堵转计时，
                # 否则长按会被每 300 ms 当成一次新按下。
                if current.get('direction') != direction:
                    current.update(started=now, moved_at=now, last_counts=counts)
                current.update(direction=direction, level=level,
                               deadline=now + self.max_hold_ms / 1000.0)
            else:
                self.holds[axis] = dict(direction=direction, level=level,
                                        deadline=now + self.max_hold_ms / 1000.0,
                                        kind='hold', started=now, moved_at=now,
                                        last_counts=counts)
            self.condition.notify_all()
        return dict(accepted=True, axis=axis, direction=direction, level=level, max_hold_ms=self.max_hold_ms)

    def _enqueue(self, kind, axis=None):
        if self.failed:
            raise RequestError('E_NOT_READY', '发送通道故障，已进入故障态')
        done = threading.Event()
        outcome = {}
        with self.condition:
            if self.position_path is not None:
                kind, axis = 'global', None
            if kind == 'global':
                self._end_position_path('stopped', queue_stop=False)
                for active in self.holds:
                    self.hold_last[active] = self.clock()
                self.holds.clear()
                # 全局停止/急停是操作员主动复位，解除堵转同向封锁；否则「按停」
                # 之后同一个方向仍被锁着，会重演「怎么按都不动」。
                self.stall.clear()
                # A broadcast stop covers queued per-axis stops. Their waiters
                # must be told so at once; dropping them silently made a
                # concurrent jog_release wait out its 0.5 s confirmation and
                # then report a false "stop not confirmed".
                covered = [item for item in self.pending if item[0] != 'global']
                self.pending = [item for item in self.pending if item[0] == 'global']
                for item in covered:
                    if item[3] is not None:
                        item[3]['covered'] = True
                    if item[2] is not None:
                        item[2].set()
            elif axis is not None:
                if self.holds.pop(axis, None) is not None:
                    self.hold_last[axis] = self.clock()
            self.pending.append((kind, axis, done, outcome))
            self.condition.notify_all()
        if not self.threads:
            def one_shot():
                try:
                    accepted = self._three(frames.broadcast(0) if kind == 'global' else frames.velocity(axis, 0, 0, 0))
                    outcome['accepted'] = accepted
                    if kind == 'global' and not accepted:
                        self.stop_unconfirmed = True
                except SendFailure as exc:
                    LOG.error('stop send failed: %s', exc)
                    outcome['failed'] = True
                    self._fail_closed(exc)
                except Exception as exc:
                    # Never let the no-pump worker die silently with failed
                    # still False: that would report nothing and leave the
                    # caller waiting on a dead confirmation.
                    LOG.exception('stop send worker failed')
                    outcome['failed'] = True
                    self._fail_closed(exc)
                finally:
                    with self.condition:
                        self.pending.clear()
                    done.set()
            worker = threading.Thread(target=one_shot)
            worker.daemon = True
            worker.start()
        elif not self.threads[0].is_alive():
            raise RequestError('E_NOT_READY', '发送泵未运行')
        if not done.wait(.5) or self.failed or outcome.get('failed'):
            if self.failed or outcome.get('failed'):
                raise RequestError('E_NOT_READY', '发送通道故障，已进入故障态')
            raise RequestError('E_NOT_READY', '停止发送未确认')
        if outcome.get('covered'):
            # The global broadcast stop already supersedes this axis stop.
            return outcome.get('accepted', 0)
        if not outcome.get('accepted'):
            # Busy errors are transient and tolerated for heartbeat/motion
            # frames, but a stop may only be reported once the driver took at
            # least one frame. The pump keeps retrying broadcast stops.
            raise RequestError('E_NOT_READY', '停止未能送到总线')
        return outcome.get('accepted', 0)

    def send_stops(self):
        self._enqueue('global')

    def client_joined(self, token=None):
        with self.condition:
            self.client_token = token
            self.condition.notify_all()

    def client_disconnect(self, token=None):
        """A UI client left: stop motion but keep transmit/receive loops alive.

        Whole-process shutdown is close(). A superseded (stale) session must
        not stop the pump or the motion of the session that replaced it.
        """
        with self.condition:
            if token is not None and self.client_token is not None and token != self.client_token:
                return
            self.client_token = None
            self._end_position_path('disconnected')
            self.holds.clear()
            self.condition.notify_all()
        if not self.failed and self.threads and self.threads[0].is_alive():
            try:
                self.send_stops()
            except RequestError as exc:
                # Not delivered yet; stop_unconfirmed keeps the pump retrying
                # broadcast stops until at least one frame is accepted.
                LOG.warning('client disconnect stop not confirmed: %s', exc.message)

    def release(self, payload):
        if set(payload) != {'axis'} or payload.get('axis') not in ('A', 'B'):
            raise RequestError('E_INVALID_JOG', '轴必须是 A 或 B')
        self._enqueue('axis', payload['axis'])
        return dict(released=True, axis=payload['axis'])

    def release_all(self, payload):
        if payload:
            raise RequestError('E_INVALID_JOG', '不接受参数')
        with self.condition:
            axes = list(self.holds)
            position_active = self.position_path is not None
        if position_active:
            self.send_stops()
        for axis in axes:
            self._enqueue('axis', axis)
        return dict(released=True, axes=axes)

    def shutdown(self):
        """Whole-run stop: best-effort stop frames, then silence the pump."""
        if not self.failed and self.threads and self.threads[0].is_alive():
            try:
                self.send_stops()
            except RequestError as exc:
                LOG.warning('shutdown stop not confirmed: %s', exc.message)
        with self.condition:
            self.stop_event.set()
            self.holds.clear()
            self._end_position_path('shutdown', queue_stop=False)
            self.condition.notify_all()

    def _send(self, frame, position_path=None):
        if position_path is None:
            return self._write_frame(frame)
        prepared = frame.pack() if self.position_driver_trial else None
        # Order cancellation and one nonblocking submission under the same lock.
        with self.condition:
            if self.position_path is not position_path or self.stop_event.is_set():
                return False
            now = self.clock()
            if self._plan_stale_feedback(now):
                self._end_position_path('feedback_stale')
                return False
            if now >= position_path.deadline:
                self._end_position_path('group_timeout')
                return False
            return self._write_frame(frame, prepared=prepared)

    def _write_frame(self, frame, prepared=None):
        """Send one frame; True when the driver accepted it.

        Busy errors (ENOBUFS/EAGAIN) are counted and dropped so the heartbeat
        pump keeps running (board 2026-11-18 23:25: letting them escape killed
        the pump permanently). Every other send error -- OSError or a transport
        that raises RuntimeError/ValueError after close() -- is a real failure
        and is raised as SendFailure so motion and stop paths fail closed
        instead of reporting success or killing a worker silently.
        """
        with self.send_lock:
            trace = self._driver_send_trace
            entered = self.clock() if trace is not None else None
            accepted = False
            error = None
            try:
                if prepared is None:
                    self.transport.send(frame)
                else:
                    self.transport.send_prepared(prepared)
            except OSError as exc:
                error = exc
                if _busy_send_error(exc):
                    self.send_errors += 1
                    if trace is None and (self.send_errors in (1, 10, 100) or self.send_errors % 500 == 0):
                        LOG.warning('send busy #%d: %s', self.send_errors, exc)
                    return False
                raise SendFailure(exc)
            except Exception as exc:
                error = exc
                raise SendFailure(exc)
            else:
                self.send_errors = 0
                self.last_sent = self.clock()
                accepted = True
                return True
            finally:
                if trace is not None:
                    self._driver_send_count += 1
                    trace.append(dict(seq=self._driver_send_count, send_enter=entered,
                                      send_return=self.clock(), can_id=frame.can_id,
                                      data=frame.data.hex(), accepted=accepted,
                                      errno=getattr(error, 'errno', None),
                                      error=type(error).__name__ if error is not None else None))

    def driver_send_trace(self):
        """Snapshot driver submissions for inspection without I/O in the send lock."""
        if self._driver_send_trace is None:
            raise RuntimeError('driver trial is not enabled')
        with self.send_lock:
            attempts = tuple(self._driver_send_trace)
            attempted = self._driver_send_count
        return dict(attempted=attempted, dropped=attempted - len(attempts),
                    attempts=[attempt.copy() for attempt in attempts])

    def _three(self, frame):
        accepted = 0
        for _ in range(3):
            if self._send(frame):
                accepted += 1
        return accepted

    def _fail_closed(self, reason):
        with self.condition:
            if self.failed:
                return
            self.failed = True
            self.stop_event.set()
            self.holds.clear()
            self._end_position_path('transport_failed', queue_stop=False)
            for item in self.pending:
                outcome = item[3]
                if outcome is not None:
                    outcome['failed'] = True
                if item[2] is not None:
                    item[2].set()
            self.pending = [('global', None, None, None)]
            self.condition.notify_all()
        LOG.error('frame pump failed closed: %s', reason)
        for _ in range(3):
            try:
                self._send(frames.broadcast(0))
            except Exception:
                LOG.exception('failure stop frame failed')

    def _heartbeat_loop(self):
        tick = self.clock()
        try:
            while not self.stop_event.is_set():
                with self.condition:
                    now = self.clock()
                    stale = self._stale_feedback(now)
                    for axis, item in list(self.holds.items()):
                        count = self.counts[axis]
                        raw = self._raw(axis, count)
                        if (stale or count is None or
                                (raw is not None and abs(raw) >= POSITION_HARD_LIMIT and
                                 self._is_outward(axis, count, item['direction'])) or
                                (item['kind'] == 'jog' and now >= item['deadline'])):
                            self.holds.pop(axis, None)
                            self.hold_last[axis] = now
                            self.pending.append(('axis', axis, None, None))
                        elif now >= item['deadline']:
                            self.holds.clear()
                            self.pending.insert(0, ('global', None, None, None))
                            break
                    if self.pending:
                        kind, axis, done, outcome = self.pending.pop(0)
                        frame = frames.broadcast(0) if kind == 'global' else frames.velocity(axis, 0, 0, 0)
                        accepted = self._three(frame)
                        if outcome is not None:
                            outcome['accepted'] = accepted
                        if kind == 'global':
                            self.stop_unconfirmed = not accepted
                        if done is not None:
                            done.set()
                        continue
                    if self.position_path is not None:
                        # 计划内存活期间按放宽后的上限判过期（b32-c03：从站运动时整段静默
                        # 1.311 s，0.3 s 会让每次长计划都在中途被撤）；上面的 stale 只用于点动。
                        action = self._next_position_frame(now, self._plan_stale_feedback(now))
                        if action is None:
                            # 等回读期间按 5 Hz 重发本组帧保活（b36-c04），避免从站
                            # 1 s 命令超时 all_stop；保活只是重发，不参与组推进。
                            if self._position_keepalive(now):
                                continue
                            if not self.pending:
                                due = self._keepalive_due(self.clock())
                                wait = self.period if due is None else min(self.period, max(.001, due))
                                self.condition.wait(wait)
                            continue
                    elif now >= tick:
                        if self.stop_unconfirmed:
                            # Keep retrying the stop until the driver accepts
                            # at least one frame; heartbeat is not "ready"
                            # again until that happens.
                            for _ in range(3):
                                if self._send(frames.broadcast(0)):
                                    self.stop_unconfirmed = False
                                    break
                        elif self.holds:
                            for axis, item in list(self.holds.items()):
                                if item.get('kind') == 'hold':
                                    duty = self._hold_duty(axis, item, self.clock())
                                else:
                                    duty = JOG_GEAR_DUTY.get(axis, {}).get(
                                        item['level'], item['level'] * 10)
                                self._send(frames.velocity(axis, 1 if item['direction'] == 1 else 2, duty, 100))
                        else:
                            self._send(frames.broadcast(0))
                        tick = self.clock()+self.period
                    if self.position_path is None:
                        wait = max(0, tick-self.clock())
                        if self.holds:
                            wait = min(wait, max(0, min(x['deadline'] for x in self.holds.values())-self.clock()))
                        self.condition.wait(wait)
                        continue
                self._send_position_frame(*action)
        except SendFailure as exc:
            LOG.exception('frame pump failed')
            self._fail_closed(exc)
        except Exception:
            LOG.exception('frame pump failed')
            self._fail_closed('unexpected pump error')

    def _receive_loop(self):
        try:
            while not self.stop_event.is_set():
                frame = self.transport.recv(timeout=.1)
                if frame is not None and frame.can_id in (0x201, 0x202):
                    try:
                        self.service.update_feedback(frame)
                    except ValueError:
                        LOG.warning('invalid telemetry frame', exc_info=True)
        except Exception:
            LOG.exception('telemetry receiver failed')
            try:
                self.send_stops()
            except Exception:
                LOG.exception('receiver failure stop failed')
            self._fail_closed('telemetry receiver failed')

    def start(self):
        # b36-c05：上次服务异常退出可能遗留 hold 文件；不清掉看门狗会永远不拉心跳。
        self.service.sleep_wake.sync_from_disk()
        self.threads = [threading.Thread(target=self._heartbeat_loop), threading.Thread(target=self._receive_loop)]
        for thread in self.threads:
            thread.daemon = True
            thread.start()

    def close(self):
        try:
            self.shutdown()
            for thread in self.threads:
                thread.join()
        finally:
            self.transport.close()


def build_parser():
    parser = argparse.ArgumentParser(description='Local UI service; live A jog is bounded')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=47800)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--dry-run', action='store_true')
    mode.add_argument('--live', action='store_true')
    parser.add_argument('--enable-position-path', action='store_true', default=False,
                        help='只与 --live 合用：放行 UI 的 position_path（默认关闭）')
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.enable_position_path and not args.live:
        parser.error('--enable-position-path 需要同时给出 --live')
    logging.basicConfig(level=logging.INFO)
    runtime = None
    server = None
    try:
        if args.live:
            runtime = LiveTelemetry(SocketCanTransport('can0'),
                                    position_path_enabled=args.enable_position_path)
            # 启动即加载软件基准：文件不存在/损坏时回退默认标定值并记一条日志，
            # 绝不因基准问题让服务起不来。
            runtime.service.calib.load()
            # b32-c05：把刚加载的锚点交给失效检测；之后每一帧 0x201 都会判一次。
            runtime.service.refresh_base_guard()
            server = make_server(args.host, args.port, runtime.service)
            runtime.start()
            LOG.info('live service listening on %s:%s; CAN telemetry started', args.host, args.port)
            signal.signal(signal.SIGTERM, lambda signum, frame: (_ for _ in ()).throw(KeyboardInterrupt()))
        else:
            server = make_server(args.host, args.port)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if server is not None:
            server.server_close()
        if runtime is not None:
            runtime.close()


if __name__ == '__main__':
    main()
