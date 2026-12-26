"""b32-c02：位置组判超时（b32-c02）的离线复现、修复与收尾日志。

现场事实（b32-c02 卡第一节，已由主控从板端 candump 取证）：板端点「恢复默认姿态」
两次都在中途撤销，界面显示「执行中途超时撤销」，服务结果码 `group_timeout`。
当时的 home 是从 (-199,440) 到 (1150,-800)，按每轴每段 ≤160 counts 拆成 9 组；每组
「发 A + 发 B → 等回读进 ±25 死区 → 出队」。旧代码每组的判超时时刻固定为组开始 +0.8 s。
b32-c04 换默认落点到 (-122,496) 后，现场起点 (858,-529) 过去是 7 组（同样 ≥4 组，
足以复现「中途撤销」），本文件按 7 组跑。

本文件三件事：

1. 复现：按现场节奏喂回读（A 轴 0.86 s 进死区、B 轴 0.7 s 进死区 + 50 ms 回传
   栅格），把 `_group_deadline` 换回旧行为（固定 0.8 s），home 7 组必须在中途判
   `group_timeout` 并撤销；
2. 修复：同一用例不改节奏，7 组全部走完、`result=reached`；
3. 反例：回读完全不动（真卡住）时仍须在有界时间内判超时撤销，不许无限等。

全部是内存替身回读，不接 CAN、不发真帧。
"""
import os
import re
import threading
import time
import unittest
from unittest import mock

from tests._keepalive import collapse_position
from canlink import proposal, ui_service
from canlink.transport import MockTelemetryTransport
from canlink.ui_service import (LiveTelemetry, POSITION_DEADBAND, POSITION_FEEDBACK_GRACE,
                                POSITION_GROUP_SILENCE, POSITION_GROUP_SPEED,
                                POSITION_GROUP_TIMEOUT, POSITION_GROUP_TIMEOUT_MAX,
                                _group_deadline, _segment_targets)

HOME_START = (858, -529)
HOME_TARGET = (-122, 496)
HOME_PLAN = _segment_targets(HOME_START, HOME_TARGET)
POSITION_IDS = (0x103, 0x104)
TELEMETRY_S = .05
# 现场第 3 组回读反推：0.8 s 时 A 轴仍差 30 counts（150 counts 只走了 120），
# 即这个长计划里 A 轴进死区约需 0.86 s；B 轴按卡片 0.7 s（现场回读已越过计划点）。
PACE = {'A': .86, 'B': .70}


class ControlledTransport(MockTelemetryTransport):
    """可以挂一个「帧被受理时」回调的替身传输（用来驱动替身从站）。"""

    def __init__(self):
        super(ControlledTransport, self).__init__()
        self.before_send = None

    def send(self, frame):
        if self.before_send is not None:
            self.before_send(frame)
        super(ControlledTransport, self).send(frame)


class PacedSlave(object):
    """按「每轴多少秒进到 ±25 死区」喂回读的替身从站。

    收到一轴位置帧后，该轴从当前虚拟计数匀速走向**该组计划点**，速度取
    ``(距离 − 死区) / pace``，因此它恰好在 pace 秒后进入 ±25 counts——与现场口径
    「某轴多久算到位」一致。回读按板端 0x201 的 50 ms 周期投递。

    ``moving=False`` 时只回读原地计数：模拟「指令发出但轴不动」，用来验反例。
    """

    def __init__(self, plan, start, pace=None, moving=True):
        self.plan, self.pace, self.moving = plan, pace or dict(PACE), moving
        self.lock = threading.Lock()
        self.group = 0
        self.served = 0
        self.position = [float(start[0]), float(start[1])]
        self.moves = {}
        self.frame_data = {}

    def on_send(self, frame):
        if frame.can_id not in POSITION_IDS:
            return
        index = frame.can_id - 0x103
        # b36-c04：保活会重发本组已受理的同一帧；逐字节相同的帧对从站不产生新组作用
        if self.frame_data.get(index) == bytes(frame.data):
            return
        self.frame_data[index] = bytes(frame.data)
        now = time.monotonic()
        with self.lock:
            self._advance(now)
            target = float(self.plan[self.group][index])
            current = self.position[index]
            distance = abs(target - current)
            if self.moving and distance > POSITION_DEADBAND:
                speed = (distance - POSITION_DEADBAND) / self.pace['AB'[index]]
            else:
                speed = 0
            self.moves[index] = (target, current, now, speed)
            self.served += 1
            if self.served == 2:
                self.served = 0
                self.group = min(self.group + 1, len(self.plan) - 1)

    def _advance(self, now):
        for index, (target, start, started, speed) in list(self.moves.items()):
            if speed <= 0 or now <= started:
                self.position[index] = start
                continue
            travel = speed * (now - started)
            if travel >= abs(target - start):
                self.position[index] = target
                del self.moves[index]
            else:
                self.position[index] = start + (1 if target > start else -1) * travel

    def counts(self):
        now = time.monotonic()
        with self.lock:
            self._advance(now)
            return int(round(self.position[0])), int(round(self.position[1]))


class FeedbackFeeder(threading.Thread):
    """按 50 ms 栅格投递 0x201 回读；每 0.5 s 补一帧 0x202 状态（否则 1.5 s 后回传过期）。"""

    def __init__(self, transport, slave, period=TELEMETRY_S):
        super(FeedbackFeeder, self).__init__()
        self.daemon = True
        self.transport, self.slave, self.period = transport, slave, period
        self.stopped = threading.Event()

    def run(self):
        tick = 0
        while not self.stopped.is_set():
            a, b = self.slave.counts()
            self.transport.incoming.put(proposal.position_telemetry(a, b))
            if tick % 10 == 0:
                self.transport.incoming.put(proposal.status(0, 0, 8, 0, 0))
            tick += 1
            self.stopped.wait(self.period)

    def stop(self):
        self.stopped.set()
        self.join(1)


class GroupDeadlineTests(unittest.TestCase):
    """判超时时刻＝基础预算 + 从站静默 + 慢轴行程时间，且始终有硬上限。"""

    def test_short_leg_keeps_the_old_base_budget(self):
        # 60/60 counts 的短段：基础 0.8 + 静默 1.5 + B 60/190=0.316 → 2.616 s（有界，不长等）
        deadline = _group_deadline((0, 0), (60, 60), 10.0)
        self.assertAlmostEqual(deadline, 10.0 + POSITION_GROUP_TIMEOUT + POSITION_GROUP_SILENCE
                               + 60 / float(POSITION_GROUP_SPEED['B']))
        self.assertLess(deadline - 10.0, POSITION_GROUP_TIMEOUT_MAX)

    def test_home_leg_adds_the_slow_axis_travel_time(self):
        # b32-c04 的 home 一组：A 140 counts、B 146 counts。按连续下发下界，
        # B 146/190≈0.768 s 比 A 140/200=0.70 s 更慢，慢轴是 B。
        deadline = _group_deadline((0, 0), (140, 146), 0.0)
        self.assertAlmostEqual(deadline, POSITION_GROUP_TIMEOUT + POSITION_GROUP_SILENCE
                               + 146 / float(POSITION_GROUP_SPEED['B']))
        self.assertGreater(deadline, POSITION_GROUP_TIMEOUT + POSITION_GROUP_SILENCE,
                           '长计划点必须多给行走时间')
        self.assertLessEqual(deadline, POSITION_GROUP_TIMEOUT_MAX)

    def test_silence_allowance_is_below_the_group_cap(self):
        # 计划内回传容忍必须小于组判超时的下限（否则「回传还算新鲜、组却已判超时」）
        self.assertLess(POSITION_FEEDBACK_GRACE, POSITION_GROUP_TIMEOUT + POSITION_GROUP_SILENCE)
        self.assertLess(POSITION_FEEDBACK_GRACE, POSITION_GROUP_TIMEOUT_MAX)
        # 实测静默上限 1.311 s 必须落在容忍值之内，且组预算要覆盖静默 + 真实行走
        self.assertGreater(POSITION_FEEDBACK_GRACE, 1.311 + .3)
        self.assertGreater(POSITION_GROUP_SILENCE, 1.311)

    def test_cap_bounds_a_stuck_axis(self):
        self.assertEqual(_group_deadline((0, 0), (1000, 1000), 0.0),
                         POSITION_GROUP_TIMEOUT_MAX)

    def test_missing_readback_uses_the_cap(self):
        self.assertEqual(_group_deadline((None, 0), (60, 60), 0.0),
                         POSITION_GROUP_TIMEOUT_MAX)


class HomePathTimeoutTests(unittest.TestCase):
    def setUp(self):
        # b32-c06 起 home 默认带落点偏置；本类断言的是分段/超时/无 legacy residual，
        # 与偏置大小无关，固定偏置为 0 保持判据不变（偏置本身的用例见 test_home_bias.py）。
        bias = mock.patch.dict(os.environ, {'S16_HOME_BIAS': 'A=0,B=0'})
        bias.start()
        self.addCleanup(bias.stop)
        self.transport = ControlledTransport()
        self.live = LiveTelemetry(self.transport, period=.02, position_rehearsal=True)
        self.service = self.live.service
        self.transport.incoming.put(proposal.status(0, 0, 8, 0, 0))
        self.transport.incoming.put(proposal.position_telemetry(*HOME_START))
        self.live.start()
        self.addCleanup(self.live.close)
        self.wait_for(lambda: self.live.heartbeat_active() and not self.live.position_fault
                      and self.live.counts == dict(zip('AB', HOME_START)))
        self.slave = PacedSlave(HOME_PLAN, HOME_START)
        self.transport.before_send = self.slave.on_send
        self.feeder = FeedbackFeeder(self.transport, self.slave)
        self.feeder.start()
        self.addCleanup(self.feeder.stop)

    def wait_for(self, predicate, timeout=1):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for send-pump state')
            time.sleep(.002)

    def position_frames(self):
        return [frame for frame in self.transport.frames if frame.can_id in POSITION_IDS]

    def end_lines(self, logs):
        return [record for record in logs.output if 'position_path end' in record]

    @staticmethod
    def legacy_fixed_deadline(current, target, now):
        """b32-c02 之前的判据：每组固定 0.8 s，不含行走时间。"""
        return now + POSITION_GROUP_TIMEOUT

    def test_legacy_fixed_deadline_aborts_the_home_path_midway(self):
        self.assertEqual(len(HOME_PLAN), 7, 'home 从现场姿态应拆成 7 组')
        with mock.patch.object(ui_service, '_group_deadline', self.legacy_fixed_deadline), \
                self.assertLogs('canlink.ui_service', level='INFO') as logs:
            self.assertEqual(self.service.dispatch('home', {}), {'accepted': True, 'groups': 7})
            self.wait_for(lambda: self.live.position_result is not None, 10)
        self.assertEqual(self.live.position_result, 'group_timeout')
        # 中途撤销：7 组没走完，位置帧不足 14 帧（每组 2 帧）
        self.assertLess(len(collapse_position(self.position_frames())), 2 * len(HOME_PLAN))
        lines = self.end_lines(logs)
        self.assertEqual(len(lines), 1)
        self.assertRegex(lines[0], r'position_path end reason=group_timeout groups=[1-6]/7 '
                                    r'err_a=-?\d+ err_b=-?\d+ fb_age=[\d.]+ stale_limit=2\.0$')

    def test_adaptive_deadline_completes_the_home_path(self):
        with self.assertLogs('canlink.ui_service', level='INFO') as logs:
            self.assertEqual(self.service.dispatch('home', {}), {'accepted': True, 'groups': 7})
            self.wait_for(lambda: self.live.position_result is not None, 30)
        self.assertEqual(self.live.position_result, 'reached')
        self.assertEqual(len(collapse_position(self.position_frames())), 2 * len(HOME_PLAN))
        lines = self.end_lines(logs)
        self.assertEqual(len(lines), 1)
        # 验收要的那行原文：理由码、已发/总组数、结束时两轴残差
        self.assertRegex(lines[0], r'position_path end reason=reached groups=7/7 '
                                    r'err_a=-?\d+ err_b=-?\d+ fb_age=[\d.]+ stale_limit=2\.0$')

    def test_stuck_readback_still_times_out_within_the_cap(self):
        self.slave.moving = False
        started = time.monotonic()
        with self.assertLogs('canlink.ui_service', level='INFO') as logs:
            self.service.dispatch('home', {})
            self.wait_for(lambda: self.live.position_result is not None, 10)
        elapsed = time.monotonic() - started
        self.assertEqual(self.live.position_result, 'group_timeout')
        self.assertLess(elapsed, POSITION_GROUP_TIMEOUT_MAX + .5,
                        '回读卡死时必须在有界时间内撤销，不许无限等')
        lines = self.end_lines(logs)
        self.assertEqual(len(lines), 1)
        # 第一组 A/B 都发出去了，但回读没动：残差就是「现场姿态 − 第一组计划点」
        self.assertRegex(lines[0], r'position_path end reason=group_timeout groups=1/7 '
                                    r'err_a=-?\d+ err_b=-?\d+ fb_age=[\d.]+ stale_limit=2\.0$')
        self.assertEqual(int(re.search(r'err_a=(-?\d+)', lines[0]).group(1)),
                         HOME_START[0] - HOME_PLAN[0][0])
        self.assertEqual(int(re.search(r'err_b=(-?\d+)', lines[0]).group(1)),
                         HOME_START[1] - HOME_PLAN[0][1])


if __name__ == '__main__':
    unittest.main()