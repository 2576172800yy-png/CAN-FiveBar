"""b32-c03：从站在执行位置指令期间整段静默，把「回传过期」判据放宽到计划内 2.0 s。

现场事实（b32-c03 卡第一节，主控板端 candump 取证 `/tmp/cap-m3.log`）：b32-c02 包上板后
真人连按「恢复默认姿态」4 次全部撤销，理由码全部是 `feedback_stale`；总线里 4 次点按各
对应一个 1.311 s 的 201/202 缺口（窗口内只有 0x100 心跳 13 帧），缺口起点在每次第一帧
103 之后约 1.0 s。发帧时回传都是新鲜的（最坏 49 ms），所以不是「一开始就没回传」，
而是运动中途从站整段静默，撞上 0.3 s 的过期判据。

本文件四件事：

1. 复现：按「1.0 s 后整段静默 1.311 s」喂时序，把计划内回传容忍换回旧值 0.3 s，
   home 7 组必须在前几组判 `feedback_stale` 并撤销；
2. 修复：同一用例不改时序，7 组全部走完、`result=reached`；
3. 反例：从站彻底不吭声（远超 3 s）时仍须在有界时间内撤销，不许无限等；
4. 作用域：计划外的判据仍是 0.3 s（同一份 0.3 s 龄的回读，计划内算新鲜、计划外算过期）。

全部是内存替身回读，不接 CAN、不发真帧。
"""
import re
import threading
import time
import unittest
from unittest import mock

from tests._keepalive import collapse_position
from canlink import proposal, ui_service
from canlink.transport import MockTelemetryTransport
from canlink.ui_service import (LiveTelemetry, POSITION_FEEDBACK_GRACE, RequestError,
                                _segment_targets)

# b32-c04 起默认落点是 (-122,496)（对称外张姿态），现场起点用主控采到的 (858,-529)：
# 从它过去是 7 组（旧的 (1150,-800) 从 (-199,440) 过去是 9 组），仍足够长到能夹住静默窗口。
HOME_START = (858, -529)
HOME_TARGET = (-122, 496)
HOME_PLAN = _segment_targets(HOME_START, HOME_TARGET)
POSITION_IDS = (0x103, 0x104)
TELEMETRY_S = .05
# 现场缺口：第一帧 103 之后约 1.0 s 起，静默 1.311 s（四次一致到毫秒）。
SILENCE_AT = 1.0
SILENCE_LEN = 1.311
# b32-c02 从现场回读反推的连发节奏：A 轴约 0.86 s 进死区、B 轴 0.7 s。
PACE = {'A': .86, 'B': .70}


class ControlledTransport(MockTelemetryTransport):
    """可以挂一个「帧被受理时」回调的替身传输（用来驱动替身从站与静默计时）。"""

    def __init__(self):
        super(ControlledTransport, self).__init__()
        self.before_send = None

    def send(self, frame):
        if self.before_send is not None:
            self.before_send(frame)
        super(ControlledTransport, self).send(frame)


class PacedSlave(object):
    """按「每轴多少秒进到 ±25 死区」匀速走的替身从站。

    收到一轴位置帧后，该轴从当前虚拟计数走向该组计划点，速度取
    ``(距离 − 死区) / pace``；回读按板端 0x201 的 50 ms 周期由 ``SilentFeeder`` 投递。
    运动本身不需要回传，所以静默窗口内轴照走——这正是现场「机械臂动了才停」的口径。
    """

    def __init__(self, plan, start, pace=None):
        self.plan, self.pace = plan, pace or dict(PACE)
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
            speed = (distance - 25) / self.pace['AB'[index]] if distance > 25 else 0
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


class SilentFeeder(threading.Thread):
    """50 ms 栅格投递 201、约 0.45 s 一帧 202，在静默窗口内**两样都不发**。

    ``silence_at=None`` 表示永不静默；``mute=True`` 表示从第一帧起一直不吭声（反例）。
    静默窗口按计划第一帧 0x103 的时刻计时（现场缺口起点就是这么算的）。202 的周期取
    现场口径（361 s 内 202 共 797 帧 ≈ 0.45 s）；静默结束的那一拍立刻补一帧 202——
    现场取证里 201/202 是同时消失、同时恢复的，这样模型的最坏状态年龄才是
    1.311 + 0.45 ≈ 1.76 s（落在 2.0 s 容忍内）。
    """

    def __init__(self, transport, slave, silence_at=None, silence_len=SILENCE_LEN, mute=False):
        super(SilentFeeder, self).__init__()
        self.daemon = True
        self.transport, self.slave = transport, slave
        self.silence_at, self.silence_len, self.mute = silence_at, silence_len, mute
        self.plan_start = None
        self.stopped = threading.Event()
        self.was_silent = False

    def note(self, frame):
        if frame.can_id == 0x103 and self.plan_start is None:
            self.plan_start = time.monotonic()

    def silent(self, now):
        if self.mute:
            return True
        if self.plan_start is None or self.silence_at is None:
            return False
        entered = self.plan_start + self.silence_at
        return entered <= now < entered + self.silence_len

    def run(self):
        tick = 0
        while not self.stopped.is_set():
            if self.silent(time.monotonic()):
                self.was_silent = True
            else:
                a, b = self.slave.counts()
                self.transport.incoming.put(proposal.position_telemetry(a, b))
                if self.was_silent or tick % 9 == 0:
                    self.was_silent = False
                    self.transport.incoming.put(proposal.status(0, 0, 8, 0, 0))
            tick += 1
            self.stopped.wait(TELEMETRY_S)

    def stop(self):
        self.stopped.set()
        self.join(1)


class SilenceBase(unittest.TestCase):
    silence_at = SILENCE_AT

    def setUp(self):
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
        self.feeder = SilentFeeder(self.transport, self.slave, self.silence_at)
        self.sent_at = []
        self.transport.before_send = self.tap
        self.feeder.start()
        self.addCleanup(self.feeder.stop)

    def tap(self, frame):
        self.sent_at.append((frame.can_id, time.monotonic(), bytes(frame.data)))
        self.slave.on_send(frame)
        self.feeder.note(frame)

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

    def run_home(self, timeout=30):
        with self.assertLogs('canlink.ui_service', level='INFO') as logs:
            self.assertEqual(self.service.dispatch('home', {}), {'accepted': True, 'groups': 7})
            self.wait_for(lambda: self.live.position_result is not None, timeout)
        return logs


class FieldSilenceTests(SilenceBase):
    def test_legacy_stale_limit_aborts_on_the_silence(self):
        """b32-c02 的参数（自适应组超时 + 0.3 s 回传容忍）下，1.311 s 静默必被撤。"""
        self.assertEqual(len(HOME_PLAN), 7, 'home 从现场姿态应拆成 7 组')
        with mock.patch.object(ui_service, 'POSITION_FEEDBACK_GRACE', .3):
            logs = self.run_home()
        self.assertEqual(self.live.position_result, 'feedback_stale')
        sent = len(collapse_position(self.position_frames())) // 2
        self.assertGreaterEqual(sent, 1, '静默前至少要有一组出队（否则不是「中途」撤销）')
        self.assertLessEqual(sent, 3, '静默在 1.0 s 处开始，撤销不会晚于第 3 组')
        lines = self.end_lines(logs)
        self.assertEqual(len(lines), 1)
        self.assertRegex(lines[0], r'position_path end reason=feedback_stale groups=[1-3]/7 '
                                    r'err_a=-?\d+ err_b=-?\d+ fb_age=0\.3\d\d stale_limit=0\.3$')
        # 撤销时回传年龄就是静默长度附近的 0.3 s（判据边界），不是「一开始就过期」
        self.assertGreaterEqual(float(re.search(r'fb_age=([\d.]+)', lines[0]).group(1)), .3)

    def test_plan_grace_completes_the_home_path(self):
        logs = self.run_home()
        self.assertEqual(self.live.position_result, 'reached')
        self.assertEqual(len(collapse_position(self.position_frames())), 2 * len(HOME_PLAN))
        lines = self.end_lines(logs)
        self.assertEqual(len(lines), 1)
        self.assertRegex(lines[0], r'position_path end reason=reached groups=7/7 '
                                    r'err_a=-?\d+ err_b=-?\d+ fb_age=[\d.]+ stale_limit=2\.0$')
        # 静默确实发生过、且计划挺过了它：第 2 组 A 帧到第 3 组 A 帧之间至少隔着一次静默
        # 每组的 A 帧时刻：按 can_id=0x103 的帧数据去重，剔掉 b36-c04 的保活重发
        starts, seen = [], {}
        for can_id, moment, data in self.sent_at:
            if can_id == 0x103 and seen.get(0x103) != data:
                seen[0x103] = data
                starts.append(moment)
        self.assertGreaterEqual(len(starts), 4)
        self.assertGreaterEqual(starts[2] - starts[1], SILENCE_LEN * .95,
                                '模拟的 1.311 s 静默缺口必须落在第 2、3 组之间')


class SilentSlaveTests(SilenceBase):
    silence_at = None

    def setUp(self):
        super(SilentSlaveTests, self).setUp()
        # 从第一帧起就彻底不吭声（模拟掉线/从站死锁），远超现场 1.311 s
        self.feeder.mute = True

    def test_silent_slave_aborts_within_the_grace(self):
        started = time.monotonic()
        logs = self.run_home(timeout=10)
        elapsed = time.monotonic() - started
        self.assertEqual(self.live.position_result, 'feedback_stale')
        self.assertGreater(elapsed, POSITION_FEEDBACK_GRACE - .2)
        self.assertLess(elapsed, POSITION_FEEDBACK_GRACE + .6,
                        '从站彻底不吭声时须在容忍上限附近有界撤销（实测 %.2f s）' % elapsed)
        lines = self.end_lines(logs)
        self.assertEqual(len(lines), 1)
        self.assertRegex(lines[0], r'position_path end reason=feedback_stale groups=1/7 '
                                    r'err_a=-?\d+ err_b=-?\d+ fb_age=[\d.]+ stale_limit=2\.0$')


class PlanScopedStalenessTests(SilenceBase):
    silence_at = None

    def freeze_feedback(self, age):
        """把回传与状态帧的时间戳统一压到 ``age`` 秒前，并冻住喂送器。"""
        self.feeder.stop()
        stamp = self.live.clock() - age
        self.service.update_feedback(proposal.position_telemetry(*HOME_START), received_at=stamp)

    def test_out_of_plan_keeps_point_three_seconds(self):
        # 计划外：0.31 s 前的回读算过期，home 直接拒
        self.freeze_feedback(.31)
        with self.assertRaises(RequestError) as caught:
            self.service.dispatch('home', {})
        self.assertEqual(caught.exception.code, 'E_STALE_FEEDBACK')
        # 状态行也随计划外判据：此时 feedback_fresh 为假
        self.assertFalse(self.service.dispatch('status', {})['feedback_fresh'])

    def test_in_plan_tolerates_the_same_age(self):
        # 计划内：同一份 0.31 s 龄的回读不算过期（静默 1.311 s 都能过）
        self.assertEqual(self.service.dispatch('home', {}), {'accepted': True, 'groups': 7})
        self.feeder.stop()
        self.wait_for(lambda: time.monotonic() - self.service.feedback_at > .31, 2)
        now = self.live.clock()
        self.assertFalse(self.live._plan_stale_feedback(now), '计划内 0.31 s 龄应仍算新鲜')
        self.assertTrue(self.live._stale_feedback(now), '计划外同一份回读应判过期')
        # 面板也按计划内判据：静默期间不闪「回读未就绪」
        self.assertTrue(self.service.dispatch('status', {})['feedback_fresh'])
        self.service.dispatch('estop', {})


if __name__ == '__main__':
    unittest.main()