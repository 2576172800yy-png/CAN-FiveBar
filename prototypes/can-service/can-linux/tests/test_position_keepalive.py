"""b36-c04：位置组内 5 Hz 保活，堵住「从站 1 s 命令超时 all_stop」这条冻结链。

背景（b36-c03 已用只读 g_dbg 与 202 时间线坐实）：服务把一组位置帧（0x103+0x104）发完后
要等回读进死区才会发下一组，这段等待一旦超过固件 `CMD_TIMEOUT_MS=1000`，从站就
`all_stop()` 并把 `g_mode_*`、`g_pos_active_*`、`path_active` 一起清零——任务后半段整段静止。

本文件断言四件事（全部内存替身，不接 CAN、不发真帧）：

1. 组内等回读期间按 `POSITION_KEEPALIVE` 重发本组帧：重发间隔 200±40 ms，
   相邻位置帧最大间隔远小于 1 s（从站超时门限）；
2. 组结束后立即停发：`reached` 之后再等 400 ms 不再出现 0x103/0x104；
3. 组内停止：`stop` 之后 100 ms 内不再出现位置帧（保活不拖尾）；
4. 重发帧就是本组最初受理的那两帧（目标不变、不误发上一组目标）。
"""
import threading
import time
import unittest

from canlink import proposal, ui_service
from canlink.transport import MockTelemetryTransport
from canlink.ui_service import LiveTelemetry, POSITION_KEEPALIVE

POSITION_IDS = (0x103, 0x104)
TELEMETRY_S = .05
START = (0, 0)
PLAN = [(20, 100)]          # 单组：A +20、B +100，B 走 60 counts/s 时约 1.25 s 到位
SLOW_SPEED = {'A': 60.0, 'B': 60.0}


class Recorder(MockTelemetryTransport):
    """记录服务真正提交给驱动的每一帧（时间戳 + can_id + 数据）。"""

    def __init__(self):
        super(Recorder, self).__init__()
        self.sent = []
        self._lock = threading.Lock()

    slave_hook = None

    def send(self, frame):
        with self._lock:
            self.sent.append((time.monotonic(), frame.can_id, bytes(frame.data)))
        if self.slave_hook is not None:
            self.slave_hook(frame)
        super(Recorder, self).send(frame)

    def position_frames(self):
        with self._lock:
            return [(at, can_id, data) for at, can_id, data in self.sent if can_id in POSITION_IDS]


class SlowSlave(object):
    """匀速替身从站：收到位置帧后按固定速度走向该轴目标；不动时计数保持不变。"""

    def __init__(self, speed=None, start=START):
        self.speed = dict(speed or SLOW_SPEED)
        self.lock = threading.Lock()
        self.position = [float(start[0]), float(start[1])]
        self.moves = {}

    def on_send(self, frame):
        if frame.can_id not in POSITION_IDS:
            return
        index = frame.can_id - 0x103
        target = float(int.from_bytes(frame.data[:4], 'little', signed=True))
        with self.lock:
            # 同一目标的重发帧（保活）不重置起点，否则会按 200 ms 一段“重新起步”
            if index not in self.moves or self.moves[index][0] != target:
                self.moves[index] = (target, self.clock(), self.position[index])
        self.seen(index, target)

    def seen(self, index, target):
        pass

    def clock(self):
        return time.monotonic()

    def _advance(self):
        now = time.monotonic()
        for index, (target, started, origin) in list(self.moves.items()):
            travel = self.speed['AB'[index]] * max(0.0, now - started)
            if travel >= abs(target - origin):
                self.position[index] = target
                del self.moves[index]
            else:
                self.position[index] = origin + (1 if target > origin else -1) * travel

    def counts(self):
        with self.lock:
            self._advance()
            return int(round(self.position[0])), int(round(self.position[1]))


class Feeder(threading.Thread):
    """50 ms 栅格投递 0x201（按替身从站当前计数）。"""

    def __init__(self, transport, slave):
        super(Feeder, self).__init__()
        self.daemon = True
        self.transport, self.slave = transport, slave
        self.stopped = threading.Event()

    def run(self):
        tick = 0
        while not self.stopped.is_set():
            a, b = self.slave.counts()
            self.transport.incoming.put(proposal.position_telemetry(a, b))
            # 状态帧 0x202 约 0.45 s 一帧（现场口径）：计划内的状态容忍是
            # max(1.5, 2.0) s，只喂 201 会在 2 s 后把计划判成 feedback_stale。
            if tick % 9 == 0:
                self.transport.incoming.put(proposal.status(0, 0, 8, 0, 0))
            tick += 1
            self.stopped.wait(TELEMETRY_S)

    def stop(self):
        self.stopped.set()
        self.join(1)


class KeepaliveBase(unittest.TestCase):
    slave_speed = SLOW_SPEED

    def setUp(self):
        self.transport = Recorder()
        self.live = LiveTelemetry(self.transport, period=.02, position_rehearsal=True)
        self.service = self.live.service
        self.transport.incoming.put(proposal.status(0, 0, 8, 0, 0))
        self.transport.incoming.put(proposal.position_telemetry(*START))
        self.live.start()
        self.addCleanup(self.live.close)
        self.wait_for(lambda: self.live.heartbeat_active() and not self.live.position_fault
                      and self.live.counts == dict(zip('AB', START)))
        self.slave = SlowSlave(self.slave_speed)
        self.transport.slave_hook = self.slave.on_send
        self.feeder = Feeder(self.transport, self.slave)
        self.feeder.start()
        self.addCleanup(self.feeder.stop)

    @staticmethod
    def wait_for(predicate, timeout=5.0, interval=.005):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(interval)
        raise AssertionError('condition not reached in %.1f s' % timeout)

    def start_plan(self):
        result = self.service.dispatch('position_path',
                                      {'start': list(START), 'targets': [list(PLAN[0])]})
        self.assertEqual(result, {'accepted': True, 'groups': len(PLAN)})
        return result


class KeepaliveTests(KeepaliveBase):

    def test_waiting_group_retransmits_at_five_hz(self):
        self.start_plan()
        # 等服务质量确认计划已结束（到位）
        self.wait_for(lambda: self.live.position_result is not None, timeout=6)
        self.assertEqual(self.live.position_result, 'reached')
        frames = self.transport.position_frames()
        first = {can_id: data for _at, can_id, data in frames[:2]}
        # 组内重发：与首帧逐字节相同的重复位置帧（A、B 是同一拍背靠背发的，
        # 所以间隔按 0x103 这一路算，避免把同拍的两帧算成 0 间隔）
        a_stamps = [at for at, can_id, data in frames
                    if can_id == 0x103 and data == first[0x103]]
        self.assertGreater(len(a_stamps), 2, '组内等回读期间应出现重发帧')
        gaps = [b - a for a, b in zip(a_stamps, a_stamps[1:])]
        self.assertTrue(gaps)
        for gap in gaps:
            self.assertAlmostEqual(gap, POSITION_KEEPALIVE, delta=.04)
        # 相邻位置帧最大间隔必须远小于从站 1 s 命令超时
        span = [at for at, _can_id, _data in frames]
        self.assertLess(max(b - a for a, b in zip(span, span[1:])), .35)

    def test_keepalive_stops_once_path_ends(self):
        with self.assertLogs('canlink.ui_service', level='INFO') as logs:
            self.start_plan()
            self.wait_for(lambda: self.live.position_result is not None, timeout=6)
            self.assertEqual(self.live.position_result, 'reached')
            count = len(self.transport.position_frames())
            time.sleep(.4)
            self.assertEqual(len(self.transport.position_frames()), count,
                             '计划结束后不得再发位置帧')
            self.assertTrue(any('POS_KEEPALIVE sent=' in line for line in logs.output))
            self.assertFalse(self.service.dispatch('status', {})['position_path']['active'])

    def test_keepalive_frames_repeat_the_current_group(self):
        self.start_plan()
        self.wait_for(lambda: len(self.transport.position_frames()) >= 4, timeout=4)
        frames = self.transport.position_frames()
        first = {can_id: data for _at, can_id, data in frames}
        self.assertEqual(set(first), set(POSITION_IDS))
        for _at, can_id, data in frames:
            self.assertEqual(data, first[can_id], '%#x 的重发帧必须与首帧同目标' % can_id)


class StuckSlave(SlowSlave):
    """从站不动（模拟堵转）：组永远进不了死区，用于验证保活与停止。"""

    def __init__(self, start=START):
        super(StuckSlave, self).__init__(speed={'A': 0.0, 'B': 0.0}, start=start)


class StopDuringGroupTests(KeepaliveBase):
    slave_speed = {'A': 0.0, 'B': 0.0}

    def test_stop_cancels_keepalive_within_100ms(self):
        self.start_plan()
        self.wait_for(lambda: len(self.transport.position_frames()) >= 4, timeout=4)
        started = time.monotonic()
        self.assertEqual(self.service.dispatch('stop', {}), {'stopped': True})
        time.sleep(.1)
        after = [at for at, _can_id, _data in self.transport.position_frames()
                 if at > started + .1]
        self.assertFalse(after, 'stop 之后 100 ms 内不得再有位置帧')
        self.assertFalse(self.service.dispatch('status', {})['position_path']['active'])


if __name__ == '__main__':
    unittest.main()