"""b35-c01：107 独立心跳源与现役 0x100#00 心跳的共存离线证明。

四条（卡片验收第 3 条）：

1. 两路互不覆盖、总线无错、0x201/0x202 回执照常；
2. 停止/急停路径仍然只有 0x100 且被优先发送（顺序断言）；
3. 位置任务组间静默（现场实测 1.311 s 不发命令）里 107 仍按 50 ms 落帧，
   最大间隔 ≤60 ms；
4. #1 固件语义：107 对 #1 是无效帧、不喂回传准入、不影响 0x201/0x202。

为什么必须离线证明共存（b33-c01 R1/R2）：
  板上切到 #2 唤醒版后，>200 ms 没有 0x107#01 就会休眠并 all_stop()。现役服务的
  100 ms 心跳是 0x100#00（广播停/刹），全文件没有发 107 的代码；位置任务组间
  静默可达 1.311 s。所以 107 必须由独立进程（`canlink heartbeat --live --loop
  --period-ms 50`）发，本文件证明它与服务帧泵同总线时不互相破坏。

全部是内存替身：不开 socket、不接 CAN、不发真帧。
"""
import statistics
import struct
import threading
import time
import unittest

from canlink import frames, proposal
from canlink.heartbeat import run_heartbeat
from canlink.transport import MockTelemetryTransport
from canlink.ui_service import LiveTelemetry
from tests._keepalive import POSITION_IDS
from tests.test_position_silence import HOME_PLAN, HOME_START, PacedSlave, SilentFeeder

HB_PERIOD = .05
HB_MAX_GAP = .06
# 现场缺口：第一帧 0x103 之后约 1.0 s 起，静默 1.311 s（b32-c03 四次一致到毫秒）。
SILENCE_AT = 1.0
SILENCE_LEN = 1.311


class StopHeartbeat(Exception):
    """让 run_heartbeat 的 sleep 可以被测试线程中断。"""


class BusTransport(MockTelemetryTransport):
    """一条共享总线：服务帧泵与独立心跳都写这里，按来源打时间戳。

    ``MockTelemetryTransport`` 同时提供 ``incoming`` 队列，供替身从站投递
    0x201/0x202；服务侧调 ``send``，心跳侧调 ``heartbeat``。
    """

    def __init__(self):
        super(BusTransport, self).__init__()
        self.lock = threading.Lock()
        self.bus = []          # [(monotonic, 'service' | 'heartbeat', Frame)]
        self.before_send = None

    def send(self, frame):
        if self.before_send is not None:
            self.before_send(frame)
        with self.lock:
            self.bus.append((time.monotonic(), 'service', frame))

    def send_prepared(self, prepared):
        with self.lock:
            self.bus.append((time.monotonic(), 'service', frames.Frame.unpack(prepared)))

    def heartbeat(self, frame):
        with self.lock:
            self.bus.append((time.monotonic(), 'heartbeat', frame))

    def snapshot(self):
        with self.lock:
            return list(self.bus)


class HeartbeatWriter(object):
    """把生产心跳通道（run_heartbeat）接到共享总线上；只发 107#01。"""

    def __init__(self, bus):
        self.bus = bus

    def send(self, frame):
        self.bus.heartbeat(frame)


class HeartbeatThread(threading.Thread):
    """独立心跳线程；复用生产的 ``run_heartbeat`` 调度，只把 sleep 换成可中断等待。"""

    def __init__(self, writer, period=HB_PERIOD):
        super(HeartbeatThread, self).__init__()
        self.daemon = True
        self.writer, self.period = writer, period
        self.stopped = threading.Event()
        self.failure = None

    def run(self):
        try:
            run_heartbeat(self.writer, period=self.period, count=None,
                          clock=time.monotonic, sleep=self._sleep)
        except StopHeartbeat:
            pass
        except Exception as exc:      # 线程异常不能静默（否则断言会误判为「心跳在跑」）
            self.failure = exc

    def _sleep(self, seconds):
        if self.stopped.wait(seconds):
            raise StopHeartbeat()

    def stop(self):
        self.stopped.set()
        self.join(2)


def gaps(timestamps):
    return [later - earlier for earlier, later in zip(timestamps, timestamps[1:])]


class CoexistTests(unittest.TestCase):
    """断言 1/2：空闲心跳 + 急停优先，两路同总线互不覆盖。"""

    def setUp(self):
        self.bus = BusTransport()
        self.live = LiveTelemetry(self.bus, period=.1)
        self.live.start()
        self.addCleanup(self.live.close)
        self.feed_stop = threading.Event()
        self.feeder = threading.Thread(target=self._feed)
        self.feeder.daemon = True
        self.feeder.start()
        self.addCleanup(self._stop_feeder)
        self.wait_for(lambda: self.live.heartbeat_active()
                      and self.live.service.feedback_at is not None)
        self.hb = HeartbeatThread(HeartbeatWriter(self.bus))
        self.hb.start()
        self.addCleanup(self.hb.stop)
        time.sleep(.6)          # 两路各跑满 6 个 107 周期 / 3 个 100 周期

    def _feed(self):
        tick = 0
        while not self.feed_stop.wait(.04):
            self.bus.incoming.put(proposal.position_telemetry(12, 34))
            if tick % 9 == 0:
                self.bus.incoming.put(proposal.status(0, 0, 8, 0, 0))
            tick += 1

    def _stop_feeder(self):
        self.feed_stop.set()
        self.feeder.join(1)

    def wait_for(self, predicate, timeout=2):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for service state')
            time.sleep(.002)

    def split(self, writer):
        return [(stamp, frame) for stamp, source, frame in self.bus.snapshot()
                if source == writer]

    def test_01_two_sources_do_not_overwrite_each_other(self):
        hb = self.split('heartbeat')
        svc = self.split('service')
        self.assertIsNone(self.hb.failure, '心跳线程异常：%r' % (self.hb.failure,))
        self.assertGreaterEqual(len(hb), 10, '0.6 s 至少 10 帧 107')
        self.assertGreaterEqual(len(svc), 4, '0.6 s 至少 4 帧 0x100')
        # 互不覆盖：心跳只发 107#01，服务在此场景只发 100#00；两种帧各按各的周期出现。
        self.assertTrue(all(frame == frames.wake_heartbeat() for _, frame in hb))
        self.assertTrue(all(frame == frames.broadcast(0) for _, frame in svc))
        self.assertFalse(any(frame.can_id == 0x100 for _, frame in hb))
        self.assertFalse(any(frame.can_id == 0x107 for _, frame in svc))
        # 节奏：107 中位 50 ms，100 中位 100 ms（100 在宿主上允许 ±15 ms 的调度抖动）。
        self.assertAlmostEqual(statistics.median(gaps([s for s, _ in hb])), HB_PERIOD, delta=.012)
        self.assertAlmostEqual(statistics.median(gaps([s for s, _ in svc])), .1, delta=.02)
        self.assertLessEqual(max(gaps([s for s, _ in hb])), HB_MAX_GAP)
        self.assertLessEqual(max(gaps([s for s, _ in svc])), .15)
        print('COEXIST hb=%d svc=%d hb_max_gap_ms=%.1f svc_max_gap_ms=%.1f' % (
            len(hb), len(svc), max(gaps([s for s, _ in hb])) * 1000,
            max(gaps([s for s, _ in svc])) * 1000))

    def test_02_feedback_stays_fresh_and_bus_has_no_errors(self):
        status = self.live.service.dispatch('status', {})
        self.assertTrue(status['heartbeat_active'])
        self.assertTrue(status['feedback_fresh'])
        self.assertLess(status['feedback_age_ms'], 300)
        self.assertEqual(status['axes']['A']['counts'], 12)
        self.assertEqual(status['axes']['B']['counts'], 34)
        # 没有发送失败、没有进入故障态；两路都在继续写总线。
        self.assertEqual(self.live.send_errors, 0)
        self.assertFalse(self.live.failed)
        before = len(self.bus.snapshot())
        time.sleep(.25)
        self.assertGreater(len(self.bus.snapshot()), before)

    def test_03_estop_is_the_only_frame_and_goes_out_first(self):
        started = time.monotonic()
        result = self.live.service.dispatch('estop', {})
        elapsed = time.monotonic() - started
        self.assertTrue(result['stopped'], result)
        self.assertLess(elapsed, .5, '急停确认被卡住')

        after = [(stamp, frame) for stamp, frame in self.split('service') if stamp >= started]
        self.assertGreaterEqual(len(after), 3, '急停必须三连 0x100#00')
        # 顺序断言：服务侧的前三帧就是三连 0x100，中间不插服务侧其它帧；
        # 头帧 ≤50 ms、尾帧 ≤100 ms 到达（沿用 test_estop_priority 的既有口径）。
        self.assertEqual([frame for _, frame in after[:3]], [frames.broadcast(0)] * 3)
        self.assertLessEqual(after[0][0] - started, .05)
        self.assertLessEqual(after[2][0] - started, .10)
        self.assertTrue(all(frame == frames.broadcast(0) for _, frame in after),
                        '急停后服务侧只能发 0x100#00')
        # 心跳不受急停影响：它仍按自己的周期继续发 107，服务侧也没有 107。
        time.sleep(.15)
        hb_after = [stamp for stamp, _ in self.split('heartbeat') if stamp > after[2][0]]
        self.assertGreaterEqual(len(hb_after), 2, '急停后心跳必须继续（否则板子会休眠）')


class GroupSilenceTests(unittest.TestCase):
    """断言 3：位置任务组间 1.311 s 静默里，107 仍按 50 ms 落帧。"""

    def setUp(self):
        self.bus = BusTransport()
        self.live = LiveTelemetry(self.bus, period=.02, position_rehearsal=True)
        self.service = self.live.service
        self.bus.incoming.put(proposal.status(0, 0, 8, 0, 0))
        self.bus.incoming.put(proposal.position_telemetry(*HOME_START))
        self.live.start()
        self.addCleanup(self.live.close)
        self.wait_for(lambda: self.live.heartbeat_active() and not self.live.position_fault
                      and self.live.counts == dict(zip('AB', HOME_START)))
        self.slave = PacedSlave(HOME_PLAN, HOME_START)
        self.feeder = SilentFeeder(self.bus, self.slave, silence_at=SILENCE_AT)
        self.bus.before_send = self.tap
        self.feeder.start()
        self.addCleanup(self.feeder.stop)
        self.hb = HeartbeatThread(HeartbeatWriter(self.bus))
        self.hb.start()
        self.addCleanup(self.hb.stop)
        time.sleep(.3)

    def tap(self, frame):
        self.slave.on_send(frame)
        self.feeder.note(frame)

    def wait_for(self, predicate, timeout=2):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for position rehearsal state')
            time.sleep(.002)

    def test_04_heartbeat_keeps_landing_through_the_group_silence(self):
        self.assertEqual(self.service.dispatch('home', {}), {'accepted': True, 'groups': 7})

        # 静默窗口从第一帧 0x103 之后 1.0 s 起、持续 1.311 s（与 b32-c03 现场同口径）。
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            plan_start = self.feeder.plan_start
            if plan_start is not None and time.monotonic() >= plan_start + SILENCE_AT + SILENCE_LEN + .35:
                break
            time.sleep(.02)
        else:
            self.fail('home 计划在 15 s 内没有跑过 1.311 s 静默窗口')

        self.service.dispatch('estop', {})
        time.sleep(.15)
        self.assertIsNone(self.hb.failure, '心跳线程异常：%r' % (self.hb.failure,))

        snap = self.bus.snapshot()
        start = self.feeder.plan_start + SILENCE_AT
        end = start + SILENCE_LEN
        hb_times = [stamp for stamp, source, frame in snap
                    if source == 'heartbeat' and frame == frames.wake_heartbeat()]
        svc_inside = [(stamp, frame) for stamp, source, frame in snap
                      if source == 'service' and start + .02 <= stamp <= end - .02]
        hb_inside = [stamp for stamp in hb_times if start + .02 <= stamp <= end - .02]

        self.assertGreaterEqual(len(hb_inside), 20,
                                '1.311 s 静默里 50 ms 心跳至少 20 帧（期望约 26）')
        # b36-c04 起服务在静默窗口里仍按 5 Hz 重发本组位置帧（保活，堵 1 s 命令超时），
        # 所以不能再断言“服务一帧都不发”；但 107 与 0x100 仍不得由服务发——
        # 107 必须由独立进程发这条结论不变。
        self.assertEqual([frame for _stamp, frame in svc_inside
                          if frame.can_id not in POSITION_IDS], [],
                         '静默窗口内服务只允许发位置保活帧（0x103/0x104），不得发 107/100')
        self.assertGreaterEqual(len([frame for _stamp, frame in svc_inside
                                     if frame.can_id in POSITION_IDS]), 4,
                                '1.311 s 静默里 5 Hz 保活至少 4 组（期望约 6）')
        self.assertLessEqual(max(gaps(hb_inside)), HB_MAX_GAP,
                             '静默窗口内 107 最大间隔必须 ≤60 ms（实测 %.1f ms）'
                             % (max(gaps(hb_inside)) * 1000))
        self.assertLessEqual(len(gaps(hb_inside)), len(hb_inside))
        print('SILENCE window_ms=%.0f hb_frames=%d svc_frames=%d hb_max_gap_ms=%.1f' % (
            SILENCE_LEN * 1000, len(hb_inside), len(svc_inside),
            max(gaps(hb_inside)) * 1000))


class LegacyV1Slave(object):
    """#1 回传版固件语义模型（只读断言用，不是硬件仿真）。

    依据 b33-c01 §2 的 F3/F4：`telemetry_valid_rx()` 白名单是 0x100..0x104；
    107 在 #1 里没有任何解析分支，既不在白名单里，也不刷新 1 s 运动看门狗。
    时间一律用整数毫秒，避免浮点累加把 50 ms 栅格算丢一帧。
    """

    VALID_IDS = (0x100, 0x101, 0x102, 0x103, 0x104)
    TIMEOUT_MS = 1000
    TELEMETRY_PERIOD_MS = 50
    STATUS_PERIOD_MS = 500

    def __init__(self, clock_ms):
        self.clock = clock_ms
        self.last_valid_rx = None
        self.telemetry_seen = False
        self.telemetry_started = None
        self.valid_rx = 0
        self.unknown_rx = 0
        self.mode = [0, 0]
        self.duty = [0, 0]
        self._next_telemetry = None
        self._next_status = None
        self._out = []

    def on_frame(self, frame):
        if frame.can_id not in self.VALID_IDS:
            # 107 落在这一支：#1 不解析，也不计为有效帧。
            self.unknown_rx += 1
            return False
        now = self.clock()
        self.valid_rx += 1
        self.last_valid_rx = now
        if not self.telemetry_seen:
            self.telemetry_seen = True
            self.telemetry_started = now
            self._next_telemetry = now
            self._next_status = now
        if frame.can_id in (0x101, 0x102):
            index = frame.can_id - 0x101
            self.mode[index] = frame.data[0]
            self.duty[index] = struct.unpack('<H', frame.data[1:3])[0]
        elif frame.can_id == 0x100:
            self.mode = [0, 0]
            self.duty = [0, 0]
        return True

    def tick(self, now):
        if self.telemetry_seen and now - self.last_valid_rx > self.TIMEOUT_MS:
            self.telemetry_seen = False
            self.mode = [0, 0]
            self.duty = [0, 0]
            return
        if not self.telemetry_seen:
            return
        while self._next_telemetry <= now:
            self._out.append(('0x201', self._next_telemetry))
            self._next_telemetry += self.TELEMETRY_PERIOD_MS
        while self._next_status <= now:
            self._out.append(('0x202', self._next_status))
            self._next_status += self.STATUS_PERIOD_MS

    def frames_out(self):
        out, self._out = self._out, []
        return out


class FirmwareV1SemanticsTests(unittest.TestCase):
    """断言 4：107 对 #1 是无效帧、不喂回传准入、不影响 0x201/0x202。"""

    def setUp(self):
        self.now_ms = 0
        self.slave = LegacyV1Slave(lambda: self.now_ms)

    def advance(self, ms):
        self.now_ms += int(ms)

    def frames(self, kind=None):
        out = self.slave.frames_out()
        return out if kind is None else [item for item in out if item[0] == kind]

    def test_05_107_alone_never_wakes_or_feeds_telemetry_on_v1(self):
        for _ in range(20):          # 1 s、20 帧 107
            self.assertFalse(self.slave.on_frame(frames.wake_heartbeat()))
            self.advance(50)
        self.slave.tick(self.now_ms)
        self.assertFalse(self.slave.telemetry_seen, '#1 的 107 不喂回传准入')
        self.assertEqual(self.slave.valid_rx, 0, '#1 不把 107 计为有效帧')
        self.assertEqual(self.slave.unknown_rx, 20)
        self.assertEqual(self.slave.mode, [0, 0])
        self.assertEqual(self.slave.duty, [0, 0])
        self.assertEqual(self.slave.frames_out(), [], '#1 没有运动就不发 0x201/0x202')

    def test_06_107_does_not_feed_the_one_second_motion_watchdog(self):
        self.assertTrue(self.slave.on_frame(frames.velocity('A', 2, 150, 100)))
        self.assertTrue(self.slave.telemetry_seen)
        self.advance(1050)           # 只过时间、不发任何有效帧
        self.slave.tick(self.now_ms)
        self.assertFalse(self.slave.telemetry_seen, '#1 的 1 s 运动看门狗到点清回传准入')
        # 再来 1 s，只发 107：1 s 看门狗不会因为 107 重新被喂起来。
        for _ in range(20):
            self.slave.on_frame(frames.wake_heartbeat())
            self.advance(50)
        self.slave.tick(self.now_ms)
        self.assertFalse(self.slave.telemetry_seen, '#1 上 107 不刷新 1 s 运动看门狗')
        self.assertEqual(self.frames(), [])

    def test_07_107_does_not_shift_telemetry_phase_on_v1(self):
        self.slave.on_frame(frames.velocity('A', 2, 150, 100))
        started = self.slave.telemetry_started
        self.slave.tick(self.now_ms)
        self.assertEqual(self.frames('0x201'), [('0x201', 0)])
        for _ in range(4):
            self.slave.on_frame(frames.wake_heartbeat())
            self.advance(50)
            self.slave.tick(self.now_ms)
        out = self.frames('0x201')
        self.assertEqual(self.slave.telemetry_started, started, '107 不改回传起点')
        self.assertEqual([stamp for _, stamp in out], [50, 100, 150, 200],
                         '107 不改变 0x201 的 50 ms 相位')


if __name__ == '__main__':
    unittest.main()