"""b36-c05：服务侧休眠/唤醒（五态状态机、hold 文件、心跳停起、运动闸门）。

全部是内存替身：不接 CAN、不发真帧、不碰串口。心跳是板端独立进程（heartbeat-send.py
每 50 ms 发 0x107#01），测试里用 ``FakeHeartbeat`` 代替 —— 它必须**真的停/起 0x201
投递**（启停 Feeder），否则测不出 ASLEEP；hold 路径注入 tempfile，不碰 /var/run。

覆盖卡片 §4.2 与 §3 的断言：五态全迁移、E_BUSY 拒绝（位置计划/点动按住）、hold 写删
三处时机、无睡眠语义（#1 固件）、wake 超时进 FAULT 且可重试、任意状态 stop/estop 可用、
休眠期运动命令被拦、sleep_state 不谎报、status 心跳字段不缓存旧值。
"""
import os
import shutil
import tempfile
import threading
import time
import unittest

from canlink import proposal, ui_service
from canlink.transport import MockTelemetryTransport
from canlink.ui_service import LiveTelemetry, RequestError

TELEMETRY_S = .05
STATUS_EVERY = 9          # 约 0.45 s 一帧 0x202
POSITION_IDS = (0x103, 0x104)
START = (0, 0)


class Recorder(MockTelemetryTransport):
    """记录服务真正提交给驱动的每一帧（时间戳 + can_id + 数据）。"""

    def __init__(self):
        super(Recorder, self).__init__()
        self.sent = []
        self.sent_lock = threading.Lock()
        self.slave_hook = None

    def send(self, frame):
        with self.sent_lock:
            self.sent.append((time.monotonic(), frame.can_id, bytes(frame.data)))
        hook = self.slave_hook
        if hook is not None:
            hook(frame)
        super(Recorder, self).send(frame)

    def mark(self):
        with self.sent_lock:
            return len(self.sent)

    def ids_since(self, mark):
        with self.sent_lock:
            return [can_id for _at, can_id, _data in self.sent[mark:]]


class Slave(object):
    """替身从站：位置帧按固定速度走向目标；不动时计数保持不变。"""

    def __init__(self, start=START, speed=None):
        self.speed = dict(speed or {'A': 60.0, 'B': 60.0})
        self.lock = threading.Lock()
        self.position = [float(start[0]), float(start[1])]
        self.moves = {}

    def on_send(self, frame):
        if frame.can_id not in POSITION_IDS:
            return
        index = frame.can_id - 0x103
        target = float(int.from_bytes(bytes(frame.data[:4]), 'little', signed=True))
        with self.lock:
            # 同一目标的重发帧（保活）不重置起点。
            if index not in self.moves or self.moves[index][0] != target:
                self.moves[index] = (target, time.monotonic(), self.position[index])

    def _advance(self, now):
        for index, (target, started, origin) in list(self.moves.items()):
            travel = self.speed['AB'[index]] * max(0.0, now - started)
            if travel >= abs(target - origin):
                self.position[index] = target
                del self.moves[index]
            else:
                self.position[index] = origin + (1 if target > origin else -1) * travel

    def counts(self):
        with self.lock:
            self._advance(time.monotonic())
            return int(round(self.position[0])), int(round(self.position[1]))


class Feeder(object):
    """可反复启停的 0x201/0x202 投递线程（心跳进程的替身投递面）。"""

    def __init__(self, transport, slave, interval=TELEMETRY_S):
        self.transport = transport
        self.slave = slave
        self.interval = interval
        self._stop = threading.Event()
        self._thread = None
        self._lock = threading.Lock()

    def start(self):
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop.clear()
            self._thread = threading.Thread(target=self._run)
            self._thread.daemon = True
            self._thread.start()

    def _run(self):
        tick = 0
        while not self._stop.is_set():
            a, b = self.slave.counts()
            self.transport.incoming.put(proposal.position_telemetry(a, b))
            if tick % STATUS_EVERY == 0:
                self.transport.incoming.put(proposal.status(0, 0, 0, 0, 0))
            tick += 1
            self._stop.wait(self.interval)

    def running(self):
        with self._lock:
            return self._thread is not None and self._thread.is_alive()

    def stop(self):
        with self._lock:
            self._stop.set()
            thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(1)


class FakeHeartbeat(object):
    """heartbeat-v2.sh stop/start 的可注入替身。

    - ``auto_resume``：start 时是否恢复 0x201 投递（默认恢复；需要稳定观察 WAKING
      时置 False，由测试手动恢复）。
    - ``keep_feeder_on_stop``：#1 回传版语义 —— 心跳进程停了，从站回传照旧。
    - ``hold_at_stop`` / ``hold_at_start``：记录每次停/起那一刻 hold 文件是否存在，
      用来证明「先写 hold 再停心跳」「先起心跳再删 hold」的顺序。
    """

    def __init__(self, feeder, hold_path=None):
        self.feeder = feeder
        self.hold_path = hold_path
        self.running = True
        self.stops = 0
        self.starts = 0
        self.auto_resume = True
        self.keep_feeder_on_stop = False
        self.fail_start = False
        self.fail_stop = False
        self.hold_at_stop = []
        self.hold_at_start = []

    def _hold_present(self):
        if self.hold_path is None:
            return None
        return os.path.exists(self.hold_path)

    def stop(self):
        self.stops += 1
        self.hold_at_stop.append(self._hold_present())
        if self.fail_stop:
            return False
        self.running = False
        if not self.keep_feeder_on_stop:
            self.feeder.stop()
        return True

    def start(self):
        self.starts += 1
        self.hold_at_start.append(self._hold_present())
        if self.fail_start:
            return False
        self.running = True
        if self.auto_resume:
            self.feeder.start()
        return True


class SleepWakeBase(unittest.TestCase):
    detect_window = .4
    wake_first_201 = .6

    def setUp(self):
        self.tmpdir = tempfile.mkdtemp(prefix='s16-sleep-wake-')
        self.hold_path = os.path.join(self.tmpdir, 'sleep.hold')
        self.transport = Recorder()
        self.slave = Slave()
        self.feeder = Feeder(self.transport, self.slave)
        self.fake = FakeHeartbeat(self.feeder, self.hold_path)
        self.live = LiveTelemetry(
            self.transport, period=.02, position_rehearsal=True, max_hold_ms=4000,
            sleep_hold=self.hold_path,
            heartbeat_stop=self.fake.stop, heartbeat_start=self.fake.start,
            sleep_asleep_silence=.2, sleep_detect_window=self.detect_window,
            sleep_wake_first_201=self.wake_first_201)
        self.service = self.live.service
        self.transport.slave_hook = self.slave.on_send
        self.feeder.start()
        self.live.start()
        self.addCleanup(self._cleanup)
        self.wait_for(lambda: self.live.heartbeat_active()
                      and self.service.feedback_at is not None
                      and self.service.status_at is not None)

    def _cleanup(self):
        self.feeder.stop()
        try:
            self.live.close()
        except Exception:
            pass
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    @staticmethod
    def wait_for(predicate, timeout=5.0, interval=.005):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(interval)
        raise AssertionError('condition not reached in %.1f s' % timeout)

    def sleep_state(self):
        return self.service.dispatch('sleep_state', {})

    def put_to_sleep(self, timeout=3):
        result = self.service.dispatch('sleep', {})
        self.assertEqual(result['state'], 'slept')
        self.wait_for(lambda: self.sleep_state()['state'] == 'ASLEEP', timeout)
        return result

    def assert_rejects(self, kind, payload, code, detail=None):
        with self.assertRaises(RequestError) as caught:
            self.service.dispatch(kind, payload)
        self.assertEqual(caught.exception.code, code, detail or kind)

    def _start_async(self, kind):
        box = {}

        def run():
            try:
                box['result'] = self.service.dispatch(kind, {})
            except Exception as exc:
                box['error'] = exc

        thread = threading.Thread(target=run)
        thread.daemon = True
        thread.start()
        return thread, box

    def _join(self, pair, timeout=5):
        thread, box = pair
        thread.join(timeout)
        self.assertFalse(thread.is_alive(), '异步命令未在 %.1f s 内返回' % timeout)
        if 'error' in box:
            raise box['error']
        return box['result']


class SleepWakeDefaultsTests(unittest.TestCase):
    def test_module_constants_match_card(self):
        self.assertEqual(ui_service.SLEEP_HOLD_PATH, '/var/run/s16ui-v2/sleep.hold')
        self.assertEqual(ui_service.SLEEP_HEARTBEAT_CTL,
                         '/root/s16b18/ui-v2/heartbeat-v2.sh')
        self.assertEqual(ui_service.SLEEP_ASLEEP_SILENCE_S, .3)
        self.assertEqual(ui_service.SLEEP_DETECT_WINDOW_S, 1.5)
        self.assertEqual(ui_service.SLEEP_WAKE_FIRST_201_S, 2.0)
        self.assertEqual(ui_service.SLEEP_POLL_S, .02)
        self.assertEqual(ui_service.SLEEP_STATES,
                         ('ONLINE', 'SLEEPING', 'ASLEEP', 'WAKING', 'FAULT'))

    def test_default_timeouts_come_from_constants(self):
        class Bare(object):
            feedback_at = None
            runtime = None

        wake = ui_service.SleepWake(Bare())
        self.assertEqual(wake.hold_path, ui_service.SLEEP_HOLD_PATH)
        self.assertEqual(wake.heartbeat_ctl, ui_service.SLEEP_HEARTBEAT_CTL)
        self.assertEqual(wake.asleep_silence, ui_service.SLEEP_ASLEEP_SILENCE_S)
        self.assertEqual(wake.detect_window, ui_service.SLEEP_DETECT_WINDOW_S)
        self.assertEqual(wake.wake_first_201, ui_service.SLEEP_WAKE_FIRST_201_S)
        self.assertEqual(wake.poll, ui_service.SLEEP_POLL_S)
        self.assertEqual(wake.state, 'ONLINE')
        self.assertIsNone(wake.describe()['silence_ms'])
        self.assertIsNone(wake.describe()['last_error'])


class SleepWakeTests(SleepWakeBase):

    def test_five_state_migration(self):
        # ONLINE
        self.assertEqual(self.sleep_state()['state'], 'ONLINE')
        self.fake.auto_resume = False
        sleeper = self._start_async('sleep')
        # SLEEPING：心跳已停但静默还没够，sleep_state 必须如实报 SLEEPING
        self.wait_for(lambda: self.sleep_state()['state'] == 'SLEEPING')
        self.wait_for(lambda: self.fake.stops == 1)
        self.assertLess(self.sleep_state()['silence_ms'], 200,
                        '刚停心跳时还不能报 ASLEEP')
        # ASLEEP：0x201 真静默 >= 200 ms（本测试注入值）
        self.wait_for(lambda: self.sleep_state()['state'] == 'ASLEEP')
        slept = self._join(sleeper)
        self.assertEqual(slept['state'], 'slept')
        self.assertGreaterEqual(slept['silence_ms'], 200)
        self.assertTrue(os.path.exists(self.hold_path))
        self.assertGreater(os.path.getsize(self.hold_path), 0)
        # WAKING：心跳已起但 0x201 还没来
        waker = self._start_async('wake')
        self.wait_for(lambda: self.sleep_state()['state'] == 'WAKING')
        self.wait_for(lambda: len(self.fake.hold_at_start) >= 1)
        self.assertTrue(self.fake.hold_at_start[-1],
                        '唤醒必须先起心跳、此时 hold 还在')
        self.feeder.start()
        woken = self._join(waker)
        self.assertEqual(woken['state'], 'online')
        self.assertGreaterEqual(woken['first_201_ms'], 0)
        # ONLINE
        self.assertEqual(self.sleep_state()['state'], 'ONLINE')
        self.assertFalse(os.path.exists(self.hold_path))

    def test_sleep_rejected_while_position_path_active(self):
        self.slave.speed = {'A': 4.0, 'B': 4.0}
        result = self.service.dispatch(
            'position_path', {'start': [0, 0], 'targets': [[20, 100]]})
        self.assertEqual(result, {'accepted': True, 'groups': 1})
        self.assertIsNotNone(self.live.position_path, '计划必须仍在进行中')
        self.assert_rejects('sleep', {}, 'E_BUSY')
        self.assertEqual(self.sleep_state()['state'], 'ONLINE')
        self.assertFalse(os.path.exists(self.hold_path), '被拒的休眠不得写 hold')
        self.assertEqual(self.service.dispatch('stop', {}), {'stopped': True})
        self.wait_for(lambda: self.live.position_path is None)

    def test_sleep_rejected_while_jog_hold_active(self):
        result = self.service.dispatch(
            'jog_hold', {'axis': 'A', 'direction': 1, 'level': 10})
        self.assertTrue(result['accepted'])
        self.assertTrue(self.live.holds)
        self.assert_rejects('sleep', {}, 'E_BUSY')
        self.assertEqual(self.sleep_state()['state'], 'ONLINE')
        self.assertFalse(os.path.exists(self.hold_path), '被拒的休眠不得写 hold')
        self.assertEqual(self.service.dispatch('stop', {}), {'stopped': True})
        self.wait_for(lambda: not self.live.holds)

    def test_hold_written_before_heartbeat_stop_and_removed_on_wake(self):
        self.assertFalse(os.path.exists(self.hold_path))
        self.put_to_sleep()
        self.assertTrue(os.path.exists(self.hold_path), '休眠期间 hold 必须存在')
        with open(self.hold_path) as handle:
            text = handle.read()
        self.assertTrue(text.strip(), 'hold 内容不能为空')
        self.assertIn('sleep', text)
        self.assertEqual(self.fake.hold_at_stop[0], True,
                         '停心跳那一刻 hold 必须已写好（防看门狗拉起）')
        woken = self.service.dispatch('wake', {})
        self.assertEqual(woken['state'], 'online')
        self.assertFalse(os.path.exists(self.hold_path), '唤醒成功后 hold 必须删掉')
        self.assertEqual(self.fake.hold_at_start[-1], True,
                         '起心跳那一刻 hold 必须还在（顺序固定）')

    def test_no_sleep_semantics_when_201_never_stops(self):
        # #1 回传版：心跳进程停了，但从站 0x201 照发 => 无睡眠语义，诚实报错。
        self.fake.keep_feeder_on_stop = True
        started = time.monotonic()
        with self.assertLogs('canlink.ui_service', level='INFO') as logs:
            with self.assertRaises(RequestError) as caught:
                self.service.dispatch('sleep', {})
        self.assertEqual(caught.exception.code, 'E_NO_SLEEP_SEMANTICS')
        elapsed = time.monotonic() - started
        self.assertGreaterEqual(elapsed, .3)
        self.assertLess(elapsed, 1.0,
                        '注入 detect_window=.4 必须生效（1.5 s 默认会明显更久）')
        report = self.sleep_state()
        self.assertEqual(report['state'], 'ONLINE')
        self.assertEqual(report['last_error'], 'no_sleep_semantics')
        self.assertFalse(os.path.exists(self.hold_path), '失败后 hold 必须删掉')
        self.assertGreaterEqual(self.fake.starts, 1, '失败后必须恢复心跳')
        self.assertEqual(self.fake.hold_at_start[-1], False,
                         '恢复心跳前必须先删 hold（否则重复拉起）')
        self.assertTrue(any('SLEEP fail reason=E_NO_SLEEP_SEMANTICS' in line
                            for line in logs.output), '必须用英文事件名记失败')
        self.assertTrue(any('HOLD remove=' in line for line in logs.output))

    def test_wake_timeout_enters_fault_and_retry_succeeds(self):
        self.put_to_sleep()
        self.fake.auto_resume = False
        started = time.monotonic()
        self.assert_rejects('wake', {}, 'E_TIMEOUT')
        elapsed = time.monotonic() - started
        self.assertGreaterEqual(elapsed, .5, '注入 wake_first_201=.6 必须生效')
        self.assertLess(elapsed, 1.5)
        report = self.sleep_state()
        self.assertEqual(report['state'], 'FAULT')
        self.assertEqual(report['last_error'], 'wake_timeout')
        self.assertFalse(os.path.exists(self.hold_path), 'FAULT 下不得残留 hold')
        # FAULT 可重试：恢复 0x201 后再次 wake 回到 ONLINE
        self.feeder.start()
        woken = self.service.dispatch('wake', {})
        self.assertEqual(woken['state'], 'online')
        report = self.sleep_state()
        self.assertEqual(report['state'], 'ONLINE')
        self.assertIsNone(report['last_error'])

    def test_stop_and_estop_available_in_every_state(self):
        for kind in ('stop', 'estop'):
            self.assertEqual(self.service.dispatch(kind, {}), {'stopped': True})
        # SLEEPING
        self.fake.auto_resume = False
        sleeper = self._start_async('sleep')
        self.wait_for(lambda: self.sleep_state()['state'] == 'SLEEPING')
        for kind in ('stop', 'estop'):
            self.assertEqual(self.service.dispatch(kind, {}), {'stopped': True})
        self.wait_for(lambda: self.sleep_state()['state'] == 'ASLEEP')
        self._join(sleeper)
        # ASLEEP：0.5 s 窗口内不得出现 0x103/0x104（替身从站不驱动）
        mark = self.transport.mark()
        for kind in ('stop', 'estop'):
            self.assertEqual(self.service.dispatch(kind, {}), {'stopped': True})
        time.sleep(.5)
        self.assertFalse([can_id for can_id in self.transport.ids_since(mark)
                          if can_id in POSITION_IDS],
                         '休眠中不得出现位置帧')
        # FAULT（起心跳但不投递 201）
        self.assert_rejects('wake', {}, 'E_TIMEOUT')
        self.assertEqual(self.sleep_state()['state'], 'FAULT')
        for kind in ('stop', 'estop'):
            self.assertEqual(self.service.dispatch(kind, {}), {'stopped': True})
        # WAKING（再唤醒，仍不投递 201，观察窗口内可稳定读到 WAKING）
        waker = self._start_async('wake')
        self.wait_for(lambda: self.sleep_state()['state'] == 'WAKING')
        for kind in ('stop', 'estop'):
            self.assertEqual(self.service.dispatch(kind, {}), {'stopped': True})
        with self.assertRaises(RequestError) as caught:
            self._join(waker)
        self.assertEqual(caught.exception.code, 'E_TIMEOUT')

    def test_motion_commands_rejected_while_asleep(self):
        self.put_to_sleep()
        cases = [
            ('position_path', {'start': [0, 0], 'targets': [[20, 30]]}),
            ('home', {}),
            ('move_angle', {'angle_a': 0.0, 'angle_b': 0.0}),
            ('shape_path', {'shape': 'circle', 'size': 1.0}),
            ('plan', {'angle_a': 0.0, 'angle_b': 0.0}),
            ('confirm', {'plan_id': 'x'}),
            ('jog', {'axis': 'A', 'direction': 1}),
            ('jog_hold', {'axis': 'A', 'direction': 1, 'level': 10}),
            ('jog_release', {'axis': 'A'}),
            ('jog_release_all', {}),
            ('zero', {}),
        ]
        for kind, payload in cases:
            self.assert_rejects(kind, payload, 'E_BUSY', '休眠中 %s 必须 E_BUSY' % kind)
        # 非运动命令不受影响
        self.assertEqual(self.service.dispatch('stop', {}), {'stopped': True})
        status = self.service.dispatch('status', {})
        self.assertIn('axes', status)
        self.assertIn('base', status)
        self.assertEqual(self.service.dispatch('hello', {}).get('version'), '0.1')
        # 唤醒后闸门解除
        self.assertEqual(self.service.dispatch('wake', {})['state'], 'online')
        self.assertEqual(self.service.dispatch('jog_release_all', {}),
                         {'released': True, 'axes': []})

    def test_sleep_state_reports_observed_silence(self):
        online = self.sleep_state()
        self.assertEqual(online['state'], 'ONLINE')
        self.wait_for(lambda: self.sleep_state()['silence_ms'] < 100, timeout=2.0)
        for key in ('state', 'since', 'since_epoch', 'silence_ms', 'last_error'):
            self.assertIn(key, online)
        self.assertIsInstance(online['since_epoch'], float)
        self.assertTrue(online['since'].endswith('Z'))
        self.assertIsNone(online['last_error'])
        self.put_to_sleep()
        asleep = self.sleep_state()
        self.assertEqual(asleep['state'], 'ASLEEP')
        self.assertGreaterEqual(asleep['silence_ms'], 200)
        self.assertGreaterEqual(asleep['since_epoch'], online['since_epoch'],
                                'since 必须随状态切换更新')
        # 真实观测：静默时长可独立复算（clock - feedback_at），不是常量
        age_ms = int(round((time.monotonic() - self.service.feedback_at) * 1000))
        self.assertGreaterEqual(age_ms, 200)
        self.assertGreaterEqual(self.sleep_state()['silence_ms'], 199)

    def test_status_heartbeat_field_is_live_not_cached(self):
        original = self.service.api.heartbeat
        try:
            # 板端 0x107 是独立进程；这里把「心跳探针」换成替身，验证 status 每次直读、
            # 不缓存旧值。真实发送泵（0x100）另有 live.heartbeat_active，两回事。
            self.service.api.heartbeat = lambda: self.fake.running
            self.assertTrue(self.service.dispatch('status', {})['heartbeat_active'])
            self.put_to_sleep()
            self.assertFalse(self.fake.running)
            self.assertFalse(self.service.dispatch('status', {})['heartbeat_active'],
                             '心跳已停，status 不能报 True')
            self.assertTrue(self.live.heartbeat_active(),
                            '发送泵仍在跑（与 0x107 心跳是两回事）')
            self.service.dispatch('wake', {})
            self.assertTrue(self.fake.running)
            self.assertTrue(self.service.dispatch('status', {})['heartbeat_active'])
        finally:
            self.service.api.heartbeat = original

    def test_sleep_protocol_payloads_and_unknown_type(self):
        for kind in ('sleep', 'wake', 'sleep_state'):
            self.assert_rejects(kind, {'x': 1}, 'E_NOT_READY')
        self.assertEqual(self.sleep_state()['state'], 'ONLINE')
        # 非实时服务上未知 type 仍走原来的 E_NOT_READY「未知命令」
        bare = ui_service.UIService()
        with self.assertRaises(RequestError) as caught:
            bare.dispatch('not-a-kind', {})
        self.assertEqual(caught.exception.code, 'E_NOT_READY')
        self.assertIn('未知命令', caught.exception.message)
        # 三条新协议不会被当成未知命令
        self.assertEqual(bare.dispatch('sleep_state', {})['state'], 'ONLINE')
        with self.assertRaises(RequestError) as caught:
            bare.dispatch('sleep', {})
        self.assertEqual(caught.exception.code, 'E_NOT_READY')

    def test_stale_hold_removed_on_startup(self):
        stale = os.path.join(self.tmpdir, 'stale-sleep.hold')
        with open(stale, 'w') as handle:
            handle.write('sleep leftover\n')
        transport = Recorder()
        live = LiveTelemetry(transport, period=.02, position_rehearsal=True,
                             sleep_hold=stale)
        self.addCleanup(live.close)
        with self.assertLogs('canlink.ui_service', level='INFO') as logs:
            live.start()
        self.assertFalse(os.path.exists(stale), '启动清理必须删掉残留 hold')
        self.assertTrue(any(('HOLD remove=%s reason=stale' % stale) in line
                            for line in logs.output),
                        '启动清理必须记英文事件 HOLD remove=… reason=stale')


class HeartbeatGuardTests(unittest.TestCase):
    """心跳停/起复核：不信任 heartbeat-v2.sh 的 --mark 口径（watchdog 用的默认 mark 不同）。"""

    class Bare(object):
        feedback_at = None
        runtime = None

    def make(self):
        return ui_service.SleepWake(self.Bare())

    def test_stop_guard_kills_leftover_that_ctl_missed(self):
        wake = self.make()
        calls = []
        state = {'pids': [4242]}

        def pids():
            return list(state['pids'])

        def terminate(got):
            calls.append(list(got))
            state['pids'] = []
            return True

        wake._heartbeat_pids = pids
        wake._terminate_pids = terminate
        self.assertTrue(wake._verify_stopped(True), 'ctl 说停了但进程还在，必须自己杀掉')
        self.assertEqual(calls, [[4242]])

    def test_stop_guard_fails_when_leftover_survives(self):
        wake = self.make()
        wake._heartbeat_pids = lambda: [4242]
        wake._terminate_pids = lambda pids: False
        self.assertFalse(wake._verify_stopped(True), '杀不掉不能报成功')

    def test_start_guard_kills_duplicates_keeps_newest(self):
        wake = self.make()
        state = {'pids': [10, 20]}
        wake._heartbeat_pids = lambda: list(state['pids'])

        def terminate(pids):
            state['pids'] = [p for p in state['pids'] if p not in pids]
            return True

        wake._terminate_pids = terminate
        self.assertTrue(wake._verify_started(True))
        self.assertEqual(state['pids'], [20], '重复心跳只能留一个')

    def test_start_guard_reports_none_running(self):
        wake = self.make()
        wake._heartbeat_pids = lambda: []
        self.assertFalse(wake._verify_started(True))

    def test_injected_heartbeat_skips_proc_scan(self):
        calls = []

        def boom():
            raise AssertionError('注入式心跳不应扫 /proc')

        wake = ui_service.SleepWake(self.Bare(), heartbeat_stop=lambda: calls.append('stop') or True,
                                    heartbeat_start=lambda: calls.append('start') or True)
        self.assertFalse(wake.uses_ctl)
        wake._heartbeat_pids = boom
        self.assertTrue(wake._heartbeat(False))
        self.assertTrue(wake._heartbeat(True))
        self.assertEqual(calls, ['stop', 'start'])

    def test_real_ctl_mode_skips_start_when_already_running(self):
        wake = self.make()
        self.assertTrue(wake.uses_ctl)
        spawned = []
        wake._heartbeat_pids = lambda: [777]
        wake._run_ctl = lambda action: spawned.append(action) or True
        wake._heartbeat_stop = lambda: spawned.append('stop')
        wake._heartbeat_start = lambda: spawned.append('start')
        self.assertTrue(wake._heartbeat(True))
        self.assertEqual(spawned, [], '已在跑就不能再 start，否则会出现两个 107 发送者')


class SleepGateExistingBehaviourTests(SleepWakeBase):
    """休眠闸门只拦运动类命令，不能改变已发布语义（stop/estop/status/hello）。"""

    def test_online_commands_still_work(self):
        self.assertEqual(self.service.dispatch('stop', {}), {'stopped': True})
        self.assertEqual(self.service.dispatch('estop', {}), {'stopped': True})
        status = self.service.dispatch('status', {})
        self.assertIn('axes', status)
        self.assertEqual(self.service.dispatch('hello', {})['version'], '0.1')
        self.assertIn('config', self.service.dispatch('config_get', {}))


if __name__ == '__main__':
    unittest.main()