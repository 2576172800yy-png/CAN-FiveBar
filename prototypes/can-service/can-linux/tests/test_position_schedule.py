import contextlib
import errno
import io
import json
import os
import socket
import threading
import time
import unittest
from unittest import mock

from tests._keepalive import collapse_position
from canlink import frames, proposal, shape_plan, ui_service
from canlink.transport import MockTelemetryTransport, SocketCanTransport
from canlink.ui_service import (LiveTelemetry, RequestError, build_parser, main, make_server,
                                POSITION_LEAD_DEC, POSITION_LEAD_INC)


START = (-180, 110)
# 每段两轴各走 60 counts：明显大于死区 25，且 60 路段的落点不会落进下一点的死区。
TARGETS = [(-120, 170), (-60, 230), (0, 290), (60, 350)]
READBACKS = list(TARGETS)
# b27-c03 标定：A 的位移≈1.474Δ−21.25、B 的位移≈0.929Δ−13.66，
# 所以每帧目标＝计划点+前伸：A 段 60 → Δ=(60+21.25)/1.4739≈55，B 段 60 → Δ=(60+13.66)/0.9293≈79。
LEAD_TARGETS = [(-125, 189), (-65, 249), (-5, 309), (55, 369)]
STOP = frames.broadcast(0)
POSITION_IDS = (0x103, 0x104)


class ControlledTransport(MockTelemetryTransport):
    def __init__(self):
        super().__init__()
        self.before_send = None

    def send(self, frame):
        if self.before_send is not None:
            self.before_send(frame)
        super().send(frame)


class PositionScheduleTests(unittest.TestCase):
    def setUp(self):
        # b32-c06 起 home 默认带落点偏置；本类断言的是分段/超时/无 legacy residual，
        # 与偏置大小无关，固定偏置为 0 保持判据不变（偏置本身的用例见 test_home_bias.py）。
        bias = mock.patch.dict(os.environ, {'S16_HOME_BIAS': 'A=0,B=0'})
        bias.start()
        self.addCleanup(bias.stop)
        self.transport = ControlledTransport()
        self.live = LiveTelemetry(self.transport, period=.02, position_rehearsal=True)
        self.service = self.live.service
        self.live.start()
        self.addCleanup(self.live.close)
        self.transport.incoming.put(proposal.status(0, 0, 8, 0, 0))
        self.transport.incoming.put(proposal.position_telemetry(*START))
        self.wait_for(lambda: self.live.heartbeat_active() and not self.live.position_fault
                      and self.live.counts == dict(zip('AB', START)))

    def wait_for(self, predicate, timeout=1):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for send-pump state')
            time.sleep(.002)

    def queue_path(self, targets=TARGETS, start=START):
        return self.service.dispatch('position_path', {
            'start': list(start), 'targets': [list(pair) for pair in targets],
        })

    def pair_sent(self):
        path = self.live.position_path
        return path is not None and path.sent_after is not None

    def positions(self):
        """位置帧序列，已折叠掉 b36-c04 的保活重发（同一组帧会重复出现）。"""
        return collapse_position(self.transport.frames)

    def expected_pair(self, group):
        axis_a, axis_b = LEAD_TARGETS[group]
        return [frames.position('A', axis_a), frames.position('B', axis_b)]

    def assert_stopped_after_first_pair(self, reason, timeout=1):
        self.wait_for(lambda: self.live.position_result == reason, timeout)
        self.wait_for(lambda: self.transport.frames[-3:] == [STOP] * 3)
        self.assertEqual(self.positions(), self.expected_pair(0))
        self.service.update_feedback(proposal.position_telemetry(*READBACKS[0]))
        self.wait_for(lambda: not self.service.dispatch('status', {})['position_path']['active'])
        self.assertEqual(len(self.positions()), 2)

    def test_four_groups_need_fresh_feedback_and_suppress_other_frames(self):
        self.assertEqual(self.queue_path(), {'accepted': True, 'groups': 4})
        self.wait_for(self.pair_sent)
        first = self.transport.frames.index(self.expected_pair(0)[0])
        expected = []
        for step, (target, readback) in enumerate(zip(TARGETS, READBACKS), 1):
            self.wait_for(lambda: len(self.positions()) == step * 2 and self.pair_sent())
            expected += self.expected_pair(step - 1)
            self.assertEqual(self.transport.frames[first:], expected)
            if step == 1:
                for kind, payload in (
                    ('jog', {'axis': 'A', 'direction': 1}),
                    ('jog_hold', {'axis': 'B', 'direction': 1, 'level': 25}),
                ):
                    with self.subTest(kind=kind), self.assertRaises(RequestError):
                        self.service.dispatch(kind, payload)
                # 时间戳不新于已受理的 B 帧：不得推进到下一组
                previous = self.live.position_path.sent_after
                self.service.update_feedback(proposal.position_telemetry(*readback), received_at=previous)
                time.sleep(.08)
                self.assertEqual(self.transport.frames[first:], expected)
            self.service.update_feedback(proposal.position_telemetry(*readback))
        self.wait_for(lambda: self.transport.frames[first + 8:first + 11] == [STOP] * 3)
        self.assertEqual(self.service.dispatch('status', {})['position_path'],
                         {'active': False, 'result': 'reached'})
        self.assertEqual(self.positions(), expected)

    def assert_stop_at_position_send(self, pause_id, submit_before_pause, expected_positions):
        at_boundary = threading.Event()
        resume_send = threading.Event()
        result = []
        original_send = self.live._send

        def pause_send(frame, *args, **kwargs):
            if frame.can_id != pause_id:
                return original_send(frame, *args, **kwargs)
            if submit_before_pause:
                accepted = original_send(frame, *args, **kwargs)
            at_boundary.set()
            if not resume_send.wait(1):
                raise AssertionError('test did not release position send')
            if submit_before_pause:
                return accepted
            return original_send(frame, *args, **kwargs)

        def request_stop():
            try:
                result.append(self.service.dispatch('estop', {}))
            except RequestError as exc:
                result.append(exc)

        self.live._send = pause_send
        self.queue_path()
        stopper = threading.Thread(target=request_stop)
        try:
            self.assertTrue(at_boundary.wait(1))
            stopper.start()
            self.wait_for(lambda: self.live.position_result == 'stopped', .35)
            self.assertEqual(self.positions(), expected_positions)
            self.assertEqual(result, [], 'stop reported success before a frame was accepted')
            stopped_at = len(self.transport.frames)
        finally:
            resume_send.set()
            if stopper.ident is not None:
                stopper.join(1)
        self.assertEqual(result, [{'stopped': True}])
        self.assertEqual(self.positions(), expected_positions)
        self.assertEqual(self.transport.frames[stopped_at:stopped_at + 3], [STOP] * 3)

    def test_stop_before_a_submission_cancels_all_targets(self):
        self.assert_stop_at_position_send(0x103, False, [])

    def test_stop_while_a_result_is_pending_cancels_b_and_later_targets(self):
        self.assert_stop_at_position_send(0x103, True, [frames.position('A', LEAD_TARGETS[0][0])])

    def test_stop_before_b_submission_cancels_b_and_later_targets(self):
        self.assert_stop_at_position_send(0x104, False, [frames.position('A', LEAD_TARGETS[0][0])])

    def test_position_submission_holds_the_stop_registration_lock(self):
        at_write = threading.Event()
        finish_write = threading.Event()

        def pause_write(frame):
            if frame.can_id == 0x103:
                at_write.set()
                if not finish_write.wait(1):
                    raise AssertionError('test did not release position write')

        self.transport.before_send = pause_write
        self.queue_path()
        try:
            self.assertTrue(at_write.wait(1))
            can_register_stop = self.live.condition.acquire(False)
            if can_register_stop:
                self.live.condition.release()
            self.assertFalse(can_register_stop, 'position write must share the stop lock')
        finally:
            finish_write.set()

    def test_axis_release_uses_global_stop_during_position(self):
        self.queue_path()
        self.wait_for(self.pair_sent)
        first = self.transport.frames.index(self.positions()[0])
        self.assertEqual(self.service.dispatch('jog_release', {'axis': 'A'}),
                         {'released': True, 'axis': 'A'})
        self.assert_stopped_after_first_pair('stopped')
        self.assertTrue(all(frame.can_id in (0x100, 0x103, 0x104)
                            for frame in self.transport.frames[first:]))

    def test_busy_b_aborts_partial_pair_and_retries_stop(self):
        stop_attempts = []
        b_rejected = threading.Event()

        def reject_b_and_first_stop_group(frame):
            if frame.can_id == 0x104:
                b_rejected.set()
                raise OSError(105, 'B queue full')
            if b_rejected.is_set() and frame == STOP:
                stop_attempts.append(frame)
                if len(stop_attempts) <= 3:
                    raise OSError(errno.EAGAIN, 'stop queue full')

        self.transport.before_send = reject_b_and_first_stop_group
        self.queue_path()
        self.wait_for(lambda: len(stop_attempts) >= 4 and not self.live.stop_unconfirmed)
        self.assertEqual(self.live.position_result, 'position_send_rejected')
        self.assertEqual(self.positions(), [frames.position('A', LEAD_TARGETS[0][0])])
        self.service.update_feedback(proposal.position_telemetry(*READBACKS[0]))
        self.assertFalse(self.live.position_path_status()['active'])

    def test_unconfirmed_stop_reports_error_and_keeps_position_cancelled(self):
        self.queue_path()
        self.wait_for(self.pair_sent)

        def reject_stop(frame):
            if frame == STOP:
                raise OSError(105, 'stop queue full')

        self.transport.before_send = reject_stop
        with self.assertRaisesRegex(RequestError, '停止未能送到总线'):
            self.service.dispatch('stop', {})
        self.assertTrue(self.live.stop_unconfirmed)
        self.assertFalse(self.live.heartbeat_active())
        self.service.update_feedback(proposal.position_telemetry(*READBACKS[0]))
        with self.assertRaises(RequestError):
            self.queue_path(start=READBACKS[0])
        self.transport.before_send = None
        self.assert_stopped_after_first_pair('stopped')
        self.wait_for(self.live.heartbeat_active)

    def test_hard_send_failure_stops_pump_and_discards_path(self):
        def reject_b(frame):
            if frame.can_id == 0x104:
                raise OSError(errno.EIO, 'B driver failed')

        self.transport.before_send = reject_b
        with self.assertLogs('canlink.ui_service', level='ERROR'):
            self.queue_path()
            self.wait_for(lambda: self.live.failed and self.transport.frames[-3:] == [STOP] * 3
                          and self.live.position_result == 'transport_failed')
        self.assertEqual(self.positions(), [frames.position('A', LEAD_TARGETS[0][0])])

    def test_out_of_range_outward_drift_aborts_path(self):
        # 越界后 |counts| 还在变大 ⇒ 判定为「继续往外推」，中止（C-137）。
        self.queue_path()
        self.wait_for(self.pair_sent)
        self.service.update_feedback(proposal.position_telemetry(START[0], -1516))
        self.service.update_feedback(proposal.position_telemetry(START[0], -1600))
        self.assert_stopped_after_first_pair('feedback_limit')

    def test_out_of_range_inward_recovery_does_not_abort_path(self):
        # 越界后 |counts| 在变小 ⇒ 回收中，路径必须继续（否则窗外起点永远回不来）。
        self.queue_path()
        self.wait_for(self.pair_sent)
        self.service.update_feedback(proposal.position_telemetry(START[0], -1516))
        self.service.update_feedback(proposal.position_telemetry(START[0], -1400))
        self.assertTrue(self.service.dispatch('status', {})['position_path']['active'])

    def test_fault_bit_aborts(self):
        self.queue_path()
        self.wait_for(self.pair_sent)
        self.service.update_feedback(proposal.status(0, 0, 12, 0, 0))
        self.assert_stopped_after_first_pair('feedback_fault')

    def test_stale_position_aborts(self):
        self.queue_path()
        self.wait_for(self.pair_sent)
        # b32-c03：位置计划存活期间回传容忍放宽到 POSITION_FEEDBACK_GRACE(2.0 s)，
        # 静默超限后才判 feedback_stale，故等待窗口按 2.6 s 给。
        self.assert_stopped_after_first_pair('feedback_stale', 2.6)

    def test_fresh_but_stationary_feedback_hits_group_deadline(self):
        self.queue_path()
        self.wait_for(self.pair_sent)
        # b32-c03：组预算含从站静默 1.5 s，60/60 counts 的段要 0.8+1.5+0.32≈2.62 s 才判超时；
        # 期间必须持续喂 201 与 202，否则会先撞上 stale 判据（那是另一条路径，本用例测的是
        # 组超时）。计划内的回传容忍是 2.0 s，故每 0.5 s 各补一帧。
        deadline = time.monotonic() + 3.2
        while self.live.position_result is None and time.monotonic() < deadline:
            self.service.update_feedback(proposal.position_telemetry(*START))
            self.service.update_feedback(proposal.status(0, 0, 8, 0, 0))
            time.sleep(.03)
        self.assert_stopped_after_first_pair('group_timeout')

    def test_takeover_cancels_old_path_through_normal_json_lines(self):
        server = make_server(port=0, service=self.service)
        server_thread = threading.Thread(target=server.serve_forever, kwargs={'poll_interval': .01})
        server_thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(server_thread.join, 1)
        self.addCleanup(server.shutdown)
        with socket.create_connection(server.server_address, timeout=1) as old_client:
            with old_client.makefile('rwb', buffering=0) as data:
                request = {'id': 1, 'type': 'position_path',
                           'payload': {'start': list(START), 'targets': [list(p) for p in TARGETS]}}
                data.write(json.dumps(request).encode() + b'\n')
                self.assertTrue(json.loads(data.readline())['ok'])
                self.wait_for(self.pair_sent)
                with socket.create_connection(server.server_address, timeout=1) as new_client:
                    with new_client.makefile('rwb', buffering=0) as new_data:
                        new_data.write(b'{"id":1,"type":"status","payload":{}}\n')
                        response = json.loads(new_data.readline())
                        self.assertEqual(response['payload']['position_path'],
                                         {'active': False, 'result': 'disconnected'})
                        self.assert_stopped_after_first_pair('disconnected')

    def test_default_service_and_socketcan_cannot_admit_position(self):
        default = LiveTelemetry(MockTelemetryTransport())
        with self.assertRaises(RequestError) as failure:
            default.service.dispatch('position_path', {'start': list(START), 'targets': [[-177, 138]]})
        self.assertEqual(failure.exception.code, 'E_NOT_READY')
        with self.assertRaisesRegex(ValueError, 'mock telemetry transport'):
            LiveTelemetry(SocketCanTransport.__new__(SocketCanTransport), position_rehearsal=True)

    def test_busy_speed_mode_refuses_position_until_release(self):
        self.service.dispatch('jog_hold', {'axis': 'A', 'direction': 1, 'level': 15})
        with self.assertRaises(RequestError) as failure:
            self.queue_path()
        self.assertEqual(failure.exception.code, 'E_NOT_READY')
        self.service.dispatch('jog_release', {'axis': 'A'})
        self.assertTrue(self.queue_path()['accepted'])

    def test_rejects_invalid_start_absolute_limit_and_bad_types(self):
        for targets, start, code in (
            (TARGETS, (-181, 110), 'E_POSITION_START'),
            ([(0, 1516)], START, 'E_LIMIT'),
            ([(False, 140)], START, 'E_INVALID_POSITION'),
            ([(-180, 320)], START, 'E_DELTA'),
        ):
            with self.subTest(code=code), self.assertRaises(RequestError) as failure:
                self.queue_path(targets, start)
            self.assertEqual(failure.exception.code, code)
        self.assertEqual(self.positions(), [])

    def test_lead_compensation_commandes_plan_plus_per_axis_lead(self):
        # 间距 60：A 指令 55（比计划点少 5，落点补偿回来的量），B 指令 79（比计划点多 19）。
        self.assertEqual(self.queue_path(targets=[(-120, 170)]), {'accepted': True, 'groups': 1})
        self.wait_for(self.pair_sent)
        self.assertEqual(self.positions(),
                         [frames.position('A', -180 + 55), frames.position('B', 110 + 79)])
        self.service.update_feedback(proposal.position_telemetry(-120, 170))
        self.wait_for(lambda: self.live.position_result == 'reached')
        self.assertEqual(self.positions(),
                         [frames.position('A', -125), frames.position('B', 189)],
                         '前伸只改指令目标，不改已发出的帧')

    def test_spacing_inside_deadband_is_skipped_and_wide_legs_are_gated(self):
        # 间距 1..25 合法但落在死区内：接单后立刻按 in_band 收尾，不再发帧。
        self.assertEqual(self.queue_path(targets=[(-179, 110)]), {'accepted': True, 'groups': 1})
        self.wait_for(lambda: self.live.position_result == 'target_already_in_band')
        self.assertEqual(self.positions(), [])
        for targets in ([(21, 110)], [(-180, 310)]):
            with self.subTest(targets=targets), self.assertRaises(RequestError) as failure:
                self.queue_path(targets)
            self.assertEqual(failure.exception.code, 'E_DELTA')
        # 200 counts 的纯 A 段（counts 增大）：按递增表前伸 154 counts，仍在上限内，放行。
        self.service.update_feedback(proposal.status(0, 0, 8, 0, 0))
        self.service.update_feedback(proposal.position_telemetry(*START))
        self.assertTrue(self.queue_path(targets=[(20, 110)])['accepted'])
        self.wait_for(self.pair_sent)
        self.assertEqual(self.positions(),
                         [frames.position('A', -180 + 154), frames.position('B', 110)])


class PositionPathEnableTests(unittest.TestCase):
    def open_runtime(self, **kwargs):
        transport = ControlledTransport()
        runtime = LiveTelemetry(transport, period=.02, **kwargs)
        runtime.start()
        self.addCleanup(runtime.close)
        transport.incoming.put(proposal.status(0, 0, 8, 0, 0))
        transport.incoming.put(proposal.position_telemetry(*START))
        deadline = time.monotonic() + 1
        while not (runtime.heartbeat_active() and runtime.counts == dict(zip('AB', START))):
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for live runtime readiness')
            time.sleep(.002)
        return transport, runtime

    def payload(self):
        return {'start': list(START), 'targets': [list(pair) for pair in TARGETS]}

    def test_live_switch_is_off_by_default_and_only_enable_flag_admits(self):
        _, default = self.open_runtime()
        with self.assertRaises(RequestError) as failure:
            default.service.dispatch('position_path', self.payload())
        self.assertEqual(failure.exception.code, 'E_NOT_READY')
        self.assertNotIn('position_path', default.service.dispatch('status', {}))
        with self.assertRaisesRegex(ValueError, 'must be a boolean'):
            LiveTelemetry(MockTelemetryTransport(), position_path_enabled='true')

        _, enabled = self.open_runtime(position_path_enabled=True)
        self.assertEqual(enabled.service.dispatch('position_path', self.payload()),
                         {'accepted': True, 'groups': 4})
        self.assertIn('position_path', enabled.service.dispatch('status', {}))
        # 现场入口用的是普通 SocketCanTransport，不需要 nonblocking（那是 position_driver_trial 的门槛）。
        live = LiveTelemetry(SocketCanTransport.__new__(SocketCanTransport), position_path_enabled=True)
        self.assertTrue(live.position_path_enabled)

    def test_enable_flag_needs_live_and_defaults_to_off(self):
        self.assertFalse(build_parser().parse_args([]).enable_position_path)
        self.assertFalse(build_parser().parse_args(['--live']).enable_position_path)
        self.assertTrue(build_parser().parse_args(['--live', '--enable-position-path']).enable_position_path)
        for argv in (['--enable-position-path'], ['--dry-run', '--enable-position-path']):
            with self.subTest(argv=argv), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as failure:
                    main(argv)
                self.assertEqual(failure.exception.code, 2)

    def test_home_and_move_angle_are_admitted_only_when_position_path_is_open(self):
        _, default = self.open_runtime()
        for kind, payload in (('home', {}), ('move_angle', {'angle_a': 15, 'angle_b': 0}),
                                  ('shape_path', {'shape': 'line'})):
            with self.subTest(kind=kind), self.assertRaises(RequestError) as failure:
                default.service.dispatch(kind, payload)
            self.assertEqual(failure.exception.code, 'E_NOT_READY')
        self.assertNotIn('default_pose_deg', default.service.dispatch('status', {}))
        self.assertNotIn('counts_per_rev', default.service.dispatch('status', {}))

        _, enabled = self.open_runtime(position_path_enabled=True)
        status = enabled.service.dispatch('status', {})
        self.assertEqual(status['default_pose_counts'], [-122, 496])
        self.assertEqual(status['default_pose_deg'], [120.0, 60.0])
        self.assertEqual(status['counts_per_rev'], 3432)
        accepted = enabled.service.dispatch('home', {})
        self.assertTrue(accepted['accepted'])
        self.assertGreaterEqual(accepted['groups'], 1)
        self.assertIsNotNone(enabled.position_path)


class PositionEntryTests(unittest.TestCase):
    """home / move_angle 入口：换算与自动分段后仍交给 position_path 的调度器。"""

    def setUp(self):
        # b32-c06 起 home 默认带落点偏置；本类断言的是分段/超时/无 legacy residual，
        # 与偏置大小无关，固定偏置为 0 保持判据不变（偏置本身的用例见 test_home_bias.py）。
        bias = mock.patch.dict(os.environ, {'S16_HOME_BIAS': 'A=0,B=0'})
        bias.start()
        self.addCleanup(bias.stop)
        self.transport = ControlledTransport()
        self.live = LiveTelemetry(self.transport, period=.02, position_rehearsal=True)
        self.service = self.live.service
        self.live.start()
        self.addCleanup(self.live.close)
        self.transport.incoming.put(proposal.status(0, 0, 8, 0, 0))
        self.transport.incoming.put(proposal.position_telemetry(*START))
        self.wait_for(lambda: self.live.heartbeat_active() and not self.live.position_fault
                      and self.live.counts == dict(zip('AB', START)))

    def wait_for(self, predicate, timeout=1):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for send-pump state')
            time.sleep(.002)

    def path_targets(self):
        self.assertIsNotNone(self.live.position_path)
        return list(self.live.position_path.targets)

    def positions(self):
        """位置帧序列，已折叠掉 b36-c04 的保活重发（同一组帧会重复出现）。"""
        return collapse_position(self.transport.frames)

    def test_home_segments_default_pose_without_stop_frames_between_legs(self):
        # home 落点＝配置里的固定物理计数（b31-c03），不再由角度换算得出。
        plan = self.service.api.config.default_pose_counts
        self.assertEqual(plan, (-122, 496))
        self.assertEqual(self.service.dispatch('home', {}), {'accepted': True, 'groups': 3})
        targets = self.path_targets()
        self.assertEqual(targets[-1], plan,
                         '分段路径的末点必须是 default_pose_counts（不叠加 residual）')
        for start, end in zip([START] + targets[:-1], targets):
            leg = max(abs(a-b) for a, b in zip(start, end))
            self.assertLessEqual(leg, 160, '每轴每段不得超过 160 counts')
            self.assertGreater(leg, 25, '每段都须在死区之外，否则会被 in_band 跳过')
        self.wait_for(lambda: len(self.positions()) == 2 and self.live.position_path.sent_after is not None)
        first = self.transport.frames.index(self.positions()[0])
        self.assertTrue(all(frame.can_id in POSITION_IDS for frame in self.transport.frames[first:]),
                        '路径活跃期间不得插入 0x100 全停')
        # b32-c04 换成对称外张姿态后，从 START (-180,110) 过去只要 3 段（B 轴 386 counts），
        # 旧落点 (1150,-800) 是 9 段；逐段喂到位再验收尾。
        for step in range(1, len(targets)):
            self.service.update_feedback(proposal.position_telemetry(*targets[step - 1]))
            self.wait_for(lambda step=step: len(self.positions()) == (step + 1) * 2
                          and self.live.position_path.sent_after is not None)
            self.assertTrue(all(frame.can_id in POSITION_IDS for frame in self.transport.frames[first:]))
        self.service.update_feedback(proposal.position_telemetry(*targets[-1]))
        self.wait_for(lambda: self.live.position_result == 'reached')
        self.wait_for(lambda: self.transport.frames[-3:] == [STOP] * 3)
        self.assertEqual(self.positions(), self.transport.frames[first:first + 2 * len(targets)])

    def test_home_at_default_pose_accepts_without_frames(self):
        # 真实回读已在 home 落点（-122/496）：目标距离为 0，不再发帧。
        self.service.update_feedback(proposal.position_telemetry(-122, 496))
        self.wait_for(lambda: self.live.counts == {'A': -122, 'B': 496})
        self.assertEqual(self.service.dispatch('home', {}),
                         {'accepted': True, 'groups': 0, 'already_in_band': True})
        time.sleep(.05)
        self.assertEqual(self.positions(), [])

    def lead(self, axis, distance, increasing):
        """与发送泵同一张前伸表：把位移换算成该帧要下发的 delta。"""
        slope, intercept = (POSITION_LEAD_INC if increasing else POSITION_LEAD_DEC)[axis]
        return int(round((distance - intercept) / slope))

    def test_move_angle_converts_sign_and_sends_lead_compensated_frames(self):
        api = self.service.api
        want = (api.deg_to_counts(30, 'A'), api.deg_to_counts(15, 'B'))
        self.assertEqual(want, (736, 925))
        result = self.service.dispatch('move_angle', {'angle_a': 30, 'angle_b': 15})
        self.assertEqual(result['accepted'], True)
        targets = self.path_targets()
        self.assertEqual(targets[-1], want, '角度输入与姿态显示必须同一坐标系（shape_plan）')
        self.assertEqual(result['groups'], len(targets))
        self.assertGreater(len(targets), 1, '远距离必须自动分段，不能一帧跳')
        for start, end in zip([START] + targets[:-1], targets):
            self.assertLessEqual(max(abs(a-b) for a, b in zip(start, end)), 160)
        self.wait_for(lambda: len(self.positions()) == 2 and self.live.position_path.sent_after is not None)
        first = targets[0]
        # 首段：A、B 都朝 counts 增大的方向走，用递增表做前伸补偿。
        self.assertTrue(first[0] > START[0] and first[1] > START[1])
        self.assertEqual(self.positions(),
                         [frames.position('A', START[0] + self.lead('A', abs(first[0] - START[0]), True)),
                          frames.position('B', START[1] + self.lead('B', abs(first[1] - START[1]), True))])

    def test_negative_angle_moves_a_positive_and_segments_long_travel(self):
        api = self.service.api
        want = (api.deg_to_counts(-15, 'A'), api.deg_to_counts(15, 'B'))
        result = self.service.dispatch('move_angle', {'angle_a': -15, 'angle_b': 15})
        self.assertEqual(result['accepted'], True)
        targets = self.path_targets()
        self.assertEqual(targets[-1], want)
        self.assertGreater(targets[0][0], START[0], '负角度应把 A 轴往正 counts 方向带')
        self.assertGreater(len(targets), 1)
        for start, end in zip([START] + targets[:-1], targets):
            self.assertLessEqual(max(abs(a-b) for a, b in zip(start, end)), 160)

    def test_angle_and_payload_errors_use_existing_request_codes(self):
        cases = (
            ({'angle_a': 361, 'angle_b': 0}, 'E_INVALID_POSITION'),
            ({'angle_a': 0, 'angle_b': -360.5}, 'E_INVALID_POSITION'),
            ({'angle_a': '30', 'angle_b': 0}, 'E_INVALID_POSITION'),
            ({'angle_a': True, 'angle_b': 0}, 'E_INVALID_POSITION'),
            ({'angle_a': float('nan'), 'angle_b': 0}, 'E_INVALID_POSITION'),
            ({'angle_a': 30}, 'E_INVALID_POSITION'),
            ({}, 'E_INVALID_POSITION'),
            # 新坐标系下 170° 仍在 ±1716 内；340° 换算成 A 轴约 −2219 counts，
            # 才越 limit_counts（既有 E_LIMIT，未新造语义）。
            ({'angle_a': 340, 'angle_b': 0}, 'E_LIMIT'),
        )
        for payload, code in cases:
            with self.subTest(payload=payload), self.assertRaises(RequestError) as failure:
                self.service.dispatch('move_angle', payload)
            self.assertEqual(failure.exception.code, code)
        with self.assertRaises(RequestError) as failure:
            self.service.dispatch('home', {'angle_a': 0})
        self.assertEqual(failure.exception.code, 'E_INVALID_POSITION')

    def test_estop_preempts_a_home_path(self):
        self.service.dispatch('home', {})
        self.wait_for(lambda: len(self.positions()) == 2 and self.live.position_path.sent_after is not None)
        self.assertEqual(self.service.dispatch('estop', {}), {'stopped': True})
        self.wait_for(lambda: self.live.position_result == 'stopped')
        self.wait_for(lambda: self.transport.frames[-3:] == [STOP] * 3)
        self.assertIsNone(self.live.position_path)


class PositionEntrySwitchTests(unittest.TestCase):
    def test_switch_off_keeps_entries_closed(self):
        transport = ControlledTransport()
        runtime = LiveTelemetry(transport)
        try:
            for kind, payload in (('home', {}), ('move_angle', {'angle_a': 15, 'angle_b': 0}),
                                  ('shape_path', {'shape': 'line'})):
                with self.subTest(kind=kind), self.assertRaises(RequestError) as failure:
                    runtime.service.dispatch(kind, payload)
                self.assertEqual(failure.exception.code, 'E_NOT_READY')
        finally:
            runtime.close()


class ShapePathTests(unittest.TestCase):
    """shape_path：模型反算的直线/矩形 + 黄金锚点 + 不可达拒绝。

    2026-11-20 b31 实机标定（zero_a/b、双轴 sign=−1）后，同一物理末端的计数整体
    变了，旧 b28 计数表作废（见 shape_plan.py 文档：标定前 C-93/C-95 的毫米级口径
    不适用本组参数）。下面的黄金表按新标定复算，物理末端仍是同一个 2.5×1.5 矩形
    与 3 cm 直线；末端坐标断言沿用厘米口径。
    """

    # 与旧表同一物理末端 (3.9353, 3.4312) cm 对应的新计数；矩形从这里向 −x 画。
    GOLDEN_COUNTS = (1303, -1141)
    GOLDEN_CORNERS = [(1484, -1240), (1279, -936), (1132, -776), (1303, -1141)]
    RECT_TARGETS = [(1371, -1227), (1431, -1250), (1484, -1240), (1415, -1126),
                    (1347, -1026), (1279, -936), (1243, -907), (1194, -854),
                    (1132, -776), (1192, -867), (1248, -980), (1303, -1141)]
    LINE_TARGETS = [(1384, -1236), (1453, -1249), (1513, -1225)]
    # 前伸补偿用例的独立起点（一组任意可达计数，仅用来验证补偿表的方向与大小，
    # 与 default_pose_counts / 图形可达性无关）。
    POSE_COUNTS = (-543, -308)

    def setUp(self):
        # b32-c06 起 home 默认带落点偏置；本类断言的是图形几何/前伸补偿/无 legacy residual，
        # 与偏置大小无关，固定偏置为 0 保持判据不变（偏置本身的用例见 test_home_bias.py）。
        bias = mock.patch.dict(os.environ, {'S16_HOME_BIAS': 'A=0,B=0'})
        bias.start()
        self.addCleanup(bias.stop)
        self.transport = ControlledTransport()
        self.live = LiveTelemetry(self.transport, period=.02, position_rehearsal=True)
        self.service = self.live.service
        self.live.start()
        self.addCleanup(self.live.close)
        self.transport.incoming.put(proposal.status(0, 0, 8, 0, 0))
        self.transport.incoming.put(proposal.position_telemetry(*START))
        self.wait_for(lambda: self.live.heartbeat_active() and not self.live.position_fault
                      and self.live.counts == dict(zip('AB', START)))

    def wait_for(self, predicate, timeout=1):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail('timed out waiting for send-pump state')
            time.sleep(.002)

    def feed(self, counts):
        self.service.update_feedback(proposal.position_telemetry(*counts))
        self.wait_for(lambda: self.live.counts == {'A': counts[0], 'B': counts[1]})

    def path_targets(self):
        self.assertIsNotNone(self.live.position_path)
        return list(self.live.position_path.targets)

    def positions(self):
        """位置帧序列，已折叠掉 b36-c04 的保活重发（同一组帧会重复出现）。"""
        return collapse_position(self.transport.frames)

    def test_golden_rectangle_matches_b28_measured_corners(self):
        self.feed(self.GOLDEN_COUNTS)
        expected = [tuple(point) for point in ui_service._densify_targets(
            self.GOLDEN_COUNTS, self.RECT_TARGETS, ui_service.POSITION_SHAPE_STEP)]
        result = self.service.dispatch('shape_path', {'shape': 'rect'})
        self.assertEqual(result, {'accepted': True, 'groups': len(expected), 'direction': 'right'})
        targets = self.path_targets()
        self.assertEqual(targets, expected, '加密后仍是同一组计数点，只是段更细')
        for corner in self.GOLDEN_CORNERS:
            self.assertIn(corner, targets, '原计划角点必须作为计划点保留')
        self.assertEqual(tuple(targets[-1]), self.GOLDEN_COUNTS, '矩形必须闭合回起点')

    def test_line_three_centimetres_right_matches_b28_frames(self):
        self.feed(self.GOLDEN_COUNTS)
        self.assertEqual(self.service.dispatch('shape_path', {'shape': 'line'}),
                         {'accepted': True, 'groups': 3, 'direction': 'right'})
        targets = self.path_targets()
        self.assertEqual(targets, self.LINE_TARGETS)
        for start, end in zip([self.GOLDEN_COUNTS] + targets[:-1], targets):
            leg = max(abs(a-b) for a, b in zip(start, end))
            self.assertGreater(leg, 25, '每段都须在死区之外')
            self.assertLessEqual(leg, 200, '每段须在前伸后仍 ≤200 的硬上限内')
        tip = shape_plan.tip_cm(targets[-1])
        self.assertAlmostEqual(tip[0], 0.9353, delta=0.15)
        self.assertAlmostEqual(tip[1], 3.4312, delta=0.15)

    def test_rectangle_closes_and_every_leg_stays_inside_hard_limits(self):
        self.feed(self.GOLDEN_COUNTS)
        self.service.dispatch('shape_path', {'shape': 'rect', 'size_cm': [2.5, 1.5]})
        targets = self.path_targets()
        self.assertGreater(len(targets), 12, '近奇异位形下计划点会被加密，点数多于原始 12 点')
        self.assertLessEqual(len(targets), ui_service.POSITION_MAX_POINTS)
        closed = max(abs(targets[-1][0] - self.GOLDEN_COUNTS[0]),
                     abs(targets[-1][1] - self.GOLDEN_COUNTS[1]))
        self.assertLessEqual(closed, 2, '矩形闭合误差须 ≤2 counts')
        for start, end in zip([self.GOLDEN_COUNTS] + targets[:-1], targets):
            leg = max(abs(a-b) for a, b in zip(start, end))
            self.assertGreaterEqual(leg, 1, '不得出现 0 跨距段')
            self.assertLessEqual(leg, ui_service.POSITION_SHAPE_STEP,
                                 '加密后每段须落在 1..POSITION_SHAPE_STEP 内')

    def test_unreachable_pose_returns_new_code_without_frames(self):
        # b31 标定后 (-550,-301) 是「line 只有 left/down、rect 四向全不可达」的现场位形，
        # 这里用它验证四向都试过之后的报错（b31-c03 的回退不会掩盖真不可达）。
        self.feed((-550, -301))
        for payload in ({'shape': 'rect'},):
            with self.subTest(payload=payload), self.assertRaises(RequestError) as failure:
                self.service.dispatch('shape_path', payload)
            self.assertEqual(failure.exception.code, 'E_UNREACHABLE')
            self.assertIn('已尝试 right/left/up/down', failure.exception.message)
        self.assertEqual(self.positions(), [])

    def test_shape_direction_falls_back_to_next_reachable(self):
        # (700,-200)：right 不可达，left 可达 → 实际方向应变成 left（UI 固定发 right 也能画）。
        self.feed((700, -200))
        raw = shape_plan.plan_shape('line', [3.0, 0.0], 'left', (700, -200))
        expected = [tuple(point) for point in ui_service._densify_targets(
            (700, -200), raw, ui_service.POSITION_SHAPE_STEP)]
        result = self.service.dispatch('shape_path', {'shape': 'line', 'size_cm': [3, 0]})
        self.assertEqual(result, {'accepted': True, 'groups': len(expected), 'direction': 'left'})
        self.assertEqual(self.path_targets(), expected)

    def test_shape_direction_fallback_skips_multiple_and_reports_actual(self):
        # (600,-250)：right、left、up 都不可达，只有 down 可达。
        self.feed((600, -250))
        raw = shape_plan.plan_shape('line', [3.0, 0.0], 'down', (600, -250))
        expected = [tuple(point) for point in ui_service._densify_targets(
            (600, -250), raw, ui_service.POSITION_SHAPE_STEP)]
        result = self.service.dispatch('shape_path', {'shape': 'line', 'size_cm': [3, 0]})
        self.assertEqual(result['direction'], 'down')
        self.assertEqual(result['accepted'], True)
        self.assertEqual(result['groups'], len(expected))
        self.assertEqual(self.path_targets(), expected)

    def test_shape_limit_error_does_not_fall_back(self):
        self.feed(self.GOLDEN_COUNTS)
        calls = []

        def boom(shape, size, direction, current, **kwargs):
            calls.append(direction)
            raise shape_plan.ShapeError('E_LIMIT', '目标计数超出 ±1716')

        with mock.patch('canlink.shape_plan.plan_shape', boom):
            with self.assertRaises(RequestError) as failure:
                self.service.dispatch('shape_path', {'shape': 'line'})
        self.assertEqual(failure.exception.code, 'E_LIMIT')
        self.assertEqual(calls, ['right'], 'E_LIMIT 不触发换向重试')

    def test_shape_payload_validation_uses_existing_codes(self):
        self.feed(self.GOLDEN_COUNTS)
        cases = (
            ({}, 'E_INVALID_POSITION'),
            ({'shape': 'circle'}, 'E_INVALID_POSITION'),
            ({'shape': 'line', 'size_cm': [0, 0]}, 'E_INVALID_POSITION'),
            ({'shape': 'line', 'size_cm': [3]}, 'E_INVALID_POSITION'),
            ({'shape': 'rect', 'size_cm': [-1, 1]}, 'E_INVALID_POSITION'),
            ({'shape': 'rect', 'direction': 'sideways'}, 'E_INVALID_POSITION'),
            ({'shape': 'rect', 'bogus': 1}, 'E_INVALID_POSITION'),
        )
        for payload, code in cases:
            with self.subTest(payload=payload), self.assertRaises(RequestError) as failure:
                self.service.dispatch('shape_path', payload)
            self.assertEqual(failure.exception.code, code)

    def test_densify_keeps_legs_within_step_and_preserves_every_plan_point(self):
        # b31-c05 后 (-220,449) 的 3 cm 直线 right 计划逐段 ≤150 counts，加密一般不再拆段；
        # 这里用更小的步长强制走插值分支，验证加密不改变计划点集合与末点。
        start = (-220, 449)
        raw = shape_plan.plan_shape('line', [3.0, 0.0], 'right', start)
        points = ui_service._densify_targets(start, raw, 40)
        pairs = [start] + [tuple(point) for point in points]
        legs = [max(abs(b[0] - a[0]), abs(b[1] - a[1])) for a, b in zip(pairs, pairs[1:])]
        self.assertTrue(legs, '加密后必须有计划点')
        self.assertGreaterEqual(min(legs), 1, '不得出现 0 跨距段')
        self.assertLessEqual(max(legs), 40, '每段 ≤ 加密步长')
        self.assertLessEqual(len(points), ui_service.POSITION_MAX_POINTS, '点数须在上限内')
        for target in raw:
            self.assertIn(tuple(target), [tuple(point) for point in points],
                          '每个原计划点都要作为计划点保留')
        self.assertEqual(tuple(points[-1]), tuple(raw[-1]), '末点须与计划末点逐计数相等')
        self.assertEqual(len(points), len(set(tuple(point) for point in points)), '计划点不得重复')

    def test_shape_entry_accepts_every_direction_at_the_new_default_pose(self):
        # b32-c04 的默认落点 (-122,496)（两上臂各外张 30°）：3 cm 直线四向都可规划，
        # 实际方向就是请求方向；旧的 (1150,-800) 只有 right 可达、要靠 right→left→up→down
        # 回退落到 right。
        self.feed((-122, 496))
        for direction in ('right', 'left', 'up', 'down'):
            with self.subTest(direction=direction):
                raw = shape_plan.plan_shape('line', [3.0, 0.0], direction, (-122, 496))
                expected = [tuple(point) for point in ui_service._densify_targets(
                    (-122, 496), raw, ui_service.POSITION_SHAPE_STEP)]
                result = self.service.dispatch('shape_path', {'shape': 'line', 'size_cm': [3, 0],
                                                              'direction': direction})
                self.assertEqual(result, {'accepted': True, 'groups': len(expected),
                                          'direction': direction})
                self.assertEqual(self.path_targets(), expected)
                pairs = [(-122, 496)] + [tuple(point) for point in self.path_targets()]
                for a, b in zip(pairs, pairs[1:]):
                    leg = max(abs(b[0] - a[0]), abs(b[1] - a[1]))
                    self.assertGreaterEqual(leg, 1)
                    self.assertLessEqual(leg, ui_service.POSITION_SHAPE_STEP)
                self.service.dispatch('estop', {})
                self.wait_for(lambda: self.live.position_path is None)
                self.feed((-122, 496))
        # 矩形从当前末端出发，_vertices 对 rect 不看 direction，四向计划点相同。
        rect_raw = shape_plan.plan_shape('rect', [2.5, 1.5], 'right', (-122, 496))
        rect_expected = [tuple(point) for point in ui_service._densify_targets(
            (-122, 496), rect_raw, ui_service.POSITION_SHAPE_STEP)]
        for direction in ('right', 'left', 'up', 'down'):
            with self.subTest(shape='rect', direction=direction):
                result = self.service.dispatch('shape_path', {'shape': 'rect',
                                                              'direction': direction})
                self.assertEqual(result, {'accepted': True, 'groups': len(rect_expected),
                                          'direction': direction})
                self.assertEqual(self.path_targets(), rect_expected)
                self.service.dispatch('estop', {})
                self.wait_for(lambda: self.live.position_path is None)
                self.feed((-122, 496))

    def test_shape_entry_densifies_rect_from_the_current_pose(self):
        self.feed((-122, 496))
        raw = shape_plan.plan_shape('rect', [2.5, 1.5], 'right', (-122, 496))
        expected = [tuple(point) for point in ui_service._densify_targets(
            (-122, 496), raw, ui_service.POSITION_SHAPE_STEP)]
        result = self.service.dispatch('shape_path', {'shape': 'rect'})
        self.assertEqual(result, {'accepted': True, 'groups': len(expected), 'direction': 'right'})
        self.assertEqual(self.path_targets(), expected)
        self.assertLessEqual(len(expected), ui_service.POSITION_MAX_POINTS)

    def test_shape_entry_falls_back_to_smaller_step_when_lead_rejects(self):
        # 150 步长下若前伸补偿后单帧指令 >200（E_DELTA 文案含「前伸补偿」），退 120 重排一次。
        # b32-c04 起用默认落点 (-122,496)；近奇异位形会先被位形门禁拒掉，这里用默认姿态。
        self.feed((-122, 496))
        seen = []
        original = self.live.start_position_path

        def flaky(payload):
            seen.append([tuple(pair) for pair in payload['targets']])
            if len(seen) == 1:
                raise RequestError('E_DELTA', '前伸补偿后单帧指令超过 200 counts，请分段')
            return original(payload)

        with mock.patch.object(self.live, 'start_position_path', side_effect=flaky):
            result = self.service.dispatch('shape_path', {'shape': 'line', 'size_cm': [3, 0]})
        self.assertEqual(len(seen), 2, '被前伸拒掉后应重排一次')
        self.assertTrue(result['accepted'])
        first_legs = [max(abs(b[0] - a[0]), abs(b[1] - a[1]))
                      for a, b in zip(seen[0], seen[0][1:])]
        second_legs = [max(abs(b[0] - a[0]), abs(b[1] - a[1]))
                       for a, b in zip(seen[1], seen[1][1:])]
        self.assertGreaterEqual(min(first_legs), 1)
        self.assertLessEqual(max(first_legs), ui_service.POSITION_SHAPE_STEP)
        self.assertGreaterEqual(min(second_legs), 1)
        self.assertLessEqual(max(second_legs), ui_service.POSITION_SHAPE_STEP_FALLBACK,
                             '重排后须按更小步长')
        self.assertEqual(seen[0][-1], seen[1][-1], '两种步长的末点相同')

    def test_shape_entry_does_not_retry_on_other_delta_errors(self):
        self.feed((-122, 496))
        calls = []

        def boom(payload):
            calls.append(payload)
            raise RequestError('E_DELTA', '计划点过多，请缩小图形')

        with mock.patch.object(self.live, 'start_position_path', side_effect=boom):
            with self.assertRaises(RequestError) as failure:
                self.service.dispatch('shape_path', {'shape': 'line', 'size_cm': [3, 0]})
        self.assertEqual(failure.exception.code, 'E_DELTA')
        self.assertEqual(len(calls), 1, '非前伸类 E_DELTA 不重试')

    def test_shape_down_plans_within_limit_at_the_old_pose_and_stays_inside_the_gate(self):
        # b31-c05 修分支判据后，(-220,449) 的 down 计划不再取镜像解：末点 A=559，未触 POSITION_LIMIT；
        # b31-c06 起该位形只是不再作为默认落点，它的 down 直线仍在门禁阈值内、照常可接受。
        self.feed((-220, 449))
        down = shape_plan.plan_shape('line', [3.0, 0.0], 'down', (-220, 449))
        self.assertLess(max(abs(value) for pair in down for value in pair), 1516)
        spans = ui_service._plan_spans((-220, 449),
                                       ui_service._densify_targets(
                                           (-220, 449), down, ui_service.POSITION_SHAPE_STEP))
        self.assertLessEqual(max(spans), ui_service.POSITION_SHAPE_MAX_SPAN)
        result = self.service.dispatch('shape_path', {'shape': 'line', 'size_cm': [3, 0],
                                                      'direction': 'down'})
        self.assertTrue(result['accepted'])
        self.assertEqual(result['direction'], 'down')

    def test_shape_entry_rejects_plan_beyond_the_position_limit(self):
        # 计划点本身越过 POSITION_LIMIT 仍须 E_LIMIT：加密、分支修正与门禁都不放宽这条硬边界。
        # 门禁阈值临时放大，让这条用例专测硬限位（否则会先被位形门禁拒成 E_DELTA）。
        self.feed((-220, 449))
        beyond = [(1600, 0), (1530, 0), (1517, 0)]
        original = shape_plan.plan_shape

        def over_limit(shape, size, direction, current, **kwargs):
            if direction == 'down':
                return beyond
            return original(shape, size, direction, current, **kwargs)

        with mock.patch('canlink.shape_plan.plan_shape', over_limit):
            with mock.patch.object(ui_service, 'POSITION_SHAPE_MAX_SPAN', 5000):
                with self.assertRaises(RequestError) as failure:
                    self.service.dispatch('shape_path', {'shape': 'line', 'size_cm': [3, 0],
                                                         'direction': 'down'})
        self.assertEqual(failure.exception.code, 'E_LIMIT')
        self.assertEqual(self.positions(), [])
        self.assertIsNone(self.live.position_path)

    def test_shape_gate_refuses_a_pose_that_would_need_a_big_turn(self):
        # (1600,700) 是模型里「一条 3 cm 直线要单轴转 2713 counts」的位形（两肘折在一起）：
        # 门禁必须拒绝，文案带实际 span 与上限，并且不发任何位置帧。
        self.feed((1600, 700))
        raw = shape_plan.plan_shape('line', [3.0, 0.0], 'right', (1600, 700))
        spans = ui_service._plan_spans((1600, 700), ui_service._densify_targets(
            (1600, 700), raw, ui_service.POSITION_SHAPE_STEP))
        self.assertGreater(max(spans), ui_service.POSITION_SHAPE_MAX_SPAN)
        with self.assertRaises(RequestError) as failure:
            self.service.dispatch('shape_path', {'shape': 'line', 'size_cm': [3, 0]})
        self.assertEqual(failure.exception.code, 'E_DELTA')
        self.assertIn('接近奇异', failure.exception.message)
        self.assertIn(str(max(spans)), failure.exception.message)
        self.assertIn(str(ui_service.POSITION_SHAPE_MAX_SPAN), failure.exception.message)
        self.assertEqual(self.positions(), [])
        self.assertIsNone(self.live.position_path)

    def test_shape_span_gate_boundary_is_six_hundred(self):
        self.feed((0, 0))

        def crafted(span):
            def planner(shape, size, direction, current, **kwargs):
                return [(span, 0)]
            return planner

        with mock.patch('canlink.shape_plan.plan_shape', crafted(600)):
            result = self.service.dispatch('shape_path', {'shape': 'line', 'size_cm': [3, 0]})
        self.assertTrue(result['accepted'], 'span=600 必须通过')
        self.service.dispatch('estop', {})
        self.wait_for(lambda: self.live.position_path is None)
        self.feed((0, 0))
        with mock.patch('canlink.shape_plan.plan_shape', crafted(601)):
            with self.assertRaises(RequestError) as failure:
                self.service.dispatch('shape_path', {'shape': 'line', 'size_cm': [3, 0]})
        self.assertEqual(failure.exception.code, 'E_DELTA')
        self.assertIn('601', failure.exception.message)
        self.assertEqual(self.positions(), [])
        self.assertIsNone(self.live.position_path)

    def test_default_pose_home_uses_fixed_counts_without_legacy_residual(self):
        api = self.service.api
        self.assertEqual(api.config.default_pose_counts, (-122, 496))
        # default_pose_deg 只是 counts 的只读参考（同一套 shape_plan 标定），不再参与落点。
        self.assertEqual(api.deg_to_counts(api.config.default_pose_deg[0], 'A'), -122)
        self.assertEqual(api.deg_to_counts(api.config.default_pose_deg[1], 'B'), 496)
        self.assertEqual(self.service.dispatch('home', {}), {'accepted': True, 'groups': 3})
        self.assertEqual(self.path_targets()[-1], (-122, 496),
                         'home 目标不得带 residual_a/residual_b 偏移')

    def test_move_angle_uses_the_same_angles_as_status_pose(self):
        # 姿态栏显示的角度回填到「角度输入」，必须落在同一个 counts（已在带内、不发帧）。
        self.feed((700, -200))
        link = self.service.dispatch('status', {})['pose']['link_deg']
        self.assertEqual(self.service.dispatch('move_angle', {'angle_a': link[0], 'angle_b': link[1]}),
                         {'accepted': True, 'groups': 0, 'already_in_band': True})
        self.assertEqual(self.positions(), [])

    def test_lead_tables_follow_command_direction(self):
        self.feed(self.POSE_COUNTS)
        # A 减小（Δ<0）用递减表、B 增大（Δ>0）用递增表。
        self.assertEqual(self.service.dispatch('position_path', {
            'start': list(self.POSE_COUNTS), 'targets': [[-600, -250]]}),
            {'accepted': True, 'groups': 1})
        self.wait_for(lambda: len(self.positions()) == 2 and self.live.position_path.sent_after is not None)
        self.assertEqual(self.positions(),
                         [frames.position('A', -543 - 53), frames.position('B', -308 + 77)])

    def test_lead_tables_reverse_direction(self):
        self.feed(self.POSE_COUNTS)
        # A 增大（Δ>0）用递增表、B 减小（Δ<0）用递减表。
        self.assertEqual(self.service.dispatch('position_path', {
            'start': list(self.POSE_COUNTS), 'targets': [[-486, -366]]}),
            {'accepted': True, 'groups': 1})
        self.wait_for(lambda: len(self.positions()) == 2 and self.live.position_path.sent_after is not None)
        self.assertEqual(self.positions(),
                         [frames.position('A', -543 + 53), frames.position('B', -308 - 77)])

    def test_status_pose_matches_kinematics_and_flags_unreachable(self):
        self.feed(self.GOLDEN_COUNTS)
        pose = self.service.dispatch('status', {})['pose']
        self.assertEqual(pose['link_deg'],
                         list(shape_plan.KINEMATICS.counts_to_angles(self.GOLDEN_COUNTS)))
        self.assertAlmostEqual(pose['tip_cm'][0], 3.9390, delta=0.001)
        self.assertAlmostEqual(pose['tip_cm'][1], 3.4296, delta=0.001)
        self.assertTrue(pose['reachable'])
        # b31 标定后 (1516,1516) 是可解姿态；(−900,1200) 仍是两肘圆不交的不可解点。
        self.feed((-900, 1200))
        pose = self.service.dispatch('status', {})['pose']
        self.assertFalse(pose['reachable'])
        self.assertIsNone(pose['tip_cm'])
        self.assertEqual(len(pose['link_deg']), 2)

    def test_estop_preempts_a_shape_path(self):
        self.feed(self.GOLDEN_COUNTS)
        self.service.dispatch('shape_path', {'shape': 'rect'})
        self.wait_for(lambda: len(self.positions()) == 2 and self.live.position_path.sent_after is not None)
        self.assertEqual(self.service.dispatch('estop', {}), {'stopped': True})
        self.wait_for(lambda: self.live.position_result == 'stopped')
        self.wait_for(lambda: self.transport.frames[-3:] == [STOP] * 3)
