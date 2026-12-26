import ast
import unittest
from canlink import frames, proposal, shape_plan
from canlink.motion_api import MotionAPI, MotionConfig, NotSupported
from canlink.transport import MockTransport


def angle_of(counts, axis):
    """counts → 单轴角度（测试里用与被测代码同源的换算来构造输入）。"""
    return shape_plan.angle_from_count(counts, axis)


class Tests(unittest.TestCase):
    def setUp(self):
        self.t = MockTransport()
        self.time = [0]
        self.api = MotionAPI(transport=self.t, dry_run=False, heartbeat=lambda: True, clock=lambda: self.time[0], report=lambda x: None)
        # 起点放在 home 落点（-122/496，上臂外张 30° 的对称姿态，角度≈120.00°/60.00°），
        # 之后所有 plan 都围绕它小幅移动，避免撞上 400 counts 的单帧上限。
        self.home = self.api.home_counts()
        self.api.read_status(proposal.position_telemetry(*self.home))

    def angles(self, delta_a=0, delta_b=0):
        return (angle_of(self.home[0] + delta_a, 'A'), angle_of(self.home[1] + delta_b, 'B'))

    def test_roundtrip(self):
        a = MotionAPI()
        for axis in ('A', 'B'):
            for counts in (-1716, -550, -220, 0, 479, 1376, 1716):
                self.assertEqual(a.deg_to_counts(a.counts_to_deg(counts, axis), axis), counts)

    def test_conversion_single_source(self):
        """角度↔计数只有 shape_plan 一个来源（b31-c03）。"""
        a = MotionAPI()
        for counts in ((-220, 449), (479, 1376), (-550, -301), (0, 0), (1303, -1141)):
            angles = shape_plan.KINEMATICS.counts_to_angles(counts)
            for axis, angle, count in zip(('A', 'B'), angles, counts):
                self.assertAlmostEqual(a.counts_to_deg(count, axis), angle, places=9)
                self.assertEqual(a.deg_to_counts(angle, axis), count)
        # plan_angles 的目标值也来自同一换算（再加 residual 补偿）
        self.assertEqual(a.deg_to_counts(130.28, 'A'), -220)
        self.assertEqual(a.deg_to_counts(64.93, 'B'), 449)

    def test_deprecated_fields_do_not_move_angles(self):
        """direction_*/zero_offset_*/counts_per_rev 保留可读，但不再参与换算。"""
        one = MotionAPI(MotionConfig(direction_a=-1, direction_b=1))
        two = MotionAPI(MotionConfig(direction_a=1, direction_b=-1, zero_offset_a=7,
                                     zero_offset_b=-7, counts_per_rev=3000))
        for counts in (-400, 0, 250):
            self.assertEqual(one.counts_to_deg(counts, 'A'), two.counts_to_deg(counts, 'A'))
            self.assertEqual(one.counts_to_deg(counts, 'B'), two.counts_to_deg(counts, 'B'))
        self.assertEqual(one.deg_to_counts(10, 'B'), two.deg_to_counts(10, 'B'))

    def test_residual(self):
        deg_a, deg_b = self.angles(100, 100)
        p = self.api.plan_angles(deg_a, deg_b)
        self.assertEqual((p.target_a, p.target_b),
                         (self.home[0] + 100 - 18, self.home[1] + 100 + 15))
        deg_a, deg_b = self.angles(-100, -100)
        p = self.api.plan_angles(deg_a, deg_b)
        self.assertEqual((p.target_a, p.target_b),
                         (self.home[0] - 100 + 18, self.home[1] - 100 - 15))

    def test_limit(self):
        with self.assertRaises(ValueError): self.api.plan_angles(340, 0)

    def test_delta(self):
        with self.assertRaisesRegex(ValueError, 'segment'): self.api.plan_angles(*self.angles(500, 0))

    def test_plan_no_send(self):
        self.api.plan_angles(*self.angles(10, 10))
        self.assertEqual(self.t.frames, [])

    def test_confirm_once(self):
        p = self.api.plan_angles(*self.angles(10, 10))
        self.api.confirm_move(p.command_id)
        self.assertEqual(self.t.frames, [frames.atomic_position(p.target_a, p.target_b)])
        with self.assertRaises(ValueError): self.api.confirm_move(p.command_id)

    def test_wrong_expired(self):
        p = self.api.plan_angles(*self.angles(10, 10))
        with self.assertRaises(ValueError): self.api.confirm_move('wrong')
        self.time[0] = 5
        with self.assertRaisesRegex(RuntimeError, 'expired'): self.api.confirm_move(p.command_id)
        self.assertFalse(self.t.frames)

    def test_heartbeat(self):
        self.api.heartbeat = None
        p = self.api.plan_angles(*self.angles(0, 0))
        with self.assertRaisesRegex(RuntimeError, '107'): self.api.confirm_move(p.command_id)
        self.assertFalse(self.t.frames)

    def test_home_targets_default_pose_counts(self):
        """b32-c05：home 目标由角度反算，``default_pose_counts`` 只是参考值。"""
        self.assertEqual(self.api.home_counts(), (-122, 496))
        self.assertEqual(self.api.home_reference_counts(), (-122, 496))
        self.assertEqual(self.api.config.default_pose_counts, (-122, 496))
        p = self.api.go_home()
        self.assertEqual((p.target_a, p.target_b), (-122, 496))
        self.assertIn('反算', p.warnings[0])
        self.assertTrue(self.api.verify_home(proposal.position_telemetry(-122, 496))['within_deadband'])
        self.assertFalse(self.api.verify_home(proposal.position_telemetry(-148, 496))['within_deadband'])
        # 默认姿态角度是权威值：两者必须自洽（两位小数参考角 vs 反算值 <0.01°）
        self.assertAlmostEqual(angle_of(-122, 'A'), self.api.config.default_pose_deg[0], places=2)
        self.assertAlmostEqual(angle_of(496, 'B'), self.api.config.default_pose_deg[1], places=2)
        self.assertLess(abs(angle_of(-122, 'A') - self.api.config.default_pose_deg[0]), .01)
        self.assertLess(abs(angle_of(496, 'B') - self.api.config.default_pose_deg[1]), .01)
        self.assertEqual(self.api.deg_to_counts(self.api.config.default_pose_deg[0], 'A'), -122)
        self.assertEqual(self.api.deg_to_counts(self.api.config.default_pose_deg[1], 'B'), 496)

    def test_home_follows_the_default_pose_angles(self):
        """改角度就改落点，改 ``default_pose_counts`` 不动落点（b32-c05 权威源是角度）。"""
        self.api.config.default_pose_deg = (119.0, 61.0)
        self.assertEqual(self.api.home_counts(),
                         (self.api.deg_to_counts(119.0, 'A'), self.api.deg_to_counts(61.0, 'B')))
        self.assertNotEqual(self.api.home_counts(), (-122, 496))
        self.api.config.default_pose_counts = (-200, 400)
        self.assertEqual(self.api.home_reference_counts(), (-200, 400))
        self.assertEqual(self.api.home_counts(),
                         (self.api.deg_to_counts(119.0, 'A'), self.api.deg_to_counts(61.0, 'B')))

    def test_home_too_far_asks_to_segment(self):
        self.api.read_status(proposal.position_telemetry(-900, -300))
        with self.assertRaisesRegex(ValueError, 'segment'):
            self.api.go_home()

    def test_home_config_change_invalidates_verify(self):
        """b32-c05：verify 重算的是「角度反算出的 counts」，不是配置里的参考 counts。"""
        self.api.go_home()
        self.api.config.default_pose_counts = (-200, 400)
        self.assertEqual(self.api.verify_home()['error_a'], -122 - self.home[0])
        self.api.config.default_pose_deg = (119.0, 61.0)
        want = self.api.deg_to_counts(119.0, 'A')
        self.assertEqual(self.api.verify_home()['error_a'], want - self.home[0])

    def test_zero_unsupported(self):
        with self.assertRaises(NotSupported): self.api.request_zero()

    def test_stop(self):
        self.api.emergency_stop()
        self.assertEqual(self.t.frames, [frames.broadcast(0)] * 3)

    def test_json(self):
        c = MotionConfig(default_pose_deg=(1.5, -2), zero_supported=True)
        self.assertEqual(MotionConfig.from_json(c.to_json()).to_json(), c.to_json())
        self.assertEqual(MotionConfig.from_json(c.to_json()).default_pose_counts, (-122, 496))
        for s in ('{"direction_a":true}', '{"counts_per_rev":NaN}', '{"unknown":1}',
                  '{"direction_a":1,"direction_a":-1}',
                  '{"default_pose_counts":[1,2,3]}', '{"default_pose_counts":[1,2000]}',
                  '{"default_pose_counts":[1.5,2]}'):
            with self.assertRaises(ValueError): MotionConfig.from_json(s)

    def test_dry(self):
        a = MotionAPI(transport=self.t, heartbeat=lambda: True, report=lambda s: None)
        a.read_status(proposal.position_telemetry(*self.home))
        p = a.plan_angles(*self.angles(10, 10))
        a.confirm_move(p.command_id)
        a.close()
        self.assertFalse(self.t.frames)

    def test_needs_feedback(self):
        a = MotionAPI(transport=self.t, dry_run=False, heartbeat=lambda: True)
        with self.assertRaisesRegex(RuntimeError, '0x201'): a.plan_angles(0, 0)

    def test_feedback(self):
        r = self.api.read_status([proposal.position_telemetry(10, -20), proposal.decode(proposal.status(1, 2, 2, 15, 16))])
        self.assertEqual((r['A'].counts, r['B'].mode, r['B'].duty), (10, 2, 16))
        self.assertIn('归零被拒', r['A'].fault_messages)

    def test_feedback_recheck(self):
        p = self.api.plan_angles(*self.angles(100, 0))
        self.api.read_status(proposal.position_telemetry(self.home[0] - 500, self.home[1]))
        with self.assertRaisesRegex(ValueError, 'segment'): self.api.confirm_move(p.command_id)
        self.assertFalse(self.t.frames)

    def test_last_command(self):
        p = self.api.plan_angles(*self.angles(100, 0))
        self.api.confirm_move(p.command_id)
        self.api.read_status(proposal.position_telemetry(self.home[0] - 900, self.home[1]))
        with self.assertRaisesRegex(ValueError, 'last command'): self.api.plan_angles(*self.angles(-600, 0))

    def test_invalidation(self):
        p = self.api.plan_angles(*self.angles(10, 10))
        self.api.config.direction_a = 1
        with self.assertRaisesRegex(RuntimeError, 'configuration'): self.api.confirm_move(p.command_id)
        p = self.api.plan_angles(*self.angles(10, 10))
        self.api.cancel()
        with self.assertRaises(ValueError): self.api.confirm_move(p.command_id)
        p = self.api.plan_angles(*self.angles(10, 10))
        self.api.plan_angles(*self.angles(20, 20))
        with self.assertRaises(ValueError): self.api.confirm_move(p.command_id)

    def test_close_all_attempts(self):
        calls = []
        class Broken(object):
            def send(self, frame):
                calls.append(frame)
                raise RuntimeError('failed')
        def fail(): raise RuntimeError('failed')
        a = MotionAPI(transport=Broken(), dry_run=False, stop_periodic=fail)
        with self.assertRaises(RuntimeError): a.close()
        self.assertEqual(calls, [frames.broadcast(0)] * 3)
        with self.assertRaises(RuntimeError): a.plan_angles(0, 0)

    def test_failed_send_consumes(self):
        def fail(frame): raise RuntimeError('send failed')
        self.t.send = fail
        p = self.api.plan_angles(*self.angles(10, 10))
        with self.assertRaisesRegex(RuntimeError, 'send failed'): self.api.confirm_move(p.command_id)
        with self.assertRaises(ValueError): self.api.confirm_move(p.command_id)

    def test_zero_dry(self):
        def fail(): raise AssertionError('callback ran')
        a = MotionAPI(MotionConfig(zero_supported=True), transport=self.t, stop_periodic=fail,
                      stop_heartbeat=fail, resume_heartbeat=fail, report=lambda s: None)
        a.request_zero()
        a.close()
        self.assertFalse(self.t.frames)

    def test_python35_syntax(self):
        import canlink.motion_api as module
        with open(module.__file__, encoding='utf-8-sig') as source:
            ast.parse(source.read(), feature_version=(3, 5))

    def test_periodic_stop_false_still_stops_and_closes(self):
        self.api.stop_periodic = lambda: False
        with self.assertRaises(RuntimeError): self.api.close()
        self.assertEqual(self.t.frames, [frames.broadcast(0)] * 3)
        self.assertTrue(self.t.closed)
        self.api.close()
        self.assertEqual(len(self.t.frames), 3)

    def test_emergency_stops_periodic_before_frames(self):
        order = []
        def stop():
            order.append('producer-stopped')
            return True
        self.api.stop_periodic = stop
        self.t.send = lambda frame: order.append(frame)
        self.api.emergency_stop()
        self.assertEqual(order, ['producer-stopped'] + [frames.broadcast(0)] * 3)

    def test_config_cannot_expand_firmware_limit(self):
        with self.assertRaises(ValueError): MotionConfig(limit_counts=1717)

    def test_configuration_changed_and_restored_invalidates(self):
        p = self.api.plan_angles(*self.angles(10, 10))
        old = self.api.config.direction_a
        self.api.config.direction_a = -old
        self.api.config.direction_a = old
        with self.assertRaises(RuntimeError): self.api.confirm_move(p.command_id)
        self.assertFalse(self.t.frames)

    def test_close_stops_heartbeat_before_transport_close(self):
        order = []
        def heartbeat_stop():
            order.append('heartbeat-stopped')
            return True
        self.api.stop_heartbeat = heartbeat_stop
        self.t.send = lambda frame: order.append(frame)
        self.t.close = lambda: order.append('transport-closed')
        self.api.close()
        self.assertEqual(order, [frames.broadcast(0)] * 3 + ['heartbeat-stopped', 'transport-closed'])

if __name__ == '__main__': unittest.main()