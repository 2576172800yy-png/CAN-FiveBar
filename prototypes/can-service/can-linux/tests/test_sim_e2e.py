import json
import os
import socket
import threading
import unittest

from canlink import frames, proposal
from canlink.motion_api import MotionAPI
from canlink.sim_slave import InMemoryTransport, SimSlave
from canlink.ui_service import UIService, make_server

K = 0.998462


class Clock(object):
    def __init__(self): self.ms = 0.0
    def __call__(self): return self.ms / 1000.0


class SimulationTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.slave = SimSlave(self.clock)
        self.transport = InMemoryTransport(self.slave)
        self.heartbeats = True
        self.api = MotionAPI(transport=self.transport, dry_run=False, clock=self.clock,
                             heartbeat=lambda: self.heartbeats and self.slave.awake)
        self.service = UIService(api=self.api, clock=self.clock)
        self.server = make_server(port=0, service=self.service)
        self.thread = threading.Thread(target=lambda: self.server.serve_forever(poll_interval=0.01))
        self.thread.daemon = True
        self.thread.start()
        self.sock = socket.create_connection(self.server.server_address, timeout=2)
        self.file = self.sock.makefile('rb')
        self.serial = 0
        self.transport.send(frames.wake_heartbeat())
        self.advance(2)

    def tearDown(self):
        self.sock.close()
        self.file.close()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.assertTrue(all(f.can_id in (0x100, 0x105, 0x107) for f in self.slave.received))

    def call(self, kind, payload=None):
        self.serial += 1
        self.sock.sendall((json.dumps(dict(id=self.serial, type=kind, payload=payload or {})) + '\n').encode('utf-8'))
        return json.loads(self.file.readline().decode('utf-8'))

    def advance(self, ms, heartbeat=True):
        for unused in range(ms):
            self.clock.ms += 1.0
            if heartbeat and self.heartbeats and int(self.clock.ms) % 100 == 0:
                self.transport.send(frames.wake_heartbeat())
            self.slave.tick(self.clock.ms)
            incoming = self.slave.frames_out()
            if incoming:
                self.service.update_feedback(incoming)

    def plan_counts(self, a, b):
        return self.call('plan', dict(angle_a=self.api.counts_to_deg(a, 'A'),
                                      angle_b=self.api.counts_to_deg(b, 'B')))

    def move(self, a, b):
        plan = self.plan_counts(a, b)
        self.assertTrue(plan['ok'], plan)
        self.assertTrue(self.call('confirm', dict(plan_id=plan['payload']['plan_id']))['ok'])
        self.advance(600)
        return plan['payload']

    def test_chain_hello_plan_confirm_status(self):
        self.assertFalse(self.call('hello')['payload']['dry_run'])
        self.move(150, 0)
        status = self.call('status')['payload']
        self.assertTrue(status['feedback_fresh'])
        self.assertLessEqual(abs(status['axes']['A']['counts'] - 150), 43)
        self.assertAlmostEqual(status['axes']['A']['angle_deg'], self.api.counts_to_deg(150, 'A'), delta=43*360/3432)

    def test_plan_without_confirm_does_not_move(self):
        self.assertTrue(self.plan_counts(150, 0)['ok'])
        self.advance(600)
        self.assertEqual((0, 0), self.slave.counts)
        self.assertFalse(any(f.can_id == 0x105 for f in self.slave.received))

    def test_rectangle(self):
        records = []
        for goal in ((150, 0), (150, 100), (0, 100), (0, 0)):
            start = self.slave.counts
            plan = self.move(*goal)
            end = self.slave.counts
            error = [end[i] - goal[i] for i in range(2)]
            self.assertLessEqual(max(abs(x) for x in error), 30)
            records.append(dict(start=start, goal=goal, command=[plan['target_a'], plan['target_b']], end=end, error=error))
        self.assertLessEqual(max(abs(x) for x in self.slave.counts), 30)
        output = os.environ.get('SIM_RECTANGLE_OUTPUT')
        if output:
            with open(output, 'w', encoding='utf-8') as f:
                json.dump(dict(segments=records, closure_error=list(self.slave.counts)), f, indent=2)

    def test_estop(self):
        plan = self.plan_counts(300, 0)['payload']
        self.call('confirm', dict(plan_id=plan['plan_id']))
        self.advance(30)
        self.assertNotEqual(0, self.slave.duty[0])
        self.assertTrue(self.call('estop')['ok'])
        end = self.slave.counts
        self.advance(510)
        self.assertEqual(end, self.slave.counts)
        self.assertEqual([0, 0], self.slave.duty)
        self.assertEqual(0, self.call('status')['payload']['axes']['A']['duty'])

    def test_watchdog_with_heartbeat(self):
        plan = self.plan_counts(150, 0)['payload']
        self.call('confirm', dict(plan_id=plan['plan_id']))
        self.advance(int(999 * K))
        self.assertEqual(3, self.slave.pos_flags)
        self.advance(5)
        self.assertEqual(0, self.slave.pos_flags)
        self.assertTrue(self.slave.awake)

    def test_heartbeat_timeout_sleeps_first(self):
        plan = self.plan_counts(300, 0)['payload']
        self.call('confirm', dict(plan_id=plan['plan_id']))
        self.advance(int(199 * K), heartbeat=False)
        self.assertTrue(self.slave.awake)
        self.advance(5, heartbeat=False)
        self.assertFalse(self.slave.awake)
        self.assertEqual(0, self.slave.pos_flags)
        self.assertEqual([0, 0], self.slave.duty)
        self.assertEqual([], self.slave.frames_out())

    def test_limit(self):
        old = self.slave.target[:]
        self.assertEqual('E_LIMIT', self.plan_counts(1800, 0)['error']['code'])
        self.assertEqual(old, self.slave.target)
        self.assertFalse(self.slave.on_frame(proposal.atomic_position(1717, 0)))
        self.assertEqual(old, self.slave.target)

    def test_home_and_verify(self):
        # home 落点是固定物理计数 -122/496（b31-c03 起固定计数，b32-c04 换成对称外张姿态）；
        # home 单帧限 400 counts，这条用例没开 position_path，所以分几步先走到落点附近。
        # plan_counts 会叠 residual（A +18、B −15），所以传入值先减去 residual，落点才是下面的数。
        for counts in ((150, 250), (-122, 250), (-122, 450)):
            self.move(*counts)
        plan = self.call('home')['payload']
        self.assertEqual((plan['target_a'], plan['target_b']), (-122, 496))
        self.assertTrue(self.call('confirm', dict(plan_id=plan['plan_id']))['ok'])
        self.advance(600)
        self.assertTrue(self.api.verify_home()['within_deadband'])

    def test_telemetry_roundtrip(self):
        p = proposal.decode(proposal.position_telemetry(-123, 456))
        s = proposal.decode(proposal.status(1, 2, 8, 180, 250))
        self.assertEqual((-123, 456), (p['enc_a'], p['enc_b']))
        self.assertEqual((1, 2, 8, 1, 180, 250), (s['mode_a'], s['mode_b'], s['fault'], s['version'], s['duty_a'], s['duty_b']))
        self.assertEqual(8, self.call('status')['payload']['axes']['A']['fault'])

    def test_bad_dlc_does_not_refresh(self):
        old = self.slave.last_motion
        self.assertFalse(self.slave.on_frame(frames.Frame(0x105, b'\x00' * 4)))
        self.assertEqual(old, self.slave.last_motion)

    def test_telemetry_periods_use_scaled_clock(self):
        clock = Clock()
        slave = SimSlave(clock)
        slave.on_frame(frames.wake_heartbeat())
        observed = {0x201: [], 0x202: []}
        for unused in range(1100):
            clock.ms += 1
            if int(clock.ms) % 100 == 0:
                slave.on_frame(frames.wake_heartbeat())
            slave.tick(clock.ms)
            for frame in slave.frames_out():
                proposal.decode(frame)
                observed[frame.can_id].append(clock.ms)
        for can_id, period in ((0x201, 50), (0x202, 500)):
            intervals = [b - a for a, b in zip(observed[can_id], observed[can_id][1:])]
            self.assertTrue(intervals)
            for interval in intervals:
                self.assertLessEqual(abs(interval - period * K), 2.0)


if __name__ == '__main__':
    unittest.main(verbosity=2)
