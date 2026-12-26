import json
import socket
import threading
import unittest
from canlink import proposal
from canlink.motion_api import MotionAPI
from canlink.ui_service import UIService, make_server


class Clock(object):
    def __init__(self): self.value = 100.0
    def __call__(self): return self.value


class ServiceTest(unittest.TestCase):
    def setUp(self):
        self.clock, self.reports, self.heartbeat = Clock(), [], True
        self.api = MotionAPI(clock=self.clock, heartbeat=lambda: self.heartbeat, report=self.reports.append)
        self.service = UIService(api=self.api, clock=self.clock)
        self.server = make_server(port=0, service=self.service)
        self.thread = threading.Thread(target=lambda: self.server.serve_forever(poll_interval=0.02))
        self.thread.daemon = True
        self.thread.start()
        self.sock = socket.create_connection(self.server.server_address, timeout=1)
        self.file = self.sock.makefile('rb')
        self.serial = 0

    def tearDown(self):
        self.sock.close()
        self.file.close()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()

    def raw(self, value):
        self.sock.sendall(value + b'\n')
        return json.loads(self.file.readline().decode('utf-8'))

    def call(self, kind, payload=None):
        self.serial += 1
        return self.raw(json.dumps(dict(id=self.serial, type=kind, payload=payload or {})).encode('utf-8'))

    def plan(self):
        api = self.service.api
        pos = api._position or (0, 0)
        return self.call('plan', dict(angle_a=api.counts_to_deg(pos[0] + 100, 'A'),
                                      angle_b=api.counts_to_deg(pos[1] + 100, 'B')))['payload']['plan_id']

    def fresh(self): self.service.update_feedback(proposal.position_telemetry(0, 0))

    def test_hello(self):
        r = self.call('hello')
        self.assertTrue(r['ok'])
        self.assertTrue({'version', 'firmware_requirement', 'zero_supported', 'dry_run'} <= set(r['payload']))
        self.assertIn('magic=0x43414E31', r['payload']['firmware_requirement'])
        self.assertFalse(r['payload']['firmware_verified'])

    def test_unexpected_error_is_not_success(self):
        def broken(*unused):
            raise RuntimeError('injected backend error')
        self.api.emergency_stop = broken
        with self.assertLogs('canlink.ui_service', level='ERROR'):
            reply = self.call('estop')
        self.assertFalse(reply['ok'])
        self.assertEqual('E_INTERNAL', reply['error']['code'])
        # Restore the API before disconnect cleanup.
        del self.api.emergency_stop

    def test_split_and_coalesced_tcp_messages(self):
        self.sock.sendall(b'{"id":1,"type":"hel')
        self.sock.sendall(b'lo","payload":{}}\n{"id":2,"type":"status","payload":{}}\n')
        first = json.loads(self.file.readline().decode('utf-8'))
        second = json.loads(self.file.readline().decode('utf-8'))
        self.assertEqual((first['id'], second['id']), (1, 2))
        self.assertTrue(first['ok'] and second['ok'])

    def test_plan_no_send(self):
        api = self.service.api
        pos = api._position or (0, 0)
        r = self.call('plan', dict(angle_a=api.counts_to_deg(pos[0] + 100, 'A'),
                                   angle_b=api.counts_to_deg(pos[1] + 100, 'B')))
        self.assertTrue(r['ok'])
        self.assertIn('target_a', r['payload'])
        self.assertEqual([], self.reports)

    def test_confirm_repeat(self):
        self.fresh()
        p = self.plan()
        self.assertTrue(self.call('confirm', dict(plan_id=p))['ok'])
        self.assertTrue(any('105#' in x for x in self.reports))
        self.assertEqual('E_PLAN_UNKNOWN', self.call('confirm', dict(plan_id=p))['error']['code'])

    def test_expired(self):
        p = self.plan()
        self.clock.value += 5
        self.assertEqual('E_PLAN_EXPIRED', self.call('confirm', dict(plan_id=p))['error']['code'])

    def test_limit(self):
        # 新坐标系下 181° 仍在 ±1716 内；340° 才越限（A 轴约 −2219 counts）。
        self.assertEqual('E_LIMIT', self.call('plan', dict(angle_a=340, angle_b=0))['error']['code'])

    def test_delta(self):
        self.assertEqual('E_DELTA', self.call('plan', dict(angle_a=200, angle_b=0))['error']['code'])

    def test_heartbeat(self):
        self.fresh()
        p = self.plan()
        self.heartbeat = False
        self.assertEqual('E_NO_HEARTBEAT', self.call('confirm', dict(plan_id=p))['error']['code'])

    def test_stale_status(self):
        self.fresh()
        p = self.plan()
        self.clock.value += 0.4
        self.service.update_feedback(proposal.status(0, 0, 2, 0, 0), telemetry_locked=True)
        status = self.call('status')['payload']
        self.assertFalse(status['feedback_fresh'])
        self.assertTrue(status['telemetry_locked'])
        self.assertIn('归零被拒', status['axes']['A']['fault_messages'])
        self.assertEqual('E_NOT_READY', self.call('confirm', dict(plan_id=p))['error']['code'])
        self.service.update_feedback(proposal.status(0, 0, 2, 0, 0), telemetry_locked=False)
        self.assertEqual('E_STALE_FEEDBACK', self.call('confirm', dict(plan_id=p))['error']['code'])

    def test_future_feedback(self):
        with self.assertRaises(ValueError): self.service.update_feedback(proposal.position_telemetry(0, 0), received_at=101)
        self.assertFalse(self.call('status')['payload']['feedback_fresh'])

    def test_zero(self):
        self.assertEqual('E_ZERO_UNSUPPORTED', self.call('zero')['error']['code'])

    def test_estop(self):
        self.assertTrue(self.call('estop')['ok'])
        self.assertEqual(3, self.reports.count('dry-run: 100#00'))

    def test_invalid(self):
        self.assertFalse(self.raw(b'{bad')['ok'])
        self.assertFalse(self.raw(b'\xff')['ok'])
        self.assertEqual('E_NOT_READY', self.call('unknown')['error']['code'])
        self.assertTrue(self.call('hello')['ok'])

    def test_duplicate_nonfinite_id(self):
        self.assertFalse(self.raw(b'{"id":1,"id":2,"type":"hello","payload":{}}')['ok'])
        self.assertFalse(self.raw(b'{"id":1,"type":"hello","payload":{"n":NaN}}')['ok'])
        self.assertFalse(self.raw(b'{"id":1,"type":"hello","payload":{"n":1e309}}')['ok'])
        self.assertFalse(self.raw(b'{"id":true,"type":"hello","payload":{}}')['ok'])
        self.assertTrue(self.call('hello')['ok'])
        self.assertFalse(self.raw(b'{"id":1,"type":"hello","payload":{}}')['ok'])

    def test_oversize(self):
        self.assertEqual('E_NOT_READY', self.raw(b'x' * 9000)['error']['code'])

    def test_configuration(self):
        p = self.plan()
        self.assertFalse(self.call('config_set', dict(config=dict(direction_a=1)))['ok'])
        r = self.call('config_set', dict(config=dict(direction_a=1), confirm_direction=True))
        self.assertTrue(r['ok'])
        self.assertEqual(1, len(r['payload']['change_log']))
        self.assertEqual('E_PLAN_UNKNOWN', self.call('confirm', dict(plan_id=p))['error']['code'])
        self.assertFalse(self.call('config_set', dict(config=dict(zero_supported=True)))['ok'])

    def test_fault_text_is_plain_language(self):
        self.service.update_feedback([proposal.position_telemetry(0, 0),
                                      proposal.status(0, 0, 9, 0, 0)])
        messages = self.call('status')['payload']['axes']['A']['fault_messages']
        self.assertIn('上次点动到点自停，属正常', messages)
        self.assertNotIn('归零被拒', messages)
        self.service.update_feedback([proposal.status(0, 0, 6, 0, 0)])
        messages = self.call('status')['payload']['axes']['B']['fault_messages']
        self.assertIn('归零被拒', messages)
        self.assertIn('回传锁止，需复位', messages)

    def test_second_client_takes_over(self):
        # Semantics 2026-11-19: the newest connection preempts the old one
        # instead of being rejected. There is still exactly one active client,
        # but a fast actual -> simulated -> actual switch cannot be refused
        # while the stale Handler is inside its 2 s recv window.
        self.assertTrue(self.call('hello')['ok'])
        other = socket.create_connection(self.server.server_address, timeout=1)
        other.settimeout(1)
        other.sendall(json.dumps(dict(id=1, type='hello', payload={})).encode('utf-8') + b'\n')
        reply = json.loads(other.recv(4096).decode('utf-8'))
        self.assertTrue(reply['ok'])
        # The superseded connection is closed by the server; it must not be
        # able to send more requests.
        try:
            self.assertEqual(b'', self.file.readline())
        except (ConnectionError, OSError):
            pass
        other.close()
        # A further reconnect after the preempting client leaves also works.
        fresh = socket.create_connection(self.server.server_address, timeout=1)
        fresh.settimeout(1)
        fresh.sendall(json.dumps(dict(id=1, type='hello', payload={})).encode('utf-8') + b'\n')
        self.assertTrue(json.loads(fresh.recv(4096).decode('utf-8'))['ok'])
        fresh.close()

    def test_disconnect(self):
        self.plan()
        self.sock.shutdown(socket.SHUT_WR)
        self.assertEqual(b'', self.file.readline())
        self.assertIsNone(self.api._plan)
        self.assertEqual(3, self.reports.count('dry-run: 100#00'))

    def test_restrict_loopback(self):
        with self.assertRaises(ValueError): make_server(host='0.0.0.0', port=0)

    def test_home_cancel(self):
        # home 落点是固定物理计数 -122/496（b32-c04）；旧 home 单帧限 400 counts，
        # 先把回读放到附近。
        self.service.update_feedback(proposal.position_telemetry(-100, 450))
        self.assertIn('plan_id', self.call('home')['payload'])
        self.assertTrue(self.call('cancel')['ok'])
        self.assertEqual(self.service.api._plan, None)


if __name__ == '__main__': unittest.main(verbosity=2)
