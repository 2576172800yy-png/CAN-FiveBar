import socket
import struct
import tempfile
import os
import unittest
from unittest import mock

from canlink.frames import Frame
from canlink import preflight


def packets(count=110, gap=0.0499, status_count=11, version=1, fault=8):
    data = [(1 + n * gap, Frame(0x201, struct.pack('<ii', n, -n))) for n in range(count)]
    data += [(1 + n * .5, Frame(0x202, struct.pack('<BBBBHH', 0, 0, fault, version, 0, 0))) for n in range(status_count)]
    return sorted(data, key=lambda x: x[0])


class Fake(object):
    def __init__(self, initial_up=False, sample=None, failure=None, silent=True):
        self.log = []
        self.is_up = initial_up
        self.sample = packets() if sample is None else sample
        self.failure = failure
        self.silent = silent
        self.t = 0.0
    def clock(self): return self.t
    def state(self):
        self.log.append('state')
        return {'admin_up': self.is_up, 'can_state': 'ERROR-ACTIVE' if self.is_up else 'STOPPED', 'bitrate': 500000}
    def configure(self): self.log.append('configure')
    def up(self): self.log.append('up'); self.is_up = True
    def down(self): self.log.append('down'); self.is_up = False
    def open(self): self.log.append('open')
    def close(self): self.log.append('close')
    def send(self, frame): self.log.append('send:%03x:%s' % (frame.can_id, frame.data.hex()))
    def start_heartbeat(self): self.log.append('heartbeat:start')
    def stop_heartbeat(self): self.log.append('heartbeat:stop')
    def sleep(self, n): self.log.append('sleep:%.1f' % n); self.t += n
    def capture(self, n):
        self.log.append('capture:%.1f' % n); self.t += n
        if n == 6 and self.failure: raise self.failure
        return self.sample if n == 6 else ([] if self.silent or n == 0.3 else self.sample[:1])


class TestPreflight(unittest.TestCase):
    def run_fake(self, fake):
        return preflight.run(fake, live=True, confirmed=True, clock=fake.clock)
    def test_dry_run_no_calls(self):
        f=Fake()
        with mock.patch.object(preflight.socket, 'socket', side_effect=AssertionError('socket')), mock.patch.object(preflight.subprocess, 'run', side_effect=AssertionError('ip')):
            r=preflight.run(f)
        self.assertTrue(r['ok']); self.assertTrue(r['planned_only']); self.assertEqual(f.log, [])
        self.assertIn('500000', ' '.join(r['plan']))
    def test_normal_and_cleanup(self):
        f=Fake(); r=self.run_fake(f)
        self.assertTrue(r['ok'], r); self.assertEqual(r['telemetry']['201']['count'],110)
        self.assertEqual(r['telemetry']['202']['count'],11); self.assertEqual(f.log.count('send:100:00'),3)
        self.assertLess(f.log.index('heartbeat:stop'), f.log.index('capture:0.3'))
        self.assertLess(f.log.index('capture:1.0'), f.log.index('down'))
    def test_insufficient_positions(self): self.check_failure(packets(count=99), 'E_201_COUNT')
    def test_interval_too_long(self): self.check_failure(packets(gap=.052), 'E_201_INTERVAL')
    def test_insufficient_status(self): self.check_failure(packets(status_count=9), 'E_202_COUNT')
    def test_version(self): self.check_failure(packets(version=2), 'E_VERSION')
    def test_fault(self): self.check_failure(packets(fault=9), 'E_FAULT')
    def test_reserved_fault(self): self.check_failure(packets(fault=0x18), 'E_FAULT')
    def check_failure(self, data, code):
        f=Fake(sample=data); r=self.run_fake(f)
        self.assertFalse(r['ok']); self.assertEqual(r['error']['code'],code); self.assertIn('down', f.log)
        self.assertEqual(f.log.count('send:100:00'),3)
    def test_initial_up_cleanup_first(self):
        f=Fake(initial_up=True); r=self.run_fake(f)
        self.assertTrue(r['ok'],r); self.assertEqual(f.log.count('send:100:00'),6)
        self.assertLess(f.log.index('send:100:00'),f.log.index('heartbeat:stop'))
        self.assertLess(f.log.index('down'),f.log.index('configure'))
    def test_confirmation_no_calls(self):
        f=Fake(); r=preflight.run(f,live=True,confirmed=False)
        self.assertEqual(r['error']['code'],'E_CONFIRM'); self.assertEqual(f.log,[])
    def test_cli_live_without_confirm(self):
        with tempfile.TemporaryDirectory() as tmp:
            target=os.path.join(tmp, 'out.json')
            with mock.patch.object(preflight.socket, 'socket', side_effect=AssertionError('socket')), mock.patch.object(preflight.subprocess, 'run', side_effect=AssertionError('ip')):
                self.assertEqual(preflight.main(['--live','--json-out',target]),2)
            with open(target,encoding='utf-8') as result:
                import json
                self.assertEqual(json.load(result)['error']['code'], 'E_CONFIRM')
    def test_bringup_failure(self):
        f=Fake()
        def fail(): raise OSError('injected config failure')
        f.configure=fail
        r=self.run_fake(f)
        self.assertEqual(r['error']['code'],'E_BRINGUP')
        self.assertEqual(f.log.count('send:100:00'),3)
    def test_stop_failure_does_not_down(self):
        f=Fake()
        def fail(frame):
            f.log.append('send-failed')
            raise OSError('injected')
        f.send=fail
        r=self.run_fake(f)
        self.assertFalse(r['ok']); self.assertEqual(f.log.count('send-failed'),3)
        self.assertNotIn('down',f.log)
    def test_movement_frame_rejected(self):
        for can_id in range(0x101,0x106):
            f=Fake(); r=preflight.run(f,live=True,confirmed=True,send_frames=[Frame(can_id,b'\x00')])
            self.assertEqual(r['error']['code'],'E_FRAME'); self.assertEqual(f.log,[])
    def test_socket_timeout_cleanup(self):
        f=Fake(failure=socket.timeout('injected')); r=self.run_fake(f)
        self.assertFalse(r['ok']); self.assertIn('down',f.log); self.assertEqual(f.log.count('send:100:00'),3)
    def test_no_down_without_silence(self):
        f=Fake(silent=False); r=self.run_fake(f)
        self.assertFalse(r['ok']); self.assertEqual(r['cleanup_error']['code'],'E_CLEANUP'); self.assertNotIn('down',f.log)
    def test_initial_up_failed_silence_no_retry(self):
        f=Fake(initial_up=True, silent=False); r=self.run_fake(f)
        self.assertFalse(r['ok']); self.assertEqual(f.log.count('send:100:00'),3)
        self.assertNotIn('configure', f.log); self.assertNotIn('down', f.log)
    def test_invalid_dlc(self):
        f=Fake(sample=packets()+[(7,Frame(0x201,b''))]);r=self.run_fake(f)
        self.assertEqual(r['error']['code'],'E_FRAME_FORMAT');self.assertIn('down',f.log)
    def test_parse_interface(self):
        a=preflight.parse_interface('2: can0: <NOARP,UP,LOWER_UP> mtu 16 state UP\n can state ERROR-ACTIVE bitrate 500000')
        self.assertTrue(a['admin_up']);self.assertEqual(a['bitrate'],500000)
        b=preflight.parse_interface('2: can0: <NOARP> mtu 16 state DOWN\n can state STOPPED bitrate 500000')
        self.assertFalse(b['admin_up']);self.assertEqual(b['can_state'],'STOPPED')


if __name__ == '__main__': unittest.main()
