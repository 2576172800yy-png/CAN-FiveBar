import unittest
import time
import threading
from canlink import frames, proposal
from canlink.ui_service import LiveTelemetry, RequestError
from tests.test_live_telemetry import FakeTransport

class JogServiceTests(unittest.TestCase):
    def ready(self, a=0, b=0, fault=0):
        t = FakeTransport()
        live = LiveTelemetry(t, period=.02)
        live.service.feedback_timeout = 2
        live.service.api.heartbeat = lambda: True
        live.service.update_feedback([proposal.position_telemetry(a,b), proposal.status(0,0,fault,0,0)])
        live.start()
        self.addCleanup(live.close)
        return live, t

    def wait_frame(self, t, frame, timeout=.7):
        deadline=time.monotonic()+timeout
        while not any(f==frame for _,f in t.sent) and time.monotonic()<deadline:
            time.sleep(.001)
        self.assertIn(frame, [f for _,f in t.sent])

    def test_four_axis_directions_and_stops(self):
        for axis, direction, speed in [('A',1,150),('A',-1,150),('B',1,250),('B',-1,250)]:
            with self.subTest(axis=axis,direction=direction):
                live,t=self.ready()
                live.service.dispatch('jog',{'axis':axis,'direction':direction})
                self.wait_frame(t,frames.velocity(axis,1 if direction==1 else 2,speed,100))
                self.wait_frame(t,frames.velocity(axis,0,0,0))
                self.assertEqual(sum(f==frames.velocity(axis,0,0,0) for _,f in t.sent),3)

    def test_default_axis_compatibility(self):
        live,t=self.ready(); live.service.dispatch('jog',{'direction':1})
        self.wait_frame(t,frames.velocity('A',1,150,100))

    def test_rejections_never_send(self):
        cases = [({'axis':'C','direction':1}, 'E_INVALID_JOG',0,0,0,False),
                 ({'axis':'B','direction':0}, 'E_INVALID_JOG',0,0,0,False),
                 ({'axis':'B','direction':True}, 'E_INVALID_JOG',0,0,0,False),
                 ({'axis':'B','direction':1,'speed':250}, 'E_INVALID_JOG',0,0,0,False),
                 ({'axis':'B','direction':1}, 'E_AXIS_FAULT',0,0,4,False),
                 ({'axis':'B','direction':1}, 'E_LIMIT',0,1516,0,False),
                 ({'axis':'A','direction':1}, 'E_LIMIT',-1516,0,0,False),
                 ({'axis':'B','direction':1}, 'E_STALE_FEEDBACK',0,0,0,True)]
        for payload, code, a, b, fault, stale in cases:
            with self.subTest(code=code, payload=payload):
                live, t = self.ready(a,b,fault)
                if stale: live.service.feedback_at -= 3
                with self.assertRaises(RequestError) as e: live.service.dispatch('jog',payload)
                self.assertEqual(e.exception.code,code)
                self.assertFalse(any(f.can_id in (0x101,0x102) and f.data[0] != 0 for _,f in t.sent))

    def test_timeout_stop_bit_alone_allows_jog(self):
        live,t=self.ready(fault=1)
        result=live.service.dispatch('jog',{'axis':'A','direction':1})
        self.assertTrue(result['accepted'])
        self.wait_frame(t,frames.velocity('A',1,150,100))
        self.assertIn('自停', ' '.join(live.service._status()['axes']['A']['fault_messages']))

    def test_timeout_and_software_pwm_bits_allow_jog(self):
        live,t=self.ready(fault=9)
        result=live.service.dispatch('jog',{'axis':'B','direction':-1})
        self.assertTrue(result['accepted'])
        self.wait_frame(t,frames.velocity('B',2,250,100))

    def test_zero_rejected_bit_alone_allows_jog(self):
        live,t=self.ready(fault=2)
        result=live.service.dispatch('jog',{'axis':'B','direction':1})
        self.assertTrue(result['accepted'])
        self.wait_frame(t,frames.velocity('B',1,250,100))

    def test_telemetry_lock_bit_rejects_jog(self):
        live, t = self.ready(fault=4)
        with self.assertRaises(RequestError) as error:
            live.service.dispatch('jog', {'axis':'A','direction':1})
        self.assertEqual(error.exception.code, 'E_AXIS_FAULT')
        self.assertIn('锁止', error.exception.message)
        self.assertFalse(any(f.can_id in (0x101,0x102) and f.data[0] != 0 for _,f in t.sent))

    def test_telemetry_lock_with_other_bits_rejects_jog(self):
        for fault in (12, 5, 6, 7):
            with self.subTest(fault=fault):
                live, t = self.ready(fault=fault)
                with self.assertRaises(RequestError) as error:
                    live.service.dispatch('jog', {'axis':'B','direction':-1})
                self.assertEqual(error.exception.code, 'E_AXIS_FAULT')
                self.assertFalse(any(f.can_id in (0x101,0x102) and f.data[0] != 0 for _,f in t.sent))

    def test_per_axis_direction_limit_and_interval(self):
        live,t=self.ready()
        live.service.dispatch('jog',{'axis':'A','direction':1})
        for axis in ('A','B'):
            with self.assertRaises(RequestError) as e: live.service.dispatch('jog',{'axis':axis,'direction':1})
            self.assertEqual(e.exception.code,'E_JOG_INTERVAL')
        self.wait_frame(t,frames.velocity('A',0,0,0))
        live.service.last_jog_at -= 3
        live.service.update_feedback([proposal.position_telemetry(0,0),proposal.status(0,0,0,0,0)])
        self.assertTrue(live.service.dispatch('jog',{'axis':'B','direction':1})['accepted'])
        self.wait_frame(t,frames.velocity('B',1,250,100))
        self.wait_frame(t,frames.velocity('B',0,0,0))
        live.service.last_jog_at -= 3
        live.service.update_feedback([proposal.position_telemetry(0,0),proposal.status(0,0,0,0,0)])
        self.assertTrue(live.service.dispatch('jog',{'axis':'A','direction':1})['accepted'])

    def test_stop_attempts_after_velocity_error(self):
        class Broken(FakeTransport):
            def send(self, frame):
                if frame.can_id==0x101 and frame.data[0]!=0: raise OSError('injected')
                super().send(frame)
        t=Broken(); live=LiveTelemetry(t); live.service.feedback_timeout=2; live.service.api.heartbeat=lambda:True
        live.service.update_feedback([proposal.position_telemetry(0,0),proposal.status(0,0,0,0,0)])
        with self.assertLogs('canlink.ui_service',level='ERROR'):
            live.start(); live.service.dispatch('jog',{'axis':'A','direction':1})
            self.assertTrue(live.stop_event.wait(1))
        deadline=time.monotonic()+1
        while len(t.sent)<3 and time.monotonic()<deadline: time.sleep(.001)
        self.assertTrue(live.failed)
        self.assertEqual([f for _,f in t.sent[-3:]],[frames.broadcast(0)]*3)
        live.close()

    def test_heartbeat_does_not_interleave_with_jog(self):
        live,t=self.ready(); live.service.dispatch('jog',{'axis':'B','direction':1})
        self.wait_frame(t,frames.velocity('B',1,250,100)); self.wait_frame(t,frames.velocity('B',0,0,0))
        seq=[f for _,f in t.sent]; i=seq.index(frames.velocity('B',1,250,100)); j=seq.index(frames.velocity('B',0,0,0),i)
        self.assertFalse(any(f.can_id==0x100 for f in seq[i:j]))

    def test_window_contains_no_stop_frames(self):
        live,t=self.ready(); live.service.dispatch('jog',{'axis':'B','direction':1})
        self.wait_frame(t,frames.velocity('B',1,250,100)); self.wait_frame(t,frames.velocity('B',0,0,0))
        seq=[f for _,f in t.sent]; i=seq.index(frames.velocity('B',1,250,100)); j=seq.index(frames.velocity('B',0,0,0),i)
        self.assertTrue(all(f.can_id==0x102 and f.data[0]==1 for f in seq[i:j]))

    def test_window_ends_with_exactly_three_stops(self):
        live,t=self.ready(); live.service.dispatch('jog',{'axis':'A','direction':-1})
        self.wait_frame(t,frames.velocity('A',2,150,100)); self.wait_frame(t,frames.velocity('A',0,0,0))
        self.assertEqual(sum(f==frames.velocity('A',0,0,0) for _,f in t.sent),3)

    def test_heartbeat_suspends_and_resumes(self):
        live,t=self.ready(); live.service.dispatch('jog',{'axis':'B','direction':1})
        self.wait_frame(t,frames.velocity('B',1,250,100)); self.wait_frame(t,frames.velocity('B',0,0,0))
        idx=next(i for i,(_,f) in enumerate(t.sent) if f==frames.velocity('B',0,0,0))
        deadline=time.monotonic()+.5
        while not any(f==frames.broadcast(0) for _,f in t.sent[idx+3:]) and time.monotonic()<deadline: time.sleep(.001)
        self.assertTrue(any(f==frames.broadcast(0) for _,f in t.sent[idx+3:]))
