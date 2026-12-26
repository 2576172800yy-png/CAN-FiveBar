import threading
import time
import unittest
from canlink import frames, proposal
from canlink.ui_service import LiveTelemetry, RequestError
from tests.test_live_telemetry import FakeTransport

class ContinuousTests(unittest.TestCase):
    def setUp(self):
        self.t = FakeTransport()
        self.live = LiveTelemetry(self.t, max_hold_ms=6000)
        self.live.start()
        self.feed_stop = threading.Event()
        self.counts = [0, 0]
        def feed():
            while not self.feed_stop.wait(.04):
                # b42-c01 起「按住但计数长期不动」会被判堵转并停轴；连续操控
                # 用例要模拟真实运动，不能再用恒为 0 的回读（否则 600 ms 就停）。
                self.counts[0] += 1
                self.live.service.update_feedback([proposal.position_telemetry(*self.counts), proposal.status(0,0,0,0,0)])
        self.feeder = threading.Thread(target=feed, daemon=True)
        self.feeder.start()
        self.wait(lambda: self.live.heartbeat_active() and self.live.service.feedback_at is not None)
    def tearDown(self):
        self.feed_stop.set()
        self.feeder.join()
        self.live.close()
    def wait(self, pred, limit=2):
        deadline=time.monotonic()+limit
        while not pred() and time.monotonic()<deadline: time.sleep(.005)
        self.assertTrue(pred())
    def hold(self, axis='A', level=15):
        return self.live.service.dispatch('jog_hold',dict(axis=axis,direction=1,level=level))
    def test_01_repeated_jog(self):
        self.live.service.jog_sender=lambda a,d: None
        for _ in range(10):
            self.live.service.last_jog_at = None
            self.assertTrue(self.live.service.dispatch('jog',dict(axis='A',direction=1))['accepted'])
    def test_02_five_seconds(self):
        self.hold(); start=time.monotonic(); time.sleep(5.05)
        stamps=[t for t,f in self.t.sent if t>=start and f.can_id==0x101 and f.data[0]==1]
        self.assertGreaterEqual(len(stamps),48); self.assertLessEqual(len(stamps),52)
        self.assertTrue(all(.07 <= b-a <= .13 for a,b in zip(stamps,stamps[1:])))
        self.assertIn('A',self.live.holds)
    def test_03_release(self):
        self.hold(); self.wait(lambda:any(f.can_id==0x101 for _,f in self.t.sent))
        start=time.monotonic(); self.live.service.dispatch('jog_release',dict(axis='A'))
        self.assertLessEqual(next(t-start for t,f in self.t.sent if t>=start and f==frames.velocity('A',0,0,0)),.1)
    def test_04_no_broadcast_during_hold(self):
        self.hold(); self.wait(lambda:any(f.can_id==0x101 for _,f in self.t.sent)); start=time.monotonic(); time.sleep(.22)
        self.assertFalse(any(f.can_id==0x100 for t,f in self.t.sent if t>=start))
        self.live.service.dispatch('jog_release',dict(axis='A')); start=time.monotonic()
        self.wait(lambda:any(t>=start and f.can_id==0x100 for t,f in self.t.sent))
    def test_05_two_axes(self):
        self.hold(); self.hold('B',25); self.wait(lambda:any(f.can_id==0x102 for _,f in self.t.sent))
        start=time.monotonic(); self.live.service.dispatch('jog_release',dict(axis='A')); time.sleep(.22)
        segment=[f for t,f in self.t.sent if t>=start]
        self.assertEqual(segment.count(frames.velocity('A',0,0,0)),3)
        self.assertFalse(any(f.can_id==0x100 for f in segment)); self.assertGreaterEqual(sum(f.can_id==0x102 for f in segment),2)
    def test_06_estop(self):
        self.hold(); self.hold('B',25); start=time.monotonic(); self.live.service.dispatch('estop',{})
        self.assertFalse(self.live.holds); self.assertEqual([f for t,f in self.t.sent if t>=start], [frames.broadcast(0)]*3)
    def test_07_invalid_levels(self):
        for axis,level in [('A',20),('B',30),('A',25)]:
            with self.assertRaises(RequestError) as e:self.hold(axis,level)
            self.assertEqual(e.exception.code,'E_LEVEL')
    def test_08_timeout(self):
        self.live.max_hold_ms=1000; start=time.monotonic(); self.hold(); self.wait(lambda:not self.live.holds,1.2)
        elapsed=time.monotonic()-start; self.assertTrue(.9<=elapsed<=1.15)
        self.assertGreaterEqual(sum(f==frames.broadcast(0) for t,f in self.t.sent if t>=start+.9),3)
    def test_09_idle(self):
        time.sleep(.22); self.assertTrue(all(f==frames.broadcast(0) for _,f in self.t.sent))
    def test_10_disconnect(self):
        # Semantics 2026-11-19: a client leaving stops motion and clears holds,
        # but the shared transmit/receive loops keep running so an actual ->
        # simulated -> actual switch can read telemetry again at once. The old
        # assertion (stop_event set) encoded the defect that killed the pump.
        self.hold(); before=len(self.t.sent); self.live.service.disconnect()
        self.assertFalse(self.live.holds)
        self.assertFalse(self.live.stop_event.is_set())
        self.assertTrue(self.live.heartbeat_active())
        self.assertIsNone(self.live.client_token)
        burst=[f for _,f in self.t.sent[before:]]
        self.assertGreaterEqual(burst.count(frames.broadcast(0)),3)
        self.assertTrue(all(f==frames.broadcast(0) for f in burst))
    def test_11_limit(self):
        self.hold(); self.feed_stop.set(); self.feeder.join()
        self.live.service.update_feedback([proposal.position_telemetry(1516,0),proposal.status(0,0,0,0,0)])
        self.wait(lambda:not self.live.holds); self.assertIn(frames.velocity('A',0,0,0),[f for _,f in self.t.sent])
    def test_12_failure(self):
        old=self.t.send
        def fail_once(frame):
            if frame.can_id==0x101:
                self.t.send=old
                raise OSError('injected')
            old(frame)
        self.t.send=fail_once; self.hold(); self.wait(lambda:self.live.failed and not self.live.holds and len(self.t.sent)>=4)
        self.assertTrue(self.live.stop_event.is_set()); self.assertEqual([f for _,f in self.t.sent[-3:]],[frames.broadcast(0)]*3)
        with self.assertRaises(RequestError) as e:self.live.service.dispatch('jog_release',dict(axis='A'))
        self.assertEqual(e.exception.code,'E_NOT_READY')
