import json
import socket
import threading
import time
import unittest
from canlink import frames, proposal
from canlink.ui_service import LiveTelemetry, make_server, RequestError
from tests.test_live_telemetry import FakeTransport

class PriorityTests(unittest.TestCase):
    def setUp(self):
        self.t=FakeTransport(); self.live=LiveTelemetry(self.t,max_hold_ms=3000)
        self.live.start(); self.run_feed=threading.Event(); self.run_feed.set()
        self.feed_counts=(0, 0)
        def feed():
            while self.run_feed.is_set():
                self.live.service.update_feedback([proposal.position_telemetry(*self.feed_counts),proposal.status(0,0,0,0,0)])
                time.sleep(.04)
        self.feeder=threading.Thread(target=feed,daemon=True); self.feeder.start()
        self.wait(lambda:self.live.heartbeat_active() and self.live.service.feedback_at is not None)
    def tearDown(self):
        self.run_feed.clear(); self.feeder.join(); self.live.close()
    def wait(self,pred,timeout=1):
        deadline=time.monotonic()+timeout
        while not pred() and time.monotonic()<deadline: time.sleep(.001)
        self.assertTrue(pred())
    def hold(self,axis='A',direction=1):
        return self.live.service.dispatch('jog_hold',dict(axis=axis,direction=direction,level=15))
    def socket_case(self,kind):
        server=make_server(port=0,service=self.live.service); thread=threading.Thread(target=server.serve_forever,daemon=True); thread.start()
        sock=socket.create_connection(server.server_address); stream=sock.makefile('rb')
        def req(i,typ,payload):
            sock.sendall((json.dumps(dict(id=i,type=typ,payload=payload))+'\n').encode()); return json.loads(stream.readline())
        try:
            payload=dict(axis='A',direction=1,level=15) if kind=='jog_hold' else dict(axis='A',direction=1)
            self.assertTrue(req(1,kind,payload)['ok'])
            self.wait(lambda:any(f==frames.velocity('A',1,150,100) for _,f in self.t.sent))
            start=time.monotonic(); self.assertTrue(req(2,'estop',{})['ok'])
            stops=[ts for ts,f in self.t.sent if ts>=start and f==frames.broadcast(0)]
            self.assertGreaterEqual(len(stops),3); self.assertLessEqual(stops[0]-start,.05); self.assertLessEqual(stops[2]-start,.1)
            print('ESTOP {} first_ms={:.3f} third_ms={:.3f}'.format(kind,(stops[0]-start)*1000,(stops[2]-start)*1000))
            time.sleep(.12); self.assertFalse(any(ts>stops[0] and f.can_id in (0x101,0x102) and f.data[0]!=0 for ts,f in self.t.sent))
        finally:
            stream.close(); sock.close(); server.shutdown(); server.server_close(); thread.join()
    def test_01_hold_socket_estop(self): self.socket_case('jog_hold')
    def test_02_jog_socket_estop(self): self.socket_case('jog')
    def test_03_jog_during_hold_returns_fast(self):
        self.hold(); start=time.monotonic(); self.live.service.dispatch('jog',dict(axis='B',direction=1))
        self.assertLess(time.monotonic()-start,.01)
    def test_04_jog_stop(self):
        self.live.service.dispatch('jog',dict(axis='A',direction=-1))
        self.wait(lambda:sum(f==frames.velocity('A',0,0,0) for _,f in self.t.sent)>=3)
        self.assertIn(frames.velocity('A',2,150,100),[f for _,f in self.t.sent])
    def test_05_1516_soft_limit_stops_only_outward_axis(self):
        # direction_a=-1 ⇒ A 轴 direction=+1 让 counts 变负（|counts| 变大），即向外。
        self.hold('A',1); self.hold('B'); self.wait(lambda:any(f==frames.velocity('B',1,200,100) for _,f in self.t.sent))
        start=time.monotonic(); self.feed_counts=(-1516, 0)
        self.wait(lambda:sum(f==frames.velocity('A',0,0,0) for ts,f in self.t.sent if ts>=start)>=3)
        self.assertNotIn('A',self.live.holds); self.assertIn('B',self.live.holds)
        self.assertFalse(any(f.can_id==0x100 for ts,f in self.t.sent if ts>=start))
    def test_06_1716_rejects_outward_but_allows_inward(self):
        self.hold('A',1); self.hold('B'); start=time.monotonic(); self.feed_counts=(-1716, 0)
        self.wait(lambda:sum(f==frames.velocity('A',0,0,0) for ts,f in self.t.sent if ts>=start)>=3)
        with self.assertRaises(RequestError) as e:self.hold('A',1)  # 继续向外
        self.assertEqual(e.exception.code,'E_LIMIT')
        time.sleep(1.05)  # 同轴两次按住至少间隔 1 s
        self.assertTrue(self.hold('A',-1)['accepted'])  # 向内回收永远放行（C-137 关键）
    def test_08_out_of_range_inward_hold_accepted(self):
        self.feed_counts=(-2600, 0)
        self.wait(lambda:self.live.counts['A']==-2600)
        self.assertTrue(self.hold('A',-1)['accepted'])  # 超出 2400 也能向内按
        self.assertTrue(self.live.heartbeat_active())
    def test_07_recover(self):
        self.run_feed.clear(); self.feeder.join()
        self.live.service.update_feedback([proposal.position_telemetry(1716,0),proposal.status(0,0,0,0,0)])
        self.wait(lambda:len(self.t.sent)>=3)
        self.live.service.update_feedback([proposal.position_telemetry(0,0),proposal.status(0,0,0,0,0)])
        self.assertTrue(self.hold()['accepted'])
