"""Deterministic, in-memory teaching model; never opens a CAN socket.

Time is supplied in host milliseconds. k maps nominal firmware time to host
time; the plant and residuals are assumptions, not a hardware simulator.
"""
import struct

from . import frames, proposal


class SimSlave(object):
    def __init__(self, clock, k=0.998462, rate_counts_per_ms=1.0,
                 deadband=25, residual_a=18, residual_b=-15):
        if not callable(clock) or k <= 0 or rate_counts_per_ms <= 0 or deadband < 0:
            raise ValueError('invalid simulator parameters')
        self.clock, self.k = clock, float(k)
        self.rate, self.deadband = float(rate_counts_per_ms), deadband
        self.residuals = (residual_a, residual_b)
        self.now_ms = float(clock()) * 1000.0
        self._next_tick = self.now_ms + self.k
        self.enc = [0.0, 0.0]
        self.target = [0, 0]
        self._end = [None, None]
        self.mode = [0, 0]
        self.duty = [0, 0]
        self.pos_flags = 0
        self.awake = False
        self.last_heartbeat = None
        self.last_motion = None
        self._next_pos = None
        self._next_status = None
        self._out = []
        self.received = []

    def _stop(self):
        self.pos_flags = 0
        self._end = [None, None]
        self.mode = [0, 0]
        self.duty = [0, 0]

    def on_frame(self, frame):
        if not isinstance(frame, frames.Frame):
            raise ValueError('expected Frame')
        self.tick(self.clock() * 1000.0)
        self.received.append(frame)
        if frame.can_id == 0x107 and frame.data == b'\x01':
            if not self.awake:
                self._next_pos = self.now_ms
                self._next_status = self.now_ms
            self.awake = True
            self.last_heartbeat = self.now_ms
            return True
        if not self.awake:
            return False
        if frame.can_id == 0x100 and frame.data == b'\x00':
            self._stop()
            return True
        if frame.can_id != 0x105 or len(frame.data) != 8:
            return False
        pair = struct.unpack('<ii', frame.data)
        if any(abs(x) > 1716 for x in pair):
            return False
        self.target = list(pair)
        self.last_motion = self.now_ms
        self.pos_flags = 3
        for i in range(2):
            delta = pair[i] - self.enc[i]
            if abs(delta) <= self.deadband:
                self._end[i] = None
                self.mode[i], self.duty[i] = 0, 0
            else:
                sign = 1 if delta > 0 else -1
                self._end[i] = pair[i] + sign * self.residuals[i]
        return True

    def _step(self, t):
        if self.awake and t - self.last_heartbeat > 200.0 * self.k:
            self.awake = False
            self._stop()
        if self.awake and self.pos_flags and t - self.last_motion > 1000.0 * self.k:
            self._stop()
        if not self.awake:
            return
        for i in range(2):
            end = self._end[i]
            if end is None:
                continue
            delta = self.target[i] - self.enc[i]
            duty = min(250, 180 + int(abs(delta) / 4))
            self.duty[i] = duty
            sign = 1 if end > self.enc[i] else -1
            self.mode[i] = (2 if sign > 0 else 1) if i == 0 else (1 if sign > 0 else 2)
            step = self.rate * duty / 180.0
            if abs(end - self.enc[i]) <= step:
                self.enc[i] = float(end)
                self._end[i] = None
                self.mode[i], self.duty[i] = 0, 0
            else:
                self.enc[i] += sign * step
        if t >= self._next_pos:
            self._out.append(proposal.position_telemetry(*self.counts))
            self._next_pos += 50.0 * self.k
        if t >= self._next_status:
            self._out.append(proposal.status(self.mode[0], self.mode[1], 8,
                                             self.duty[0], self.duty[1]))
            self._next_status += 500.0 * self.k

    @property
    def counts(self):
        return tuple(int(round(x)) for x in self.enc)

    def tick(self, now_ms):
        now_ms = float(now_ms)
        if now_ms < self.now_ms:
            raise ValueError('clock moved backwards')
        while self._next_tick <= now_ms:
            self._step(self._next_tick)
            self._next_tick += self.k
        self.now_ms = now_ms

    def frames_out(self):
        result, self._out = self._out, []
        return result


class InMemoryTransport(object):
    def __init__(self, slave):
        self.slave, self.closed = slave, False

    def send(self, frame):
        if self.closed:
            raise RuntimeError('transport is closed')
        self.slave.on_frame(frame)

    def close(self):
        self.closed = True
