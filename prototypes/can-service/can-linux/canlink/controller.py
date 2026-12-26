"""Bounded periodic commands and best-effort three-frame shutdown."""

import math
import time

from .frames import broadcast, velocity, position, atomic_position
from .kinematics import validate_path
from .transport import MockTransport


class Controller(object):
    SPEED_PERIOD = 0.2
    POSITION_PERIOD = 0.04

    def __init__(self, transport=None, dry_run=True, clock=None, sleep=None):
        self.clock = clock if clock is not None else time.monotonic
        self.sleep = sleep if sleep is not None else time.sleep
        if dry_run:
            if transport is not None and not isinstance(transport, MockTransport):
                raise ValueError('dry-run accepts only MockTransport')
            self.transport = transport if transport is not None else MockTransport(clock=self.clock)
        else:
            if transport is None:
                raise ValueError('live mode requires an explicit transport')
            self.transport = transport
        self.closed = False
        self.stop_errors = []

    def __enter__(self):
        if self.closed:
            raise RuntimeError('controller is closed')
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.close(suppress_errors=exc_type is not None)
        return False

    def close(self, suppress_errors=False):
        """Attempt all three stops even when one fails; preserve an active error."""
        if self.closed:
            return
        self.closed = True
        for unused in range(3):
            try:
                self.transport.send(broadcast(0))
            except BaseException as error:
                self.stop_errors.append(error)
        try:
            self.transport.close()
        except BaseException as error:
            self.stop_errors.append(error)
        if self.stop_errors and not suppress_errors:
            raise RuntimeError('shutdown failed: {0}'.format(self.stop_errors[0]))

    def _periodic(self, frames_at, period, seconds):
        if self.closed:
            raise RuntimeError('controller is closed')
        if isinstance(seconds, bool) or not isinstance(seconds, (int, float)):
            raise ValueError('seconds must be a positive finite number')
        if not math.isfinite(seconds) or seconds <= 0:
            raise ValueError('seconds must be a positive finite number')
        start = self.clock()
        end = start + seconds
        deadline = start
        index = 0
        while True:
            now = self.clock()
            if now >= end - 1e-12:
                return index
            if now < deadline - 1e-12:
                self.sleep(min(deadline, end) - now)
                continue
            for frame in frames_at(index):
                self.transport.send(frame)
            index += 1
            deadline += period
            # Do not emit a burst of stale targets after a scheduling stall.
            if deadline < self.clock() - 1e-12:
                deadline = self.clock() + period

    def speed(self, mode_a=0, speed_a=0, mode_b=0, speed_b=0,
              seconds=1.0, duration_ms=0):
        with self:
            pair = (velocity('A', mode_a, speed_a, duration_ms),
                    velocity('B', mode_b, speed_b, duration_ms))
            self._periodic(lambda index: pair, self.SPEED_PERIOD, seconds)

    def brake(self, seconds=1.0):
        """Hold broadcast brake for a bounded interval, then coast-stop."""
        with self:
            self._periodic(lambda index: (broadcast(1),), self.SPEED_PERIOD, seconds)

    def positions(self, points, seconds=None, initial=None):
        """Prevalidate the full count path; hold its final point until timeout.

        initial is a separately established current position. It is never read
        over CAN; this controller does not read telemetry.
        """
        with self:
            path = validate_path(points, initial=initial)
            pairs = [(position('A', a), position('B', b)) for a, b in path]
            if seconds is None:
                seconds = len(pairs) * self.POSITION_PERIOD
            elif seconds < len(pairs) * self.POSITION_PERIOD - 1e-12:
                raise ValueError('seconds is shorter than the complete path')
            sent = self._periodic(lambda index: pairs[min(index, len(pairs) - 1)],
                                  self.POSITION_PERIOD, seconds)
            if sent < len(pairs):
                raise RuntimeError('path incomplete: sent {0}/{1} target pairs before timeout'.format(
                    sent, len(pairs)))

    def atomic_positions(self, points, seconds=None, initial=None):
        """Prevalidate all steps from externally established initial counts."""
        with self:
            if initial is None:
                raise ValueError('atomic position needs initial counts')
            path = validate_path(points, initial=initial)
            frames = [atomic_position(a, b) for a, b in path]
            if seconds is None:
                seconds = len(frames) * self.POSITION_PERIOD
            elif seconds < len(frames) * self.POSITION_PERIOD - 1e-12:
                raise ValueError('seconds is shorter than the complete path')
            sent = self._periodic(lambda index: (frames[min(index, len(frames) - 1)],),
                                  self.POSITION_PERIOD, seconds)
            if sent < len(frames):
                raise RuntimeError('path incomplete: sent {0}/{1} targets before timeout'.format(
                    sent, len(frames)))
