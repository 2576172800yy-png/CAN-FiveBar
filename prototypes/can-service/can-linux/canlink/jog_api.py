"""Bounded, single-axis velocity jogs; no position guarantee."""
import time

from . import frames


def _bounded_int(value, name, low, high):
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise ValueError('{} must be an integer in {}..{}'.format(name, low, high))
    return value


class JogAPI(object):
    def __init__(self, transport=None, dry_run=True, max_duty=150, max_duration_ms=1000):
        if not isinstance(dry_run, bool):
            raise ValueError('dry_run must be bool')
        self.max_duty = _bounded_int(max_duty, 'max_duty', 0, 150)
        self.max_duration_ms = _bounded_int(max_duration_ms, 'max_duration_ms', 1, 1000)
        if not dry_run and (transport is None or not callable(getattr(transport, 'send', None))):
            raise ValueError('live mode requires an explicit transport')
        self.transport = transport
        self.dry_run = dry_run

    def _emit(self, frame):
        if self.dry_run:
            print('dry-run: {:03X}#{}'.format(frame.can_id, frame.data.hex().upper()))
        else:
            self.transport.send(frame)

    def stop(self):
        first_error = None
        for _ in range(3):
            try:
                self._emit(frames.broadcast(0))
            except Exception as exc:
                if first_error is None:
                    first_error = exc
        if first_error is not None:
            raise first_error

    def jog(self, axis, mode, speed, duration_ms=None):
        _bounded_int(mode, 'mode', 0, 3)
        _bounded_int(speed, 'speed', 0, self.max_duty)
        if duration_ms is None:
            duration_ms = 0 if speed == 0 else None
        _bounded_int(duration_ms, 'duration_ms', 1 if speed else 0, self.max_duration_ms)
        frame = frames.velocity(axis, mode, speed, duration_ms)
        try:
            self._emit(frames.broadcast(0))
            self._emit(frame)
            if speed and not self.dry_run:
                time.sleep(duration_ms / 1000.0)
        except BaseException:
            try:
                self.stop()
            except Exception:
                pass
            raise
        self.stop()
        return frame
