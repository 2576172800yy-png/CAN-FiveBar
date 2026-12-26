"""Independent heartbeat scheduling; no implicit socket or stop commands."""
import math
import time
from .frames import wake_heartbeat


def run_heartbeat(transport, period=0.1, count=1, clock=None, sleep=None):
    if (isinstance(period, bool) or not isinstance(period, (int, float)) or
            not math.isfinite(period) or not 0 < period < 0.2):
        raise ValueError('period must be finite and strictly between 0 and 0.2 s')
    if count is not None and (isinstance(count, bool) or
            not isinstance(count, int) or count <= 0):
        raise ValueError('count must be a positive integer or None')
    clock = clock or time.monotonic
    sleep = sleep or time.sleep
    deadline = clock()
    sent = 0
    while count is None or sent < count:
        delay = deadline - clock()
        if delay > 0:
            sleep(delay)
        transport.send(wake_heartbeat())
        sent += 1
        deadline += period
        now = clock()
        if deadline <= now:
            deadline = now + period
