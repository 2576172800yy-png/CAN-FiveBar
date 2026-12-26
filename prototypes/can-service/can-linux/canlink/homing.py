"""Candidate zero sequence; caller owns an exclusive sender quiescence barrier."""
import time

from .proposal import zero


def run_zero(transport, stop_periodic=None, stop_heartbeat=None,
             resume_heartbeat=None, dry_run=True, clock=None, sleep=None,
             report=print):
    """Stop and hold all senders, wait >=300 ms, send once, optionally resume.

    In live mode both stop callbacks must synchronously establish and retain an
    exclusive barrier and return True; all producers on the bus must cooperate.
    Failure aborts without zero or resume. This API cannot verify remote nodes.
    """
    if not isinstance(dry_run, bool):
        raise ValueError('dry_run must be bool')
    if resume_heartbeat is not None and not callable(resume_heartbeat):
        raise ValueError('resume_heartbeat must be callable')
    if not dry_run and (not callable(stop_periodic) or not callable(stop_heartbeat)):
        raise ValueError('live zero requires both exclusive sender stop callbacks')
    if dry_run:
        report('dry-run: stop periodic senders (simulated)')
        report('dry-run: stop heartbeat (simulated)')
        report('dry-run: wait at least 300 ms (simulated)')
        report('dry-run: send once 106#01 (simulated)')
        if resume_heartbeat is not None:
            report('dry-run: resume heartbeat (simulated)')
        return
    clock = clock or time.monotonic
    sleep = sleep or time.sleep
    report('stop periodic senders')
    if stop_periodic() is not True:
        raise RuntimeError('periodic sender barrier not established')
    report('stop heartbeat')
    if stop_heartbeat() is not True:
        raise RuntimeError('heartbeat barrier not established')
    report('wait at least 300 ms')
    deadline = clock() + 0.3
    while True:
        remaining = deadline - clock()
        if remaining <= 0:
            break
        sleep(remaining)
    report('send once 106#01')
    transport.send(zero())
    if resume_heartbeat is not None:
        report('resume heartbeat')
        if resume_heartbeat() is not True:
            raise RuntimeError('heartbeat resume failed')
