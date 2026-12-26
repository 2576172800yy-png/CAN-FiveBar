"""Offline-first CAN preflight. Live mode requires an attended, exclusive bench."""
import argparse
import datetime
import json
import re
import socket
import statistics
import struct
import subprocess
import threading
import time

from .frames import Frame, broadcast, wake_heartbeat
from .heartbeat import run_heartbeat

PLAN = [
    'inspect can0; if UP: three 100#00, stop heartbeat, wait >=300 ms, verify silence 1 s, down',
    'confirm DOWN/STOPPED; set bitrate 500000 restart-ms 100; up; verify state and bitrate',
    'start 107#01 heartbeat every 100 ms',
    'capture 201/202 for >=6 s; 201 >=100, median 49.4..50.4 ms; 202 >=10',
    'record positions and status; version 1; fault only bit3 permitted',
    'three 100#00; stop heartbeat; wait >=300 ms; capture 1 s silence; down; confirm DOWN',
]
ALLOWED = ((0x100, b'\x00'), (0x107, b'\x01'))


class PreflightError(Exception):
    def __init__(self, code, message):
        super(PreflightError, self).__init__(message)
        self.code = code


def validate_frames(frames):
    for frame in frames:
        if (frame.can_id, frame.data) not in ALLOWED:
            raise PreflightError('E_FRAME', 'only 100#00 and 107#01 are permitted')


def parse_interface(text):
    flags = re.search(r'<([^>]*)>', text)
    if not flags:
        raise PreflightError('E_INTERFACE', 'cannot parse interface flags')
    flagset = set(flags.group(1).split(','))
    can = re.search(r'\bcan\s+state\s+([\w-]+)', text, re.I)
    bitrate = re.search(r'\bbitrate\s+(\d+)', text)
    return {'admin_up': 'UP' in flagset, 'can_state': can.group(1).upper() if can else None,
            'bitrate': int(bitrate.group(1)) if bitrate else None, 'raw': text}


class _StopHeartbeat(Exception):
    pass


class LiveBackend(object):
    def __init__(self, interface):
        if interface != 'can0':
            raise PreflightError('E_INTERFACE', 'only can0 is supported')
        self.interface = interface
        self.sock = None
        self.stop_event = threading.Event()
        self.worker = None
        self.worker_error = None
        self.send_lock = threading.Lock()

    def _ip(self, *args):
        p = subprocess.run(['ip'] + list(args), stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE, universal_newlines=True, timeout=5)
        if p.returncode:
            raise OSError('ip failed: ' + p.stderr.strip())
        return p.stdout

    def state(self):
        return parse_interface(self._ip('-details', 'link', 'show', self.interface))

    def configure(self):
        self._ip('link', 'set', self.interface, 'type', 'can', 'bitrate', '500000', 'restart-ms', '100')

    def up(self):
        self._ip('link', 'set', self.interface, 'up')

    def down(self):
        self._ip('link', 'set', self.interface, 'down')

    def open(self):
        if self.sock is None:
            sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            try:
                sock.settimeout(0.2)
                sock.bind((self.interface,))
            except BaseException:
                sock.close()
                raise
            self.sock = sock

    def send(self, frame):
        validate_frames([frame])
        with self.send_lock:
            if self.sock.send(frame.pack()) != 16:
                raise OSError('short CAN send')

    def start_heartbeat(self):
        owner = self
        self.stop_event.clear()
        class Sender(object):
            def send(self, frame):
                if owner.stop_event.is_set():
                    raise _StopHeartbeat()
                owner.send(frame)
        def wait(seconds):
            if owner.stop_event.wait(seconds):
                raise _StopHeartbeat()
        def worker():
            try:
                run_heartbeat(Sender(), period=0.1, count=None, sleep=wait)
            except _StopHeartbeat:
                pass
            except BaseException as exc:
                owner.worker_error = str(exc)
        self.worker = threading.Thread(target=worker, daemon=True)
        self.worker.start()

    def stop_heartbeat(self):
        self.stop_event.set()
        if self.worker is not None:
            self.worker.join(2.0)
            if self.worker.is_alive():
                raise PreflightError('E_BARRIER', 'heartbeat worker did not stop')
            self.worker = None
        if self.worker_error:
            raise PreflightError('E_HEARTBEAT', self.worker_error)

    def capture(self, seconds):
        end = time.monotonic() + seconds
        packets = []
        while time.monotonic() < end:
            if self.worker_error:
                raise PreflightError('E_HEARTBEAT', self.worker_error)
            self.sock.settimeout(min(0.2, max(0.001, end - time.monotonic())))
            try:
                raw = self.sock.recv(16)
            except socket.timeout:
                continue
            try:
                frame = Frame.unpack(raw)
            except ValueError:
                continue
            if frame.can_id in (0x201, 0x202):
                packets.append((time.monotonic(), frame))
        return packets

    def sleep(self, seconds):
        time.sleep(seconds)

    def close(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None


def analyze(packets):
    positions, statuses = [], []
    for stamp, frame in packets:
        if len(frame.data) != 8:
            raise PreflightError('E_FRAME_FORMAT', 'invalid telemetry DLC')
        if frame.can_id == 0x201:
            a, b = struct.unpack('<ii', frame.data)
            positions.append({'time': stamp, 'enc_a': a, 'enc_b': b})
        elif frame.can_id == 0x202:
            a, b, fault, version, da, db = struct.unpack('<BBBBHH', frame.data)
            statuses.append({'time': stamp, 'mode_a': a, 'mode_b': b, 'fault': fault,
                             'version': version, 'duty_a': da, 'duty_b': db})
    intervals = [(positions[i]['time'] - positions[i-1]['time']) * 1000.0
                 for i in range(1, len(positions))]
    stat = {'count': len(positions), 'mean_ms': statistics.mean(intervals) if intervals else None,
            'median_ms': statistics.median(intervals) if intervals else None,
            'max_ms': max(intervals) if intervals else None, 'samples': positions}
    result = {'201': stat, '202': {'count': len(statuses), 'samples': statuses}}
    if len(positions) < 100:
        return result, 'E_201_COUNT'
    if not 49.4 <= stat['median_ms'] <= 50.4:
        return result, 'E_201_INTERVAL'
    if len(statuses) < 10:
        return result, 'E_202_COUNT'
    if any(s['version'] != 1 for s in statuses):
        return result, 'E_VERSION'
    if any(s['fault'] & 0xf7 for s in statuses):
        return result, 'E_FAULT'
    return result, None


def run(backend=None, live=False, confirmed=False, send_frames=None, clock=None):
    now = clock or time.monotonic
    result = {'version': '1.0', 'timestamp_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
              'mode': 'live' if live else 'dry-run', 'ok': False, 'error': None,
              'steps': [], 'telemetry': None, 'final_interface': None, 'plan': PLAN}
    frames = send_frames if send_frames is not None else [broadcast(0), wake_heartbeat()]
    try:
        validate_frames(frames)
        if live and not confirmed:
            raise PreflightError('E_CONFIRM', 'live requires --i-am-at-the-bench')
    except PreflightError as exc:
        result['error'] = {'code': exc.code, 'message': str(exc)}
        return result
    if not live:
        result['ok'] = True
        result['planned_only'] = True
        return result
    backend = backend or LiveBackend('can0')
    cleanup_needed = False
    opened = False
    open_attempted = False
    def step(name, func):
        start = now()
        entry = {'name': name, 'ok': False, 'started_monotonic_s': start, 'elapsed_s': 0}
        result['steps'].append(entry)
        try:
            value = func()
            entry['ok'] = True
            return value
        finally:
            entry['elapsed_s'] = max(0, now() - start)
    def shutdown():
        errors = []
        for unused in range(3):
            try:
                backend.send(broadcast(0))
            except Exception as exc:
                errors.append('stop: ' + str(exc))
        try:
            backend.stop_heartbeat()
        except Exception as exc:
            errors.append('heartbeat: ' + str(exc))
        try:
            backend.capture(0.3)  # drain frames queued during the 300 ms sleep transition
            silent = backend.capture(1.0)
            if silent:
                errors.append('telemetry not silent')
        except Exception as exc:
            errors.append('silence: ' + str(exc))
        if errors:
            raise PreflightError('E_CLEANUP', '; '.join(errors) + '; interface left up')
        backend.down()
        state = backend.state()
        result['final_interface'] = state
        if state['admin_up'] or state['can_state'] != 'STOPPED':
            raise PreflightError('E_CLEANUP', 'interface is not DOWN/STOPPED')
    try:
        state = step('baseline_read', backend.state)
        if state['admin_up']:
            cleanup_needed = True
            open_attempted = True
            backend.open()
            opened = True
            try:
                step('baseline_cleanup', shutdown)
            finally:
                cleanup_needed = False  # no automatic retry of a failed cleanup
            backend.close()
            opened = False
            open_attempted = False
            state = backend.state()
        if state['admin_up'] or state['can_state'] != 'STOPPED':
            raise PreflightError('E_BASELINE', 'interface must be DOWN/STOPPED')
        def bringup():
            backend.configure()
            backend.up()
            state_up = backend.state()
            if not state_up['admin_up'] or state_up['bitrate'] != 500000 or state_up['can_state'] not in ('ERROR-ACTIVE', 'ERROR-WARNING', 'ERROR-PASSIVE'):
                raise PreflightError('E_BRINGUP', 'unexpected interface state or bitrate')
        cleanup_needed = True
        try:
            step('bringup', bringup)
        except Exception as exc:
            raise PreflightError('E_BRINGUP', str(exc))
        open_attempted = True
        backend.open()
        opened = True
        step('heartbeat', backend.start_heartbeat)
        samples = step('capture_6s', lambda: backend.capture(6.0))
        def acceptance():
            decoded, error = analyze(samples)
            result['telemetry'] = decoded
            if error:
                raise PreflightError(error, 'telemetry acceptance failed')
        step('acceptance', acceptance)
    except BaseException as exc:
        result['error'] = {'code': getattr(exc, 'code', 'E_EXCEPTION'), 'message': str(exc)}
    finally:
        if cleanup_needed:
            try:
                if not opened:
                    if open_attempted:
                        raise PreflightError('E_CLEANUP', 'socket unavailable; no automatic retry')
                    backend.open()
                    opened = True
                step('cleanup', shutdown)
            except BaseException as exc:
                result['cleanup_error'] = {'code': getattr(exc, 'code', 'E_CLEANUP'), 'message': str(exc)}
        try:
            backend.close()
        except Exception as exc:
            result['cleanup_error'] = {'code': 'E_CLOSE', 'message': str(exc)}
        if result['final_interface'] is None:
            try:
                result['final_interface'] = backend.state()
            except Exception as exc:
                result['final_interface'] = {'unknown': True, 'error': str(exc)}
    result['ok'] = result['error'] is None and 'cleanup_error' not in result
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--live', action='store_true')
    mode.add_argument('--dry-run', action='store_true')
    parser.add_argument('--i-am-at-the-bench', action='store_true')
    parser.add_argument('--json-out', default='preflight.json')
    args = parser.parse_args(argv)
    # Reserve the report before side effects; never overwrite a previous result.
    with open(args.json_out, 'x', encoding='utf-8') as out:
        result = run(live=args.live, confirmed=args.i_am_at_the_bench)
        json.dump(result, out, ensure_ascii=False, indent=2)
        out.write('\n')
    print('Preflight:', 'PLAN ONLY' if result.get('planned_only') else ('PASS' if result['ok'] else 'FAIL'))
    for line in PLAN:
        print('-', line)
    print('error:', result['error'], 'cleanup_error:', result.get('cleanup_error'))
    print('JSON:', args.json_out)
    return 0 if result['ok'] else 2
