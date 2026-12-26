"""Command line; all operations default to a recording-only mock."""

import argparse
import csv
import json
import math
import sys

from .controller import Controller
from .frames import velocity
from .kinematics import Kinematics, validate_path
from .heartbeat import run_heartbeat
from .homing import run_zero
from .transport import MockTransport, SocketCanTransport


class HeartbeatDryRun(object):
    """Print without retaining an unbounded loop in memory."""
    def send(self, frame):
        print('{0:03X}#{1}'.format(frame.can_id, frame.data.hex().upper()), flush=True)

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        return False


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    group = result.add_mutually_exclusive_group()
    group.add_argument('--live', action='store_true', help='use real SocketCAN')
    group.add_argument('--dry-run', action='store_true', help='record only (default)')
    result.add_argument('--interface', default='can0')
    result.add_argument('--seconds', type=float, default=None)
    result.add_argument('command', choices=('stop', 'brake', 'speed', 'position', 'atomic-position', 'path', 'xy', 'heartbeat', 'zero'))
    for axis in ('a', 'b'):
        result.add_argument('--mode-' + axis, type=int, default=0)
        result.add_argument('--speed-' + axis, type=int, default=0)
        result.add_argument('--target-' + axis, type=int, default=0)
        result.add_argument('--initial-' + axis, type=int)
        result.add_argument('--zero-' + axis, type=float, default=-90.0)
        result.add_argument('--sign-' + axis, type=int, choices=(-1, 1), default=1)
        result.add_argument('--origin-' + axis, type=int, default=0)
    heartbeat_group = result.add_mutually_exclusive_group()
    heartbeat_group.add_argument('--count', type=int, default=None)
    heartbeat_group.add_argument('--loop', action='store_true')
    result.add_argument('--period-ms', type=float, default=100.0)
    result.add_argument('--resume-heartbeat', action='store_true', help='simulate heartbeat resume after zero')
    result.add_argument('--duration-ms', type=int, default=0)
    result.add_argument('--path-csv', help='target_a,target_b CSV')
    result.add_argument('--xy-json', help='JSON array of [x_cm,y_cm] vertices')
    return result


def main(argv=None):
    raw = list(sys.argv[1:] if argv is None else argv)
    if raw and raw[0] == 'preflight':
        from .preflight import main as preflight_main
        return preflight_main(raw[1:])
    args_parser = parser()
    args = args_parser.parse_args(argv)
    try:
        if args.command == 'zero':
            raw = list(sys.argv[1:] if argv is None else argv)
            allowed = {'zero', '--dry-run', '--live', '--resume-heartbeat'}
            if any(item not in allowed for item in raw):
                raise ValueError('zero accepts only --dry-run, --live and --resume-heartbeat')
            if args.live:
                raise ValueError('live zero unavailable: no cross-process sender barrier')
            run_zero(None, resume_heartbeat=(lambda: True) if args.resume_heartbeat else None)
            return 0
        if args.resume_heartbeat:
            raise ValueError('--resume-heartbeat is only valid for zero')
        if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
            raise ValueError('--seconds must be positive and finite')
        if (args.initial_a is None) != (args.initial_b is None):
            raise ValueError('provide both --initial-a and --initial-b')
        initial = None if args.initial_a is None else (args.initial_a, args.initial_b)
        path = None
        if args.command == 'speed':
            velocity('A', args.mode_a, args.speed_a, args.duration_ms)
            velocity('B', args.mode_b, args.speed_b, args.duration_ms)
        elif args.command in ('position', 'atomic-position'):
            path = [(args.target_a, args.target_b)]
        elif args.command == 'path':
            if not args.path_csv:
                raise ValueError('path requires --path-csv')
            with open(args.path_csv, newline='', encoding='utf-8-sig') as handle:
                reader = csv.DictReader(handle)
                if reader.fieldnames is None or not {'target_a', 'target_b'}.issubset(reader.fieldnames):
                    raise ValueError('CSV needs target_a,target_b columns')
                path = [(int(row['target_a']), int(row['target_b'])) for row in reader]
        elif args.command == 'xy':
            if not args.xy_json:
                raise ValueError('xy requires --xy-json')
            with open(args.xy_json, encoding='utf-8') as handle:
                vertices = json.load(handle)
            kin = Kinematics(zero_a=args.zero_a, zero_b=args.zero_b,
                             sign_a=args.sign_a, sign_b=args.sign_b,
                             origin_counts=(args.origin_a, args.origin_b))
            path = kin.make_path(vertices)
        if args.command == 'atomic-position' and initial is None:
            raise ValueError('atomic-position needs --initial-a/--initial-b')
        if path is not None:
            path = validate_path(path, initial=initial)
            if args.seconds is not None and args.seconds < len(path) * Controller.POSITION_PERIOD - 1e-12:
                raise ValueError('--seconds is shorter than the complete path')
            if args.live and initial is None:
                raise ValueError('live position/path needs separately verified --initial-a/--initial-b')
        if args.command == 'heartbeat':
            if not math.isfinite(args.period_ms) or not 0 < args.period_ms < 200:
                raise ValueError('--period-ms must be finite and strictly between 0 and 200')
            if args.count is not None and args.count <= 0:
                raise ValueError('--count must be positive')
            count = None if args.loop else (args.count if args.count is not None else 1)
            transport = SocketCanTransport(args.interface) if args.live else HeartbeatDryRun()
            with transport:
                run_heartbeat(transport, args.period_ms / 1000.0, count)
            return 0
        # No socket is constructed until all inputs and paths have been checked.
        transport = SocketCanTransport(args.interface) if args.live else MockTransport()
        controller = Controller(transport=transport, dry_run=not args.live)
        with controller:
            if args.command == 'speed':
                controller.speed(args.mode_a, args.speed_a, args.mode_b, args.speed_b,
                                 seconds=args.seconds if args.seconds is not None else 1.0,
                                 duration_ms=args.duration_ms)
            elif args.command == 'atomic-position':
                controller.atomic_positions(path, seconds=args.seconds, initial=initial)
            elif path is not None:
                controller.positions(path, seconds=args.seconds, initial=initial)
            elif args.command == 'brake':
                controller.brake(seconds=args.seconds if args.seconds is not None else 1.0)
            # stop sends only the three shutdown frames.
        if not args.live:
            for frame in transport.frames:
                print('{0:03X}#{1}'.format(frame.can_id, frame.data.hex().upper()))
            print('dry-run: {0} frames recorded; no CAN socket opened'.format(len(transport.frames)))
        return 0
    except KeyboardInterrupt:
        print('Interrupted.' if args.command == 'heartbeat' else
              'Interrupted; shutdown stop frames attempted.', file=sys.stderr)
        return 130
    except (ValueError, OSError, RuntimeError) as error:
        print('Error: {0}'.format(error), file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
