"""Transport abstractions; creating a SocketCAN socket is always explicit."""
import abc
import math
import queue
import select
import socket
import sys
import time

from .frames import Frame


class Transport(object, metaclass=abc.ABCMeta):
    @abc.abstractmethod
    def send(self, frame):
        pass

    @abc.abstractmethod
    def close(self):
        pass

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
        return False


class SocketCanTransport(Transport):
    def __init__(self, interface='can0', timeout=1.0, *, nonblocking=False):
        if not sys.platform.startswith('linux'):
            raise RuntimeError('SocketCAN requires Linux')
        if not all(hasattr(socket, name) for name in ('AF_CAN', 'CAN_RAW', 'SOCK_RAW')):
            raise RuntimeError('Python socket lacks AF_CAN or CAN_RAW support')
        if not isinstance(interface, str) or not interface:
            raise ValueError('interface must be a nonempty string')
        if (isinstance(timeout, bool) or not isinstance(timeout, (int, float)) or
                not math.isfinite(timeout) or timeout <= 0):
            raise ValueError('timeout must be a finite positive number')
        if type(nonblocking) is not bool:
            raise ValueError('nonblocking must be a boolean')
        self._socket = None
        self._nonblocking = nonblocking
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            if nonblocking:
                sock.setblocking(False)
            else:
                sock.settimeout(timeout)
            sock.bind((interface,))
        except BaseException:
            sock.close()
            raise
        self._socket = sock

    @property
    def nonblocking(self):
        return self._nonblocking

    def send(self, frame):
        if self._socket is None:
            raise RuntimeError('transport is closed')
        if not isinstance(frame, Frame):
            raise ValueError('expected Frame')
        self.send_prepared(frame.pack())

    def send_prepared(self, raw):
        """Submit one packed CAN frame; leave SocketCAN errors to the caller."""
        if self._socket is None:
            raise RuntimeError('transport is closed')
        if not isinstance(raw, bytes) or len(raw) != 16:
            raise ValueError('expected a packed CAN frame')
        if self._socket.send(raw) != len(raw):
            raise OSError('short CAN frame send')

    def recv(self, timeout=0.1):
        if self._socket is None:
            raise RuntimeError('transport is closed')
        if (isinstance(timeout, bool) or not isinstance(timeout, (int, float)) or
                not math.isfinite(timeout) or timeout < 0):
            raise ValueError('timeout must be finite and nonnegative')
        if not select.select([self._socket], [], [], timeout)[0]:
            return None
        try:
            raw = self._socket.recv(16)
        except BlockingIOError:
            if not self._nonblocking:
                raise
            return None
        return Frame.unpack(raw)

    def close(self):
        if self._socket is not None:
            sock, self._socket = self._socket, None
            sock.close()


class MockTransport(Transport):
    def __init__(self, clock=time.monotonic):
        self.frames = []
        self.events = []
        self.closed = False
        self._clock = clock

    def send(self, frame):
        if self.closed:
            raise RuntimeError('transport is closed')
        if not isinstance(frame, Frame):
            raise ValueError('expected Frame')
        timestamp = self._clock()
        self.frames.append(frame)
        self.events.append((timestamp, frame))

    def close(self):
        self.closed = True


class MockTelemetryTransport(MockTransport):
    """Memory-only send log and a queue of injected telemetry frames."""
    def __init__(self, clock=time.monotonic):
        super().__init__(clock)
        self.incoming = queue.Queue()

    def recv(self, timeout=0.1):
        try:
            return self.incoming.get(timeout=timeout)
        except queue.Empty:
            return None
