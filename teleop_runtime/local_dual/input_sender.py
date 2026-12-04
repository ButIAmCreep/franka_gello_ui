"""Optional local UDP publisher of right GELLO input; never commands hardware."""
from __future__ import annotations
import math
import os
import stat
import socket
import threading
import time
import uuid
from .input_transport import InputFrame, encode_input, encode_authenticated


class InputSender:
    def __init__(self, source, operator, *, port=5603, max_age_ns=250_000_000,
                 period_sec=0.03, sock=None, clock_ns=time.monotonic_ns, secret=None):
        if type(port) is not int or not 1 <= port <= 65535:
            raise ValueError('invalid loopback port')
        if type(max_age_ns) is not int or max_age_ns <= 0 or not math.isfinite(period_sec) or period_sec <= 0:
            raise ValueError('invalid sender timing')
        if secret is not None and (not isinstance(secret, bytes) or len(secret) < 32):
            raise ValueError('authentication secret must contain at least 32 bytes')
        self.secret = secret
        self.source, self.operator = source, operator
        self.address = ('127.0.0.1', port)
        self.max_age_ns, self.period_sec, self.clock_ns = max_age_ns, period_sec, clock_ns
        self.socket = sock or socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if sock is None:
            self.socket.setblocking(False)
        self.session = uuid.uuid4().hex
        self.sequence = 0
        self._stop = threading.Event()
        self._thread = None

    def send_once(self) -> bool:
        try:
            ticks, sample_s, error = self.source.right_gripper_snapshot()
            engaged = self.operator.poll_hands().get('right', False)
            now_ns = self.clock_ns()
            if error is not None or ticks is None or sample_s is None or type(engaged) is not bool:
                return False
            sample_ns = int(sample_s * 1_000_000_000)
            if not 0 <= now_ns - sample_ns <= self.max_age_ns:
                return False
            frame = InputFrame(self.session, self.sequence, ticks, sample_ns, engaged)
            data = encode_authenticated(frame, self.secret) if self.secret is not None else encode_input(frame)
            self.socket.sendto(data, self.address)
            self.sequence += 1
            return True
        except (OSError, ValueError, TypeError, OverflowError):
            return False

    def start(self):
        if self._thread is not None:
            raise RuntimeError('sender already started')
        self._thread = threading.Thread(target=self._run, name='gello-gripper-telemetry', daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            self.send_once()
            self._stop.wait(self.period_sec)

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self.socket.close()


def load_secret_file(path) -> bytes:
    """Load a local private secret without following symlinks."""
    flags = os.O_RDONLY | getattr(os, 'O_NOFOLLOW', 0)
    fd = os.open(path, flags)
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
            raise ValueError('secret file owner or permissions are unsafe')
        if not 32 <= info.st_size <= 4096:
            raise ValueError('secret file must contain 32 to 4096 bytes')
        secret = os.read(fd, 4097)
        if len(secret) != info.st_size:
            raise ValueError('could not read complete secret')
        return secret
    finally:
        os.close(fd)
