"""Validated local hand-input frames; no sockets or hardware commands.

Monotonic timestamps are meaningful only for processes on the same host.
Callers must fail closed on any decode error and on missing heartbeats.
"""
from __future__ import annotations
from dataclasses import dataclass
import json

MAX_BYTES = 512


@dataclass(frozen=True)
class InputFrame:
    session_id: str
    sequence: int
    raw_ticks: int
    sample_monotonic_ns: int
    engaged: bool

    def validate(self):
        if not isinstance(self.session_id, str) or not 1 <= len(self.session_id) <= 64 or not self.session_id.isalnum():
            raise ValueError('invalid session')
        if type(self.sequence) is not int or not 0 <= self.sequence < 2**63:
            raise ValueError('invalid sequence')
        if type(self.raw_ticks) is not int or not 0 <= self.raw_ticks <= 4095:
            raise ValueError('invalid encoder ticks')
        if type(self.sample_monotonic_ns) is not int or not 0 < self.sample_monotonic_ns < 2**63:
            raise ValueError('invalid monotonic timestamp')
        if type(self.engaged) is not bool:
            raise ValueError('invalid engaged flag')


def encode_input(frame: InputFrame) -> bytes:
    frame.validate()
    return json.dumps({'version': 1, 'session': frame.session_id,
                       'sequence': frame.sequence, 'ticks': frame.raw_ticks,
                       'sample_ns': frame.sample_monotonic_ns,
                       'engaged': frame.engaged}, separators=(',', ':'), allow_nan=False).encode('utf-8')


class InputReceiver:
    def __init__(self, *, max_age_ns: int):
        if type(max_age_ns) is not int or max_age_ns <= 0:
            raise ValueError('invalid max age')
        self.max_age_ns = max_age_ns
        self._session = None
        self._sequence = -1
        self._last_engaged = False

    def receive(self, data: bytes, *, now_ns: int) -> InputFrame:
        if type(now_ns) is not int or now_ns <= 0:
            raise ValueError('invalid clock')
        if not isinstance(data, bytes) or not 0 < len(data) <= MAX_BYTES:
            raise ValueError('invalid packet size')
        try:
            packet = json.loads(data)
            if not isinstance(packet, dict) or set(packet) != {'version','session','sequence','ticks','sample_ns','engaged'} or type(packet['version']) is not int or packet['version'] != 1:
                raise ValueError('invalid packet schema')
            frame = InputFrame(packet['session'], packet['sequence'], packet['ticks'], packet['sample_ns'], packet['engaged'])
            frame.validate()
        except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError) as exc:
            raise ValueError('invalid packet') from exc
        age = now_ns - frame.sample_monotonic_ns
        if age < 0:
            raise ValueError('future input')
        if age > self.max_age_ns:
            raise ValueError('stale input')
        if self._session is None and frame.engaged:
            raise ValueError('first input must be released')
        if self._session is not None and frame.session_id != self._session:
            if self._last_engaged or frame.engaged:
                raise ValueError('session change requires released input')
            self._sequence = -1
        if frame.sequence <= self._sequence:
            raise ValueError('sequence must increase')
        self._session, self._sequence, self._last_engaged = frame.session_id, frame.sequence, frame.engaged
        return frame


def _validate_secret(secret: bytes) -> None:
    if not isinstance(secret, bytes) or len(secret) < 32:
        raise ValueError('authentication secret must contain at least 32 bytes')


def encode_authenticated(frame: InputFrame, secret: bytes) -> bytes:
    import hashlib
    import hmac
    _validate_secret(secret)
    payload = encode_input(frame)
    signature = hmac.new(secret, payload, hashlib.sha256).hexdigest().encode('ascii')
    return signature + b'.' + payload


class AuthenticatedReceiver:
    def __init__(self, secret: bytes, *, max_age_ns: int):
        _validate_secret(secret)
        self._secret = secret
        self._receiver = InputReceiver(max_age_ns=max_age_ns)

    def receive(self, data: bytes, *, now_ns: int) -> InputFrame:
        import hashlib
        import hmac
        if not isinstance(data, bytes) or len(data) > MAX_BYTES + 65 or len(data) <= 65 or data[64:65] != b'.':
            raise ValueError('invalid authenticated packet')
        signature, payload = data[:64], data[65:]
        expected = hmac.new(self._secret, payload, hashlib.sha256).hexdigest().encode('ascii')
        if not hmac.compare_digest(signature, expected):
            raise ValueError('authentication failed')
        return self._receiver.receive(payload, now_ns=now_ns)
