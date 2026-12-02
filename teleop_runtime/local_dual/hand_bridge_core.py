"""Combine authenticated GELLO input, real feedback, and a hand supervisor.

This core has no ROS, sockets, or direct hardware calls. The supplied driver is
responsible for actually implementing and confirming stop requests. Call all
methods serially from one executor thread.
"""
from __future__ import annotations
import math
from .input_transport import AuthenticatedReceiver


class HandBridgeCore:
    def __init__(self, secret, calibration, supervisor, *, input_max_age_ns=250_000_000):
        self.receiver = AuthenticatedReceiver(secret, max_age_ns=input_max_age_ns)
        self.input_max_age_ns = input_max_age_ns
        self.calibration = calibration
        self.supervisor = supervisor
        self._input = None
        self._width = None
        self._feedback_ns = None

    def _fault(self, reason):
        self.supervisor.gate._fail(reason)
        self.supervisor._stop()

    def receive(self, packet: bytes, *, now_ns: int) -> bool:
        try:
            self._input = self.receiver.receive(packet, now_ns=now_ns)
            return True
        except ValueError:
            self._fault('invalid, stale, replayed, or unauthenticated input')
            return False

    def feedback(self, width_m, *, now_ns: int):
        if type(now_ns) is not int or now_ns <= 0 or isinstance(width_m, bool) or not isinstance(width_m, (int, float)) or not math.isfinite(width_m):
            self._fault('invalid gripper feedback')
            return
        self._width, self._feedback_ns = float(width_m), now_ns

    def input_engaged(self, *, now_ns: int) -> bool:
        """Return fresh operator engagement for recording, never a motor state."""
        if (
            type(now_ns) is not int
            or now_ns <= 0
            or self._input is None
            or self.supervisor.gate.fault
        ):
            return False
        age = now_ns - self._input.sample_monotonic_ns
        return 0 <= age <= self.input_max_age_ns and self._input.engaged

    def tick(self, *, now_ns: int):
        if type(now_ns) is not int or now_ns <= 0:
            self._fault('invalid bridge clock')
            return None
        frame = self._input
        if frame is None:
            return None
        if not frame.engaged:
            return self.supervisor.update(engaged=False, now=now_ns / 1e9,
                input_fraction=None, input_time=None, measured_width_m=None, state_time=None)
        # The driver may temporarily stop publishing state during a move/stop.
        # Never send the next goal using feedback from before completion.
        wait = getattr(self.supervisor.driver, 'waiting_for_fresh_stop_feedback', None)
        age = now_ns - frame.sample_monotonic_ns
        if wait and self.supervisor.gate.fault is None and 0 <= age <= self.input_max_age_ns:
            try:
                if wait(now_ns, self._feedback_ns):
                    return None
            except RuntimeError as error:
                self._fault(str(error))
                return None
        try:
            fraction = self.calibration.open_fraction(frame.raw_ticks)
        except ValueError:
            self._fault('input calibration invalid or not verified')
            return None
        return self.supervisor.update(engaged=True, now=now_ns / 1e9,
            input_fraction=fraction, input_time=frame.sample_monotonic_ns / 1e9,
            measured_width_m=self._width,
            state_time=None if self._feedback_ns is None else self._feedback_ns / 1e9)
