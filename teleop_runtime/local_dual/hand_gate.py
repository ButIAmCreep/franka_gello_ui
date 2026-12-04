"""Fail-closed planning for a Franka Hand; does not communicate with hardware."""
from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class HandGateConfig:
    max_width_m: float
    max_speed_m_s: float
    source_timeout_s: float
    state_timeout_s: float
    max_initial_delta_m: float
    input_calibration_verified: bool = False
    hardware_limits_verified: bool = False

    def __post_init__(self):
        values = (self.max_width_m, self.max_speed_m_s, self.source_timeout_s,
                  self.state_timeout_s, self.max_initial_delta_m)
        if any(not math.isfinite(value) or value <= 0 for value in values):
            raise ValueError('hand limits and timeouts must be finite and positive')
        if self.max_initial_delta_m > self.max_width_m:
            raise ValueError('initial delta cannot exceed hand width')
        if type(self.input_calibration_verified) is not bool or type(self.hardware_limits_verified) is not bool:
            raise ValueError('verification fields must be booleans')


class HandGate:
    """Return speed-limited targets only while inputs and feedback remain valid.

    A returned target is a proposed target, not evidence that a driver accepted
    or executed an action. Failures latch until the operator releases control.
    """
    def __init__(self, config: HandGateConfig):
        self.config = config
        self.fault: str | None = None
        self._last_width: float | None = None
        self._last_time: float | None = None

    def _fail(self, reason: str):
        self.fault = reason
        self._last_width = None
        self._last_time = None
        return None

    def update(self, *, engaged: bool, now: float, input_fraction: float | None,
               input_time: float | None, measured_width_m: float | None,
               state_time: float | None) -> float | None:
        if type(engaged) is not bool:
            return self._fail('invalid engagement')
        if not engaged:
            self.fault = None
            self._last_width = None
            self._last_time = None
            return None
        if self.fault is not None:
            return None
        c = self.config
        if not c.input_calibration_verified or not c.hardware_limits_verified:
            return self._fail('calibration or hardware limits are unverified')
        values = (now, input_fraction, input_time, measured_width_m, state_time)
        if any(value is None or not isinstance(value, (float, int)) or isinstance(value, bool)
               or not math.isfinite(value) for value in values):
            return self._fail('missing or nonfinite input or state')
        if not 0.0 <= input_fraction <= 1.0 or not 0.0 <= measured_width_m <= c.max_width_m:
            return self._fail('input or state outside allowed range')
        if not 0 <= now - input_time <= c.source_timeout_s:
            return self._fail('input stale or from the future')
        if not 0 <= now - state_time <= c.state_timeout_s:
            return self._fail('state stale or from the future')
        desired = input_fraction * c.max_width_m
        if self._last_width is None:
            if abs(desired - measured_width_m) > c.max_initial_delta_m:
                return self._fail('input and gripper are not aligned')
            self._last_width = measured_width_m
            self._last_time = now
            return measured_width_m
        dt = now - self._last_time
        if dt <= 0:
            return self._fail('clock not increasing')
        limit = c.max_speed_m_s * min(dt, c.source_timeout_s, c.state_timeout_s)
        delta = max(-limit, min(limit, desired - self._last_width))
        self._last_width += delta
        self._last_time = now
        return self._last_width
