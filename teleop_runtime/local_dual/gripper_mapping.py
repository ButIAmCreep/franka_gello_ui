"""Pure, read-only GELLO gripper input normalization.

This module neither opens a device nor sends robot commands. Its output is not a
validated Franka Hand command; physical calibration and a safety bridge are
required before use with hardware.
"""
from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GripperCalibration:
    open_ticks: int
    closed_ticks: int
    verified: bool = False
    minimum_span_ticks: int = 100
    max_overrun_ticks: int = 64

    def __post_init__(self) -> None:
        if isinstance(self.open_ticks, bool) or isinstance(self.closed_ticks, bool):
            raise ValueError('encoder endpoints must be integers')
        if not isinstance(self.open_ticks, int) or not isinstance(self.closed_ticks, int):
            raise ValueError('encoder endpoints must be integers')
        if not (0 <= self.open_ticks <= 4095 and 0 <= self.closed_ticks <= 4095):
            raise ValueError('encoder endpoints must be in a single 12-bit revolution')
        if self.minimum_span_ticks < 1 or self.max_overrun_ticks < 0:
            raise ValueError('invalid calibration thresholds')
        if abs(self.open_ticks - self.closed_ticks) < self.minimum_span_ticks:
            raise ValueError('gripper calibration span is too small')

    def open_fraction(self, ticks: int, *, allow_unverified: bool = False) -> float:
        if not self.verified and not allow_unverified:
            raise ValueError('gripper calibration has not been verified')
        if isinstance(ticks, bool) or not isinstance(ticks, int):
            raise ValueError('encoder reading must be an integer')
        lo, hi = sorted((self.open_ticks, self.closed_ticks))
        if ticks < lo - self.max_overrun_ticks or ticks > hi + self.max_overrun_ticks:
            raise ValueError('gripper reading is outside the calibrated range')
        fraction = (ticks - self.closed_ticks) / (self.open_ticks - self.closed_ticks)
        return max(0.0, min(1.0, fraction))


def fresh_open_fraction(calibration: GripperCalibration, ticks: int,
                        sample_monotonic: float, now_monotonic: float,
                        max_age_sec: float) -> float:
    values = (sample_monotonic, now_monotonic, max_age_sec)
    if any(not math.isfinite(value) for value in values) or max_age_sec <= 0:
        raise ValueError('invalid timing information')
    age = now_monotonic - sample_monotonic
    if age < 0 or age > max_age_sec:
        raise ValueError('gripper input is stale or in the future')
    return calibration.open_fraction(ticks)
