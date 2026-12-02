"""Validate real Franka Hand JointState width before it reaches a gate."""
import math


def measured_width(message, expected_names, *, now_ros_ns: int, max_age_ns: int,
                   max_width_m: float) -> float:
    if len(expected_names) != 2 or len(set(expected_names)) != 2 or any(not x for x in expected_names):
        raise ValueError('two distinct finger joint names are required')
    names = tuple(message.name)
    positions = tuple(message.position)
    if len(names) != len(set(names)) or len(names) != len(positions) or set(names) != set(expected_names):
        raise ValueError('hand joint names or positions do not match the expected fingers')
    if any(not isinstance(v, (int, float)) or isinstance(v, bool) or not math.isfinite(v) or v < 0 for v in positions):
        raise ValueError('invalid finger positions')
    if type(now_ros_ns) is not int or type(max_age_ns) is not int or now_ros_ns <= 0 or max_age_ns <= 0:
        raise ValueError('invalid ROS clock or max age')
    sec, nanosec = message.header.stamp.sec, message.header.stamp.nanosec
    if type(sec) is not int or type(nanosec) is not int or sec < 0 or not 0 <= nanosec < 1_000_000_000:
        raise ValueError('invalid hand state timestamp')
    stamp = sec * 1_000_000_000 + nanosec
    if stamp <= 0 or not 0 <= now_ros_ns - stamp <= max_age_ns:
        raise ValueError('hand state stale or from the future')
    if not math.isfinite(max_width_m) or max_width_m <= 0:
        raise ValueError('invalid max hand width')
    width = float(sum(positions))
    # The Franka gripper can report a sub-millimeter excess at the fully open
    # stop. Accept that telemetry-only overrun, while keeping every command
    # bounded by max_width_m. Larger inconsistencies remain a hard fault.
    feedback_overrun_tolerance_m = 0.001
    if width > max_width_m + feedback_overrun_tolerance_m:
        overrun = width - max_width_m
        raise ValueError(
            f'hand width {width:.6f} m exceeds verified range '
            f'{max_width_m:.6f} m by {overrun:.6f} m'
        )
    return min(width, max_width_m)
