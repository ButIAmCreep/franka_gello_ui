"""Fail-closed validation for locally verified right-hand deployment settings."""
from .gripper_mapping import GripperCalibration
from .hand_gate import HandGateConfig


def parse_bridge_config(raw):
    try:
        right = raw['gello']['right']
        endpoints = right['gripper_endpoints']
        hand = raw['right_gripper']
        flags = (right['direction_and_zero_verified'], right['hand_input_verified'],
                 endpoints['verified_for_motion'],
                 hand['control_verified'], hand['telemetry_verified'])
        if any(flag is not True for flag in flags):
            raise ValueError('right arm, GELLO hand input, gripper calibration, control and telemetry must be verified')
        if endpoints['motor_id'] != 8 or hand['model'] != 'franka_hand':
            raise ValueError('unexpected gripper motor or model')
        calibration = GripperCalibration(endpoints['open_raw_ticks'], endpoints['closed_raw_ticks'], verified=True)
        def number(name):
            value = hand[name]
            if type(value) not in (int, float):
                raise ValueError(f'{name} must be a number')
            return float(value)
        gate = HandGateConfig(max_width_m=number('max_width_m'), max_speed_m_s=number('max_speed_m_s'),
            source_timeout_s=number('source_timeout_s'), state_timeout_s=number('state_timeout_s'),
            max_initial_delta_m=number('max_initial_delta_m'),
            input_calibration_verified=True, hardware_limits_verified=True)
        if gate.max_width_m > 0.08 or gate.max_speed_m_s > 0.1 or gate.source_timeout_s > 0.25 or gate.state_timeout_s > 1.0 or gate.max_initial_delta_m > 0.08:
            raise ValueError('hand settings exceed local conservative bounds')
        names = hand['joint_names']
        if not isinstance(names, list) or len(names) != 2 or any(not isinstance(name, str) or not name.strip() for name in names) or len(set(names)) != 2:
            raise ValueError('two distinct verified hand joint names are required')
        return calibration, gate, tuple(names)
    except (KeyError, TypeError) as exc:
        raise ValueError('incomplete right-hand configuration') from exc
