"""Pure safety checks: no ROS, hardware, socket or real clock."""
import pytest
from teleop_runtime.local_dual.hand_gate import HandGate, HandGateConfig


def config():
    return HandGateConfig(max_width_m=0.08, max_speed_m_s=0.02,
                          source_timeout_s=0.25, state_timeout_s=0.25,
                          max_initial_delta_m=0.005,
                          input_calibration_verified=True,
                          hardware_limits_verified=True)


def test_unverified_config_never_engages():
    gate=HandGate(HandGateConfig(max_width_m=0.08, max_speed_m_s=0.02,
        source_timeout_s=0.25, state_timeout_s=0.25, max_initial_delta_m=0.005))
    assert gate.update(engaged=True, now=1.0, input_fraction=0.5, input_time=1.0,
                       measured_width_m=0.04, state_time=1.0) is None
    assert gate.fault


def test_engage_anchors_to_measured_and_limits_change():
    gate=HandGate(config())
    assert gate.update(engaged=True, now=1.0, input_fraction=0.5, input_time=1.0,
                       measured_width_m=0.04, state_time=1.0) == pytest.approx(0.04)
    assert gate.update(engaged=True, now=1.1, input_fraction=1.0, input_time=1.1,
                       measured_width_m=0.04, state_time=1.1) == pytest.approx(0.042)


def test_fault_is_latched_until_release_and_fresh_state():
    gate=HandGate(config())
    gate.update(engaged=True, now=1.0, input_fraction=0.5, input_time=1.0,
                measured_width_m=0.04, state_time=1.0)
    assert gate.update(engaged=True, now=2.0, input_fraction=0.6, input_time=1.0,
                       measured_width_m=0.04, state_time=2.0) is None
    assert gate.fault
    assert gate.update(engaged=True, now=2.1, input_fraction=0.6, input_time=2.1,
                       measured_width_m=0.04, state_time=2.1) is None
    gate.update(engaged=False, now=2.2, input_fraction=None, input_time=None,
                measured_width_m=None, state_time=None)
    assert gate.update(engaged=True, now=2.3, input_fraction=0.5, input_time=2.3,
                       measured_width_m=0.04, state_time=2.3) == pytest.approx(0.04)


def test_invalid_out_of_range_and_backwards_clock_reject():
    gate=HandGate(config())
    assert gate.update(engaged=True, now=1.0, input_fraction=float('nan'), input_time=1.0,
                       measured_width_m=0.04, state_time=1.0) is None
    gate.update(engaged=False, now=1.0, input_fraction=None, input_time=None,
                measured_width_m=None, state_time=None)
    assert gate.update(engaged=True, now=1.0, input_fraction=0.5, input_time=1.1,
                       measured_width_m=0.04, state_time=1.0) is None
