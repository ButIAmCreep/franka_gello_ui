"""Offline checks only: no network, serial device, ROS node or robot motion."""
import time
from types import SimpleNamespace

import numpy as np
import pytest

from pico_bimanual_franka_teleop.gello_input import _SideReader, DualGelloJointInput, GelloConfig, GelloSideConfig
from teleop_core.contract import LEFT_COMMAND_JOINT_NAMES
from teleop_core.safety import CommandSafetyGate
from teleop_runtime.local_dual.gripper_mapping import GripperCalibration, fresh_open_fraction


class FakeReader:
    def __init__(self, port, baudrate, joint_ids):
        self.ids = joint_ids
    def read(self):
        return np.array([0.0] * 7 + ([2063 * np.pi / 2048] if len(self.ids) == 8 else []))
    def close(self):
        pass


def wait_sample(reader):
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        value, at, error, count = reader.snapshot()
        if count:
            return value, at, error, count
        time.sleep(0.005)
    raise AssertionError('mock reader did not return data')


def test_separate_gripper_channel_preserves_seven_joint_shape():
    reader = _SideReader('right', SimpleNamespace(port='fake'), baudrate=57600,
        joint_ids=tuple(range(1, 8)), signs=np.ones(7), max_joint_jump=0.35,
        stale_timeout=0.25, reader_factory=FakeReader, read_gripper=True)
    try:
        positions, _, error, _ = wait_sample(reader)
        assert positions.shape == (7,) and error is None
        ticks, at, error = reader.gripper_snapshot()
        assert ticks == 2063 and at is not None and error is None
    finally:
        reader.close()


def test_original_reader_does_not_request_gripper():
    reader = _SideReader('left', SimpleNamespace(port='fake'), baudrate=57600,
        joint_ids=tuple(range(1, 8)), signs=np.ones(7), max_joint_jump=0.35,
        stale_timeout=0.25, reader_factory=FakeReader)
    try:
        positions, _, _, _ = wait_sample(reader)
        assert positions.shape == (7,)
        assert reader._reader.ids == tuple(range(1, 8))
        assert reader.gripper_snapshot()[:2] == (None, None)
    finally:
        reader.close()


def test_gripper_calibration_is_fail_closed_and_rejects_stale():
    unverified = GripperCalibration(2063, 1457)
    with pytest.raises(ValueError, match='not been verified'):
        unverified.open_fraction(1800)
    calibrated = GripperCalibration(2063, 1457, verified=True)
    assert calibrated.open_fraction(2063) == 1.0
    assert calibrated.open_fraction(1457) == 0.0
    with pytest.raises(ValueError, match='stale'):
        fresh_open_fraction(calibrated, 1800, 1.0, 2.0, 0.25)
    with pytest.raises(ValueError, match='outside'):
        calibrated.open_fraction(2500)


def test_acceleration_limit_is_optional_and_bounds_initial_velocity():
    gate = CommandSafetyGate(1.5, 0.05, 0.01, [12] * 4 + [6] * 3, max_joint_acceleration=1.0)
    measured = np.array([0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0] * 2)
    baseline = measured[:7].copy()
    gate.validate(('left',), LEFT_COMMAND_JOINT_NAMES, baseline, measured, 1.0)
    target = baseline.copy(); target[0] += 0.2
    output = gate.validate(('left',), LEFT_COMMAND_JOINT_NAMES, target, measured, 1.01)
    assert 0.0 <= output.positions[0] - baseline[0] <= 0.000101
    gate.reset()
    assert all(np.all(v == 0) for v in gate.last_velocity.values())


def test_unverified_right_arm_is_denied_and_left_remains_available():
    side = GelloSideConfig(port='fake', expected_serial='fake',
        direction_correction=(1,) * 7, joint_sensitivity=(1.0,) * 7,
        max_relative_delta=(1.5,) * 7)
    config = GelloConfig(side, side, 57600, tuple(range(1, 8)), (1,) * 7,
        1.0, 0.25, 0.35, 0.8)
    class Operator:
        def __init__(self): self.denied = []
        def poll(self): return {'left': True, 'right': True}
        def deny(self, side, reason): self.denied.append((side, reason))
    operator = Operator()
    source = DualGelloJointInput(config, operator, FakeReader,
        read_right_gripper=True, right_motion_verified=False)
    try:
        sample = source.sample()
        assert sample.activations == {'left': True, 'right': False}
        assert operator.denied and operator.denied[0][0] == 'right'
        assert source.right_gripper_snapshot()[0] == 2063
    finally:
        source.close()


def test_optional_gripper_reader_does_not_write_torque_to_motor_8(monkeypatch):
    import sys
    import types
    from pico_bimanual_franka_teleop import gello_input
    written = []
    module = types.ModuleType('gello.dynamixel.driver')
    class Driver:
        def __init__(self, ids, **kwargs):
            self._ids = ids
            self.set_torque_mode(False)
        def set_torque_mode(self, enabled):
            written.extend(self._ids)
        def get_joints(self):
            return np.zeros(8)
        def close(self):
            pass
    module.DynamixelDriver = Driver
    monkeypatch.setitem(sys.modules, 'gello', types.ModuleType('gello'))
    monkeypatch.setitem(sys.modules, 'gello.dynamixel', types.ModuleType('gello.dynamixel'))
    monkeypatch.setitem(sys.modules, 'gello.dynamixel.driver', module)
    monkeypatch.setattr(gello_input.subprocess, 'run',
        lambda *a, **k: SimpleNamespace(returncode=1, stdout=''))
    reader = gello_input.DynamixelJointReader('fake', 57600, tuple(range(1,9)))
    try:
        assert written == list(range(1,8))
    finally:
        reader.close()


def test_acceleration_config_rejects_invalid_values():
    for value in (0.0, -1.0, float('nan'), float('inf')):
        with pytest.raises(ValueError):
            CommandSafetyGate(1.5, 0.05, 0.01, [12] * 4 + [6] * 3,
                              max_joint_acceleration=value)


def test_acceleration_limit_does_not_bypass_contact_gate():
    gate=CommandSafetyGate(1.5,0.05,0.01,[12]*4+[6]*3,max_joint_acceleration=1.0)
    measured=np.array([0.,0.,0.,-1.,0.,1.,0.]*2)
    initial=measured[:7].copy()
    gate.validate(('left',),LEFT_COMMAND_JOINT_NAMES,initial,measured,1.0)
    target=initial.copy();target[0]=.2
    output=gate.validate(('left',),LEFT_COMMAND_JOINT_NAMES,target,measured,1.01,
                         external_torques={'left':np.array([13.,0.,0.,0.,0.,0.,0.])})
    assert output.positions[0] == pytest.approx(0.)
    assert gate.pressing_joints['left'] == (1,)
