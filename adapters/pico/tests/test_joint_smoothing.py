"""Offline checks for time-based GELLO target smoothing."""
import numpy as np
import pytest
from pico_bimanual_franka_teleop.joint_mapping import RelativeJointMapper


def mapper(**kwargs):
    return RelativeJointMapper(np.full(7, -3.), np.full(7, 3.), 2.,
                               smoothing_time_constant=0.1, **kwargs)


def test_smoothing_uses_elapsed_time_and_reduces_step():
    m = mapper()
    m.update(np.zeros(7), True, np.zeros(7), now=0.)
    target = m.update(np.ones(7), True, np.zeros(7), now=0.1)
    np.testing.assert_allclose(target, 1 - np.exp(-1))
    split = mapper()
    split.update(np.zeros(7), True, np.zeros(7), now=0.)
    split.update(np.ones(7), True, np.zeros(7), now=0.04)
    np.testing.assert_allclose(split.update(np.ones(7), True, np.zeros(7), now=0.1), target)


def test_disengage_discards_history_and_reanchors_to_measurement():
    m = mapper()
    m.update(np.zeros(7), True, np.zeros(7), now=0.)
    m.update(np.ones(7), True, np.zeros(7), now=0.1)
    assert m.update(np.ones(7), False, np.zeros(7), now=0.2) is None
    np.testing.assert_allclose(m.update(np.ones(7), True, np.full(7, 0.3), now=0.3), 0.3)


def test_velocity_limit_still_applies():
    m = mapper(max_target_velocity=0.2)
    m.update(np.zeros(7), True, np.zeros(7), now=0.)
    target = m.update(np.ones(7), True, np.zeros(7), now=0.1)
    assert np.max(np.abs(target)) <= 0.020000001


@pytest.mark.parametrize('tau', [-1., float('nan'), float('inf')])
def test_invalid_time_constant_rejected(tau):
    with pytest.raises(ValueError):
        RelativeJointMapper(np.full(7, -3.), np.full(7, 3.), 2., smoothing_time_constant=tau)
