import pytest
from types import SimpleNamespace
from teleop_runtime.local_dual.hand_feedback import measured_width


def msg(names=('f1','f2'), positions=(.02,.02), sec=10, nanosec=0):
    return SimpleNamespace(name=list(names),position=list(positions),
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec,nanosec=nanosec)))


def test_verified_fingers_width_and_header_freshness():
    assert measured_width(msg(),('f1','f2'),now_ros_ns=10100000000,max_age_ns=250000000,max_width_m=.08)==pytest.approx(.04)


def test_invalid_missing_stale_or_outside_are_rejected():
    args={'now_ros_ns':10100000000,'max_age_ns':250000000,'max_width_m':.08}
    for m in [msg(names=('f1','f1')),msg(positions=(.1,.1)),msg(sec=9),msg(sec=11),msg(positions=(float('nan'),.02))]:
        with pytest.raises(ValueError): measured_width(m,('f1','f2'),**args)
