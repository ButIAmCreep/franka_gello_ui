import pytest
from teleop_runtime.local_dual.hand_gate import HandGate, HandGateConfig
from teleop_runtime.local_dual.hand_supervisor import HandSupervisor


class Driver:
    def __init__(self): self.moves=[]; self.stops=0
    def request_move(self, width, speed): self.moves.append((width,speed)); return 'goal-1'
    def stop(self): self.stops += 1


def setup():
    d=Driver(); g=HandGate(HandGateConfig(max_width_m=.08,max_speed_m_s=.02,
      source_timeout_s=.25,state_timeout_s=.25,max_initial_delta_m=.005,
      input_calibration_verified=True,hardware_limits_verified=True))
    accepted=[]
    return d,HandSupervisor(g,d,lambda goal,width:accepted.append((goal,width))),accepted


def step(s, now, fraction, engaged=True, input_time=None):
    return s.update(engaged=engaged, now=now, input_fraction=fraction,
        input_time=now if input_time is None else input_time,
        measured_width_m=.04, state_time=now)


def test_only_driver_accepted_goals_are_reported():
    d,s,accepted=setup()
    step(s,1.0,.5)
    step(s,1.1,1.0)
    assert len(d.moves)==1 and accepted==[]
    s.goal_accepted('goal-1',1.11)
    assert accepted==[('goal-1',pytest.approx(.08))]


def test_stale_input_stops_and_late_ack_is_not_recorded():
    d,s,accepted=setup()
    step(s,1.0,.5); step(s,1.1,1.0)
    step(s,2.0,1.0,input_time=1.0)
    assert d.stops==1
    s.goal_accepted('goal-1',2.01)
    assert accepted==[]


def test_late_ack_without_tick_is_rejected():
    d,s,accepted=setup()
    step(s,1.0,.5); step(s,1.1,1.0)
    s.goal_accepted('goal-1',2.0)
    assert accepted==[] and d.stops==1


def test_release_stops_outstanding_goal():
    d,s,accepted=setup()
    step(s,1.0,.5); step(s,1.1,1.0)
    step(s,1.2,.5,engaged=False)
    assert d.stops==1


def test_pending_goal_does_not_advance_unissued_targets():
    d,s,accepted=setup()
    step(s,1.0,.5); step(s,1.1,1.0)
    s.goal_accepted('goal-1',1.11)
    for t in (1.2,1.3,1.4,1.5,1.6): step(s,t,1.0)
    assert len(d.moves)==1
    s.goal_result('goal-1', True)
    s.update(engaged=True, now=1.7, input_fraction=1.0, input_time=1.7,
             measured_width_m=.042, state_time=1.7)
    assert len(d.moves)==2
    assert d.moves[1][0] == pytest.approx(.08)


def test_unexpected_late_acceptance_requests_stop():
    d,s,accepted=setup()
    step(s,1.0,.5); step(s,1.1,1.0)
    step(s,2.0,1.0,input_time=1.0)
    s.goal_accepted('goal-1',2.01)
    assert d.stops==2 and accepted==[] and s.gate.fault


def test_acceptance_audit_failure_requests_stop():
    d=Driver(); g=HandGate(HandGateConfig(max_width_m=.08,max_speed_m_s=.02,
      source_timeout_s=.25,state_timeout_s=.25,max_initial_delta_m=.005,
      input_calibration_verified=True,hardware_limits_verified=True))
    def fail(*args): raise RuntimeError('recording not available')
    s=HandSupervisor(g,d,fail)
    step(s,1.0,.5); step(s,1.1,1.0)
    with pytest.raises(RuntimeError): s.goal_accepted('goal-1',1.11)
    assert d.stops==1 and g.fault


def test_pending_goal_timeout_requests_stop_even_with_fresh_input():
    d,s,accepted=setup()
    step(s,1.0,.5);step(s,1.1,1.0);s.goal_accepted('goal-1',1.11)
    step(s,5.2,1.0)
    assert d.stops==1 and s.gate.fault


def test_correlated_driver_completion_is_reported_with_outcome():
    d=Driver(); g=HandGate(HandGateConfig(max_width_m=.08,max_speed_m_s=.02,
      source_timeout_s=.25,state_timeout_s=.25,max_initial_delta_m=.005,
      input_calibration_verified=True,hardware_limits_verified=True))
    completions=[]
    s=HandSupervisor(g,d,lambda *_:None,
      result_callback=lambda goal,succeeded:completions.append((goal,succeeded)))
    step(s,1.0,.5); step(s,1.1,1.0); s.goal_accepted('goal-1',1.11)
    s.goal_result('unrelated-goal',False)
    assert completions==[]
    s.goal_result('goal-1',True)
    assert completions==[('goal-1',True)]
