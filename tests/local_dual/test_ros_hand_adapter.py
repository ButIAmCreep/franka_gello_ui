from concurrent.futures import Future
from types import SimpleNamespace
from teleop_runtime.local_dual.ros_hand_adapter import RosHandAdapter


class Move:
    class Goal:
        def __init__(self): self.width=0.; self.speed=0.


class UUID:
    def __init__(self): self.uuid=[]


class Trigger:
    class Request: pass


class Action:
    def __init__(self): self.goals=[]
    def server_is_ready(self): return True
    def send_goal_async(self,goal,goal_uuid=None):
        future=Future(); self.goals.append((goal,goal_uuid,future));return future


class Stop:
    def __init__(self): self.calls=0
    def service_is_ready(self): return True
    def call_async(self,request): self.calls+=1; return Future()


class Handle:
    def __init__(self,accepted=True): self.accepted=accepted;self.result=Future();self.cancelled=0
    def get_result_async(self): return self.result
    def cancel_goal_async(self): self.cancelled+=1;return Future()


class Supervisor:
    def __init__(self): self.accepted=[];self.results=[]
    def goal_accepted(self,goal,now): self.accepted.append((goal,now))
    def goal_result(self,goal,succeeded): self.results.append((goal,succeeded))


def test_acceptance_and_result_are_delivered_only_after_callbacks_drained():
    action,stop,supervisor=Action(),Stop(),Supervisor()
    adapter=RosHandAdapter(action,stop,Move,Trigger,UUID,max_width_m=.08,max_speed_m_s=.02)
    goal=adapter.request_move(.04,.02);handle=Handle();action.goals[0][2].set_result(handle)
    assert supervisor.accepted==[]
    adapter.drain(supervisor,now=1.0)
    assert supervisor.accepted==[(goal,1.0)]
    handle.result.set_result(SimpleNamespace(status=4,result=SimpleNamespace(success=True)))
    adapter.drain(supervisor,now=1.1)
    assert supervisor.results==[(goal,True)]


def test_late_accepted_goal_after_stop_reissues_stop_after_response():
    class TrackedStop(Stop):
        def __init__(self): super().__init__(); self.futures=[]
        def call_async(self,request):
            self.calls+=1; future=Future(); self.futures.append(future); return future
    action,stop,supervisor=Action(),TrackedStop(),Supervisor()
    adapter=RosHandAdapter(action,stop,Move,Trigger,UUID,max_width_m=.08,max_speed_m_s=.02)
    adapter.request_move(.04,.02); adapter.stop(); handle=Handle(); action.goals[0][2].set_result(handle)
    adapter.drain(supervisor,now=1.0)
    assert handle.cancelled==0 and stop.calls==1 and supervisor.accepted==[]
    stop.futures[0].set_result(SimpleNamespace(success=True))
    adapter.drain(supervisor,now=1.1)
    assert stop.calls==2


def test_invalid_goal_never_reaches_action_client():
    import pytest
    action,stop=Action(),Stop()
    adapter=RosHandAdapter(action,stop,Move,Trigger,UUID,max_width_m=.08,max_speed_m_s=.02)
    for width,speed in [(-.01,.01),(.09,.01),(.04,.03),(float('nan'),.01)]:
        with pytest.raises(ValueError): adapter.request_move(width,speed)
    assert action.goals==[]


def test_active_goal_stop_uses_stop_service_without_action_cancel():
    action,stop,supervisor=Action(),Stop(),Supervisor()
    adapter=RosHandAdapter(action,stop,Move,Trigger,UUID,max_width_m=.08,max_speed_m_s=.02)
    adapter.request_move(.04,.02);handle=Handle();action.goals[0][2].set_result(handle)
    adapter.drain(supervisor,now=1.0)
    adapter.stop()
    assert stop.calls==1 and handle.cancelled==0


def test_retarget_waits_for_old_result_and_stop_ack():
    from teleop_runtime.local_dual.hand_gate import HandGate, HandGateConfig
    from teleop_runtime.local_dual.hand_supervisor import HandSupervisor
    class TrackedStop(Stop):
        def __init__(self): super().__init__(); self.futures=[]
        def call_async(self, request):
            self.calls+=1; future=Future(); self.futures.append(future); return future
    action, stop = Action(), TrackedStop()
    adapter=RosHandAdapter(action,stop,Move,Trigger,UUID,max_width_m=.08,max_speed_m_s=.1)
    gate=HandGate(HandGateConfig(.08,.1,.25,.25,.005,True,True))
    sup=HandSupervisor(gate,adapter,lambda *_:None)
    def tick(t, fraction, measured):
        return sup.update(engaged=True, now=t, input_fraction=fraction, input_time=t,
                          measured_width_m=measured, state_time=t)
    tick(1.,1.,.08); tick(1.1,0.,.08)
    handle=Handle(); action.goals[0][2].set_result(handle); adapter.drain(sup,now=1.11)
    tick(1.2,1.,.07)
    assert stop.calls==1 and handle.cancelled==0
    handle.result.set_result(SimpleNamespace(status=6,result=SimpleNamespace(success=False)))
    adapter.drain(sup,now=1.21)
    tick(1.22,1.,.07)
    assert len(action.goals)==1
    stop.futures[0].set_result(SimpleNamespace(success=True)); adapter.drain(sup,now=1.23)
    assert not adapter.waiting_for_fresh_stop_feedback(1_240_000_000,1_240_000_000)
    tick(1.24,1.,.07)
    assert len(action.goals)==2 and action.goals[1][0].width==.08


def test_stop_service_failure_remains_a_fault():
    import pytest
    class TrackedStop(Stop):
        def call_async(self,request): self.future=Future(); return self.future
    class Gate:
        def __init__(self): self.fault=None
        def _fail(self,reason): self.fault=reason
    action,stop=Action(),TrackedStop()
    sup=SimpleNamespace(gate=Gate())
    adapter=RosHandAdapter(action,stop,Move,Trigger,UUID,max_width_m=.08,max_speed_m_s=.1)
    adapter.stop(); stop.future.set_result(SimpleNamespace(success=False))
    with pytest.raises(RuntimeError,match='physical state unknown'): adapter.drain(sup,now=1.)
    assert sup.gate.fault=='hand stop failed'


def test_stop_requires_feedback_after_ack_before_new_goal():
    action, stop = Action(), Stop()
    adapter = RosHandAdapter(action,stop,Move,Trigger,UUID,max_width_m=.08,max_speed_m_s=.02)
    adapter._stop_completed_ns = 1_000_000_000
    assert not adapter.ready_for_goal()
    assert adapter.waiting_for_fresh_stop_feedback(1_100_000_000, 999_000_000)
    assert not adapter.waiting_for_fresh_stop_feedback(1_200_000_000, 1_100_000_000)
    assert adapter.ready_for_goal()
    adapter._stop_completed_ns = 1_000_000_000
    import pytest
    with pytest.raises(RuntimeError, match='no fresh gripper feedback'):
        adapter.waiting_for_fresh_stop_feedback(4_000_000_001, 999_000_000)


def test_successful_move_waits_for_new_width_before_next_goal():
    action, stop, supervisor = Action(), Stop(), Supervisor()
    adapter = RosHandAdapter(action, stop, Move, Trigger, UUID, max_width_m=.08, max_speed_m_s=.02)
    adapter.request_move(.04,.02)
    handle = Handle(); action.goals[0][2].set_result(handle)
    adapter.drain(supervisor, now=1.0)
    handle.result.set_result(SimpleNamespace(status=4, result=SimpleNamespace(success=True)))
    adapter.drain(supervisor, now=2.0)
    assert not adapter.ready_for_goal()
    assert adapter.waiting_for_fresh_stop_feedback(2_010_000_000, 1_990_000_000)
    assert not adapter.waiting_for_fresh_stop_feedback(2_020_000_000, 2_010_000_000)
    assert adapter.ready_for_goal()
