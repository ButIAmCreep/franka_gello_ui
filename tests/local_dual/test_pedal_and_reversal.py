from concurrent.futures import Future
from types import SimpleNamespace

from teleop_runtime.local_dual import foot_pedals
from teleop_runtime.local_dual.hand_gate import HandGate, HandGateConfig
from teleop_runtime.local_dual.hand_supervisor import HandSupervisor
from teleop_runtime.local_dual.ros_hand_adapter import RosHandAdapter


def test_pedals_start_once_stop_and_request_ready(monkeypatch):
    calls = []
    state = {'active': False, 'can_start': True}
    def request(port, command):
        calls.append((port, command))
        return dict(state) if command == 'status' else {}
    monkeypatch.setattr(foot_pedals, 'request', request)
    monkeypatch.setattr(foot_pedals, 'move_ready', lambda: calls.append(('arm', 'move_ready')))
    foot_pedals.handle_key(foot_pedals.KEY_A)
    state.update(active=True, can_start=False)
    foot_pedals.handle_key(foot_pedals.KEY_A)
    foot_pedals.handle_key(foot_pedals.KEY_B)
    foot_pedals.handle_key(foot_pedals.KEY_C)
    assert calls == [(5592, 'status'), (5592, 'start'), (5592, 'status'),
                     ('arm', 'move_ready'), (5592, 'stop')]


def test_reversal_survives_small_opposite_jitter_and_reports_terminal():
    class Driver:
        def __init__(self): self.stops = 0
        def request_move(self, width, speed): return 'goal'
        def stop(self): self.stops += 1
    driver = Driver()
    gate = HandGate(HandGateConfig(.08, .1, .25, .25, .08, True, True))
    results = []
    supervisor = HandSupervisor(gate, driver, lambda *_: None,
        result_callback=lambda goal, success, **kw: results.append((goal, success, kw)))
    def tick(t, fraction):
        return supervisor.update(engaged=True, now=t, input_fraction=fraction,
            input_time=t, measured_width_m=.08, state_time=t)
    tick(1.00, 1.0)
    tick(1.01, .25)
    supervisor.goal_accepted('goal', 1.02)
    tick(1.03, .27)   # 1.6 mm back
    tick(1.04, .265)  # small jitter toward the original direction
    assert driver.stops == 0
    tick(1.05, .28)   # 2.4 mm back from the original minimum
    assert driver.stops == 1 and results == []
    supervisor.goal_result('goal', False)
    assert results == [('goal', False, {'cancelled': True})]


def test_stop_before_acceptance_keeps_goal_until_terminal_result():
    class Action:
        def server_is_ready(self): return True
        def send_goal_async(self, goal, goal_uuid=None):
            self.future = Future()
            return self.future
    class Stop:
        def __init__(self): self.futures = []
        def service_is_ready(self): return True
        def call_async(self, request):
            future = Future(); self.futures.append(future); return future
    class Handle:
        accepted = True
        def __init__(self): self.result = Future()
        def get_result_async(self): return self.result
    class Move:
        class Goal: pass
    class Trigger:
        class Request: pass
    class UUID:
        def __init__(self): self.uuid = []
    action, stop = Action(), Stop()
    adapter = RosHandAdapter(action, stop, Move, Trigger, UUID, max_width_m=.08, max_speed_m_s=.1)
    received = []
    supervisor = SimpleNamespace(goal_accepted=lambda *a: None,
        goal_result=lambda *a, **kw: received.append((a, kw)))
    goal = adapter.request_move(.04, .1)
    adapter.stop()
    handle = Handle()
    action.future.set_result(handle)
    adapter.drain(supervisor, now=1.0)
    stop.futures[0].set_result(SimpleNamespace(success=True))
    adapter.drain(supervisor, now=1.1)
    stop.futures[1].set_result(SimpleNamespace(success=True))
    adapter.drain(supervisor, now=1.2)
    assert not adapter.ready_for_goal()
    handle.result.set_result(SimpleNamespace(status=6, result=SimpleNamespace(success=False)))
    adapter.drain(supervisor, now=1.3)
    assert not adapter.waiting_for_fresh_stop_feedback(1_300_000_000,1_300_000_000)
    assert adapter.ready_for_goal() and received == [((goal, False), {})]
