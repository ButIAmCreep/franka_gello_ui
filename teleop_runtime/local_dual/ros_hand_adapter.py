"""ROS action adapter, dependency-injected for offline checks.

This module creates no nodes and connects no hardware. Callbacks only enqueue
results; a single executor must call drain() in the same thread as the hand
supervisor. Stopping is a request, not proof of physical stop.
"""
from __future__ import annotations
from collections import deque
import math
import threading
import uuid


class RosHandAdapter:
    def __init__(self, action_client, stop_client, move_type, trigger_type, uuid_type,
                 *, max_width_m: float, max_speed_m_s: float):
        if any(not math.isfinite(v) or v <= 0 for v in (max_width_m, max_speed_m_s)):
            raise ValueError('invalid hand driver limits')
        self.action, self.stop_client = action_client, stop_client
        self.move_type, self.trigger_type, self.uuid_type = move_type, trigger_type, uuid_type
        self.max_width_m, self.max_speed_m_s = max_width_m, max_speed_m_s
        self._goals = {}
        self._events = deque()
        self._lock = threading.Lock()
        self._stop_inflight = False
        self._stop_again = False
        self._stop_completed_ns = None

    def _enqueue(self, event):
        with self._lock:
            self._events.append(event)

    def ready_for_goal(self):
        return not self._goals and not self._stop_inflight and not self._stop_again and self._stop_completed_ns is None

    def waiting_for_fresh_stop_feedback(self, now_ns, feedback_ns):
        """Block replacement goals until fresh feedback follows stop or success."""
        if self._stop_inflight or self._stop_again:
            return True
        if self._stop_completed_ns is None:
            return False
        if feedback_ns is not None and feedback_ns > self._stop_completed_ns:
            self._stop_completed_ns = None
            return False
        if now_ns - self._stop_completed_ns > 3_000_000_000:
            raise RuntimeError('no fresh gripper feedback after action or stop')
        return True

    def request_move(self, width: float, speed: float):
        if any(isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v) for v in (width, speed)):
            raise ValueError('nonfinite hand goal')
        if not 0 <= width <= self.max_width_m or not 0 < speed <= self.max_speed_m_s:
            raise ValueError('hand goal outside verified limits')
        if self._goals:
            raise RuntimeError('another hand goal is pending')
        if not self.action.server_is_ready() or not self.stop_client.service_is_ready():
            raise RuntimeError('hand action or stop service unavailable')
        identifier = uuid.uuid4()
        ros_uuid = self.uuid_type()
        ros_uuid.uuid = list(identifier.bytes)
        goal = self.move_type.Goal()
        goal.width, goal.speed = float(width), float(speed)
        key = identifier.hex
        self._goals[key] = {'handle': None, 'cancelled': False}
        try:
            future = self.action.send_goal_async(goal, goal_uuid=ros_uuid)
            future.add_done_callback(lambda f: self._enqueue(('ack', key, f)))
        except Exception:
            self._goals.pop(key, None)
            raise
        return key

    def _request_stop(self):
        if self._stop_inflight:
            self._stop_again = True
            return
        if not self.stop_client.service_is_ready():
            raise RuntimeError('hand stop service unavailable')
        future = self.stop_client.call_async(self.trigger_type.Request())
        self._stop_inflight = True
        future.add_done_callback(lambda f: self._enqueue(('stop', None, f)))

    def stop(self):
        for state in self._goals.values():
            state['cancelled'] = True
        # The Franka Move cancellation handler also calls gripper.stop().
        # Use only the stop service to avoid racing two stop commands.
        self._request_stop()

    def drain(self, supervisor, *, now: float):
        while True:
            with self._lock:
                if not self._events:
                    break
                kind, key, future = self._events.popleft()
            if kind == 'stop':
                self._stop_inflight = False
                try:
                    response = future.result()
                    if not response.success:
                        raise RuntimeError('hand stop service rejected request')
                    self._stop_completed_ns = int(now * 1_000_000_000)
                    if self._stop_again:
                        self._stop_again = False
                        self._request_stop()
                except Exception as exc:
                    supervisor.gate._fail('hand stop failed')
                    raise RuntimeError('hand stop failed; physical state unknown') from exc
                continue
            state = self._goals.get(key)
            if state is None:
                continue
            try:
                value = future.result()
            except Exception:
                self._goals.pop(key, None)
                supervisor.goal_result(key, False, result_received=False)
                continue
            if kind == 'ack':
                if not value.accepted:
                    self._goals.pop(key, None)
                    supervisor.goal_result(key, False)
                    continue
                state['handle'] = value
                if state['cancelled']:
                    # A stop may have arrived before this goal was accepted.
                    # Stop again now that the server has accepted it, and keep
                    # the goal tracked until its terminal result arrives.
                    self._request_stop()
                    result = value.get_result_async()
                    result.add_done_callback(
                        lambda f, goal_key=key: self._enqueue(('result', goal_key, f))
                    )
                    continue
                supervisor.goal_accepted(key, now)
                if state['cancelled']:
                    # Keep the action tracked until its terminal result arrives.
                    # That prevents a replacement Move from racing the stop.
                    result = value.get_result_async()
                    result.add_done_callback(
                        lambda f, goal_key=key: self._enqueue(('result', goal_key, f))
                    )
                    continue
                result = value.get_result_async()
                result.add_done_callback(lambda f, goal_key=key: self._enqueue(('result', goal_key, f)))
            else:
                self._goals.pop(key, None)
                success = value.status == 4 and bool(value.result.success)
                if success:
                    # The last observed width may predate completion. Do not
                    # issue another goal using that stale width as evidence.
                    self._stop_completed_ns = int(now * 1_000_000_000)
                supervisor.goal_result(key, success)
