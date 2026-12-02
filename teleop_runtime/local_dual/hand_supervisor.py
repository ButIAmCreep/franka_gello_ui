"""Driver-neutral supervisor; it neither owns ROS nor starts hardware.

All update/goal callbacks must be serialized by the caller. The driver must
queue callbacks until request_move returns, and stop() must request a stop of
any pending or active goal. A stop request is not proof of a physical stop.
"""
from __future__ import annotations
import math
from .hand_gate import HandGate


class HandSupervisor:
    def __init__(self, gate: HandGate, driver, accepted_callback, *, result_callback=None,
                 tolerance_m=0.0005, reversal_threshold_m=0.002, goal_timeout_s=4.0):
        if (not math.isfinite(tolerance_m) or tolerance_m <= 0 or
                not math.isfinite(reversal_threshold_m) or reversal_threshold_m <= 0 or
                not math.isfinite(goal_timeout_s) or goal_timeout_s <= 0):
            raise ValueError('tolerances and goal timeout must be finite and positive')
        self.gate = gate
        self.driver = driver
        self.accepted_callback = accepted_callback
        self.result_callback = result_callback
        self.tolerance_m = tolerance_m
        self.reversal_threshold_m = reversal_threshold_m
        self.goal_timeout_s = goal_timeout_s
        self._goal = None
        self._goal_width = None
        self._goal_direction = 0
        self._deadline = None
        self._goal_timeout_at = None
        self._reported = False
        self._last_desired_width = None
        self._reverse_anchor_width = None
        self._reverse_stop_pending = False
        self._cancelled_goals = set()

    def _clear_goal_state(self):
        self._goal = None
        self._goal_width = None
        self._goal_direction = 0
        self._deadline = None
        self._goal_timeout_at = None
        self._reported = False
        self._reverse_anchor_width = None
        self._reverse_stop_pending = False

    def _observe_reversal(self, desired):
        self._last_desired_width = desired
        if self._goal is None or self._goal_direction == 0:
            self._reverse_anchor_width = None
            return False
        # Track the furthest input in the current motion direction. Encoder
        # jitter within a reversal must not repeatedly reset its distance.
        if self._reverse_anchor_width is None:
            self._reverse_anchor_width = desired
        progress = (desired - self._reverse_anchor_width) * self._goal_direction
        if progress > 0:
            self._reverse_anchor_width = desired
            if not self._reported:
                self._reverse_stop_pending = False
        elif progress <= -self.reversal_threshold_m:
            self._reverse_stop_pending = True
            return True
        return False

    def _stop(self):
        if self._goal is not None:
            try:
                self.driver.stop()
                if self._reported:
                    self._cancelled_goals.add(self._goal)
            finally:
                self._clear_goal_state()

    def update(self, *, engaged, now, input_fraction, input_time,
               measured_width_m, state_time):
        pending = self._goal is not None
        last_width, last_time = self.gate._last_width, self.gate._last_time
        first_sample = last_width is None
        target = self.gate.update(engaged=engaged, now=now, input_fraction=input_fraction,
                                  input_time=input_time, measured_width_m=measured_width_m,
                                  state_time=state_time)
        if target is not None and pending:
            # Do not advance the command anchor while a previous goal is pending.
            self.gate._last_width, self.gate._last_time = last_width, last_time
        if target is None:
            self._stop()
            return None
        if self._goal_timeout_at is not None and now > self._goal_timeout_at:
            self.gate._fail('hand driver goal did not complete in time')
            self._stop()
            return None
        self._deadline = min(input_time + self.gate.config.source_timeout_s,
                             state_time + self.gate.config.state_timeout_s)
        desired = input_fraction * self.gate.config.max_width_m
        reversal_detected = self._observe_reversal(desired)
        if first_sample:
            return target
        # The verified endpoint mapping is absolute. The Franka driver enforces
        # speed for a Move goal; the gate above still checks alignment and age.
        if self._goal is not None:
            # Stop only after a meaningful input reversal. If the Move goal is
            # still awaiting acceptance, defer the stop until acceptance so a
            # stop cannot race ahead of the command it is meant to stop.
            if reversal_detected and self._reported:
                self._stop()
            return desired
        if not getattr(self.driver, 'ready_for_goal', lambda: True)():
            return desired
        if abs(desired - measured_width_m) <= self.tolerance_m:
            return desired
        target = desired
        try:
            goal = self.driver.request_move(target, self.gate.config.max_speed_m_s)
            if goal is None:
                raise RuntimeError('driver did not supply a goal identifier')
        except Exception:
            self.gate._fail('driver request failed')
            raise
        self._goal = goal
        self._goal_width = target
        self._goal_direction = 1 if target > measured_width_m else -1
        self._reverse_anchor_width = desired
        self._reported = False
        return target

    def goal_accepted(self, goal, now):
        if self._goal is None or goal != self._goal:
            self.gate._fail('unexpected driver acceptance')
            try:
                self.driver.stop()
            finally:
                self._clear_goal_state()
            return
        if self._reported:
            return
        if not isinstance(now, (int, float)) or isinstance(now, bool) or not math.isfinite(now) or self._deadline is None or now > self._deadline:
            self.gate._fail('driver acceptance arrived after input or state expiry')
            self._stop()
            return
        try:
            self.accepted_callback(goal, self._goal_width)
        except Exception:
            self.gate._fail('failed to record accepted action')
            self._stop()
            raise
        self._reported = True
        self._goal_timeout_at = now + self.goal_timeout_s
        if self._reverse_stop_pending:
            self._stop()

    def goal_result(self, goal, succeeded: bool, *, result_received=True):
        if goal in self._cancelled_goals:
            self._cancelled_goals.remove(goal)
            if self.result_callback is not None:
                try:
                    self.result_callback(goal, bool(succeeded), cancelled=bool(result_received))
                except Exception:
                    self.gate._fail('failed to record cancelled hand driver result')
                    raise
            if not result_received:
                self.gate._fail('cancelled driver goal result unavailable')
            return
        if goal != self._goal or self._goal is None:
            return
        if self.result_callback is not None:
            try:
                self.result_callback(goal, bool(succeeded))
            except Exception:
                self.gate._fail('failed to record hand driver result')
                self._stop()
                raise
        if not succeeded or not self._reported:
            self.gate._fail('driver goal failed or was not accepted')
            self._stop()
            return
        self._clear_goal_state()
