# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
The MoveToPosition action: accept, preempt, run, brake.

READS: self._current_goal_handle, self._goal_lock, self._lang,
  self._limit_neg_rad, self._limit_pos_rad, self._motor_pos_rad,
  self._tunables, self.cli_esp32_set_pos, self.pub_vel
WRITES: self._current_goal_handle, self._current_target_rad
CALLS: self._call_esp32 (FirmwareLinkMixin), self._estop_active (SafetyMixin),
  self._paused (SafetyMixin), self._publish_event (StateReportMixin),
  self._set_position_target (FirmwareLinkMixin), self.get_logger (Node)
"""

import math
import time

from nema_bench.i18n import tr
from nema_bench_interfaces.action import MoveToPosition
from nema_bench_interfaces.srv import Esp32SetPositionTarget
from rclpy.action import CancelResponse, GoalResponse
from std_msgs.msg import Float32


class MoveActionMixin:
    """Callbacks and execution of the MoveToPosition action."""

    # ---- Accept, preempt, cancel ----

    def _goal_callback(self, goal_request):
        """
        Decide whether to accept a new goal; called by the action server.

        A goal is refused only in ESTOP.
        """
        if self._estop_active:
            self.get_logger().warn(
                f'Goal REJECT (estop): target={goal_request.target_rad:+.3f} rad')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _handle_accepted(self, goal_handle):
        """
        Start an accepted goal, aborting the one in flight; called by the server.

        The new goal becomes the current one before it executes.
        """
        # Preemption: a goal in flight is aborted before the new one starts.
        with self._goal_lock:
            prev = self._current_goal_handle
            if prev is not None and prev.is_active:
                self.get_logger().info('Preempting previous MoveToPosition goal')
                prev.abort()
            self._current_goal_handle = goal_handle
        # execute() runs _execute_move in another thread, thanks to the reentrant
        # callback group and the multi-threaded executor of main().
        goal_handle.execute()

    def _cancel_callback(self, goal_handle):
        """Accept every cancel request; called by the action server."""
        return CancelResponse.ACCEPT

    # ---- Run ----

    def _execute_move(self, goal_handle):
        """
        Run one goal: send the target, then follow the motor until it ends.

        Called by the action server in its own thread. The loop runs every
        feedback_period_s and ends, in this priority, with `estop`, `paused`,
        `canceled`, `preempted`, `timeout` or `completed`; only `completed`
        succeeds. After `estop`, `canceled` and `timeout` it brakes. Returns the
        result with the final position and the elapsed time.
        """
        # Snapshot at start: this goal uses the tunables and limits in effect at
        # this moment. A change on /system_config/changes during the move applies
        # to the next goal.
        snap_lim_neg = self._limit_neg_rad
        snap_lim_pos = self._limit_pos_rad
        snap_tolerance = self._tunables['goal_tolerance_rad']
        snap_timeout = self._tunables['goal_timeout_s']
        snap_feedback = self._tunables['feedback_period_s']

        target = max(snap_lim_neg, min(snap_lim_pos,
                                       float(goal_handle.request.target_rad)))
        initial_pos = self._motor_pos_rad
        total_distance = abs(target - initial_pos)

        # Send to the firmware with force=True: the action is an explicit operator
        # command (HOME, slider, Go degrees) that must take priority over any
        # velocity in flight. Without force=True the firmware refuses the target
        # while g_motor_moving=1 (for example after passing the limit in
        # MODE_VELOCITY) and the goal would wait until the timeout.
        self._set_position_target(target, force=True)
        self.get_logger().info(
            f'Goal accepted: target={math.degrees(target):+.1f}° '
            f'(dist {math.degrees(total_distance):.1f}°)')
        self._publish_event(tr(self._lang, 'ev_move_started').format(
            t=math.degrees(target), dist=math.degrees(total_distance)))

        feedback = MoveToPosition.Feedback()
        start_t = time.monotonic()
        success = False
        reason = 'unknown'

        while True:
            # Exits, in priority order
            if self._estop_active:
                reason = 'estop'
                self._stop_at_current()
                break
            if self._paused:
                reason = 'paused'
                # _do_play_toggle has already braked the motor.
                break
            if goal_handle.is_cancel_requested:
                reason = 'canceled'
                self._stop_at_current()
                break
            if not goal_handle.is_active:
                # Aborted from outside: a new goal preempted this one.
                reason = 'preempted'
                break
            if time.monotonic() - start_t > snap_timeout:
                reason = 'timeout'
                self._stop_at_current()
                break

            cur = self._motor_pos_rad
            distance = abs(target - cur)

            if distance < snap_tolerance:
                success = True
                reason = 'completed'
                break

            feedback.current_pos_rad = cur
            feedback.distance_remaining_rad = distance
            feedback.progress_pct = (
                max(0.0, min(1.0, (total_distance - distance) / total_distance))
                if total_distance > 1e-6 else 1.0
            )
            goal_handle.publish_feedback(feedback)
            time.sleep(snap_feedback)

        result = MoveToPosition.Result()
        result.success = success
        result.reason = reason
        result.final_pos_rad = self._motor_pos_rad
        result.elapsed_s = time.monotonic() - start_t

        # Set the final state of the goal, only if it is still active: a goal
        # aborted from outside cannot change state again.
        if goal_handle.is_active:
            if success:
                goal_handle.succeed()
            elif reason == 'canceled':
                goal_handle.canceled()
            else:
                goal_handle.abort()

        self.get_logger().info(
            f'Goal {reason}: pos={math.degrees(result.final_pos_rad):+.1f}° '
            f'in {result.elapsed_s:.2f}s')
        self._publish_event(tr(self._lang, 'ev_move_done').format(
            reason=tr(self._lang, 'reason_' + reason),
            pos=math.degrees(result.final_pos_rad), secs=result.elapsed_s))
        return result

    # ---- Brake and abort ----

    def _abort_active_goal(self):
        """Abort the active MoveToPosition goal if there is one, without waiting."""
        with self._goal_lock:
            gh = self._current_goal_handle
            if gh is not None and gh.is_active:
                gh.abort()

    def _stop_at_current(self):
        """
        Brake softly: velocity 0 and the firmware target at the present position.

        Does not touch the state machine. Called by the move loop on `estop`,
        `canceled` and `timeout`.
        """
        cur = self._motor_pos_rad
        self.pub_vel.publish(Float32(data=0.0))
        req = Esp32SetPositionTarget.Request()
        req.target_rad = float(cur)
        req.force = True
        self._call_esp32(self.cli_esp32_set_pos, req, 'set_pos(stop_anchor)')
        self._current_target_rad = cur
