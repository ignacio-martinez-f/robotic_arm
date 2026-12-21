# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Play, pause and stop, and /playback_state.

~/set_playback and an action's cancel reach whatever is running, goal or
routine. /playback_state carries the routine in progress, the action within
it, its progress by trajectory time and what a wait holds still for.

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _activity _exec_t0 _executing _pb_actions _pb_index _pb_laps _pb_routine
       _pb_total _playback_pub
WRITES _act_base _act_dur _act_held _act_hold_t0 _act_t0 _pause_t _pb_action
       _pb_paused _pb_state _pb_stop _pb_waiting
CALLS  _interrupt
"""

from rclpy.action import CancelResponse

from barc_interfaces.action import ExecuteRoutine
from barc_interfaces.msg import ExecutionState
from barc_interfaces.msg import PlaybackState
from barc_interfaces.srv import SetPlayback


class PlaybackMixin:
    """Play, pause and stop, and /playback_state."""

    # ---- Playback ----

    def _set_waiting(self, text):
        """What a wait holds still for, shown in /playback_state; publishes on change."""
        if text != self._pb_waiting:
            self._pb_waiting = text
            self._publish_playback()

    def _srv_playback(self, req, res):
        """Play, pause and stop, for whatever is running.

        Deliberately not routine-only. A single goal can take as long to cross the
        workspace as a short routine, and an operator watching the arm head
        somewhere they did not intend should not have to know which of the two
        they started in order to stop it.
        """
        routine = self._activity == ExecutionState.ACTIVITY_ROUTINE
        running = routine or self._activity == ExecutionState.ACTIVITY_GOAL

        if not running and req.command != SetPlayback.Request.CMD_STOP:
            res.success, res.message = False, "nothing is running"
            res.state = self._pb_state
            return res

        if req.command == SetPlayback.Request.CMD_PAUSE:
            self._pause_t = self.get_clock().now()
            self._pb_paused.clear()
            if self._act_hold_t0 is None:
                self._act_hold_t0 = self._pause_t
            if routine:
                # A routine holds where the arm is if a trajectory is executing,
                # and play replans the rest of the run along the same path
                # (_do_segment). During planning or a tool action nothing is
                # moving: it holds when that ends, before the next motion.
                # Interrupting those would only cut short work that has to be
                # done again.
                self._set_playback(PlaybackState.STATE_PAUSED)
                if self._executing:
                    self._interrupt()
            else:
                # A goal holds where it is and play replans from there.
                self._interrupt()
            res.success, res.message = True, "paused"
        elif req.command == SetPlayback.Request.CMD_PLAY:
            if self._act_hold_t0 is not None:
                self._act_held += (self.get_clock().now() - self._act_hold_t0).nanoseconds / 1e9
                self._act_hold_t0 = None
            self._pb_paused.set()
            if routine:
                self._set_playback(PlaybackState.STATE_PLAYING)
            res.success, res.message = True, "playing"
        elif req.command == SetPlayback.Request.CMD_STOP:
            # Stop is an operating decision, not an estop: what was loaded is
            # dropped and the arm winds down, with no latch to clear. It takes
            # effect NOW, mid-trajectory, because an operator pressing stop does
            # not mean "stop at the next convenient point".
            self._pb_stop = True
            self._pb_paused.set()          # release a paused loop so it can exit
            self._interrupt()
            res.success, res.message = True, "stopping"
        else:
            res.success, res.message = False, f"unknown command {req.command}"
        res.state = self._pb_state
        return res

    def _on_cancel(self, handle):
        """Accept a cancel AND act on it.

        Accepting alone only lets the action report that it was cancelled; the
        coroutine is still blocked on a motion that has no reason to end early,
        so the arm would carry on to wherever it was going.
        """
        self._pb_stop = True
        self._pb_paused.set()
        self._interrupt()
        return CancelResponse.ACCEPT

    def _set_playback(self, state):
        """Set the playback state (PlaybackState.STATE_*) and publish it."""
        self._pb_state = state
        self._publish_playback()

    def _start_action(self, step):
        """The action that holds `step` is now the one in progress."""
        for n, (_, first, last) in enumerate(self._pb_actions):
            if first <= step <= last:
                self._pb_action = n
                break
        self._act_t0 = self.get_clock().now()
        self._act_held = 0.0
        self._act_hold_t0 = None if self._pb_paused.is_set() else self._act_t0
        self._act_base = 0.0
        self._act_dur = 0.0
        self._publish_playback()

    @staticmethod
    def _duration(traj):
        """[s] from the start of a trajectory to its last point."""
        if not traj.points:
            return 0.0
        t = traj.points[-1].time_from_start
        return t.sec + t.nanosec * 1e-9

    def _act_progress(self):
        """[0, 1] along the run of moves in progress, or -1 for a tool action.

        By trajectory time: the controller follows the plan's timing, so the
        time since execution started over the plan's length is how far along
        it the arm is, and it needs nothing from the arm to know it."""
        if not self._pb_actions:
            return 0.0
        if self._pb_actions[self._pb_action][0] != "move":
            return -1.0
        if not self._executing or self._act_dur <= 0.0:
            return self._act_base
        t = (self.get_clock().now() - self._exec_t0).nanoseconds / 1e9
        return self._act_base + (1.0 - self._act_base) * min(1.0, max(0.0, t / self._act_dur))

    def _tick_playback(self):
        """Timer callback (5 Hz): republish the playback state while a routine is
        loaded, so the progress bar moves between events."""
        if self._pb_state != PlaybackState.STATE_IDLE:
            self._publish_playback()

    def _playback_msg(self):
        """Build the PlaybackState message from the routine, laps and action in progress."""
        m = PlaybackState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.state = self._pb_state
        m.routine_name = self._pb_routine
        m.current_index = self._pb_index
        m.total_points = self._pb_total
        m.laps_completed = self._pb_laps
        m.routine_progress = (self._pb_index / self._pb_total) if self._pb_total else 0.0
        if self._pb_state != PlaybackState.STATE_IDLE and self._pb_actions:
            kind, first, last = self._pb_actions[self._pb_action]
            m.action_index = self._pb_action
            m.action_count = len(self._pb_actions)
            m.action_kind = (PlaybackState.ACTION_TOOL if kind == "tool"
                             else PlaybackState.ACTION_LOGIC if kind == "logic"
                             else PlaybackState.ACTION_MOVE)
            m.waiting_for = self._pb_waiting
            m.action_first_step = first
            m.action_last_step = last
            m.action_progress = float(self._act_progress())
            if self._act_t0 is not None:
                now = self.get_clock().now()
                held = self._act_held
                if self._act_hold_t0 is not None:
                    held += (now - self._act_hold_t0).nanoseconds / 1e9
                m.action_elapsed = max(0.0, (now - self._act_t0).nanoseconds / 1e9 - held)
        return m

    def _publish_playback(self):
        """Publish the playback state on /playback_state."""
        self._playback_pub.publish(self._playback_msg())

    def _publish_routine_feedback(self, handle, steps, last_idx, done):
        """Send the ExecuteRoutine feedback after the step `last_idx` was reached."""
        fb = ExecuteRoutine.Feedback()
        fb.playback = self._playback_msg()
        fb.current_name = steps[last_idx].point.name
        fb.phase = ExecuteRoutine.Feedback.PHASE_EXECUTING
        fb.leg_progress = 1.0
        handle.publish_feedback(fb)
