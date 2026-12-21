# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
Operator jogging: the velocity stream and the fine increment service.

READS: self._current_target_rad, self._lang, self._limit_neg_rad,
  self._limit_pos_rad, self._mode, self._motor_pos_rad, self._state,
  self.pub_vel
WRITES: self._current_target_rad, self._mode
CALLS: self._abort_active_goal (MoveActionMixin), self._estop_active
  (SafetyMixin), self._publish_event (StateReportMixin),
  self._set_position_target (FirmwareLinkMixin), self._set_state (SafetyMixin)
"""

import math

from nema_bench.i18n import tr
from std_msgs.msg import Float32

from .controller_states import MODE_IDLE, MODE_VELOCITY, ST_OPERATIONAL, ST_PAUSED


class JogMixin:
    """Velocity stream and fine position increments."""

    # ---- Velocity stream ----

    def _on_velocity_intent(self, msg: Float32):
        """
        Forward /ui/intent/velocity to /cmd_vel_target.

        Called for every message of the stream (about 50 Hz while the stick is out
        of its dead zone). Ignored in ESTOP. A value of 0 stops the stream and
        returns the mode to idle; any other value aborts the goal in flight, takes
        the controller out of PAUSED and sets the mode to velocity.
        """
        if self._estop_active:
            return
        rpm = float(msg.data)
        if rpm == 0.0:
            self.pub_vel.publish(Float32(data=0.0))
            if self._mode == MODE_VELOCITY:
                self._mode = MODE_IDLE
            return
        # A velocity cancels any position goal in flight: the operator took manual
        # control.
        self._abort_active_goal()
        if self._state == ST_PAUSED:
            self._set_state(ST_OPERATIONAL, 'velocity intent')
        self.pub_vel.publish(Float32(data=rpm))
        self._current_target_rad = self._motor_pos_rad
        self._mode = MODE_VELOCITY

    # ---- Fine increment ----

    def _srv_pos_incr(self, request, response):
        """
        Serve /ui/intent/pos_incr: move to the current target plus `delta_rad`.

        Called by the D-pad of the gamepad and by the CW and CCW buttons of the
        panel. The target is clamped to the limits. Refused in ESTOP, and when the
        motor is already beyond a limit and the delta points away from it.
        """
        if self._estop_active:
            response.accepted = False
            response.reason = 'estop_active'
            response.effective_target_rad = self._current_target_rad
            return response
        self._abort_active_goal()

        cur = self._motor_pos_rad
        delta = float(request.delta_rad)
        delta_deg = math.degrees(delta)

        # Overshoot safety: if the motor is outside the operational range (brake
        # inertia, for example), only a delta that points back toward the range
        # is allowed. An outward delta is refused with an explanatory event. Back
        # in range, every delta is accepted.
        if cur > self._limit_pos_rad and delta > 0.0:
            response.accepted = False
            response.reason = 'over_pos_limit_no_outward'
            response.effective_target_rad = self._current_target_rad
            self._publish_event(tr(self._lang, 'ev_incr_reject_pos').format(
                d=delta_deg, lim=math.degrees(self._limit_pos_rad),
                cur=math.degrees(cur)))
            return response
        if cur < self._limit_neg_rad and delta < 0.0:
            response.accepted = False
            response.reason = 'over_neg_limit_no_outward'
            response.effective_target_rad = self._current_target_rad
            self._publish_event(tr(self._lang, 'ev_incr_reject_neg').format(
                d=delta_deg, lim=math.degrees(self._limit_neg_rad),
                cur=math.degrees(cur)))
            return response

        target = self._current_target_rad + delta
        target = max(self._limit_neg_rad, min(self._limit_pos_rad, target))
        # force=True, as in the MoveToPosition action: the D-pad is an explicit
        # operator command and must override an active velocity or the braking
        # after an overshoot, which can leave g_motor_moving=1 for a few ticks.
        self._set_position_target(target, force=True)
        self._publish_event(tr(self._lang, 'ev_incr_target').format(
            d=delta_deg, t=math.degrees(target)))
        response.accepted = True
        response.reason = 'ok'
        response.effective_target_rad = target
        return response
