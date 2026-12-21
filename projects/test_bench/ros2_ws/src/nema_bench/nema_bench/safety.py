# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
The ESTOP / PAUSE / OPERATIONAL state machine and the ui/intent/safety service.

READS: self._current_target_rad, self._lang, self._motor_pos_rad,
  self._saved_target_rad, self._state, self.cli_esp32_estop,
  self.cli_esp32_set_pos, self.cli_esp32_zero, self.pub_vel
WRITES: self._current_target_rad, self._mode, self._saved_target_rad,
  self._state
CALLS: self._abort_active_goal (MoveActionMixin), self._call_esp32
  (FirmwareLinkMixin), self._publish_event (StateReportMixin),
  self._set_position_target (FirmwareLinkMixin), self.get_logger (Node)
"""

import math

from nema_bench.i18n import tr
from nema_bench_interfaces.srv import Esp32SetPositionTarget, SafetyAction
from std_msgs.msg import Float32
from std_srvs.srv import SetBool, Trigger

from .controller_states import MODE_IDLE, ST_ESTOP, ST_OPERATIONAL, ST_PAUSED


class SafetyMixin:
    """ESTOP, PAUSE and OPERATIONAL transitions and their service."""

    # ---- State derivations ----
    @property
    def _estop_active(self) -> bool:
        """Whether the state is ESTOP. Read by every handler that must refuse then."""
        return self._state == ST_ESTOP

    @property
    def _paused(self) -> bool:
        """Whether the state is PAUSED. Read by the move loop and the report."""
        return self._state == ST_PAUSED

    def _set_state(self, new_state: str, reason: str = ''):
        """
        Move to `new_state`, logging and announcing the change on /ui/event_log.

        Called by every transition. Does nothing when the state does not change.
        """
        if new_state != self._state:
            msg_txt = f'STATE: {self._state} → {new_state}' + (f' ({reason})' if reason else '')
            self.get_logger().info(msg_txt)
            self._publish_event(msg_txt)
            self._state = new_state

    # ---- Safety service ----

    def _srv_safety(self, request, response):
        """
        Serve /ui/intent/safety: run the action code of the request.

        Called by the GUI and the input router. An unknown code is refused with
        the reason `unknown_action_<code>`.
        """
        a = request.action
        Req = SafetyAction.Request
        if a == Req.ESTOP_ENGAGE:
            return self._do_estop_engage(response)
        if a == Req.ESTOP_RELEASE:
            return self._do_estop_release(response)
        if a == Req.ESTOP_TOGGLE:
            return (self._do_estop_release(response) if self._estop_active
                    else self._do_estop_engage(response))
        if a == Req.PLAY_TOGGLE:
            return self._do_play_toggle(response)
        if a == Req.ZERO:
            return self._do_zero(response)
        if a == Req.REQ_STATUS:
            # The STATUS line is served by the watchdog's /ui/intent/refresh_status.
            # Refuse here with a reason that points the caller there.
            response.accepted = False
            response.reason = 'use_/ui/intent/refresh_status'
            return response
        response.accepted = False
        response.reason = f'unknown_action_{a}'
        return response

    # ---- Transitions ----

    def _do_estop_engage(self, response):
        """
        Enter ESTOP: latch the firmware, stop the motor, abort the goal.

        Refused with `already_engaged` when in ESTOP. Called by `_srv_safety`.
        """
        if self._estop_active:
            response.accepted = False
            response.reason = 'already_engaged'
            return response
        # From OPERATIONAL, save the current target. From PAUSED, the PLAY that
        # paused already saved it.
        if self._state == ST_OPERATIONAL:
            self._saved_target_rad = self._current_target_rad
        self._set_state(ST_ESTOP, 'engage')
        self._call_esp32(self.cli_esp32_estop, SetBool.Request(data=True),
                         'set_estop(true)')
        self.pub_vel.publish(Float32(data=0.0))
        self._abort_active_goal()
        self.get_logger().warn('ESTOP engaged')
        self._publish_event(tr(self._lang, 'ev_estop_engaged'))
        response.accepted = True
        response.reason = 'engaged'
        return response

    def _do_estop_release(self, response):
        """
        Leave ESTOP for PAUSED and release the firmware latch.

        Refused with `not_engaged` when not in ESTOP. Called by `_srv_safety`.
        """
        if not self._estop_active:
            response.accepted = False
            response.reason = 'not_engaged'
            return response
        # ESTOP always releases to PAUSED: the operator decides explicitly with
        # PLAY (resume the saved target) or a new command (override it).
        self._set_state(ST_PAUSED, 'release → paused')
        self._call_esp32(self.cli_esp32_estop, SetBool.Request(data=False),
                         'set_estop(false)')
        self.get_logger().info('ESTOP released (now PAUSED — PLAY or new cmd to resume)')
        self._publish_event(tr(self._lang, 'ev_estop_released'))
        response.accepted = True
        response.reason = 'released_to_paused'
        return response

    def _do_play_toggle(self, response):
        """
        Toggle PLAY and PAUSE.

        From PAUSED it resumes, moving to the saved target if the motor is more
        than 0.01 rad away. From OPERATIONAL it saves the target, aborts the goal,
        stops the motor and anchors the firmware target at the present position.
        Refused with `estop_active` in ESTOP. Called by `_srv_safety`.
        """
        if self._estop_active:
            response.accepted = False
            response.reason = 'estop_active'
            return response
        if self._state == ST_PAUSED:
            self._set_state(ST_OPERATIONAL, 'PLAY resume')
            target = self._saved_target_rad
            if abs(target - self._motor_pos_rad) > 0.01:
                self._set_position_target(target)
                self._publish_event(tr(self._lang, 'ev_play_resume').format(
                    t=math.degrees(target)))
            else:
                self._publish_event(tr(self._lang, 'ev_play_at_target'))
            response.accepted = True
            response.reason = 'resumed'
        else:
            self._saved_target_rad = self._current_target_rad
            self._set_state(ST_PAUSED, 'PLAY pause')
            self._abort_active_goal()
            self.pub_vel.publish(Float32(data=0.0))
            req = Esp32SetPositionTarget.Request()
            req.target_rad = float(self._motor_pos_rad)
            req.force = True
            self._call_esp32(self.cli_esp32_set_pos, req, 'set_pos(pause_anchor)')
            self._mode = MODE_IDLE
            self._publish_event(tr(self._lang, 'ev_pause_anchored').format(
                cur=math.degrees(self._motor_pos_rad),
                prev=math.degrees(self._saved_target_rad)))
            response.accepted = True
            response.reason = 'paused'
        return response

    def _do_zero(self, response):
        """
        Re-zero the encoder and set the target to 0.

        Aborts the goal and stops the motor first. Refused with `estop_active` in
        ESTOP. Called by `_srv_safety`.
        """
        if self._estop_active:
            response.accepted = False
            response.reason = 'estop_active'
            return response
        self._abort_active_goal()
        self.pub_vel.publish(Float32(data=0.0))
        self._call_esp32(self.cli_esp32_zero, Trigger.Request(), 'zero_encoder')
        self._current_target_rad = 0.0
        self._mode = MODE_IDLE
        self._publish_event(tr(self._lang, 'ev_zero'))
        response.accepted = True
        response.reason = 'ok'
        return response
