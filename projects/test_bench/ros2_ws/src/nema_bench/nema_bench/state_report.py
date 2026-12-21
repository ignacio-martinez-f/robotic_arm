# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""
What the controller tells others: /controller_state, its pull service, /ui/event_log.

READS: self._current_target_rad, self._last_event_text, self._mode,
  self._saved_target_rad, self.pub_event_log, self.pub_state
WRITES: self._last_event_text
CALLS: self._estop_active (SafetyMixin), self._paused (SafetyMixin),
  self.get_clock (Node)
"""

from nema_bench_interfaces.msg import ControllerState
from std_msgs.msg import String


class StateReportMixin:
    """Publishes the controller state and the operator event log."""

    # ---- Operator event log ----

    def _publish_event(self, text: str, force: bool = False):
        """
        Publish an operator-facing line on /ui/event_log.

        Called by every handler that reports to the operator. By default a line
        equal to the previous one is dropped, so the log shows only real changes
        and not repeats during the XRCE warm-up.

        force=True skips that check. Use it for lines that answer an operator
        action, where the operator expects a line each time even if it repeats.
        """
        if not force and text == self._last_event_text:
            return
        self._last_event_text = text
        self.pub_event_log.publish(String(data=text))

    # ---- Controller state ----

    def _build_state_msg(self) -> ControllerState:
        """Build a ControllerState message from the current state."""
        msg = ControllerState()
        msg.estop_active = self._estop_active
        msg.paused = self._paused
        msg.mode = self._mode
        msg.current_target_rad = self._current_target_rad
        msg.saved_target_rad = self._saved_target_rad
        msg.stamp = self.get_clock().now().to_msg()
        return msg

    def _publish_state(self):
        """Publish /controller_state; called by the state timer."""
        self.pub_state.publish(self._build_state_msg())

    def _srv_get_state(self, request, response):
        """Serve /motion_controller/get_state with the current state snapshot."""
        response.state = self._build_state_msg()
        return response
