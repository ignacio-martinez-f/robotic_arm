# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What the node says: /link_state, its heartbeat state, a refusal in /ui/event_log.

READS
  _attempt, _degraded, _detail, _hb, _log, _max_attempts, _option, _phase,
  _port, _reload, _session, _stack, _stacks, _state_pub.

WRITES
  _attempt, _detail, _phase, _session.

CALLS (methods in other mixins or in the node file)
  _rescan_while_no_port.
"""

from barc_interfaces.msg import (EventLog, LinkState)


PHASE_NAMES = {
    LinkState.PHASE_NO_PORT: "NO_PORT",
    LinkState.PHASE_CONNECTING: "CONNECTING",
    LinkState.PHASE_CONNECTED: "CONNECTED",
    LinkState.PHASE_LINK_LOST: "LINK_LOST",
    LinkState.PHASE_DISCONNECTING: "DISCONNECTING",
    LinkState.PHASE_FAILED: "FAILED",
}


class ReportingMixin:
    """What the node says: /link_state, its heartbeat state, a refusal in /ui/event_log."""

    # ------------------------------------------------------------------
    # Output
    # ------------------------------------------------------------------
    def _publish(self):
        """Publish /link_state from the node's port, phase, attempt, detail,
        port lists, option, session and reload flag. Called by _set and when a
        port list changes.
        """
        msg = LinkState()
        msg.port = self._port
        msg.phase = self._phase
        msg.attempt = self._attempt
        # The M of "attempt N of M", so the screen does not carry its own.
        # uint8: a parameter beyond it would not serialise.
        msg.max_attempts = min(max(self._max_attempts, 0), 255)
        msg.detail = self._detail
        msg.ports = [self._stacks[p].entry()
                     for p in (LinkState.SIM, LinkState.USB, LinkState.WIFI)]
        msg.active_option = self._option
        msg.session = self._session
        msg.reloading = self._reload is not None
        self._state_pub.publish(msg)

    def _set(self, phase=None, detail=None, attempt=None):
        """Change what /link_state says; publish only if something changed."""
        before = (self._port, self._phase, self._attempt, self._detail,
                  self._option)
        old_phase = self._phase
        if phase is not None:
            self._phase = phase
        if detail is not None:
            self._detail = detail
        if attempt is not None:
            self._attempt = attempt
        if (self._phase == LinkState.PHASE_CONNECTED
                and old_phase != LinkState.PHASE_CONNECTED):
            # A new session: the phase change alone already publishes.
            self._session += 1
        if (self._port, self._phase, self._attempt, self._detail,
                self._option) != before:
            self._publish()
        if self._phase != old_phase:
            self.get_logger().info(f"phase {PHASE_NAMES[self._phase]}")
            self._rescan_while_no_port()
        self._beat()

    def _beat(self):
        """Set this node's own heartbeat state from its phase: busy while
        connecting, closing, climbing the ladder or relaunching move_group,
        degraded while a piece is down, else ok. Called at the end of _set.
        """
        if self._phase == LinkState.PHASE_CONNECTING:
            self._hb.busy(f"connecting over {self._stack.name}")
        elif self._phase == LinkState.PHASE_DISCONNECTING:
            self._hb.busy(self._detail)
        elif self._phase == LinkState.PHASE_LINK_LOST and self._degraded:
            self._hb.degraded(self._degraded)
        elif self._phase == LinkState.PHASE_LINK_LOST:
            self._hb.busy(self._detail)
        elif self._reload is not None:
            self._hb.busy("relaunching move_group with the fitted tool")
        else:
            self._hb.ok()

    # ---- A refusal in the event log ----
    def _refuse(self, res, word, why):
        """A refusal, said ONCE in /ui/event_log: here.

        The one who refuses is the one who writes it. input_router passes
        the answer back to whoever asked and does not log refusals from this
        node's services, so each one is a single line. `word` is the door's
        word for the request (connect, disconnect, rescan).
        """
        self._log(EventLog.LEVEL_WARN, f"{word} refused: {why}")
        res.success, res.message = False, why
        return res
