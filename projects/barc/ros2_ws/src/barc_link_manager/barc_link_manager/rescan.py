# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Which ports this machine offers.

READS
  _log, _phase, _rescan_timer, _stacks.

WRITES
  _rescan_timer.

CALLS (methods in other mixins or in the node file)
  _publish, _refuse.
"""

from barc_interfaces.msg import (EventLog, LinkState)


class RescanMixin:
    """Which ports this machine offers."""

    # ------------------------------------------------------------------
    # Rescan
    # ------------------------------------------------------------------
    def _rescan_all(self):
        """Rescan what every port offers and publish /link_state if a list
        changed. Returns whether one did. Called on entering NO_PORT and by its
        timer.
        """
        changed = False
        for stack in self._stacks.values():
            changed = stack.rescan() or changed
        if changed and self._phase is not None:
            self._publish()
        return changed

    def _rescan_while_no_port(self):
        """Rescan on entering NO_PORT and every rescan_period s while there."""
        if self._phase == LinkState.PHASE_NO_PORT:
            if self._rescan_timer is None:
                self._rescan_all()
                self._rescan_timer = self.create_timer(
                    float(self.get_parameter("rescan_period").value),
                    self._rescan_all)
        elif self._rescan_timer is not None:
            self._rescan_timer.cancel()
            self.destroy_timer(self._rescan_timer)
            self._rescan_timer = None

    # ---- The ~/rescan service ----
    def _srv_rescan(self, req, res):
        """~/rescan: rescan one port's offer, publish if it changed, and leave
        one line in /ui/event_log. Refuses an unknown port.
        """
        stack = self._stacks.get(req.port)
        if stack is None:
            return self._refuse(res, "rescan", f"unknown port: {req.port}")
        if stack.rescan():
            # Same guard as _rescan_all: a message with phase None does not
            # serialise, and the exception would take the node down.
            if self._phase is not None:
                self._publish()
            res.message = f"{stack.name} list updated"
        else:
            res.message = f"{stack.name} list unchanged"
        # One line for the operator, so that a rescan always leaves a trace:
        # a button that says nothing reads as a button that did nothing. The
        # periodic rescan of NO_PORT does not write it: it would be a line
        # every rescan_period s.
        self._log(EventLog.LEVEL_INFO, f"{stack.summary()}; {res.message}")
        res.success = True
        return res
