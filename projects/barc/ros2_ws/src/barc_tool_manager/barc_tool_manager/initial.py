# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The sheet's `initial` action: when it is due and when it can run.

READS   _busy _connected _enabled _estop _ext _fitted _initial_due _lock _log _reloading _spec
WRITES  _initial_due
CALLS   _command (ActionsMixin), _is_external (FittingMixin)
"""

from barc_interfaces.msg import EventLog
from barc_interfaces.srv import ToolCommand


class InitialMixin:
    """Putting the tool in a known state when the arm starts."""

    # ---- The initial action ----
    def _initial_action(self):
        """The fitted sheet's `initial` action, or None."""
        name = ((self._spec or {}).get("actions") or {}).get("initial")
        return name if isinstance(name, str) else None

    def _try_initial(self):
        """Do the sheet's `initial` action, when it is due and can be done.

        BARC cannot read where a servo is: it only sends it pulses, and until
        it sends one it counts the output at the low end of its range, which
        need not be where the tool is. So a sheet may name an action that
        puts the tool in a known state (`initial: open` for a gripper), and
        it is done here whenever the two could have parted: the arm enabled
        (the power-on protocol: drives on, HOME, the tool's initial), the tool
        fitted, the simulator giving the arm back after a tool change -- and
        only with the arm enabled: a tool fitted to a DISABLED arm waits for
        ENABLE. It runs as any action does, logged; a part in the jaws is let
        go, which is the price of starting from a known state.
        """
        with self._lock:                  # callbacks run in parallel: decide once
            name = self._initial_action()
            if not self._initial_due or name is None or not self._fitted:
                return
            if not (self._connected and self._enabled) or self._reloading \
                    or self._estop or self._busy:
                return                    # due still: tried again when that changes
            if self._is_external() and (self._ext is None or not self._ext.ready):
                return                    # _tick tries again
            self._initial_due = False
        self._log(EventLog.LEVEL_INFO, f"'{name}' on '{self._fitted}', its sheet's initial "
                  "action: the tool and BARC start from a known state")
        req = ToolCommand.Request()
        req.action = name
        res = self._command(req, ToolCommand.Response())
        if not res.success and not res.action:
            self._log(EventLog.LEVEL_WARN, f"the initial action did not run: {res.message}")
