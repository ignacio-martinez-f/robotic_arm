# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Closing a port: ~/disconnect, DISCONNECTING, entering NO_PORT.

READS
  _adopt_until, _clock_proc, _closing, _detail, _down, _log, _motion_active,
  _part, _phase, _stack, _step, _up.

WRITES
  _adopted, _clock_pending, _clock_proc, _closing, _degraded, _down, _option,
  _part, _port, _stack, _step, _step_at, _up.

CALLS (methods in other mixins or in the node file)
  _clock_cmd, _drop_ask, _expect_restart, _refuse, _set, _stop_clock.
"""

import time

from barc_interfaces.msg import (EventLog, LinkState)

from barc_link_manager import processes
from barc_link_manager.opening import ADOPTING


class ClosingMixin:
    """Closing a port: ~/disconnect, DISCONNECTING, entering NO_PORT."""

    # ---- The ~/disconnect service ----
    def _srv_disconnect(self, req, res):
        """~/disconnect: close the open port. Refused while adopting, with no
        port, while already closing, and while CONNECTED with motion active.
        """
        if self._adopt_until:
            # _tick_adopting would overwrite the close with its own decision,
            # and the port would read NONE with the stack up. ADOPT_WINDOW s
            # at most; the refusal says to wait.
            return self._refuse(res, "disconnect", ADOPTING)
        if self._phase == LinkState.PHASE_NO_PORT:
            return self._refuse(res, "disconnect", "no port is open")
        if self._phase == LinkState.PHASE_DISCONNECTING:
            return self._refuse(res, "disconnect",
                                "the port is already closing")
        if self._phase == LinkState.PHASE_CONNECTED and self._motion_active:
            return self._refuse(res, "disconnect", "stop first")
        self._close()
        res.success, res.message = True, self._detail
        return res

    # ------------------------------------------------------------------
    # Closing
    # ------------------------------------------------------------------
    def _close(self):
        """Closing: DISCONNECTING with port already NONE; the name goes in detail.

        The decision to leave the port is taken when Close is pressed, so
        closing reads as "no port, closing X" and not as disconnected.
        """
        self._closing = self._stack
        processes.terminate(self._up)
        processes.terminate(self._part)
        self._up = self._part = None
        self._stop_clock()
        self._adopted = False
        self._drop_ask()
        text = f"closing the {self._closing.name} port"
        self._port = LinkState.PORT_NONE
        self._option = ""
        self._degraded = ""
        self._log(EventLog.LEVEL_INFO, text)
        self._step, self._step_at = "drain", time.monotonic()
        self._set(phase=LinkState.PHASE_DISCONNECTING, detail=text, attempt=0)

    def _tick_disconnecting(self, now):
        """DISCONNECTING tick: let a clock restart under way finish, bring the
        stack down, put the clock nodes back on the wall clock, then enter
        NO_PORT.
        """
        if self._step == "drain":
            # A clock restart already under way finishes first: two of them at
            # once would fight over the same two nodes.
            if self._clock_proc is not None and self._clock_proc.poll() is None:
                return
            self._clock_proc = None
            self._expect_restart()
            self._down = self._closing.down()
            self._step = "down"
        if self._step == "down":
            if self._down is not None and self._down.poll() is None:
                return
            self._down = None
            # ALWAYS, whatever the port: closing mirrors opening. The
            # watchdog was told in "drain" (FLAG_WARNED if that went out).
            self._clock_proc = processes.launch(self._clock_cmd("real"))
            self._step = "real"
        if self._step == "real":
            proc = self._clock_proc
            rc = proc.poll()
            if rc is None:
                return
            self._clock_proc = None
            if rc != 0:
                self._log(EventLog.LEVEL_WARN,
                          "the motion nodes did not come back on the wall "
                          f"clock: {processes.failure(proc, rc)}")
            self._log(EventLog.LEVEL_INFO, "port closed")
            self._enter_no_port()

    def _enter_no_port(self):
        """Forget the stack and enter NO_PORT with nothing chosen. Called when
        a close finishes, at birth with no port, and when the initial port is
        refused.
        """
        self._stack = self._closing = None
        self._port = LinkState.PORT_NONE
        self._option = ""
        self._step = ""
        self._clock_pending = False
        self._degraded = ""
        self._set(phase=LinkState.PHASE_NO_PORT, detail="", attempt=0)
