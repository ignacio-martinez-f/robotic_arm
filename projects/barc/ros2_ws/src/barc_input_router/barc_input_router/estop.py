# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The stop and the alarms.

The emergency stop, the way back from it (rearm) and the alarm clear.

READS
  self._cli, self._state.
WRITES
  (none)
CALLS
  self._call (door.py), self._home_once_enabled (drives.py),
  self._log (the node).
"""

import time

from std_srvs.srv import SetBool, Trigger
from barc_interfaces.msg import EventLog

from .drives import ENABLE_STATE_WAIT


class EstopMixin:
    """The emergency stop, its rearm and the alarm clear."""

    # ---- Stop and alarms ----
    def _act_estop(self, source, argument=""):
        """One button, two meanings, decided by the state -- never by a toggle
        in the service. A service that toggled would RELEASE the stop on a
        repeated or retried call, which is ordinary on a network."""
        st = self._state
        if st is not None and st.estop_latched:
            if st.estop_hw:
                return False, ("the physical stop is still pressed: release the "
                               "button on the arm")
            return self._rearm()
        return self._call("estop", Trigger.Request())

    def _rearm(self):
        """Release the stop: mode_manager's rearm, which leaves the arm DISABLED.

        Released, the arm stays disarmed with J2, J3 and J5 holding it; arming
        it again -- `enable` -- is a step of its own, with the arming's check
        and its first HOME.
        """
        cli = self._cli["rearm"]
        if not cli.service_is_ready():
            return False, "rearm is not answering"

        def done(fut):
            res = fut.result()
            if res is None or not res.success:
                why = res.message if res is not None else "no answer"
                self._log(EventLog.LEVEL_WARN, f"rearm refused: {why}")
                return
            # NOT WIRED IN. This branch never fires: mode_manager's rearm
            # answers only "stop released; DISABLED", "nothing to rearm" or a
            # refusal. It was meant to send a HOME right after the rearm, if
            # mode_manager's answer asks for it. Missing: a rearm answer that
            # names HOME.
            if "HOME" in res.message:
                self._home_once_enabled(time.monotonic() + ENABLE_STATE_WAIT)

        cli.call_async(Trigger.Request()).add_done_callback(done)
        return True, "rearming"

    def _act_estop_button(self, source, argument=""):
        """Press or release the PHYSICAL button, simulated.

        Only exists because the simulator has no mushroom. It is what makes the
        ISO 13850 sequence demonstrable end to end -- press, watch the release
        be refused, button up (the stop released, the arm disarmed), arm it
        again (the rearm) -- and over USB and WiFi the service behind it
        refuses, saying why: there the button is the arm's own, and releasing a
        physical latch from a screen is the one thing that protocol forbids.
        """
        st = self._state
        down = (argument.lower() not in ("0", "false", "off", "no")
                if argument else not (st is not None and st.estop_hw))
        req = SetBool.Request()
        req.data = down
        return self._call("sim_button", req)

    def _act_clear_alarm(self, source, argument=""):
        """CLEAR_ALARM: ask mode_manager to clear the alarm. Called by the door."""
        return self._call("clear_alarm", Trigger.Request())
