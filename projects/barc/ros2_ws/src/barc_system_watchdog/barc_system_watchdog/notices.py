# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Announced absences: the restart window and the on-demand stops.

READS   _restart_until _stopping _beats _expected _log, parameter restart_grace
WRITES  _left _restart_until _restart_began _stopping _beats (deletes entries)
CALLS   (none)
"""

import time

from barc_interfaces.msg import EventLog


# How recent every node's last heartbeat has to be for a restart to count as
# over: a beat and a half of barc_utils.heartbeat's one-second period. A node
# killed with the others shows up here within 1.5 s, long before the
# heartbeat timeout would call it silent (see _check).
BACK_FRESH = 1.5


class NoticesMixin:
    """The notices of a restart or of a stop on purpose, and what they
    silence."""

    # ---- Restart window ----
    def _srv_expect_restart(self, req, res):
        """Notice that the layer is about to be restarted.

        Called by whoever is about to kill nodes on purpose. It does not turn
        the watching off: the conditions are still seen and published, the
        only thing that does not happen is an absent node becoming an alarm
        while the window lasts. It is also what tells closing a window apart
        from a crash: this node cannot see the difference by itself, so it
        has to be told.

        The deadline is a LIMIT OF PATIENCE, not a duration: the window closes
        by itself as soon as everybody beats again. Running it out would turn
        every restart into half a minute in which a node can really die with
        nobody saying so.

        And if nobody leaves, or leaves and does not come back, it EXPIRES
        after restart_grace seconds: from then on an absent core node is an
        alarm again. It is the net for whoever gives notice and then kills
        nobody, or kills and does not relaunch.

        THE DEADLINE IS KEPT IN time.monotonic(), the clock _check measures
        `now` with. On the ROS clock -- wall time in seconds since 1970 here,
        or whatever Gazebo says under use_sim_time -- the comparison with
        seconds since boot would come out true for ever, and the window would
        close only on seeing somebody leave and come back. At a start from the
        desktop icon the notice arrives during the startup grace and nobody
        is seen leaving, so a core node could then die unreported for the
        rest of the session. test/test_restart_window.py pins it.
        """
        grace = self.get_parameter("restart_grace").value
        if not self._restarting(time.monotonic()):
            # A notice inside an open window extends it and keeps who left:
            # they are still part of a restart that has not ended.
            self._left = set()
        self._restart_until = time.monotonic() + grace
        self._restart_began = False
        self._log(EventLog.LEVEL_INFO,
                  f"restart announced: {grace:.0f} s without alarming on "
                  "absent nodes")
        res.success, res.message = True, "notice received"
        return res

    def _restarting(self, now):
        """Whether the expect_restart window is still open.

        `now` is time.monotonic(), like _restart_until: mixing the ROS clock
        with the monotonic one here would leave the window open for ever.
        """
        return now < self._restart_until

    def _quiet(self, now, older_than):
        """Whether a watched node that has beaten before has been silent for
        more than `older_than` seconds."""
        return any(now - self._beats[name][0] > older_than
                   for name in self._expected if name in self._beats)

    # ---- On-demand stops ----
    def _srv_expect_stop(self, name, res):
        """Notice that the on-demand node `name` is about to be stopped.

        Switching the pad off from the interface is an order, not a crash, and
        this node cannot tell the two apart by itself: both are a heartbeat
        that stops. So whoever stops it says so first, as with expect_restart,
        and the silence that follows is forgotten instead of reported.

        The notice lasts restart_grace seconds, a limit of patience like the
        restart window's: a stop that was announced and never happened leaves
        the node watched as ever once it runs out.
        """
        grace = self.get_parameter("restart_grace").value
        self._stopping[name] = time.monotonic() + grace
        res.success, res.message = True, "notice received"
        return res

    def _forget_stopped(self, now):
        """Forget the on-demand nodes that went quiet after their notice.

        Forgotten means dropped from the heartbeats, as if it had never
        beaten: a node that never appeared raises nothing unless it is core,
        and it is watched again from its first beat, when it is switched back
        on. Quiet means BACK_FRESH without a beat, well inside the heartbeat
        timeout, so an announced stop is forgotten before _check_nodes could
        call it silent.
        """
        for name, until in list(self._stopping.items()):
            beat = self._beats.get(name)
            if beat is None or now - beat[0] > BACK_FRESH:
                del self._stopping[name]
                if beat is not None:
                    del self._beats[name]
                    self._log(EventLog.LEVEL_INFO,
                              f"{name} stopped on request; watched again when "
                              "it beats")
            elif now > until:
                del self._stopping[name]
                self._log(EventLog.LEVEL_WARN,
                          f"{name} was announced as stopping and is still "
                          "beating; watched as ever")
