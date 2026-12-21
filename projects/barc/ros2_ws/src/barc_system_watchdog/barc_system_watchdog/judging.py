# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The periodic check: what is wrong, what is listed and what is raised, and
/link_ok.

READS   _started _grace _hb _expected _core _beats _left _hb_timeout _js_at
        _js_timeout _link_ok _link_pub _arm_fault _joints _state
        _joint_names _lower _upper _margin _restart_hint _strikes _debounce
        _raised _restart_began _log
WRITES  _left _restart_until _restart_began _strikes _raised _link_ok
CALLS   _retry_arm_estop (ArmBridgeMixin),
        _forget_stopped _restarting _quiet (NoticesMixin),
        _publish_alarms _raise (AlarmsMixin)
"""

import time

from std_msgs.msg import Bool

from barc_interfaces.msg import EventLog

from .alarm_rules import arm_fault_alarm, joint_limit_alarm, nodes_alarm
from .notices import BACK_FRESH


class JudgingMixin:
    """The periodic check and the rules it applies to the node's state."""

    # ---- The periodic check ----
    def _check(self):
        """One check: publish /link_ok, report everything, raise the worst.

        Worst first: the arm being outside its travel outranks a node being
        quiet, because one is about the machine and the other about the
        software watching it. Tipping outranks everything: it is the one fault
        where waiting for another check to agree costs more than being wrong.

        All checks run and are listed: a short circuit would hide every fault
        behind the first. What gets RAISED is still the first in this order --
        whether the arm may move is decided by priority -- but what gets
        REPORTED on /active_alarms is everything.
        """
        now = time.monotonic()
        starting = (now - self._started) < self._grace

        self._update_link(now)
        self._retry_arm_estop()

        if starting:
            self._hb.busy("startup grace period")
            return

        self._forget_stopped(now)
        arm = self._check_arm_fault()
        limits = self._check_joint_limits()
        nodes = self._check_nodes(now)

        # EVERYTHING is published, during a restart too: the window silences
        # the alarm, not the fact... except the nodes being restarted. A node
        # quiet inside the window, or back from it and still settling (the
        # relaunched motion_controller says "no /system_state" until the
        # latched state reaches it), is not a fact yet: listing it would put
        # "stopped responding" on every screen for the seconds between its
        # kill and its first heartbeat -- after every Close, link_manager
        # says NO_PORT before the relaunched tool_manager beats. If it does
        # not come back, or does not settle, the window expires and it is
        # listed, and raised, as ever. `nodes` keeps them: whether somebody
        # has left is what tells when the restart began and ended (below).
        #
        # So _check_nodes runs twice: `nodes` (every node) is what is raised
        # and what tells when a restart ends, `shown` (without the nodes
        # restarted inside the window) is what is listed on /active_alarms.
        restarting = self._restarting(now)
        if restarting:
            self._left.update(
                name for name in self._expected if name in self._beats
                and now - self._beats[name][0] > BACK_FRESH)
        shown = (self._check_nodes(now, restarted=self._left) if restarting
                 else nodes)
        active = [f for f in (arm, limits, shown) if f is not None]
        self._publish_alarms(active)

        if restarting:
            if self._quiet(now, self._hb_timeout):
                # Somebody has gone: the restart is really under way. Gone,
                # not unhappy: a node that says it is degraded is still there,
                # and taking that for a departure would let the window close
                # as soon as it recovers, before anybody was killed.
                self._restart_began = True
            elif (self._restart_began and nodes is None
                  and not self._quiet(now, BACK_FRESH)):
                # And they are all back: it is over, and there is no reason to
                # stay blind for the rest of the window. The window is a limit
                # of patience, not a duration: running it out would turn every
                # restart into half a minute in which a node can really die
                # with nobody saying so.
                #
                # Somebody has to have been SEEN leaving before the restart
                # counts as finished. Whoever gives notice does so BEFORE
                # killing, so in those first seconds everybody is still alive:
                # without this condition the window would close by itself
                # before what it came to cover began, and the alarm would come
                # anyway.
                #
                # And "all back" is judged on BACK_FRESH, not on the
                # heartbeat timeout. The nodes of one restart are killed
                # together and come back one by one: with the timeout, the
                # first to beat again would close the window while the last
                # beat of the one still starting is younger than the timeout,
                # and that one would read as "stopped responding" a moment
                # later, with the window already shut.
                self._restart_until = 0.0
                self._restart_began = False
                self._left.clear()
                self._log(EventLog.LEVEL_INFO,
                          "the layer is back; watching again")

        if self._restarting(now) and nodes is not None:
            # Somebody said they were going to restart the layer, so a node
            # going quiet is explained. Without this the remedy for one alarm
            # would cause another: restarting kills the nodes, the watchdog
            # misses them and raises a HALT that blocks the arm right after
            # fixing it. Measured, not assumed.
            #
            # Only the nodes go quiet. Tipping or a joint out of its travel
            # during a restart is still tipping and a joint out of its travel:
            # somebody restarting software does not explain the arm falling.
            active = [f for f in (arm, limits) if f is not None]

        fault = active[0] if active else None

        if fault is None:
            self._strikes.clear()
            if self._raised is not None:
                # Deliberately NOT calling clear_alarm. The condition going
                # away is not the operator having seen it: they clear it, and
                # if it is still there this node raises it again on the next
                # check.
                self._log(EventLog.LEVEL_INFO,
                          "the cause of the alarm is gone; it is still to be "
                          "cleared")
                self._raised = None
            self._hb.ok()
            return

        cause, severity, detail, action = fault
        self._hb.degraded(detail)
        self._strikes[cause] = self._strikes.get(cause, 0) + 1
        if self._strikes[cause] < self._debounce:
            return
        self._raise(cause, severity, detail, action)

    def _update_link(self, now):
        """/link_ok: is the arm talking.

        In simulation the arm's stand-in is the simulator, so this is whether
        /joint_states is arriving. Not debounced against a count: at 200 Hz, a
        second of silence is already two hundred missing messages, and waiting
        longer to admit the arm is gone is not caution.
        """
        fresh = self._js_at > 0 and (now - self._js_at) < self._js_timeout
        if fresh == self._link_ok:
            self._link_pub.publish(Bool(data=self._link_ok))
            return
        self._link_ok = fresh
        self._link_pub.publish(Bool(data=fresh))
        self._log(EventLog.LEVEL_INFO if fresh else EventLog.LEVEL_ERROR,
                  "link to the arm restored" if fresh
                  else "lost the link to the arm: no /joint_states arriving")

    # ---- The rules applied to the node's state ----
    def _check_arm_fault(self):
        """Apply alarm_rules.arm_fault_alarm to the node's state.

        Called by _check.
        """
        return arm_fault_alarm(self._arm_fault)

    def _check_joint_limits(self):
        """Apply alarm_rules.joint_limit_alarm to the node's state.

        Called by _check.
        """
        if not self._joints:
            return None
        # Before the first HOME since enabling the soft limits are not
        # applied: the real arm whose drives were off rests where it fell,
        # often past one, and that HOME is what brings it back
        # (SystemState.homed). From that HOME on, out of its travel is an
        # alarm.
        st = self._state
        if st is not None and not st.homed:
            return None
        return joint_limit_alarm(self._joints, self._joint_names, self._lower,
                                 self._upper, self._margin)

    def _check_nodes(self, now, restarted=None):
        """Apply alarm_rules.nodes_alarm to the node's state.

        Called by _check.
        """
        return nodes_alarm(self._expected, self._core, self._beats, now,
                           self._hb_timeout, self._restart_hint, restarted)
