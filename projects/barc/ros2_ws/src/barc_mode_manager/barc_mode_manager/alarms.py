# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The standing alarm: raise, clear, withdraw a notice, and drop the port's
alarms on a Close.

READS   _alarm_cause _alarm_severity _alarm_detail _system_alarm_latched _log
WRITES  _status _alarm_cause _alarm_severity _alarm_detail _alarm_action
        _system_alarm_latched _armed_at_stop _base
CALLS   _publish_state (SystemStateMixin) _mode (ModeMixin)
        _transition_explained (SystemStateMixin) _drives_off (DrivesMixin)
"""

from barc_interfaces.msg import ActiveAlarms, SystemState, EventLog

from .names import ALARM_NAMES, MODE_NAMES


# Severity by how much it restricts, which is NOT the order the constants are
# numbered in: HALT is zero so that an unset field stops the arm. Compare
# through here, never with < and >.
SEVERITY_RANK = {
    SystemState.SEVERITY_NOTICE: 0,
    SystemState.SEVERITY_BLOCK: 1,
    SystemState.SEVERITY_HALT: 2,
    SystemState.SEVERITY_DEENERGISE: 3,
}

# The severity as the operator reads it in the alarm's log line.
SEVERITY_NAMES = {
    SystemState.SEVERITY_NOTICE: "notice",
    SystemState.SEVERITY_BLOCK: "blocking",
    SystemState.SEVERITY_HALT: "halt",
    SystemState.SEVERITY_DEENERGISE: "power cut",
}

# What clears each alarm, when the detector does not say something more
# specific. An alarm that reaches the operator without a way out is a machine
# that has stopped for reasons of its own, which is the thing GRBL's numbered
# alarms exist to avoid.
ALARM_ACTIONS = {
    SystemState.ALARM_TILT:
        "right the base and check its footing, then clear the alarm",
    SystemState.ALARM_JOINT_LIMIT:
        "move the joint back inside its travel and clear the alarm",
    SystemState.ALARM_ENCODER_MISMATCH:
        "check the motor coupling and redo the homing",
    SystemState.ALARM_HOMING_FAILED:
        "check the reference sensor and repeat the homing",
    SystemState.ALARM_ROUTINE_INVALID:
        "fix the points outside the limits or teach the routine again",
    SystemState.ALARM_ENCODER_LOST:
        "check that joint's encoder connector",
    SystemState.ALARM_ENCODER_BUS:
        "check the encoder bus and the node that reads it",
    SystemState.ALARM_DRIVER_FAULT:
        "check that driver's power supply and enable line",
    SystemState.ALARM_OTHER:
        "check the detail and clear the alarm",
    SystemState.ALARM_ROUTINE_FAILED:
        "read why in the detail, fix the routine or what it waits for, and clear the alarm",
}

# The ARM's causes: a requested Close drops them at any severity, DEENERGISE
# included, because their source is disconnected and the arm reports
# them again on the next port if they persist. The port stack's alarm goes with
# them: link_manager's ALARM_OTHER, recognised by its text
# (_is_link_manager_alarm).
ARM_CAUSES = (
    SystemState.ALARM_ENCODER_MISMATCH,
    SystemState.ALARM_ENCODER_LOST,
    SystemState.ALARM_ENCODER_BUS,
    SystemState.ALARM_JOINT_LIMIT,
    SystemState.ALARM_HOMING_FAILED,
    SystemState.ALARM_TILT,
    SystemState.ALARM_DRIVER_FAULT,
)

# The SYSTEM's causes stay on a Close: they do not depend on the port. Besides
# these, any ALARM_OTHER that is not link_manager's -- a core node not running
# or not answering, no /system_state -- (_is_system_alarm). An unnamed arm
# fault also travels as ALARM_OTHER; it stays with the system's because the
# number cannot tell them apart, and staying is the prudent side.
SYSTEM_CAUSES = (
    SystemState.ALARM_ROUTINE_INVALID,
)


class AlarmsMixin:
    """Raising, clearing and withdrawing the standing alarm."""

    # ---- Is an alarm blocking ----
    def _blocking(self):
        """Does the standing alarm restrict anything at all."""
        return (self._alarm_cause != SystemState.ALARM_NONE
                and self._alarm_severity != SystemState.SEVERITY_NOTICE)

    # ---- Withdrawing a notice and dropping the port's alarms ----
    def _on_active_alarms(self, msg: ActiveAlarms):
        """Withdraw a standing NOTICE once the watchdog stops reporting it.

        WHAT IT DOES: if the standing alarm is a NOTICE and no alarm in the
        list has its cause, the alarm is dropped, with a line in the log. A
        NOTICE blocks nothing and the mode never went to ALARM for it, so
        there is nothing to acknowledge; latched, it would leave alarm_cause
        standing until somebody called clear_alarm -- a notice about a
        restarted move_group would stay for the rest of the session.

        WHAT IT DOES NOT DO: withdraw anything that restricts. HALT, BLOCK
        and DEENERGISE stay latched until clear_alarm: the condition going
        away is not the operator having seen it. Nor a latched system alarm
        that a NOTICE has since covered (_system_alarm_latched): when the
        notice repeats the cause -- link_manager's ALARM_OTHER on top of a
        node that stopped answering -- raise_alarm takes its severity, it
        reads NOTICE, and without the mark the notice going away would take
        the dead node's alarm with it. A tilt raised as NOTICE is withdrawn
        like any other notice. Nor does it touch base_mode, which clear_alarm
        drops to IDLE: a notice never took it anywhere. And nothing is
        decided while the watchdog is silent: no list, no withdrawal.

        No race with the raise: the watchdog publishes the list before it
        raises, and only after the same cause has headed it for
        alarm_debounce checks, so any list that arrives after a raise
        already carries it while the condition holds.
        """
        if (self._alarm_cause == SystemState.ALARM_NONE
                or self._alarm_severity != SystemState.SEVERITY_NOTICE
                or self._system_alarm_latched):
            return
        if any(a.cause == self._alarm_cause for a in msg.alarms):
            return
        withdrawn = ALARM_NAMES.get(self._alarm_cause, "fault")
        detail = self._alarm_detail
        self._clear_alarm_fields()
        self._status = MODE_NAMES[self._mode()]
        self._publish_state()
        self._log(EventLog.LEVEL_INFO,
                  f"notice withdrawn, its cause is gone ({withdrawn}): {detail}")

    def _drop_session_alarm(self):
        """On a Close the operator asked for, drop what came from the port.

        An alarm lives as long as its source; the stop lives as long as the
        operator decides.

        WHAT IT DROPS: the standing alarm when it is the ARM's -- ARM_CAUSES,
        at any severity, DEENERGISE included -- or the PORT STACK's,
        link_manager's own ALARM_OTHER. Their source is disconnected. The
        arm that answers on the next port reports again whatever
        it still has, and the mode follows from that; in Gazebo it does not
        come back, because the virtual arm restarts whole. Closing a port is
        not a verdict on the arm either way.

        WHAT IT NEVER DROPS: the stop -- estop_sw, the latch and estop_hw are
        not even read here: it is a decision, not a report -- and the
        SYSTEM's alarms: ROUTINE_INVALID and any other ALARM_OTHER (a core node
        not running or not answering), whose cause is not the port. Nor
        anything at all while _system_alarm_latched is set: then the cause
        and detail on show may be a milder alarm's, raised on top of a system
        one that is still underneath.

        base_mode is already IDLE (leaving CONNECTED dropped it), so this
        does not go through clear_alarm, which would log it as the operator's.
        """
        cause = self._alarm_cause
        if cause == SystemState.ALARM_NONE:
            return
        if self._system_alarm_latched or self._is_system_alarm(cause,
                                                               self._alarm_detail):
            self._log(EventLog.LEVEL_WARN,
                      f"the system alarm stays after closing the port "
                      f"({ALARM_NAMES.get(cause, 'fault')}): {self._alarm_detail}; "
                      "its cause does not depend on the port")
            return
        from_port = (cause in ARM_CAUSES
                     or (cause == SystemState.ALARM_OTHER
                         and self._is_link_manager_alarm(self._alarm_detail)))
        if not from_port:
            # A cause these tables do not know: staying is the prudent side.
            return
        detail = self._alarm_detail
        self._clear_alarm_fields()
        self._publish_state()
        self._log(EventLog.LEVEL_INFO,
                  f"alarm of the closed port withdrawn "
                  f"({ALARM_NAMES.get(cause, 'fault')}): {detail}; "
                  "if it persists, the arm reports it again on reconnecting")

    @classmethod
    def _is_system_alarm(cls, cause, detail):
        """ROUTINE_INVALID, or an ALARM_OTHER that is not link_manager's.

        By cause and detail only, not by severity: the severity says how much
        it restricts, not where it came from. A DEENERGISE is the arm's
        through its cause (only the arm cuts power, and it does so as TILT).
        """
        return (cause in SYSTEM_CAUSES
                or (cause == SystemState.ALARM_OTHER
                    and not cls._is_link_manager_alarm(detail)))

    @staticmethod
    def _is_link_manager_alarm(detail):
        """Whether an ALARM_OTHER is link_manager's own degraded heartbeat.

        The watchdog writes it as "<node>: <detail>", one per degraded node
        joined with "; ". It counts only if EVERY part is link_manager's: a
        second node degraded in the same alarm is a symptom a new port does
        not cure, and that one stays.
        """
        parts = detail.split("; ") if detail else []
        return bool(parts) and all(p.startswith("link_manager: ") for p in parts)

    def _clear_alarm_fields(self):
        """Empty the alarm fields, and nothing else. base_mode is not touched."""
        self._alarm_cause = SystemState.ALARM_NONE
        self._alarm_severity = SystemState.SEVERITY_HALT
        self._alarm_detail = ""
        self._alarm_action = ""
        self._system_alarm_latched = False

    # ---- Raising and clearing: ~/raise_alarm, ~/clear_alarm ----
    def _srv_raise_alarm(self, req, res):
        """~/raise_alarm: stand an alarm. Called by the detectors, and by
        _check_tool_change for its timeout.

        A different cause never lowers the standing severity. The power-cut
        severity also drops the drives. Raising the same cause again updates
        it without a new log line.
        """
        cause = req.cause if req.cause in ALARM_NAMES else SystemState.ALARM_OTHER
        detail = req.detail or ALARM_NAMES[cause]

        # Re-raising the same cause is normal, not an error: the detector keeps
        # reporting while the condition holds, and that is what stops an
        # operator from clearing their way past a fault that is still there.
        repeated = (self._alarm_cause == cause)

        # The WORST standing alarm wins while more than one is up. A lost
        # encoder arriving after a routine-invalid notice must not be softened
        # by it.
        severity = (req.severity if req.severity in SEVERITY_RANK
                    else SystemState.SEVERITY_HALT)
        if (repeated or self._alarm_cause == SystemState.ALARM_NONE
                or SEVERITY_RANK[severity] >= SEVERITY_RANK[self._alarm_severity]):
            self._alarm_severity = severity
        if severity == SystemState.SEVERITY_DEENERGISE:
            # A power cut (system_watchdog cuts the drives): DISABLED once the
            # alarm is cleared, and the next HOME is the first again.
            self._drives_off()
            self._armed_at_stop = False
        # Remembered even when a milder alarm covers the cause: it is what
        # stops a Close, or a notice going away, from taking a covered dead
        # node with it (see __init__). Only if it latches: a system notice (an
        # optional node going quiet) still does not latch, and is withdrawn
        # when the watchdog stops listing it, like any notice.
        if (self._is_system_alarm(cause, detail)
                and severity != SystemState.SEVERITY_NOTICE):
            self._system_alarm_latched = True

        self._alarm_cause = cause
        self._alarm_detail = detail
        self._alarm_action = req.action or ALARM_ACTIONS.get(cause, "")
        self._status = f"alarm: {detail}"
        self._transition_explained()
        self._publish_state()

        if not repeated:
            self._log(EventLog.LEVEL_ERROR,
                      f"ALARM {SEVERITY_NAMES.get(self._alarm_severity, '')} "
                      f"({ALARM_NAMES[cause]}): {detail}")

        res.success = True
        res.message = f"alarm raised: {ALARM_NAMES[cause]}"
        return res

    def _srv_clear_alarm(self, req, res):
        """~/clear_alarm: clear the standing alarm and take the base state
        back to IDLE. The cause is not checked: the detector raises it again if
        it persists."""
        if self._alarm_cause == SystemState.ALARM_NONE:
            res.success, res.message = True, "no alarm to clear"
            return res

        # No check that the cause is gone: this node is not the one watching for
        # it. Whatever raised the alarm will raise it again on its next check if
        # the condition still holds, which keeps the fault authoritative without
        # mode_manager having to know how to measure every kind of fault.
        cleared = ALARM_NAMES.get(self._alarm_cause, "fault")
        self._clear_alarm_fields()
        self._base = SystemState.MODE_IDLE
        self._status = "alarm cleared, IDLE"
        self._transition_explained()
        self._publish_state()
        self._log(EventLog.LEVEL_WARN, f"alarm cleared ({cleared}); IDLE")

        res.success = True
        res.message = f"alarm cleared ({cleared}); IDLE"
        return res
