# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The output: /active_alarms, and raising to mode_manager (with the one
automatic power cut).

READS   _raised _strikes _alarm_cli _pub_alarms _log
WRITES  _raised _power_cut
CALLS   _real_port (SeamsMixin), _command_arm_estop (ArmBridgeMixin)
"""

from barc_interfaces.msg import ActiveAlarms, Alarm, EventLog, SystemState
from barc_interfaces.srv import RaiseAlarm


# A re-raise of the same cause goes out once every this many bad checks: it
# keeps the alarm true while the condition holds without burying the log.
RERAISE_EVERY = 20


class AlarmsMixin:
    """Publishing what is wrong and raising the worst of it."""

    # ---- Output ----
    def _publish_alarms(self, active):
        """What is wrong right now, all of it.

        Published always, also when there is nothing: an empty list is an
        answer -- nothing is wrong -- and silence is not. Latched, so that a
        screen that opens later learns it too.
        """
        msg = ActiveAlarms()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.alarms = []
        for cause, severity, detail, action in active:
            a = Alarm()
            a.cause = cause
            a.severity = severity
            a.detail = detail
            a.action = action
            msg.alarms.append(a)
        self._pub_alarms.publish(msg)

    def _raise(self, cause, severity, detail, action):
        """Raise an alarm on mode_manager's raise_alarm, without flooding it.

        A cause already raised is sent again only every RERAISE_EVERY bad
        checks. A DEENERGISE severity also cuts the arm's power.
        """
        if (self._raised == cause
                and self._strikes.get(cause, 0) % RERAISE_EVERY != 0):
            return
        first = self._raised != cause
        self._raised = cause
        if not self._alarm_cli.service_is_ready():
            if first:
                self._log(EventLog.LEVEL_ERROR,
                          f"{detail} (mode_manager is not answering to raise it)")
            return
        req = RaiseAlarm.Request()
        req.cause = cause
        req.severity = severity
        req.detail = detail
        req.action = action
        self._alarm_cli.call_async(req)

        # THE ONE AUTOMATIC POWER CUT. Everything else in this node stops the
        # arm and leaves it holding; this is the case where holding is a
        # fiction. It goes out here rather than through estop_sw because it is
        # a fault the system detected, not a stop anybody asked for, and it is
        # released from _on_state when the alarm goes (_follow_power_cut).
        if severity == SystemState.SEVERITY_DEENERGISE:
            if self._real_port():
                self._power_cut = True
            self._command_arm_estop(True)

        if first:
            self._log(EventLog.LEVEL_ERROR, f"ALARM: {detail}")
