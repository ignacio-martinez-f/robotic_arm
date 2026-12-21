# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Building and publishing /system_state, and logging mode changes nobody
announced.

READS   _base _alarm_cause _alarm_severity _alarm_detail _alarm_action
        _estop_hw _estop_sw _enabled _by_hand _rearm_due _homed _link_ok
        _frame _active_space _last_mode _activity _work_zero_set _status
        _activity_detail _log _machine_origin _state_pub
WRITES  _last_mode _status
CALLS   _mode (ModeMixin) _check_tool_change (ToolChangeMixin)
        _permissions (ModeMixin) _estop_latched (EstopMixin)
        _drives_mask (DrivesMixin) _space_zero (WorkSpacesMixin)
        _space_frame (WorkSpacesMixin) _link_status (LinkMixin)
"""

from barc_interfaces.msg import ExecutionState, SystemState, EventLog

from .names import MODE_NAMES


# Which source a state hands the arm to. The finer arbitration between the GUI
# and the pendant belongs to input_router, which is the node that can see which
# one is actually being touched.
SOURCE_FOR_MODE = {
    SystemState.MODE_IDLE:  SystemState.SOURCE_NONE,
    SystemState.MODE_JOG:   SystemState.SOURCE_GUI,
    SystemState.MODE_MOVE:  SystemState.SOURCE_GUI,
    SystemState.MODE_AUTO:  SystemState.SOURCE_ROUTINE,
    SystemState.MODE_TEACH: SystemState.SOURCE_GUI,
    SystemState.MODE_ESTOP: SystemState.SOURCE_NONE,
    SystemState.MODE_ALARM: SystemState.SOURCE_NONE,
}


class SystemStateMixin:
    """Publishing /system_state and explaining its changes."""

    # ---- Mode changes nobody announced ----
    def _transition_explained(self):
        """Count the transition just caused as already told.

        Whoever changes the mode on purpose knows WHY, and writes a better line
        than the one that comes from comparing before and after: "ESTOP: link
        to the arm lost" says something "IDLE -> ESTOP" does not, and its
        status text must not be overwritten with the bare mode name either.
        Marking it BEFORE publishing is what keeps the same change from
        appearing twice in /ui/event_log, the good line and the generic one
        behind it.
        """
        self._last_mode = self._mode()

    # ---- Publishing /system_state ----
    def _publish_state(self):
        """Build and publish /system_state, latched.

        Called on every change of state and by the publish_rate timer. Also
        the one place that notices a mode change nobody announced (the hold
        running out) and logs it.
        """
        self._check_tool_change()
        mode = self._mode()

        # THE MODE ALSO CHANGES WITHOUT ANYBODY CALLING, and this is the only
        # place both cases pass through. The ARRIVED / UNREACHABLE hold runs
        # out on its own: _holding() turns false and the mode drops to IDLE on
        # this very tick, with no callback involved. Handled anywhere else,
        # that change would go unseen: the published state would be IDLE with
        # the permissions open while status_message still said UNREACHABLE,
        # and barc_gui paints that text on its detail line, describing an arm
        # waiting for something that ended long ago.
        if mode != self._last_mode:
            detail = (self._activity_detail
                      if self._activity != ExecutionState.ACTIVITY_NONE else "")
            self._status = f"{MODE_NAMES[mode]}: {detail}" if detail \
                else MODE_NAMES[mode]
            self._log(EventLog.LEVEL_INFO,
                      f"{MODE_NAMES[self._last_mode]} -> {MODE_NAMES[mode]}")
            self._last_mode = mode

        perms = self._permissions()

        msg = SystemState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mode = mode
        msg.base_mode = self._base
        msg.authorised_source = SOURCE_FOR_MODE.get(mode, SystemState.SOURCE_NONE)

        msg.allow_jog = perms.jog
        msg.allow_goal = perms.goal
        msg.allow_routine = perms.routine

        msg.alarm_cause = self._alarm_cause
        msg.alarm_severity = self._alarm_severity
        msg.alarm_detail = self._alarm_detail
        msg.alarm_action = self._alarm_action
        msg.motion_active = self._activity != ExecutionState.ACTIVITY_NONE
        msg.estop_latched = self._estop_latched()
        msg.estop_hw = self._estop_hw
        msg.estop_sw = self._estop_sw
        msg.drives_enabled = self._enabled
        msg.drives = self._drives_mask()
        msg.drivers_by_hand = self._by_hand
        msg.rearm_due = self._rearm_due
        msg.homed = self._homed
        msg.link_ok = self._link_ok
        msg.active_frame = self._frame
        # The origin of the space ALREADY CHOSEN is published, so whoever does
        # the arithmetic has nothing to index. With the absolute space active
        # it is the machine origin, which is exactly what there is to subtract.
        active = self._active_space
        msg.machine_origin = [float(v) for v in self._machine_origin]
        origin, quat, is_set = self._space_zero(active)
        msg.work_origin = [float(v) for v in origin]
        msg.work_orientation = [float(v) for v in quat]
        msg.work_origin_set = is_set
        msg.work_frame = self._space_frame(active)
        msg.active_work_space = active
        msg.work_space_set = list(self._work_zero_set)
        if mode in (SystemState.MODE_NO_PORT, SystemState.MODE_DISCONNECTED):
            msg.status_message = self._link_status()
        else:
            msg.status_message = self._status

        self._state_pub.publish(msg)
