# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""TOOL_CHANGE: entering it from /tool_state or the planner, leaving it, and
its timeout alarm.

READS   _changing _log _last_mode _tool_tcp _tool_name _model_tcp _link_state
        _change_alarmed _tool_change_timeout _model_detail _changing_since
WRITES  _changing _changing_since _change_alarmed _model_detail _status
        _tool_tcp _tool_name _model_tcp
CALLS   _no_port (LinkMixin) _disconnected (LinkMixin) _now (ModeMixin)
        _transition_explained (SystemStateMixin)
        _publish_frames (WorkSpacesMixin) _publish_state (SystemStateMixin)
        _mode (ModeMixin) _srv_raise_alarm (AlarmsMixin)
"""

import math

from barc_utils.rotations import rpy_to_matrix
from barc_interfaces.msg import ExecutionState, SystemState, EventLog, ToolState
from barc_interfaces.srv import RaiseAlarm

from .names import MODE_NAMES


# When two TCPs are the same one (_same_tcp): the planner's, as
# motion_controller reads it back, and the fitted tool's. The tool's file
# carries six decimals, so the same tool agrees to far less than this.
TCP_POS_TOL = 5e-4        # [m]
TCP_ANGLE_TOL = 0.002     # [rad]

def _same_tcp(a, b):
    """Whether two TCPs, x y z [m] roll pitch yaw [rad], are the same."""
    if len(a) != 6 or len(b) != 6:
        return False
    if math.dist(a[:3], b[:3]) > TCP_POS_TOL:
        return False
    rel = rpy_to_matrix(*a[3:]).T @ rpy_to_matrix(*b[3:])
    cos = (float(rel.trace()) - 1.0) / 2.0
    return math.acos(max(-1.0, min(1.0, cos))) <= TCP_ANGLE_TOL


class ToolChangeMixin:
    """Entering, holding and leaving TOOL_CHANGE."""

    # ---- Is a tool change in progress ----
    def _tool_changing(self):
        """The planner is being given another tool: TOOL_CHANGE."""
        return self._changing and not self._no_port() and not self._disconnected()

    # ---- Entering TOOL_CHANGE ----
    def _enter_tool_change(self, why):
        """Enter TOOL_CHANGE: start its timeout, set the status and log it.

        `why` is the reason shown. Called by _on_tool_state and _on_model.
        """
        self._changing = True
        self._changing_since = self._now()
        self._change_alarmed = False
        self._model_detail = why
        self._status = f"tool change: the planner is being given the fitted tool ({why})"
        self._log(EventLog.LEVEL_WARN, f"{MODE_NAMES[self._last_mode]} -> TOOL_CHANGE: {why}")
        self._transition_explained()

    def _on_tool_state(self, msg: ToolState):
        """Another tool: TOOL_CHANGE now, before anything can start.

        Another TCP, or another name with the same TCP: that one may have
        another 3D model, and the planner's is checked as its TCP is
        (motion_controller); if it turns out the same, the change ends at its
        first answer.

        motion_controller looks at the planner once a second; in that second
        a goal could still be planned for the tool that came off. So the
        change is entered here as soon as the fitted tool's TCP differs from
        the planner's last answer, and left only when the planner answers
        with this one (_on_model).
        """
        tcp = [msg.tcp_offset.x, msg.tcp_offset.y, msg.tcp_offset.z,
               msg.tcp_rotation_rpy.x, msg.tcp_rotation_rpy.y, msg.tcp_rotation_rpy.z]
        was, was_name = self._tool_tcp, self._tool_name
        self._tool_tcp, self._tool_name = tcp, msg.name
        # WPos0 is the TCP at HOME: another tool moves it.
        if not _same_tcp(was, tcp):
            self._publish_frames()
            self._publish_state()
        connected = not self._no_port() and not self._disconnected()
        other_tcp = not _same_tcp(was, tcp) and not _same_tcp(self._model_tcp, tcp)
        other_name = bool(was) and msg.name != was_name
        if (connected and not self._changing and self._model_tcp
                and (other_tcp or other_name)):
            self._enter_tool_change(f"'{msg.name or 'no tool'}' fitted")
            self._publish_state()

    def _on_model(self, msg: ExecutionState):
        """Enter or leave TOOL_CHANGE from what the planner has; True if it changed."""
        self._model_tcp = list(msg.model_tcp)
        connected = not self._no_port() and not self._disconnected()
        if msg.model == ExecutionState.MODEL_STALE and connected and not self._changing:
            self._enter_tool_change(msg.model_detail)
            return True
        if msg.model == ExecutionState.MODEL_STALE and self._changing:
            # The better reason: the two TCPs, for the alarm if it comes to it.
            self._model_detail = msg.model_detail
        # Left only when the planner has THIS tool: an OK judged against a TF
        # that had not yet heard of the new tool is the old one agreeing with
        # itself.
        # And only when link_manager has finished giving the stack the tool:
        # in the simulator the arm is spawned again, and its controllers come
        # back after the planner does.
        reloading = bool(getattr(self._link_state, "reloading", False))
        if (msg.model == ExecutionState.MODEL_OK and self._changing and not reloading
                and (not self._tool_tcp or _same_tcp(self._model_tcp, self._tool_tcp))):
            self._changing = False
            # After the change: its base, or DISABLED with the drives off.
            after = self._mode()
            self._status = MODE_NAMES[after]
            self._log(EventLog.LEVEL_INFO,
                      f"TOOL_CHANGE -> {MODE_NAMES[after]}: the planner "
                      "has the fitted tool")
            self._transition_explained()
            return True
        return False

    # ---- Leaving it, and its timeout ----
    def _check_tool_change(self):
        """Without a port the change is dropped; one that lasts too long, an alarm."""
        if self._changing and (self._no_port() or self._disconnected()):
            # No planner to wait for. The next connection starts a planner
            # from the file tool_manager wrote, and if that one still differs
            # it is TOOL_CHANGE again.
            self._changing = False
            return
        if (not self._changing or self._change_alarmed
                or self._now() - self._changing_since < self._tool_change_timeout):
            return
        self._change_alarmed = True
        req = RaiseAlarm.Request()
        req.cause = SystemState.ALARM_OTHER
        req.severity = SystemState.SEVERITY_BLOCK
        req.detail = (f"the planner did not take the fitted tool in "
                      f"{self._tool_change_timeout:.0f} s: {self._model_detail}")
        req.action = ("look at move_group's output in /tmp/arm_launch.log; "
                      "close the port and open it again, or fit the tool again")
        self._srv_raise_alarm(req, RaiseAlarm.Response())
