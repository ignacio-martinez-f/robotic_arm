# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What the node hears: the system state and the joints.

/system_state is kept as the authority every request is checked against,
and its edge into an estop or a halting alarm abandons whatever runs.
/joint_states is kept as the latest position of each joint and as a short
history, so the joints at a past instant can be read (a guard that fired).

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _activity _joint_names _lock _log
WRITES _joint_hist _joints _pb_paused _pb_stop _state
CALLS  _interrupt
"""

import time

from sensor_msgs.msg import JointState

from barc_interfaces.msg import ExecutionState
from barc_interfaces.msg import EventLog, SystemState


class ReadingsMixin:
    """What the node hears: the system state and the joints."""

    # ---- Inputs ----

    def _on_state(self, msg: SystemState):
        """Subscription callback of /system_state: keep it, and abandon what is
        running on the edge into an estop or a halting alarm."""
        previous = self._state
        self._state = msg

        # An estop that waits for the current motion to finish is not an estop.
        # Authority is also rechecked between routine segments, but a segment can
        # be seconds long and a goal longer, so the edge is acted on here.
        #
        # On a PHYSICAL estop the arm has already stopped by the time this
        # arrives -- the button is resolved in firmware, without ROS. Sending the
        # order anyway is harmless and keeps one path for both cases; what
        # matters is that whatever was running is abandoned rather than resumed
        # when the arm comes back.
        #
        # Not every alarm stops what is running. A BLOCK refuses new work and
        # lets the current segment finish -- tool_manager dying mid-routine does
        # not justify clamping the arm somewhere between two taught points --
        # while a HALT means the position cannot be trusted and the arm stops
        # where it is. mode_manager has withdrawn the permission either way,
        # so the routine ends at its next boundary regardless.
        alarm_halts = (msg.mode == SystemState.MODE_ALARM
                       and msg.alarm_severity in (SystemState.SEVERITY_HALT,
                                                  SystemState.SEVERITY_DEENERGISE))
        halted = msg.estop_latched or alarm_halts
        was = previous is not None and (
            previous.estop_latched
            or (previous.mode == SystemState.MODE_ALARM
                and previous.alarm_severity in (SystemState.SEVERITY_HALT,
                                                SystemState.SEVERITY_DEENERGISE)))
        if halted and not was and self._activity != ExecutionState.ACTIVITY_NONE:
            self._pb_stop = True
            self._pb_paused.set()
            self._interrupt()
            self._log(EventLog.LEVEL_WARN,
                      "emergency stop: whatever was running is abandoned")

    def _on_joints(self, msg: JointState):
        """Subscription callback of /joint_states: keep the latest positions and
        append to the joint history once every joint has been heard."""
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = pos
            if all(n in self._joints for n in self._joint_names):
                self._joint_hist.append(
                    (time.monotonic(), [self._joints[n] for n in self._joint_names]))

    def _joints_at(self, t):
        """The joints at the monotonic instant `t`, between the two states
        around it; the latest if it is newer than all."""
        with self._lock:
            hist = list(self._joint_hist)
        if not hist:
            return self._current_positions()
        if t >= hist[-1][0]:
            return list(hist[-1][1])
        for (t0, q0), (t1, q1) in zip(hist, hist[1:]):
            if t0 <= t <= t1:
                a = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                return [x + a * (y - x) for x, y in zip(q0, q1)]
        return list(hist[0][1])

    def _current_positions(self):
        with self._lock:
            if not all(n in self._joints for n in self._joint_names):
                return None
            return [self._joints[n] for n in self._joint_names]
