# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What is stored from the nodes and the arm, and forgetting the arm's
readings when its session ends.

READS   _link_phase _arm_fault _log
WRITES  _beats _js_at _joints _arm_fault _link_phase
CALLS   _follow_port (SeamsMixin)
"""

import time

from sensor_msgs.msg import JointState

from arm_interfaces.msg import ArmFault
from barc_interfaces.msg import EventLog, Heartbeat as HeartbeatMsg, LinkState


class ReadingsMixin:
    """The input callbacks that keep the latest readings."""

    # ---- Inputs ----
    def _on_beat(self, msg: HeartbeatMsg):
        """Store a node's latest heartbeat with its arrival time.

        Called on every /node_heartbeat message.
        """
        self._beats[msg.node] = (time.monotonic(), msg.status, msg.detail)

    def _on_joints(self, msg: JointState):
        """Store the latest joint positions and when they arrived.

        Called on every /joint_states message; the arrival time feeds /link_ok.
        """
        self._js_at = time.monotonic()
        for name, pos in zip(msg.name, msg.position):
            self._joints[name] = pos

    def _on_arm_fault(self, msg: ArmFault):
        """What the arm says about itself.

        Stored, not judged: the mapping from fault to alarm is a table, because
        the decision of WHICH fault this is was already made where the sensor
        is. Re-deciding it here would be a second opinion that is wrong exactly
        when it matters.
        """
        self._arm_fault = msg if msg.fault != ArmFault.FAULT_NONE else None

    def _on_link_state(self, msg: LinkState):
        """Follow the port; forget what the arm said when its link ends.

        The port decides who drives /estop_button and /arm_fault
        (_follow_port, and the header).

        WHAT IT DOES: on the way OUT of CONNECTED -- to LINK_LOST,
        DISCONNECTING or anything else -- it drops the last /arm_fault and the
        last joint positions: nobody will say FAULT_NONE for a port that is
        gone, and a fault kept with no expiry would stay in /active_alarms in
        NO_PORT and come back on reconnecting, in a session where nobody
        reported it.

        WHAT IT DOES NOT DO: forget on every phase other than CONNECTED. The
        CONNECTING phase is republished as its detail advances, and a fault
        the arm reports while the link is still being made would be wiped by
        the next step. Nor does it touch mode_manager's alarm: whether the
        alarm itself survives the Close is decided there, where the stop and
        the safety alarms are kept.

        The joint positions go for the same reason as the fault. They are a
        reading from the arm, and a joint left past its travel would keep
        re-raising JOINT_LIMIT from the old session's last sample, in NO_PORT,
        every RERAISE_EVERY checks.
        """
        self._follow_port(msg.port)
        leaving = (self._link_phase == LinkState.PHASE_CONNECTED
                   and msg.phase != LinkState.PHASE_CONNECTED)
        self._link_phase = msg.phase
        if not leaving:
            return
        if self._arm_fault is not None:
            joint = f", {self._arm_fault.joint}" if self._arm_fault.joint else ""
            self._log(EventLog.LEVEL_INFO,
                      "forgetting the arm fault of the session that ends "
                      f"({self._arm_fault.fault}{joint}): if it persists, the "
                      "arm will report it again when it comes back")
        self._arm_fault = None
        self._joints = {}
