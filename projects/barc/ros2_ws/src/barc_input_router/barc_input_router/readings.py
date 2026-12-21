# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What the input router stores from the system's topics.

Callbacks of /system_state, /link_state, /joint_states and
/robot_description. They only store: every decision is taken later, by
the actions, against what was stored here.

READS
  self.get_logger.
WRITES
  self._joints, self._limits, self._link, self._state.
CALLS
  (none)
"""

from xml.etree import ElementTree

from sensor_msgs.msg import JointState
from std_msgs.msg import String
from barc_interfaces.msg import LinkState, SystemState


class ReadingsMixin:
    """Callbacks that store what the topics say, for the actions to read."""

    # ---- Inputs ----
    def _on_state(self, msg: SystemState):
        """Callback of /system_state: keep the latest, which the refusals read."""
        self._state = msg

    def _on_link(self, msg: LinkState):
        """Callback of /link_state: keep the latest, to know the port and the arm."""
        self._link = msg

    def _on_joints(self, msg: JointState):
        """Callback of /joint_states: keep the latest, for goals that start from it."""
        self._joints = msg

    def _on_urdf(self, msg: String):
        """The limits of each joint, taken from the URDF the system publishes.

        Kept in radians, which is how they arrive and how they travel; turning
        them into degrees is the business of whoever shows them.
        """
        try:
            root = ElementTree.fromstring(msg.data)
        except ElementTree.ParseError as e:
            self.get_logger().warning(f"could not parse the URDF: {e}")
            return
        limits = {}
        for joint in root.findall("joint"):
            lim = joint.find("limit")
            name = joint.get("name")
            if lim is None or name is None:
                continue
            lo, hi = lim.get("lower"), lim.get("upper")
            if lo is None or hi is None:
                continue
            limits[name] = (float(lo), float(hi))
        if limits:
            self._limits = limits
            self.get_logger().info(f"limits of {len(limits)} joints read from the URDF")
