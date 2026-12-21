# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""/joint_states and the fresh reading a point is taught from.

READS   _lock  _joints_stamp  _js_timeout  _joints  _joint_names
WRITES  _joints  _joints_stamp
CALLS   -
"""

from sensor_msgs.msg import JointState


class JointsMixin:
    """The arm's joints as last read, and how fresh they are."""

    # ------------------------------------------------------------------
    # Joint state
    # ------------------------------------------------------------------
    def _on_joints(self, msg: JointState):
        """Remember the latest position of each joint and when it arrived.
        Called on every /joint_states message."""
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = pos
            self._joints_stamp = self.get_clock().now()

    def _live_positions(self):
        """Current joint values, or None with a reason.

        Teaching means "save exactly where it is", so a stale reading is worse
        than no reading: it would store a position the arm left seconds ago."""
        with self._lock:
            if self._joints_stamp is None:
                return None, "no /joint_states received yet"
            age = (self.get_clock().now() - self._joints_stamp).nanoseconds / 1e9
            if age > self._js_timeout:
                return None, f"/joint_states is {age:.1f} s old"
            missing = [n for n in self._joint_names if n not in self._joints]
            if missing:
                return None, f"missing joints: {', '.join(missing)}"
            return [self._joints[n] for n in self._joint_names], ""
