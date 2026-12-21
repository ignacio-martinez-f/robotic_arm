# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The fitted tool's model: /tool_description, its joints on /tf_static, and in
Gazebo driving its joints and reading them back.

READS   _flange _gz_at _gz_cmd _gz_drawn _gz_joints _gz_speeds _joint_msgs _model _sim _tcp_lock
        _tf _view_pub _view_sent
WRITES  _gz_at _gz_drawn _gz_joints _gz_speeds _joint_msgs _view_sent
CALLS   _out_now (ChannelsMixin), _outputs (ChannelsMixin), _placement (TcpMixin)
"""

import time

from rclpy.duration import Duration

from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from barc_utils.tool_model import empty_view

from barc_tool_manager.actions import POLL


# In Gazebo: how old a reading may be to still be drawn [s], and how far a
# joint has to have moved to be drawn again [m or rad].
GZ_FRESH = 0.5
GZ_DRAW_STEP = 1e-4
# How far ahead the point sent to Gazebo's tool_controller is [s]: about two
# steps of a move, so the joint is never asked to jump.
GZ_LEAD = 0.1
# In Gazebo a set ends when the tool's joints are at rest -- arrived, or
# stopped on a part -- and not only when the sheet's speed says it should:
# the jaws follow through a PID and lag a little behind, and a routine that
# moved on would lift before they grip. At rest: under GZ_STILL [m/s or
# rad/s] for GZ_STILL_FOR [s]; waited at most GZ_SETTLE_MAX [s] past the
# estimated time.
GZ_STILL = 0.002
GZ_STILL_FOR = 0.1
GZ_SETTLE_MAX = 1.5


class ModelViewMixin:
    """Drawing the fitted tool's model, and driving its joints in Gazebo."""

    # ---- The model, drawn ----
    def _publish_view(self):
        """/tool_description for the fitted tool, and its joints where they are."""
        if self._model is not None:
            xyz, rpy = self._placement()
            text = self._model.view_description(self._flange, xyz, rpy)
        else:
            text = empty_view(self._flange)
        if text != self._view_sent:
            self._view_sent = text
            self._view_pub.publish(String(data=text))
        self._publish_joints()

    def _joint_values(self):
        """The model's joints driven by outputs: q = value * per_unit + offset."""
        given = {}
        for name, ch in self._outputs().items():
            j = ch.get("joint")
            if not isinstance(j, dict):
                continue
            value = self._out_now(name)
            if value is None:
                # Never set: where the output starts, the low end of its range.
                value = float((ch.get("range") or [0.0])[0])
            given[j["name"]] = float(value) * float(j["per_unit"]) + float(j.get("offset", 0.0))
        return given

    # ---- Gazebo's side of the tool ----
    def _gz_reading(self):
        """Where Gazebo has the tool's joints, or None when it is not saying."""
        if not self._sim or time.monotonic() - self._gz_at > GZ_FRESH:
            return None
        return dict(self._gz_joints)

    def _on_gz_joints(self, msg):
        """Keep where the tool's joints are and how fast they move, from Gazebo."""
        self._gz_joints = dict(zip(msg.name, msg.position))
        self._gz_speeds = dict(zip(msg.name, msg.velocity))
        self._gz_at = time.monotonic()

    def _settle_gz(self):
        """In Gazebo, wait until the tool's joints are at rest: arrived, or
        stopped on a part. Outside Gazebo, nothing to wait for: the move took
        the time the sheet's speed says, which is all a servo can tell."""
        if self._gz_reading() is None:
            return
        deadline = time.monotonic() + GZ_SETTLE_MAX
        still_since = None
        while time.monotonic() < deadline:
            speeds = list(self._gz_speeds.values())
            now = time.monotonic()
            if all(abs(v) < GZ_STILL for v in speeds):
                still_since = still_since or now
                if now - still_since >= GZ_STILL_FOR:
                    return
            else:
                still_since = None
            time.sleep(POLL)

    def _follow_gz(self):
        """In Gazebo, draw the joints again when they have moved there."""
        reading = self._gz_reading()
        if reading is None or self._model is None:
            return
        drawn = self._gz_drawn or {}
        if any(abs(v - drawn.get(k, float("inf"))) > GZ_DRAW_STEP for k, v in reading.items()):
            self._publish_joints()

    def _drive_gz(self):
        """In Gazebo, send the tool's joints where its outputs are now."""
        model = self._model
        if not self._sim or model is None:
            return
        joints = model.sim_joints()
        if not joints:
            return
        q = model.positions(self._joint_values())
        msg = JointTrajectory()
        msg.joint_names = list(joints)
        point = JointTrajectoryPoint()
        # Off the limits by a hair (ToolModel.sim_target): a jaw sent onto its
        # stop would have the PID's integral pushing into it for good.
        point.positions = [float(model.sim_target(j, q.get(j, 0.0))) for j in joints]
        point.time_from_start = Duration(seconds=GZ_LEAD).to_msg()
        msg.points = [point]
        self._gz_cmd.publish(msg)

    # ---- The joints on /tf_static ----
    def _publish_joints(self):
        """Each joint of the model on /tf_static, rewritten in place.

        Where the outputs have them; in Gazebo, where the simulator says they
        are, so a jaw stopped by a part is drawn stopped.
        """
        model = self._model
        if model is None:
            return
        xyz, rpy = self._placement()
        reading = self._gz_reading()
        given = reading if reading else self._joint_values()
        self._gz_drawn = reading
        with self._tcp_lock:
            sent = []
            for parent, child, pos, quat in model.transforms(self._flange, given, xyz, rpy):
                tf = self._joint_msgs.get(child)
                if tf is None:
                    tf = self._joint_msgs[child] = TransformStamped()
                tf.header.stamp = self.get_clock().now().to_msg()
                tf.header.frame_id = parent
                tf.child_frame_id = child
                tf.transform.translation.x, tf.transform.translation.y, \
                    tf.transform.translation.z = pos
                (tf.transform.rotation.x, tf.transform.rotation.y,
                 tf.transform.rotation.z, tf.transform.rotation.w) = quat
                sent.append(tf)
            self._tf.sendTransform(sent)
