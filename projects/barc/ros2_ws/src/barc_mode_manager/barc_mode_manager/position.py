# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""/arm_position: BPos, MPos and WPos.

READS   _active_space _machine_origin _tool_name _tcp_frame _flange_frame
        _position_pub _tf
CALLS   _base_frame (WorkSpacesMixin) _space_frame (WorkSpacesMixin)
        _space_zero (WorkSpacesMixin)
"""

import numpy as np

from rclpy.time import Time

from tf2_ros import TransformException

from geometry_msgs.msg import Pose

from barc_utils.rotations import matrix_to_quat, quat_to_matrix
from barc_interfaces.msg import ArmPosition, SystemState


class PositionMixin:
    """Computing and publishing /arm_position."""

    # ---- Publishing /arm_position ----
    def _publish_position(self):
        """/arm_position: the TCP and the flange, in the three systems.

        BPos is the TCP as TF has it. MPos is the flange from the machine
        origin, so it does not depend on the tool. WPos is the TCP from the
        active zero and along its axes, exactly as a goal written in the
        active space is read: what the screen shows is what can be typed.
        """
        msg = ArmPosition()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._base_frame()
        msg.active_work_space = self._active_space
        msg.work_frame = self._space_frame(self._active_space)
        msg.tool = self._tool_name or ""
        try:
            tcp = self._tf.lookup_transform(self._base_frame(), self._tcp_frame, Time())
            fl = self._tf.lookup_transform(self._base_frame(), self._flange_frame, Time())
        except TransformException:
            msg.valid = False
            self._position_pub.publish(msg)
            return
        msg.valid = True

        tp, tq = tcp.transform.translation, tcp.transform.rotation
        msg.bpos = _pose([tp.x, tp.y, tp.z], [tq.x, tq.y, tq.z, tq.w])

        fp, fq = fl.transform.translation, fl.transform.rotation
        mo = self._machine_origin
        msg.mpos = _pose([fp.x - mo[0], fp.y - mo[1], fp.z - mo[2]],
                         [fq.x, fq.y, fq.z, fq.w])

        def seen_from(space):
            origin, quat, is_set = self._space_zero(space)
            if not is_set:
                return None
            r = quat_to_matrix(_Quat(*quat))
            p = r.T @ (np.array([tp.x, tp.y, tp.z]) - np.array(origin))
            q = matrix_to_quat(r.T @ quat_to_matrix(tq))
            return _pose(p, q)

        msg.wpos0 = seen_from(SystemState.WORK_SPACE_ABSOLUTE)
        # In MPos what is written and read is the FLANGE, so that is WPos.
        wpos = (msg.mpos if self._active_space == SystemState.WORK_SPACE_MACHINE
                else seen_from(self._active_space))
        msg.wpos_valid = wpos is not None
        if wpos is not None:
            msg.wpos = wpos
        self._position_pub.publish(msg)


class _Quat:
    """A quaternion with x y z w fields, for quat_to_matrix."""

    def __init__(self, x, y, z, w):
        self.x, self.y, self.z, self.w = x, y, z, w


def _pose(p, q):
    """A geometry_msgs Pose from a position x y z [m] and a quaternion x y z w."""
    out = Pose()
    out.position.x, out.position.y, out.position.z = (float(v) for v in p)
    (out.orientation.x, out.orientation.y, out.orientation.z,
     out.orientation.w) = (float(v) for v in q)
    return out
