# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The arm's geometry: the model, TF, and MoveIt's IK and FK.

The joint axes, limits and reach come from /robot_description; the live TCP
and any frame come from TF; joint values for a pose come from /compute_ik and
a pose for joint values from /compute_fk. Goals, routines and the jog share
these, and also the test for the wrist singularity.

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _base _fk_client _group _ik_client _jog_axis_cos _jog_axis_dist
       _joint_names _state _tf_buffer _tip _work_prefix
WRITES _reach _shoulder _urdf
CALLS  _current_positions
"""

from xml.etree import ElementTree

import numpy as np

import rclpy
from rclpy.duration import Duration as RclDuration

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from tf2_ros import TransformException

from barc_utils.rotations import quat_to_matrix


class KinematicsMixin:
    """The arm's geometry: the model, TF, and MoveIt's IK and FK."""

    # ---- The model, TF and the kinematics services ----

    async def _solve_ik(self, pose_stamped: PoseStamped, timeout=1.0, seed=None):
        """Joint values for a pose, or None.

        The search starts from `seed`, where the arm is if none is given, and
        answers with the solution it finds near it: of the postures that
        reach the same pose, the one the seed is in.
        """
        if not self._ik_client.wait_for_service(timeout_sec=2.0):
            return None
        if seed is None:
            seed = self._current_positions()
        if seed is None:
            return None

        req = GetPositionIK.Request()
        req.ik_request.group_name = self._group
        req.ik_request.avoid_collisions = True
        # The trials of _approach go with a shorter timeout: there are many of
        # them, they run after a failure and they only have to answer yes or no.
        req.ik_request.timeout = Duration(sec=int(timeout),
                                          nanosec=int((timeout % 1) * 1e9))
        req.ik_request.pose_stamped = pose_stamped
        req.ik_request.robot_state = RobotState()
        req.ik_request.robot_state.joint_state.name = list(self._joint_names)
        req.ik_request.robot_state.joint_state.position = seed

        res = await self._ik_client.call_async(req)
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None

        got = dict(zip(res.solution.joint_state.name,
                       res.solution.joint_state.position))
        if not all(n in got for n in self._joint_names):
            return None
        return [got[n] for n in self._joint_names]

    def _wrist_singular(self):
        """The joint that has to leave zero, or None if the wrist is fine.

        Two joints with parallel axes are, for what matters, one: the wrist
        loses a degree of freedom and the IK has no reliable answer right
        there. The one that undoes it is the joint between the two, which is
        what separates them when it turns.

        It is checked this way and not as "J5 at zero" because what makes the
        singularity is the parallelism, not a particular number: if the model
        ever changes, this stays true and a comparison against zero does not.
        """
        if not self._urdf:
            return None
        tip = self._tcp_pose()
        if tip is None:
            return None
        p_tcp = np.array([tip.position.x, tip.position.y, tip.position.z])

        axes, through_tcp = [], []
        for name in self._joint_names:
            data = self._urdf.get(name)
            if data is None or data["child"] is None:
                return None
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._base, data["child"], rclpy.time.Time(),
                    timeout=RclDuration(seconds=0.2))
            except TransformException:
                return None
            axis = quat_to_matrix(tf.transform.rotation) @ data["axis"]
            axes.append(axis)
            # If the axis passes through the tip, turning that joint does not
            # move the tip. That is what tells the WRIST joints from the arm's.
            d = p_tcp - np.array([tf.transform.translation.x,
                                  tf.transform.translation.y,
                                  tf.transform.translation.z])
            through_tcp.append(float(np.linalg.norm(d - np.dot(d, axis) * axis))
                               <= self._jog_axis_dist)

        # TWO PARALLEL AXES ARE NOT ENOUGH. On this arm J2, J3 and J5 all pitch
        # and are parallel all the time without that being a singularity: they
        # move the tip, so they still contribute. The one that hurts is the
        # WRIST one, two tool turns about the same line, and what tells them
        # apart is that their axis passes through the tip.
        for i in range(len(axes)):
            j = i + 2
            if (j < len(axes) and through_tcp[i] and through_tcp[j]
                    and abs(float(np.dot(axes[i], axes[j]))) > self._jog_axis_cos):
                return self._joint_names[i + 1]
        return None

    async def _fk_pose(self, joints):
        """The TCP pose for these joint values, base frame; None without an answer."""
        if not self._fk_client.wait_for_service(timeout_sec=2.0):
            return None
        req = GetPositionFK.Request()
        req.header.frame_id = self._base
        req.fk_link_names = [self._tip]
        req.robot_state.joint_state.name = list(self._joint_names)
        req.robot_state.joint_state.position = [float(v) for v in joints]
        res = await self._fk_client.call_async(req)
        if (res is None or res.error_code.val != MoveItErrorCodes.SUCCESS
                or not res.pose_stamped):
            return None
        return res.pose_stamped[0].pose

    async def _fk_position(self, joints):
        """The TCP position for these joint values, base frame; None without an answer."""
        if not self._fk_client.wait_for_service(timeout_sec=2.0):
            return None
        req = GetPositionFK.Request()
        req.header.frame_id = self._base
        req.fk_link_names = [self._tip]
        req.robot_state.joint_state.name = list(self._joint_names)
        req.robot_state.joint_state.position = [float(v) for v in joints]
        res = await self._fk_client.call_async(req)
        if (res is None or res.error_code.val != MoveItErrorCodes.SUCCESS
                or not res.pose_stamped):
            return None
        p = res.pose_stamped[0].pose.position
        return np.array([p.x, p.y, p.z])

    def _tcp_position(self):
        """The TCP position in the base as an xyz array [m], or None when unknown."""
        pose = self._tcp_pose()
        if pose is None:
            return None
        return np.array([pose.position.x, pose.position.y, pose.position.z])

    def _frame_in_base(self, frame_id):
        """(rotation, translation) of a frame in the base frame, or (None, why).

        Goals, jogs and routine points may be written in any frame TF has: the
        base, the TCP, or a work space that mode_manager publishes (its
        machine zero, work_1 .. work_N). A work space is used only while
        /system_state says it is marked: a cleared zero stays in TF.
        """
        frame_id = frame_id or self._base
        if frame_id == self._base:
            return (np.eye(3), np.zeros(3)), ""
        if frame_id.startswith(self._work_prefix):
            try:
                n = int(frame_id[len(self._work_prefix):])
            except ValueError:
                n = 0
            st = self._state
            # work_0 is the TCP origin, and work_1.. follow it until a zero
            # is marked in them: all are always there, published by
            # mode_manager. Only a number past the last space is refused.
            count = len(st.work_space_set) if st is not None else 3
            if not 0 <= n <= count:
                return None, f"there is no work space {frame_id}"
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base, frame_id, rclpy.time.Time(),
                timeout=RclDuration(seconds=0.5))
        except TransformException as exc:
            return None, f"no TF {self._base} -> {frame_id}: {exc}"
        t = tf.transform.translation
        return (quat_to_matrix(tf.transform.rotation),
                np.array([t.x, t.y, t.z])), ""

    def _on_urdf(self, msg):
        """The axis, the child link and the limits of each revolute joint.

        The axis is expressed in the joint frame, which is the CHILD link's,
        and turning about its own axis does not move it: so the axis in base
        is the child's rotation applied to the URDF axis, nothing more.
        """
        try:
            root = ElementTree.fromstring(msg.data)
        except ElementTree.ParseError as e:
            self.get_logger().warning(f"could not parse the URDF: {e}")
            return
        joints = {}
        for j in root.findall("joint"):
            name = j.get("name")
            if name is None or j.get("type") not in ("revolute", "continuous"):
                continue
            axis, child, lim = j.find("axis"), j.find("child"), j.find("limit")
            if axis is None or child is None or axis.get("xyz") is None:
                continue
            v = np.array([float(x) for x in axis.get("xyz").split()])
            n = float(np.linalg.norm(v))
            if n < 1e-9:
                continue
            data = {"axis": v / n, "child": child.get("link"),
                    "lo": None, "hi": None}
            if lim is not None and lim.get("lower") and lim.get("upper"):
                data["lo"] = float(lim.get("lower"))
                data["hi"] = float(lim.get("upper"))
            joints[name] = data
        # THE REACH, adding up the links of the chain. It separates two
        # failures that look alike: a point that does not fit in the arm --
        # nothing to be done about that -- and one that fits but not in the
        # posture asked for. It comes from the model and not from a number
        # typed by hand, which would age badly.
        #
        # It takes the shoulder to be the SECOND joint, which is what it is on
        # an arm of this shape: the first turns about the vertical and brings
        # the tip neither closer nor further.
        origin = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [0.0, 0.0, 0.0]
            if o is not None and o.get("xyz"):
                xyz = [float(x) for x in o.get("xyz").split()]
            origin[j.find("child").get("link")] = (
                j.find("parent").get("link"), np.array(xyz))

        def place(link):
            if link not in origin:
                return np.zeros(3)
            parent, xyz = origin[link]
            return place(parent) + xyz

        chain = [place(data["child"]) for data in joints.values()]
        if len(chain) > 2:
            self._shoulder = chain[1]
            self._reach = float(sum(
                np.linalg.norm(chain[k + 1] - chain[k])
                for k in range(1, len(chain) - 1)))
            self.get_logger().info(
                f"model reach: {self._reach * 1000:.0f} mm from the shoulder")

        if joints:
            self._urdf = joints
            self.get_logger().info(
                f"URDF read: {len(joints)} joints with axis and limits")

    def _link_pose(self, link):
        """Current pose of any link in the base frame, read from TF."""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base, link, rclpy.time.Time(),
                timeout=RclDuration(seconds=0.5))
        except TransformException:
            return None
        pose = Pose()
        pose.position.x = tf.transform.translation.x
        pose.position.y = tf.transform.translation.y
        pose.position.z = tf.transform.translation.z
        pose.orientation = tf.transform.rotation
        return pose

    def _tcp_pose(self):
        """Current TCP pose in the base frame, read from TF."""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base, self._tip, rclpy.time.Time(),
                timeout=RclDuration(seconds=0.5))
        except TransformException as exc:
            self.get_logger().warning(f"no TF {self._base} -> {self._tip}: {exc}",
                                      throttle_duration_sec=5.0)
            return None
        pose = Pose()
        pose.position.x = tf.transform.translation.x
        pose.position.y = tf.transform.translation.y
        pose.position.z = tf.transform.translation.z
        pose.orientation = tf.transform.rotation
        return pose
