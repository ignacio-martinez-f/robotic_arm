# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The reference frame, the work spaces and their zeros, and their frames on
/tf_static.

READS   _frames _activity _log _frame _default_frame _active_space _work_zeros
        _work_quats _tool_tcp _work_marked_with _tool_name _work_zero_set
        _tcp_frame _flange_frame _tf _machine_origin _machine_frame
        _work_prefix _frames_pub
WRITES  _frame _work_zeros _work_quats _work_marked_with _work_zero_set
        _active_space
CALLS   _publish_state (SystemStateMixin)
"""

import numpy as np

from rclpy.time import Time

from tf2_ros import TransformException

from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage

from barc_utils.rotations import matrix_to_quat, quat_to_matrix
from barc_interfaces.msg import ExecutionState, SystemState, EventLog


class WorkSpacesMixin:
    """The reference frame and the work spaces with their zeros."""

    # ---- The reference frame: ~/set_reference_frame ----
    def _srv_set_frame(self, req, res):
        """~/set_reference_frame: choose the frame jog and cartesian goals are
        expressed in, among available_frames. Refused for an unknown frame or
        while the arm moves."""
        if req.frame_id not in self._frames:
            res.success = False
            res.message = f"unknown frame '{req.frame_id}'"
            res.active_frame, res.available = self._frame, self._frames
            return res

        # Changing the frame mid-motion would move the goalposts under a jog
        # that is already resolving against the old one.
        if self._activity != ExecutionState.ACTIVITY_NONE:
            res.success = False
            res.message = "motion in progress; cannot change the reference frame"
            res.active_frame, res.available = self._frame, self._frames
            return res

        self._frame = req.frame_id
        self._publish_state()
        self._log(EventLog.LEVEL_INFO, f"reference frame -> {self._frame}")

        res.success = True
        res.message = f"reference frame {self._frame}"
        res.active_frame, res.available = self._frame, self._frames
        return res

    def _base_frame(self):
        """What absolute coordinates are measured from: `default_frame`.

        No new name is invented: it is the same frame the system starts in, so
        there are not two ideas of what absolute means.
        """
        return self._default_frame

    # ---- The work zeros: ~/set_zero, ~/set_work_space, ~/clear_zero ----
    def _srv_set_zero(self, req, res):
        """Set the zero of a work space: where the TCP is, or from numbers.

        WHERE THE TCP IS, the usual way: read from TF, the same transform
        chain the planner uses, so it lands where the tool really was. Axis by
        axis or whole, and with the TCP's orientation or base_link's axes.

        FROM NUMBERS (`from_pose`): a pose in the base frame, BPos. For
        hand-written routines and the terminal, where a part's zero comes from
        a drawing and the arm does not have to be taken there first.

        `space` 0 is the ACTIVE space, the one chosen beforehand; 1..N names
        one. A fixed space (the TCP origin, MPos, BPos) takes no zero. With
        `space` 0 and no `from_pose`, a fixed active space sends the zero to
        WPos1 and makes it the active one. A fixed space named explicitly, or
        with `from_pose`, is refused out loud: doing nothing in silence would
        leave the operator believing they set something.
        """
        space = req.space or self._active_space
        fixed = (SystemState.WORK_SPACE_ABSOLUTE, SystemState.WORK_SPACE_MACHINE,
                 SystemState.WORK_SPACE_BASE)
        switched_from = None
        if space in fixed:
            if req.space == 0 and not req.from_pose:
                # SET ZERO PRESSED IN A FIXED SPACE goes to WPos1: the zero is
                # set there and WPos1 becomes the active space, so what the
                # screen shows is the zero just marked. Said in the log, with
                # whether WPos1 had a zero that is replaced.
                switched_from = space
                space = 1
                self._active_space = space
            else:
                # Named explicitly (space:N, a routine): refused, out loud.
                # input_router puts the reason in the log.
                res.success = False
                res.message = ("only WPos1 to WPos3 take a zero; the TCP origin, "
                               "MPos and BPos are fixed")
                return res
        if space > SystemState.WORK_SPACES:
            res.success = False
            res.message = (f"there is no space {space}; the relative ones are "
                           f"1 to {SystemState.WORK_SPACES}")
            return res
        i = space - 1

        if req.from_pose:
            p, q = req.pose.position, req.pose.orientation
            rot = quat_to_matrix(q)
            self._work_zeros[i] = [p.x, p.y, p.z]
            self._work_quats[i] = list(matrix_to_quat(rot))
            self._work_marked_with[i] = None
            self._work_zero_set[i] = True
            self._publish_state()
            self._publish_frames()
            text = (f"zero of space {space} given as {p.x * 1000:.1f}, "
                    f"{p.y * 1000:.1f}, {p.z * 1000:.1f} mm in {self._base_frame()}")
            self._log(EventLog.LEVEL_INFO, text)
            res.success, res.message = True, f"zero set in space {space}"
            return res

        try:
            tr = self._tf.lookup_transform(self._base_frame(), self._tcp_frame, Time())
        except TransformException as e:
            res.success = False
            res.message = f"could not read where the tip is: {e}"
            return res
        flange = None
        try:
            fl = self._tf.lookup_transform(self._base_frame(), self._flange_frame, Time())
            t = fl.transform.translation
            flange = [t.x - self._machine_origin[0], t.y - self._machine_origin[1],
                      t.z - self._machine_origin[2]]
        except TransformException:
            pass    # only the record: the zero does not need it

        # All three false means ALL THREE are asked for: a service where
        # asking for nothing did nothing would be a call that can be written
        # wrong without anybody noticing.
        axes = [req.x, req.y, req.z]
        if not any(axes):
            axes = [True, True, True]

        # THE AXES FIRST, because the axis-by-axis zeroing is measured along
        # them: the TCP's if asked for, base_link's if not.
        tp = tr.transform.translation
        current = np.array([tp.x, tp.y, tp.z])
        rot = quat_to_matrix(tr.transform.rotation) if req.orientation else np.eye(3)

        # A space never marked FOLLOWS THE TCP ORIGIN, so that is where its
        # zero starts: zeroing only Z moves the TCP origin's Z onto the TCP
        # and leaves X and Y where the TCP origin has them.
        origin = (np.array(self._work_zeros[i]) if self._work_zero_set[i]
                  else np.array(self._home_tcp()))
        # The TCP in the new axes, seen from the old origin: the components
        # asked for are moved onto the TCP, the others stay where they were.
        d = rot.T @ (current - origin)
        moved = np.array([d[k] if axes[k] else 0.0 for k in range(3)])
        origin = origin + rot @ moved

        self._work_zeros[i] = [float(v) for v in origin]
        self._work_quats[i] = [float(v) for v in matrix_to_quat(rot)]
        tcp = (list(self._tool_tcp[:3]) if self._tool_tcp else None)
        self._work_marked_with[i] = {"flange": flange, "tool": self._tool_name,
                                     "tcp": tcp}
        replaced = self._work_zero_set[i]
        self._work_zero_set[i] = True
        self._publish_state()
        self._publish_frames()

        if switched_from is not None:
            name = {SystemState.WORK_SPACE_ABSOLUTE: "the TCP origin",
                    SystemState.WORK_SPACE_MACHINE: "MPos",
                    SystemState.WORK_SPACE_BASE: "BPos"}[switched_from]
            self._log(EventLog.LEVEL_WARN,
                      f"{name} is fixed and takes no zero: switched to WPos1 and "
                      + ("replaced its zero" if replaced else "set its zero there"))
        which = "".join(n for n, on in zip("xyz", axes) if on)
        o = self._work_zeros[i]
        along = "the TCP" if req.orientation else self._base_frame()
        self._log(EventLog.LEVEL_INFO,
                  f"zero {which} of space {space} at "
                  f"{o[0] * 1000:.1f}, {o[1] * 1000:.1f}, {o[2] * 1000:.1f} mm, "
                  f"along {along}")
        # WHAT IT WAS MARKED WITH, a line of its own: the record that lets the
        # zero be checked if the tool's TCP is recalibrated afterwards.
        if flange is not None:
            mpos = (f"{flange[0] * 1000:.1f}, {flange[1] * 1000:.1f}, "
                    f"{flange[2] * 1000:.1f}")
            if self._tool_name and tcp is not None:
                self._log(EventLog.LEVEL_INFO,
                          f"marked with the flange at MPos {mpos} mm and the tool "
                          f"{self._tool_name} (TCP {tcp[0] * 1000:.1f}, "
                          f"{tcp[1] * 1000:.1f}, {tcp[2] * 1000:.1f} mm)")
            else:
                self._log(EventLog.LEVEL_INFO,
                          f"marked with the flange at MPos {mpos} mm, with no tool")
        res.success = True
        res.message = f"zero {which} set in space {space}"
        return res

    def _srv_set_work_space(self, req, res):
        """Which space to work in. Choosing is not zeroing.

        Choosing is cheap and frequent; zeroing moves the origin of everything
        read afterwards. That is why they are two services and not one with a
        flag: a single call doing both would set the zero every time somebody
        switched space just to LOOK.

        A space without a zero can be chosen. It is not an error: it is how one
        gets to zero it. What is published says that space is empty, and
        whoever reads it knows there is nothing to subtract yet.
        """
        if req.space > SystemState.WORK_SPACE_BASE:
            res.success = False
            res.message = (f"there is no space {req.space}; there are the TCP "
                           f"origin, 1 to {SystemState.WORK_SPACES}, MPos and BPos")
            res.active_space = self._active_space
            return res

        self._active_space = req.space
        self._publish_state()
        if req.space == SystemState.WORK_SPACE_ABSOLUTE:
            text = "working in the TCP origin"
        elif req.space == SystemState.WORK_SPACE_MACHINE:
            text = "working in MPos: goals place the flange"
        elif req.space == SystemState.WORK_SPACE_BASE:
            text = "working in BPos"
        elif self._work_zero_set[req.space - 1]:
            text = f"working in space {req.space}"
        else:
            text = f"space {req.space}, following the TCP origin until a zero is set"
        self._log(EventLog.LEVEL_INFO, text)
        res.success, res.message = True, text
        res.active_space = self._active_space
        return res

    def _srv_clear_zero(self, req, res):
        """~/clear_zero: clear the zero of the active work space, which then
        follows the TCP origin again. Refused when the active space is a fixed
        one."""
        if not 1 <= self._active_space <= SystemState.WORK_SPACES:
            res.success = False
            res.message = "only WPos1 to WPos3 take a zero; the TCP origin, MPos and BPos are fixed"
            return res
        i = self._active_space - 1
        if not self._work_zero_set[i]:
            res.success, res.message = True, "there was no zero to clear"
            return res
        self._work_zeros[i] = [0.0, 0.0, 0.0]
        self._work_quats[i] = [0.0, 0.0, 0.0, 1.0]
        self._work_marked_with[i] = None
        self._work_zero_set[i] = False
        self._publish_state()
        # Its frame goes back to the TCP origin.
        self._publish_frames()
        self._log(EventLog.LEVEL_INFO, "work zero cleared; the space follows the TCP origin again")
        res.success, res.message = True, "work zero cleared"
        return res

    # ---- The spaces as frames on /tf_static ----
    def _space_frame(self, space):
        """The TF name of a space: work_0 (TCP origin) .. work_N, then the
        machine zero (MPos) and the base frame (BPos)."""
        if space == SystemState.WORK_SPACE_MACHINE:
            return self._machine_frame
        if space == SystemState.WORK_SPACE_BASE:
            return self._base_frame()
        return f"{self._work_prefix}{space}"

    def _home_tcp(self):
        """The TCP origin: the fitted tool's TCP with every joint at zero.

        The flange there (machine_origin) plus the tool's TCP offset. With
        the joints at zero the flange's axes are base_link's, so the offset
        is added as it is. With no tool the offset is zero and this is the
        machine zero. NOT the HOME posture, which bends the wrist.
        """
        off = self._tool_tcp[:3] if self._tool_tcp else [0.0, 0.0, 0.0]
        return [m + o for m, o in zip(self._machine_origin, off)]

    def _space_zero(self, space):
        """Origin, axes (quaternion x y z w) and whether a space has a zero.

        EVERY SPACE HAS ONE. The TCP origin: the TCP at HOME with the tool
        fitted, with base_link's axes, so it reads 0 0 0 at HOME like MPos.
        WPos1..3 FOLLOW IT until a zero is marked in them (and again once it
        is cleared): by default they are the TCP origin, and their zero can
        be changed. The third value says whether a space is usable, which is
        always; work_space_set says which have a zero of their own.
        """
        if space == SystemState.WORK_SPACE_ABSOLUTE:
            return self._home_tcp(), [0.0, 0.0, 0.0, 1.0], True
        if space == SystemState.WORK_SPACE_MACHINE:
            return list(self._machine_origin), [0.0, 0.0, 0.0, 1.0], True
        if space == SystemState.WORK_SPACE_BASE:
            return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], True
        i = space - 1
        if not self._work_zero_set[i]:
            return self._home_tcp(), [0.0, 0.0, 0.0, 1.0], True
        return self._work_zeros[i], self._work_quats[i], True

    def _publish_frames(self):
        """The machine zero and every marked work zero, on /tf_static.

        All in one message: the latch keeps only the last one, and a listener
        that arrives later must find every frame in it.
        """
        now = self.get_clock().now().to_msg()
        frames = [(self._machine_frame, self._machine_origin, [0.0, 0.0, 0.0, 1.0])]
        for space in range(SystemState.WORK_SPACES + 1):
            origin, quat, is_set = self._space_zero(space)
            if is_set:
                frames.append((self._space_frame(space), origin, quat))
        out = []
        for child, origin, quat in frames:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self._base_frame()
            t.child_frame_id = child
            (t.transform.translation.x, t.transform.translation.y,
             t.transform.translation.z) = [float(v) for v in origin]
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = [float(v) for v in quat]
            out.append(t)
        self._frames_pub.publish(TFMessage(transforms=out))
