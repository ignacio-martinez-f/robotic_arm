# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The joint targets of one jog step, and why a step is refused.

A joint step adds to the joints. A cartesian step is resolved in its frame,
by turning one joint when the turn lies on its axis, keeping pitch and roll
with the wrist straight, and through the IK otherwise; an answer that moves
a joint more than the step deserves is refused with a sentence that says why.

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _base _group _ik_client _jog_axis_cos _jog_axis_dist _jog_free_yaw
       _jog_jump_per_m _jog_jump_per_rad _jog_max_jump _jog_near_straight
       _joint_names _tf_buffer _tip _urdf
WRITES _jog_notice _jog_refused _jog_why
CALLS  _current_positions _frame_in_base _tcp_pose _wrist_singular
"""

import math
import time

import numpy as np

import rclpy
from rclpy.duration import Duration as RclDuration

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetPositionIK
from tf2_ros import TransformException

from barc_utils.rotations import matrix_to_quat, quat_to_matrix, rpy_to_matrix
from barc_interfaces.msg import JogStep


class JogTargetsMixin:
    """The joint targets of one jog step, and why a step is refused."""

    # ---- Jog targets ----

    def _jog_targets(self, msg: JogStep):
        """Joint values for one increment, resolved in the requested frame.

        A cartesian step that the IK CAN solve is still refused when the answer
        moves a joint further than the step deserves: the per-step bound grows
        with the size of the step (jog_max_joint_jump + per metre + per radian),
        and at a wrist singularity the two parallel wrist joints get the bare
        floor only. The refusal goes to /ui/event_log as "jog refused: ...".

        With the wrist straight a translation keeps pitch and roll and lets
        the yaw follow J1 (jog_free_yaw_at_singularity, see
        `_jog_straight_wrist`); away from it the orientation is kept whole. The
        joint jog is not touched by any of this -- it is the way out of the
        singularity.
        """
        self._jog_why = ""
        self._jog_refused = False
        self._jog_notice = ""
        if msg.space == JogStep.SPACE_JOINT:
            cur = self._current_positions()
            if cur is None or len(msg.joint_delta) != len(cur):
                self._jog_why = "no joint readings, or the delta does not match the joints"
                return None
            return [c + d for c, d in zip(cur, msg.joint_delta)]

        cur_pose = self._tcp_pose()
        if cur_pose is None:
            self._jog_why = "no TF for the arm's current pose"
            return None

        R = quat_to_matrix(cur_pose.orientation)
        cur = np.array([cur_pose.position.x, cur_pose.position.y,
                        cur_pose.position.z])
        d = np.array([msg.linear.x, msg.linear.y, msg.linear.z])
        dR = rpy_to_matrix(msg.angular.x, msg.angular.y, msg.angular.z)
        frame = msg.header.frame_id or self._base

        if msg.space in (JogStep.SPACE_CYLINDRICAL, JogStep.SPACE_SPHERICAL):
            # Not supported: read as cartesian, a d_rho would move the arm along x.
            self._jog_why = "curvilinear coordinates are frozen"
            return None
        elif frame == self._base:
            # Absolute: the delta is already world-aligned.
            new_pos = cur + d
            new_rot = dR @ R
        elif frame == self._tip:
            # Relative: carry the delta through the current orientation, which
            # is what makes jogging follow whatever tool is fitted.
            new_pos = cur + R @ d
            new_rot = R @ dR
        else:
            # A work space (or any fixed frame): along ITS axes, turning about
            # them through the TCP. A zero marked with the TCP's orientation is
            # jogged along the part.
            fixed, why = self._frame_in_base(frame)
            if fixed is None:
                self._jog_why = why
                return None
            Rf = fixed[0]
            new_pos = cur + Rf @ d
            new_rot = Rf @ dR @ Rf.T @ R

        # BEFORE THE IK: if this is a pure turn about ONE axis and that axis is
        # the axis of a joint that passes through the TCP, it is solved by
        # turning that joint.
        #
        # A single angular component is required on purpose. A turn about one
        # rpy axis alone IS a turn about that base axis, exactly; composing
        # two, the resulting axis is not the sum of the two and the shortcut
        # would be turning about something other than what was asked. With two
        # components it goes through the IK, which knows how to compose them.
        comp = [msg.angular.x, msg.angular.y, msg.angular.z]
        live = [k for k, v in enumerate(comp) if abs(v) > 1e-12]
        if len(live) == 1 and float(np.linalg.norm(d)) < 1e-12:
            axis = np.zeros(3)
            axis[live[0]] = math.copysign(1.0, comp[live[0]])
            if frame == self._tip:
                axis = R @ axis
            elif frame != self._base:
                axis = Rf @ axis
            shortcut = self._jog_per_axis(axis, abs(comp[live[0]]), cur)
            if shortcut == "no_room":
                return None      # _jog_per_axis has said why
            if shortcut is not None:
                return shortcut

        # WITH THE WRIST STRAIGHT, THE PLANE: see `_jog_straight_wrist`. Off
        # the singularity the target orientation stays exactly as asked.
        culprit = self._wrist_singular()
        yaw = 0.0
        if culprit in self._joint_names:
            straight = self._jog_straight_wrist(culprit, cur, new_pos, R, new_rot)
            if straight is None:
                return None
            new_rot, yaw = straight

        target = PoseStamped()
        target.header.frame_id = self._base
        target.pose.position.x, target.pose.position.y, target.pose.position.z = new_pos
        qx, qy, qz, qw = matrix_to_quat(new_rot)
        target.pose.orientation.x = qx
        target.pose.orientation.y = qy
        target.pose.orientation.z = qz
        target.pose.orientation.w = qw

        if not self._ik_client.service_is_ready():
            self._jog_why = "/compute_ik is not available"
            return None
        future = self._ik_client.call_async(self._ik_request(target))
        # Polled rather than spun, for the same reason as the trajectory send
        # in _run_jog: this runs in a worker thread and the node already
        # belongs to the executor in main().
        t0 = time.monotonic()
        while not future.done() and time.monotonic() - t0 < 1.5:
            time.sleep(0.005)
        res = future.result()
        if res is None:
            self._jog_why = "/compute_ik did not answer in time"
            return None
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            if culprit in self._joint_names:
                # From a straight wrist the IK may find no way out at all,
                # turn or step: the code says nothing the operator can use.
                self._jog_refused = True
                self._jog_why = self._straight_wrist_no_ik(culprit)
                return None
            t = target.pose
            self._jog_why = (
                f"the IK found no solution ({res.error_code.val}) for "
                f"({t.position.x:.4f}, {t.position.y:.4f}, {t.position.z:.4f}) "
                f"q=({t.orientation.x:.3f},{t.orientation.y:.3f},"
                f"{t.orientation.z:.3f},{t.orientation.w:.3f}) "
                f"frame={target.header.frame_id}")
            return None
        got = dict(zip(res.solution.joint_state.name,
                       res.solution.joint_state.position))
        if not all(n in got for n in self._joint_names):
            self._jog_why = "the IK returned joints that are not the arm's"
            return None
        goal = [got[n] for n in self._joint_names]

        # AND THEN HOW FAR IT MOVES. A jog is a small increment: the answer has
        # to be CLOSE to where the arm is. KDL's IK does not look for the
        # nearest answer, it looks for any, and near a singularity the family of
        # answers is infinite: measured on this arm, one degree of RX at the
        # rest posture can come back as J4 = -154 and J6 = +155. The rotation
        # comes out, but that is not what was asked -- it is another posture
        # that ends up facing the same way -- and executing it is a wrist lash
        # at the press of an arrow.
        #
        # It is refused rather than clipped: half an IK answer is not an answer,
        # and the only useful thing to do with it is to say so.
        #
        # THE BOUND BELONGS TO THIS STEP, not one fixed for all: the floor plus
        # what the size of the step justifies. See the parameter's comment.
        #
        # The yaw let go at the wrist singularity counts as tool rotation.
        current = self._current_positions()
        if current is not None:
            jumps = [abs(t - c) for t, c in zip(goal, current)]
            turn = math.acos(max(-1.0, min(1.0, (float(np.trace(dR)) - 1.0) / 2.0)))
            bound = (self._jog_max_jump
                     + self._jog_jump_per_m * float(np.linalg.norm(d))
                     + self._jog_jump_per_rad * (turn + abs(yaw)))

            # AND BEFORE SENDING IT, THE SINGULARITY. With the wrist singular --
            # two wrist joints on the same line, `_wrist_singular` -- the pair
            # that turns about that line does NOT get the proportional part:
            # there a step of any size that asks to change the orientation in
            # the plane the wrist has lost is only reached by turning that pair
            # close to a quarter turn, which is exactly the sweep not wanted.
            # The legitimate work -- a +x from rest, which does not touch the
            # wrist -- stays well under the floor. The way out is to move the
            # middle joint off zero with a joint jog.
            #
            # With the yaw let go the pair has nothing to do, so this stays
            # as the safety net: an answer that sweeps the wrist anyway is
            # still refused.
            if culprit in self._joint_names:
                k = self._joint_names.index(culprit)
                pair = [i for i in (k - 1, k + 1) if 0 <= i < len(jumps)]
                wrist = max((jumps[i] for i in pair), default=0.0)
                if wrist > self._jog_max_jump:
                    self._jog_refused = True
                    self._jog_why = (
                        f"jog refused: near a singularity the wrist would turn "
                        f"{math.degrees(wrist):.0f} degrees "
                        f"({', '.join(self._joint_names[i] for i in pair)}; "
                        f"the limit is {math.degrees(self._jog_max_jump):.0f}). "
                        f"{culprit} is at zero: move it off zero with a joint "
                        f"jog and try again")
                    return None

            worst = max(range(len(jumps)), key=lambda k: jumps[k])
            if jumps[worst] > bound:
                self._jog_refused = True
                self._jog_why = self._jump_refusal(
                    worst, jumps[worst], bound, float(np.linalg.norm(d)), turn,
                    culprit in self._joint_names)
                return None
        # Shown with one decimal: a yaw that rounds to zero is no news.
        if abs(math.degrees(yaw)) >= 0.05:
            self._jog_notice = (
                f"jog with free yaw: the wrist is straight; the tool turns "
                f"{math.degrees(yaw):+.1f} degrees with the base")
        return goal

    def _jump_refusal(self, worst, jump, bound, dist, turn, singular):
        """The sentence for a step whose answer moves a joint past its bound.

        `worst` is the index of that joint, `jump` and `bound` [rad] how far it
        would go and how far this step allows, `dist` [m] and `turn` [rad] the
        size of the step, `singular` whether the wrist is straight.

        The general sentence says it is another posture or a singularity
        nearby, which is true and leaves the operator nowhere. With the wrist
        NEARLY straight -- bent, but less than jog_wrist_near_straight_deg --
        and the joint being one of the wrist's, the cause is known and so are
        the ways out, and the sentence says them: a shorter step, or more bend.
        """
        name = self._joint_names[worst]
        bend = None if singular else self._wrist_bend()
        if bend is not None:
            middle, angle = bend
            k = self._joint_names.index(middle)
            if angle < self._jog_near_straight and abs(worst - k) <= 1:
                cur = self._current_positions()
                at = math.degrees(cur[k]) if cur is not None else math.degrees(angle)
                size = (f"{dist * 1000.0:.0f} mm" if dist * 1000.0 >= 0.5
                        else f"{math.degrees(turn):.0f} degrees")
                return (f"jog refused: the wrist is nearly straight ({middle} at "
                        f"{at:.0f} degrees) and a step of {size} would turn {name} "
                        f"{math.degrees(jump):.0f} degrees, where this step allows "
                        f"{math.degrees(bound):.0f}; try a shorter step, or move "
                        f"{middle} further from zero with a joint jog first")
        return (f"jog refused: the IK moves {name} {math.degrees(jump):.0f} degrees "
                f"and this step allows {math.degrees(bound):.0f}. That is not an "
                f"increment: it is another posture of the arm, or a singularity "
                f"nearby")

    def _wrist_bend(self):
        """(middle joint, bend [rad]) of the wrist, or None if it cannot be seen.

        The wrist is the pair of joints two apart whose axes MEET, the outer
        one passing through the TCP -- J4 and J6 on this arm, J5 between them.
        The bend is the angle between those two axes, zero when the wrist is
        straight (`_wrist_singular`). Found from the model and TF, like
        `_wrist_singular` and for the same reason: it stays true if the model
        changes. Looked for from the tip, where a wrist is.
        """
        if not self._urdf:
            return None
        tip = self._tcp_pose()
        if tip is None:
            return None
        p_tcp = np.array([tip.position.x, tip.position.y, tip.position.z])
        lines = [self._axis_in_base(name) for name in self._joint_names]

        def off_line(p, line):
            v = p - line[1]
            return float(np.linalg.norm(v - float(np.dot(v, line[0])) * line[0]))

        for i in range(len(lines) - 3, -1, -1):
            inner, outer = lines[i], lines[i + 2]
            if inner is None or outer is None:
                continue
            if off_line(p_tcp, outer) > self._jog_axis_dist:
                continue
            normal = np.cross(inner[0], outer[0])
            n = float(np.linalg.norm(normal))
            # Apart by the distance between the two lines; parallel, by how
            # far a point of one is from the other.
            apart = (abs(float(np.dot(outer[1] - inner[1], normal))) / n if n > 1e-6
                     else off_line(inner[1], outer))
            if apart > self._jog_axis_dist:
                continue
            bend = math.acos(min(1.0, abs(float(np.dot(inner[0], outer[0])))))
            return self._joint_names[i + 1], bend
        return None

    def _jog_per_axis(self, axis_asked, ang, cur_pos):
        """A turn that lies on the axis of a joint is made by turning THAT joint.

        WHY THIS EXISTS. At the rest posture J4 and J6 both turn about the
        same axis -- the classic wrist singularity, with J5 at zero -- and that
        leaves infinitely many answers with J4 + J6 constant. KDL's numerical
        IK starts from random seeds and returns ANY ONE of that family:
        measured on this arm, one degree of RX can come back as J4 = -154 and
        J6 = +155. The sum comes out, but the arm lashes its wrist 150 degrees
        at the press of an arrow. And half the time it does not even converge,
        and answers -31 without saying why.

        THE CONDITION. An axis parallel to the turn asked for is not enough: it
        has to PASS THROUGH THE TCP. If it does, turning that joint gives
        exactly the rotation asked for and leaves the tip where it was, which
        is what was asked. If it does not -- J5 has its axis 125 mm from the
        tip -- turning it would also drag the TCP, and that is not "turn about
        X", so it is left to the IK, which knows how to coordinate several
        joints.

        THE ORDER. From the tip towards the base. The last joint moves the
        least arm, and at the singularity it is the one the operator expects
        to turn. When it runs out of travel the next joint that meets the
        condition takes over -- J4 here, not J5: J5 turns about another axis --
        and between the two they give the full 360 degrees about X the arm
        really has.

        Returns the joint targets, None to leave it to the IK, or "no_room"
        when every candidate is at its limit (the reason is in _jog_why).
        """
        if not self._urdf:
            return None
        cur = self._current_positions()
        if cur is None:
            return None

        candidates = []
        for i, name in reversed(list(enumerate(self._joint_names))):
            data = self._urdf.get(name)
            if data is None or data["child"] is None:
                continue
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._base, data["child"], rclpy.time.Time(),
                    timeout=RclDuration(seconds=0.2))
            except TransformException:
                continue
            R = quat_to_matrix(tf.transform.rotation)
            axis = R @ data["axis"]
            proj = float(np.dot(axis, axis_asked))
            if abs(proj) < self._jog_axis_cos:
                continue
            # Distance from the TCP to the line of the axis. It is what tells
            # "turn about the axis" from "turn around somewhere else".
            point = np.array([tf.transform.translation.x,
                              tf.transform.translation.y,
                              tf.transform.translation.z])
            d = cur_pos - point
            if float(np.linalg.norm(d - np.dot(d, axis) * axis)) > self._jog_axis_dist:
                continue
            candidates.append((i, name, math.copysign(ang, proj), data))

        if not candidates:
            return None

        at_limit = []
        for i, name, step, data in candidates:
            target = cur[i] + step
            if data["lo"] is not None and not (data["lo"] <= target <= data["hi"]):
                at_limit.append(name)
                continue
            goal = list(cur)
            goal[i] = target
            self.get_logger().info(
                f"turn resolved by turning {name} {math.degrees(step):.2f} degrees: "
                f"its axis passes through the TCP", throttle_duration_sec=5.0)
            return goal

        self._jog_why = (
            "the turn lies on the axis of " + ", ".join(at_limit)
            + ", at the end of its travel that way")
        return "no_room"

    @staticmethod
    def _straight_wrist_no_ik(culprit):
        """The refusal of a jog the IK has no answer for, with the wrist straight."""
        return (f"jog refused: the wrist is straight ({culprit} at zero) and the IK "
                f"finds no way to this step from there; bend the wrist with a jog of "
                f"{culprit}, or go HOME, and try again")

    def _jog_straight_wrist(self, culprit, cur, new_pos, R, new_rot):
        """The target orientation of a cartesian step with the wrist straight.

        Returns (orientation, yaw), yaw [rad] being the turn let go about the
        J1 axis, zero when none was; or None, with the reason in _jog_why.

        With `culprit` at zero the joints on either side of it turn about the
        same line, and the one turn the wrist has lost is about the normal to
        that line and to the axis of `culprit` -- at rest, the vertical. The
        only answer that turn has is a quarter turn of that pair, so a rotation
        that asks for any of it is refused.

        A translation that carries the TCP around the J1 axis turns the tool
        with J1, by as much as J1 turns: keeping the whole orientation would be
        that same quarter turn. With jog_free_yaw_at_singularity the target is
        the current orientation turned about the J1 axis by the angle J1 is
        going to turn, so pitch and roll are kept, J4 and J6 stay put and J5
        only takes up the small pitch that J2 and J3 add. That angle is the
        change of the azimuth of the arm plane, which the TCP lies in: the
        azimuth of the target minus asin(offset / radius), the offset being
        how far the plane passes from the J1 axis. Off, the orientation is
        left whole and the step meets the wrist bound in `_jog_targets`.
        """
        k = self._joint_names.index(culprit)
        side = self._axis_in_base(self._joint_names[k - 1]) if k > 0 else None
        middle = self._axis_in_base(culprit)
        if side is None or middle is None:
            self._jog_why = f"no TF for the wrist ({culprit})"
            return None

        lost = np.cross(side[0], middle[0])
        n = float(np.linalg.norm(lost))
        turn = new_rot @ R.T
        w = np.array([turn[2, 1] - turn[1, 2], turn[0, 2] - turn[2, 0],
                      turn[1, 0] - turn[0, 1]])
        s = float(np.linalg.norm(w))
        # More than about 6 degrees off the plane of the two axes the wrist
        # still has: whatever is left of the rotation is a turn it cannot make.
        if n > 1e-6 and s > 1e-9 and abs(float(np.dot(w / s, lost / n))) > 0.1:
            self._jog_refused = True
            self._jog_why = (
                f"jog refused: with the wrist straight, a yaw turn takes a "
                f"quarter turn of J{k} and J{k + 2}; bend the wrist with a jog "
                f"of J{k + 1} and try again")
            return None

        if not self._jog_free_yaw or float(np.linalg.norm(new_pos - cur)) < 1e-9:
            return new_rot, 0.0
        base = self._axis_in_base(self._joint_names[0])
        shoulder = self._axis_in_base(self._joint_names[1])
        if base is None or shoulder is None:
            return new_rot, 0.0
        e1, c1 = base

        def off_j1_axis(p):
            v = p - c1
            return v - float(np.dot(v, e1)) * e1

        h0, h1 = off_j1_axis(cur), off_j1_axis(new_pos)
        r0, r1 = float(np.linalg.norm(h0)), float(np.linalg.norm(h1))
        # The offset of the arm plane, measured along the normal that has the
        # TCP in front: the shoulder axis is that normal.
        u = shoulder[0] - float(np.dot(shoulder[0], e1)) * e1
        off = 0.0
        if float(np.linalg.norm(u)) > 1e-6:
            u = u / float(np.linalg.norm(u))
            if float(np.dot(h0, np.cross(u, e1))) < 0.0:
                u = -u
            off = float(np.dot(h0, u))
        if min(r0, r1) <= abs(off) + 1e-4:
            return new_rot, 0.0      # over the J1 axis: no azimuth to follow
        b1 = h0 / r0
        b2 = np.cross(e1, b1)
        yaw = (math.atan2(float(np.dot(h1, b2)), float(np.dot(h1, b1)))
               - math.asin(off / r1) + math.asin(off / r0))
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))

        K = np.array([[0.0, -e1[2], e1[1]],
                      [e1[2], 0.0, -e1[0]],
                      [-e1[1], e1[0], 0.0]])
        about_j1 = np.eye(3) + math.sin(yaw) * K + (1.0 - math.cos(yaw)) * (K @ K)
        return about_j1 @ new_rot, yaw

    def _axis_in_base(self, name):
        """(axis, a point on it) of a joint, in the base frame; or None."""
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
        point = np.array([tf.transform.translation.x,
                          tf.transform.translation.y,
                          tf.transform.translation.z])
        return axis, point

    def _ik_request(self, pose_stamped, timeout=0.5):
        """The GetPositionIK request for `pose_stamped`, seeded with the current joints;
        `timeout` is in seconds."""
        seed = self._current_positions() or []
        req = GetPositionIK.Request()
        req.ik_request.group_name = self._group
        req.ik_request.avoid_collisions = True
        # Short: a jog step only has to answer yes or no, with the operator
        # holding the stick in front of the arm.
        req.ik_request.timeout = Duration(sec=int(timeout),
                                          nanosec=int((timeout % 1) * 1e9))
        req.ik_request.pose_stamped = pose_stamped
        req.ik_request.robot_state = RobotState()
        req.ik_request.robot_state.joint_state.name = list(self._joint_names)
        req.ik_request.robot_state.joint_state.position = seed
        return req
