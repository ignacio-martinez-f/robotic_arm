# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A goal pose the IK cannot reach: say why, or give up what was not asked for.

Called by goals.py when the IK finds no answer. It tells a point beyond the
arm's reach from one that does not fit the posture asked for, and tries
a few nearby orientations and positions that the request left free.

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _reach _shoulder _state
WRITES none
CALLS  _solve_ik
"""

import math

import numpy as np

from geometry_msgs.msg import PoseStamped

from barc_utils.rotations import matrix_to_quat, matrix_to_rpy, quat_to_matrix, rpy_to_matrix


class ApproachMixin:
    """A goal pose the IK cannot reach: say why, or give up what was not asked for."""

    # ---- Unreachable goals ----

    async def _approach(self, req, pose):
        """Give up what was not asked for, just enough to get there.

        Returns (joints, notice, reason): either an answer with what had to be
        given up, or a reason why there is none.

        AN EMPTY BOX IS NOT A DEMAND. It is filled with where the arm is
        because that is what is preferred, but if holding it leaves the point
        out of reach, what the operator asked for is the point: the rest give
        way. The opposite -- refusing to move over a condition nobody wrote --
        would look from outside like the system inventing RPY constraints it
        was never given.

        It gives way in order: first the orientation, which matters least
        when nothing was said about it, then the held positions. And it always
        SAYS what it gave up and by how much, because an arm that reaches a
        place with the tool turned without a word is worse than one that does
        not reach it.

        A few alternatives are tried, from least to most deviation, not all
        of them: this runs with the operator waiting, and the first that works
        is the closest OF THOSE TRIED -- which is not the same as the closest
        that exists, and that is why it is not called that.
        """
        mask = list(req.specified)
        if len(mask) != 6:
            mask = [True, True, True, False, False, False]
        pos = np.array([pose.pose.position.x, pose.pose.position.y,
                        pose.pose.position.z])

        # ONE: does it fit at all? Geometry, without asking the IK anything.
        #
        # TOLD IN THE NUMBERS THAT WERE WRITTEN. The shoulder is a place inside
        # the model: saying "769 mm from the shoulder" makes whoever is in
        # front place a part they cannot see to understand a number they
        # cannot compare with anything. What they can use is their own point,
        # in their own work space, and how far over it is.
        if self._shoulder is not None and self._reach > 0.0:
            far = float(np.linalg.norm(pos - self._shoulder))
            if far > self._reach:
                origin = np.zeros(3)
                space = "absolute"
                if self._state is not None:
                    origin = np.array(self._state.work_origin)
                    space = self._work_space_name(self._state.active_work_space)
                typed = (pos - origin) * 1000.0
                sentence = (f"out of reach: ({typed[0]:.1f}, {typed[1]:.1f}, "
                            f"{typed[2]:.1f}) in {space} is "
                            f"{(far - self._reach) * 1000:.0f} mm beyond what the "
                            "arm can stretch")
                limit = self._axis_limit(mask, pos, origin)
                return None, None, (sentence if limit is None
                                    else sentence + "; " + limit)

        free_ori = [k for k in range(3, 6) if not mask[k]]
        free_pos = [k for k in range(3) if not mask[k]]

        # TWO: THE ORIENTATION GIVES WAY. It goes first because it matters
        # least when nothing was written about it: whoever asks for a point
        # without saying how to hold the tool is asking for the point.
        if free_ori:
            base = matrix_to_rpy(quat_to_matrix(pose.pose.orientation))
            for rpy in self._orientation_trials(base, free_ori):
                trial = PoseStamped()
                trial.header.frame_id = pose.header.frame_id
                trial.pose.position = pose.pose.position
                qx, qy, qz, qw = matrix_to_quat(rpy_to_matrix(*rpy))
                (trial.pose.orientation.x, trial.pose.orientation.y,
                 trial.pose.orientation.z, trial.pose.orientation.w) = (qx, qy, qz, qw)
                joints = await self._solve_ik(trial, timeout=0.15)
                if joints is not None:
                    # Only the ones that really moved. A trial changes one at a
                    # time, and listing the other two with the same number on
                    # both sides of the arrow is noise that hides the one that
                    # matters.
                    change = ", ".join(
                        f"{'RPY'[k - 3]} {math.degrees(base[k - 3]):.1f} -> "
                        f"{math.degrees(rpy[k - 3]):.1f}" for k in free_ori
                        if abs(rpy[k - 3] - base[k - 3]) > 2e-3)
                    return joints, ("to get there the orientation had to move, "
                                    f"which was not asked for: {change} degrees"), None

        # THREE: A HELD POSITION GIVES WAY, if the orientation was not enough.
        if free_pos:
            origin = (np.array(self._state.work_origin)
                      if self._state is not None else np.zeros(3))
            for step in (0.03, 0.06, 0.12):
                for k in free_pos:
                    for sign in (1.0, -1.0):
                        trial = PoseStamped()
                        trial.header.frame_id = pose.header.frame_id
                        trial.pose.position.x = pos[0] + (step * sign if k == 0 else 0.0)
                        trial.pose.position.y = pos[1] + (step * sign if k == 1 else 0.0)
                        trial.pose.position.z = pos[2] + (step * sign if k == 2 else 0.0)
                        trial.pose.orientation = pose.pose.orientation
                        joints = await self._solve_ik(trial, timeout=0.15)
                        if joints is not None:
                            held = (pos[k] - origin[k]) * 1000.0
                            return joints, (
                                f"to get there {'XYZ'[k]} had to move, which was "
                                f"not asked for: {held:.1f} -> "
                                f"{held + step * sign * 1000:.1f} mm"), None

        return None, None, "not reachable with the constraints given"

    @staticmethod
    def _work_space_name(index):
        """Name of work space `index` in messages: "absolute" for 0, else "relative N"."""
        return "absolute" if index == 0 else f"relative {index}"

    def _axis_limit(self, mask, pos, origin):
        """How far that axis reaches, if only ONE was asked for.

        It is the number needed to correct: not how much is over, but which
        value is fine. It comes from cutting the reach sphere with the line of
        the axis, the other two coordinates where they go, and so it only
        makes sense with one axis asked for: with two, the limit stops being a
        number and becomes a curve, and a curve does not fit in a box.
        """
        asked = [k for k in range(3) if mask[k]]
        if len(asked) != 1:
            return None
        k = asked[0]
        aside = sum((pos[j] - self._shoulder[j]) ** 2 for j in range(3) if j != k)
        if aside >= self._reach ** 2:
            # The other two are out on their own: no value of this axis fixes
            # anything, and giving one would send the operator to try in vain.
            return None
        arm = math.sqrt(self._reach ** 2 - aside)
        # On the side asked for: the sphere cuts the line in two places, and
        # the useful one is towards where the operator wanted to go.
        side = 1.0 if pos[k] >= self._shoulder[k] else -1.0
        limit = self._shoulder[k] + side * arm
        return (f"with the other two where they are, {'XYZ'[k]} reaches "
                f"{(limit - origin[k]) * 1000:.0f} mm at most")

    def _orientation_trials(self, base, free):
        """A few alternative orientations, moving only what was not asked for."""
        out = []
        for step in (0.35, 0.7, 1.2, 1.9):        # ~20, 40, 70 and 110 degrees
            for sign in (1.0, -1.0):
                for k in free:
                    rpy = list(base)
                    rpy[k - 3] = base[k - 3] + step * sign
                    out.append(rpy)
        return out
