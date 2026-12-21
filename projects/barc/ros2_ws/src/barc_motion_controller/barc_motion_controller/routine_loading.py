# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Getting a routine ready to fly.

Fetching it from routine_manager, setting the work zeros it declares through
mode_manager, and turning each of its points into joint values, so a
routine that cannot be flown is refused before it moves.

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _base _joint_names _log _routine_client _work_prefix _zero_client
WRITES none
CALLS  _frame_in_base _solve_ik _tcp_pose
"""

import time

import numpy as np

from geometry_msgs.msg import PoseStamped

from barc_utils.rotations import matrix_to_quat, quat_to_matrix, rpy_to_matrix
from barc_interfaces.action import ExecuteRoutine
from barc_interfaces.msg import EventLog, RoutineStep, Waypoint
from barc_interfaces.srv import LoadRoutine, SetZero


class RoutineLoadingMixin:
    """Getting a routine ready to fly."""

    # ---- Loading a routine ----

    async def _apply_work_zeros(self, routine, zeros):
        """Set the zeros a routine declares; '' when done, or why not.

        Through mode_manager, as a hand-marked zero, so they show and stay like
        one. Then it waits until /system_state and TF have them: the points
        are resolved straight afterwards, against those frames.
        """
        if not zeros:
            return ""
        if not self._zero_client.wait_for_service(timeout_sec=2.0):
            return "mode_manager/set_zero is not answering"
        for z in zeros:
            req = SetZero.Request()
            req.space = z.space
            req.from_pose = True
            req.pose = z.pose
            res = await self._zero_client.call_async(req)
            if res is None or not res.success:
                return (f"routine '{routine}': zero {z.space} not set: "
                        f"{res.message if res else 'no answer'}")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 3.0:
            ready = True
            for z in zeros:
                frame, _ = self._frame_in_base(f"{self._work_prefix}{z.space}")
                p = z.pose.position
                if frame is None or np.linalg.norm(
                        frame[1] - np.array([p.x, p.y, p.z])) > 1e-6:
                    ready = False
                    break
            if ready:
                self._log(EventLog.LEVEL_INFO,
                          f"routine '{routine}' set its zero(s): "
                          + ", ".join(str(z.space) for z in zeros))
                return ""
            time.sleep(0.05)
        return f"routine '{routine}': its zeros did not reach TF in time"

    async def _fetch_routine(self, name, result):
        """The routine's steps and its summary, or None with the reason in `result`.

        The summary travels with the steps because it carries the routine's own
        speed, the one its points fall back on."""
        if not self._routine_client.wait_for_service(timeout_sec=3.0):
            result.error_code = ExecuteRoutine.Result.ERROR_UNKNOWN_ROUTINE
            result.message = "routine_manager is not running"
            return None
        req = LoadRoutine.Request()
        req.routine_name = name
        res = await self._routine_client.call_async(req)
        if res is None or not res.success:
            result.error_code = ExecuteRoutine.Result.ERROR_UNKNOWN_ROUTINE
            result.message = res.message if res else "routine_manager did not answer"
            return None
        if res.summary.tool_problem:
            # Made for another tool than the one on the arm, or with no tool
            # recorded: its distances were not made for this one.
            result.error_code = ExecuteRoutine.Result.ERROR_NO_PLAN
            result.message = f"routine '{name}' cannot run: {res.summary.tool_problem}"
            return None
        # The header first: a signal refused there is the cause, and the steps
        # that use it only its consequence.
        if res.header_problems:
            result.error_code = ExecuteRoutine.Result.ERROR_NO_PLAN
            result.message = ("routine cannot run: " + "; ".join(res.header_problems))
            return None
        if res.invalid_indices:
            result.error_code = ExecuteRoutine.Result.ERROR_NO_PLAN
            result.message = ("routine holds unusable steps: "
                              + "; ".join(res.invalid_reasons))
            return None
        if not res.steps:
            result.error_code = ExecuteRoutine.Result.ERROR_EMPTY_ROUTINE
            result.message = f"routine '{name}' has no steps"
            return None
        return list(res.steps), res.summary, list(res.work_zeros), res

    async def _resolve_steps(self, steps):
        """Turn every move into joint values, carrying the inheritance forward.

        A point may leave out its position or its orientation, meaning "do not
        move" or "do not turn". The missing half comes from the PREVIOUS point
        rather than from the planner, so the same file flies the same way twice;
        letting the planner choose could reach a point with the tool rolled
        differently on another run.

        THE IK OF EACH POINT STARTS FROM THE JOINTS OF THE MOVE BEFORE IT, the
        first one's from where the arm is. The same pose is reached with the
        wrist one way round or the other, and a straight move or an arc keeps
        the posture it starts in all along its path. Solved from anywhere
        else, a point may come out in the other posture: the plan gets there
        in the one it started in all the same, but the joint values kept for
        the point are not the ones the trajectory passes, and a pause could
        not tell whether it was behind."""
        resolved = {}
        bad = []
        prev = None                      # the joints of the move before

        pose = self._tcp_pose()          # where the arm is, for the first point
        if pose is None:
            return {}, ["no TF for the arm's current pose"]
        cur_pos = np.array([pose.position.x, pose.position.y, pose.position.z])
        cur_rot = quat_to_matrix(pose.orientation)

        for i, s in enumerate(steps):
            if s.kind != RoutineStep.KIND_MOVE:
                continue
            if s.names:
                # A computed point: worked out when its segment starts.
                continue
            w = s.point
            label = w.name or f"step {i}"

            if w.target_kind == Waypoint.TARGET_JOINTS:
                if len(w.joint_positions) != len(self._joint_names):
                    bad.append(f"'{label}': wrong number of joint values")
                    continue
                resolved[i] = list(w.joint_positions)
                prev = resolved[i]
                # A taught point does not feed the inheritance: where it leaves
                # the arm is unknown here without forward kinematics, so cur_pos
                # and cur_rot stay at the last pose the routine states (or where
                # the arm started), and a later point that leaves out half of
                # its pose takes it from there. The routines guide asks for the
                # next pose to be written whole after a taught point.
                continue

            # A point written against a work frame (work_1, machine_zero...)
            # is taken to the base here, so the inheritance below stays in one
            # frame: what a point leaves out is where the previous one WAS,
            # wherever each was written.
            frame, why = self._frame_in_base(w.work_frame)
            if frame is None:
                bad.append(f"'{label}': {why}")
                continue
            rf, tf = frame
            pos = cur_pos
            if w.has_position:
                pos = self._point_position(w)
                if pos is not None:
                    pos = tf + rf @ pos
            rot = cur_rot if not w.has_orientation else rf @ rpy_to_matrix(
                w.orientation_rpy.x, w.orientation_rpy.y, w.orientation_rpy.z)
            if pos is None:
                bad.append(f"'{label}': unknown coordinate system")
                continue

            target = PoseStamped()
            target.header.frame_id = self._base
            target.pose.position.x, target.pose.position.y, target.pose.position.z = (
                float(v) for v in pos)
            qx, qy, qz, qw = matrix_to_quat(rot)
            target.pose.orientation.x = qx
            target.pose.orientation.y = qy
            target.pose.orientation.z = qz
            target.pose.orientation.w = qw

            joints = await self._solve_ik(target, seed=prev)
            if joints is None:
                bad.append(f"'{label}': no IK solution")
                continue
            resolved[i] = joints
            prev = joints
            cur_pos, cur_rot = pos, rot

        return resolved, bad

    def _point_position(self, w):
        """The point's position in cartesian, whatever system it was written in."""
        p = np.array([w.position.x, w.position.y, w.position.z])
        if w.coordinates == Waypoint.COORD_CARTESIAN:
            return p
        # Not supported: curvilinear systems. A routine holding such a point is
        # refused at load.
        return None
