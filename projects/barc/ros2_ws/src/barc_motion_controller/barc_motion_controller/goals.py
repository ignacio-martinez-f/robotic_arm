# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""MoveToPosition: one goal, from its target to the arm at rest there.

A goal is accepted only with the authority and the arm free; its target
(joints, a pose or a taught point) becomes joint values before anything is
planned; move_group plans it and execution.py sends the trajectory. A pause
holds the arm and play plans again from where it stopped.

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _base _def_acc _def_vel _group _joint_names _log _move_client
       _plan_attempts _plan_time _routine_client _state _tf_buffer _tip
WRITES _inflight _last_end _pb_paused _pb_stop
CALLS  _approach _await_server _claim _current_positions _execute
       _frame_in_base _jog_duration _link_pose _permitted _release _same_server
       _solve_ik _tcp_pose _wait_still _wrist_singular
"""

import math

import numpy as np

import rclpy
from rclpy.action import GoalResponse
from rclpy.duration import Duration as RclDuration

from builtin_interfaces.msg import Duration
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from tf2_ros import TransformException
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from barc_utils.rotations import matrix_to_quat, matrix_to_rpy, quat_to_matrix, rpy_to_matrix
from barc_interfaces.action import MoveToPosition
from barc_interfaces.msg import ExecutionState
from barc_interfaces.msg import EventLog, RoutineStep, Waypoint
from barc_interfaces.srv import LoadRoutine

from barc_motion_controller.server_waits import ServerLost


# The first HOME after enabling goes unplanned (_move_unplanned) at the jog's
# speed and accelerations, this many times slower: the arm comes from where it
# fell, and nobody chose the path.
HOMING_SLOWER = 2.0


class GoalsMixin:
    """MoveToPosition: one goal, from its target to the arm at rest there."""

    # ---- MoveToPosition ----

    def _accept_goal(self, goal):
        """Goal callback of move_to_position: accept it if the arm may take a goal and is free."""
        why = self._permitted("goal")
        if why:
            self._log(EventLog.LEVEL_WARN, f"goal refused: {why}")
            return GoalResponse.REJECT
        if not self._claim(ExecutionState.ACTIVITY_GOAL, "goal"):
            self._log(EventLog.LEVEL_WARN, "goal refused: the arm is already busy")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def _execute_goal(self, handle):
        """Resolve the target, plan and move, and say how it ended.

        The target becomes joint values first, so an unreachable one ends here
        as ENDED_UNREACHABLE before anything is planned. A pause holds the arm
        where it is and play replans from where it stopped.
        """
        req = handle.request
        result = MoveToPosition.Result()
        self._pb_stop = False
        self._pb_paused.set()
        try:
            targets = await self._resolve_targets(req, result)
            if targets is None:
                # SAID OUT LOUD: aborting in silence would leave the log at
                # "going to ..." and the mode in ARRIVED with the arm not having
                # moved, which from the screen reads as having arrived. The
                # action result, where the reason also goes, is read by nobody.
                handle.abort()
                self._last_end = ExecutionState.ENDED_UNREACHABLE
                self._log(EventLog.LEVEL_WARN, result.message)
                return result

            fb = MoveToPosition.Feedback()
            fb.phase = MoveToPosition.Feedback.PHASE_PLANNING
            handle.publish_feedback(fb)

            # Pausing a goal holds the arm where it is; play replans from there
            # to the same target. That is why this is a loop rather than a
            # single call, and why resuming is a fresh plan and not a resumed
            # one: the arm is not where the original plan assumed.
            while True:
                ok, code, detail = await self._plan_and_move(req, targets)
                if ok or detail != "preempted":
                    break
                if self._pb_stop or handle.is_cancel_requested:
                    ok, code, detail = False, MoveToPosition.Result.ERROR_CANCELLED, "stopped"
                    break
                if self._pb_paused.is_set():
                    # Preempted by neither pause nor stop: somebody else
                    # cancelled it, and retrying would fight them.
                    ok, code, detail = False, MoveToPosition.Result.ERROR_CANCELLED, "cancelled"
                    break
                self._wait_still()
                self._log(EventLog.LEVEL_INFO, "paused; play replans from here")
                self._pb_paused.wait()
                if self._pb_stop:
                    ok, code, detail = False, MoveToPosition.Result.ERROR_CANCELLED, "stopped"
                    break

            result.success = ok
            result.error_code = self._blame(code)
            result.message = detail
            result.final_joint_positions = self._current_positions() or []
            if ok:
                handle.succeed()
                self._last_end = ExecutionState.ENDED_OK
                self._log(EventLog.LEVEL_INFO, "goal reached")
            else:
                handle.abort()
                self._last_end = (ExecutionState.ENDED_CANCELLED
                                  if code == MoveToPosition.Result.ERROR_CANCELLED
                                  else ExecutionState.ENDED_FAILED)
                self._log(EventLog.LEVEL_WARN, f"goal failed: {detail}")
            return result
        finally:
            self._pb_paused.set()
            self._release()

    def _blame(self, code):
        """Report an estop as an estop.

        A goal killed by one would otherwise fail as ERROR_CANCELLED or
        ERROR_EXECUTION_FAILED, which reads as a fault in the motion and sends
        whoever is debugging it to look at the planner.
        """
        st = self._state
        if code != MoveToPosition.Result.ERROR_NONE and st is not None \
                and st.estop_latched:
            return MoveToPosition.Result.ERROR_ESTOP
        return code

    async def _resolve_targets(self, req, result):
        """Every target type becomes joint values before planning.

        Doing the IK here rather than handing MoveIt a pose constraint keeps one
        execution path, and it makes an unreachable pose report ERROR_IK_FAILED
        instead of the generic no-plan that a pose constraint would return."""
        if req.target_type == MoveToPosition.Goal.TARGET_JOINTS:
            if len(req.joint_positions) != len(self._joint_names):
                result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                result.message = (f"expected {len(self._joint_names)} joint values, "
                                  f"got {len(req.joint_positions)}")
                return None
            return list(req.joint_positions)

        if req.target_type == MoveToPosition.Goal.TARGET_POSE:
            pose = self._pose_in_cartesian(req)
            frame = None
            if pose is not None:
                frame, why = self._frame_in_base(pose.header.frame_id)
                if frame is None:
                    result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                    result.message = why
                    return None
            if pose is not None and not self._complete_pose(req, pose, frame,
                                                            req.tip_frame):
                result.error_code = MoveToPosition.Result.ERROR_IK_FAILED
                result.message = "no TCP reading to fill in what was not asked for"
                return None
            if pose is None:
                result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                result.message = f"unknown coordinate system {req.coordinates}"
                return None
            joints = await self._solve_ik(pose)
            if joints is None:
                # Holding what was not asked for does not work. Giving it up is
                # tried next, because what was really asked for is the point.
                joints, notice, reason = await self._approach(req, pose)
                if joints is None:
                    result.error_code = MoveToPosition.Result.ERROR_IK_FAILED
                    result.message = reason
                    return None
                self._log(EventLog.LEVEL_WARN, notice)

            if req.path_type == MoveToPosition.Goal.PATH_CIRC:
                # Not supported: from the rest posture the wrist is singular and no arc leaves it.
                result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                result.message = "the arc is frozen; use ptp or lin"
                return None
            return joints

        if req.target_type == MoveToPosition.Goal.TARGET_WAYPOINT:
            joints = await self._waypoint_joints(req.waypoint_name)
            if joints is None:
                result.error_code = MoveToPosition.Result.ERROR_UNKNOWN_WAYPOINT
                result.message = f"no reachable waypoint named '{req.waypoint_name}'"
                return None
            return joints

        result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
        result.message = f"unknown target type {req.target_type}"
        return None

    async def _waypoint_joints(self, name):
        """Find a taught point, named `routine/point`.

        The routine is REQUIRED, and a bare point name resolves to nothing: two
        routines may each have a `p1`, and picking one of them would be a guess
        that looks like a feature until the day it picks wrong.

        Only taught points resolve this way. A programmed one is a pose against
        a work frame, and answering it here would mean guessing which frame the
        caller meant."""
        if "/" in name:
            routine_name, point_name = name.split("/", 1)
        else:
            routine_name, point_name = "", name
        if not routine_name or not self._routine_client.wait_for_service(timeout_sec=2.0):
            return None
        req = LoadRoutine.Request()
        req.routine_name = routine_name
        res = await self._routine_client.call_async(req)
        if res is None or not res.success:
            return None
        for s in res.steps:
            if (s.kind == RoutineStep.KIND_MOVE and s.point.name == point_name
                    and s.point.target_kind == Waypoint.TARGET_JOINTS):
                return list(s.point.joint_positions)
        return None

    def _pose_in_cartesian(self, req):
        """The goal pose in cartesian coordinates, or None if it cannot be read.

        A destination is a point; the coordinate system only decides which three
        numbers were convenient to type, and the rest of the node deals with one
        kind of pose."""
        if req.coordinates == MoveToPosition.Goal.COORD_CARTESIAN:
            return req.pose

        # Not supported: curvilinear systems. Carrying three coordinate systems
        # through every layer would triple each change.
        return None

    async def _move_unplanned(self, req, targets):
        """The first HOME after enabling: straight to the joints, no MoveIt.

        With its drives off the real arm falls and comes to rest where its links
        stop it, often past a soft limit, and MoveIt refuses to plan from a
        start outside the limits. So this one goal goes as the jog goes: one
        point, interpolated in joint space by the controller, in the time the
        jog's speed and accelerations give (_jog_duration) times
        HOMING_SLOWER. Only joint targets, and only while SystemState.homed is
        false: once the soft limits hold every motion is planned.
        """
        st = self._state
        if req.target_type != MoveToPosition.Goal.TARGET_JOINTS:
            return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                    "an unplanned move takes joint values only")
        if st is None or st.homed:
            return (False, MoveToPosition.Result.ERROR_NOT_AUTHORISED,
                    "an unplanned move is only the first HOME after enabling")
        cur = self._current_positions()
        if cur is None:
            return (False, MoveToPosition.Result.ERROR_EXECUTION_FAILED,
                    "no joint readings to start from")
        dt = HOMING_SLOWER * self._jog_duration([abs(t - c) for t, c in zip(targets, cur)])
        traj = JointTrajectory()
        traj.joint_names = list(self._joint_names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in targets]
        sec = int(dt)
        pt.time_from_start = Duration(sec=sec, nanosec=int((dt - sec) * 1e9))
        traj.points = [pt]
        self._log(EventLog.LEVEL_INFO, f"first HOME, unplanned, in {dt:.1f} s")
        outcome, text = await self._execute(traj)
        if outcome == "done":
            return True, MoveToPosition.Result.ERROR_NONE, ""
        if outcome == "preempted":
            return False, MoveToPosition.Result.ERROR_CANCELLED, "preempted"
        return False, MoveToPosition.Result.ERROR_EXECUTION_FAILED, text

    async def _plan_and_move(self, req, targets):
        """Plan to the joint targets with move_group, and execute the plan.

        Returns (ok, error_code, detail). detail is "preempted" when a pause or
        a stop from here ended it, so the caller can tell which; otherwise it
        is the sentence the operator reads.
        """
        if req.unplanned:
            return await self._move_unplanned(req, targets)
        if not self._move_client.wait_for_server(timeout_sec=3.0):
            return False, MoveToPosition.Result.ERROR_NO_PLAN, "move_group not available"

        goal = MoveGroup.Goal()
        goal.request.group_name = self._group
        goal.request.num_planning_attempts = self._plan_attempts
        goal.request.allowed_planning_time = self._plan_time
        goal.request.max_velocity_scaling_factor = req.velocity_scaling or self._def_vel
        goal.request.max_acceleration_scaling_factor = (
            req.acceleration_scaling or self._def_acc)

        c = Constraints()
        for name, pos in zip(self._joint_names, targets):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(pos)
            jc.tolerance_above = 0.005
            jc.tolerance_below = 0.005
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        goal.request.goal_constraints = [c]

        # THE PATH TYPE IS HONOURED. PTP is left to the default planner;
        # straight and arc go to Pilz, which is the one that knows lines and
        # circles in the tool's space.
        if req.path_type in (MoveToPosition.Goal.PATH_LIN,
                             MoveToPosition.Goal.PATH_CIRC):
            goal.request.pipeline_id = "pilz_industrial_motion_planner"
            goal.request.planner_id = (
                "LIN" if req.path_type == MoveToPosition.Goal.PATH_LIN else "CIRC")

        # Planned only: the trajectory is executed from here (see the module
        # docstring).
        goal.planning_options.plan_only = True

        ready = self._same_server("/move_action", self._move_client)
        try:
            handle = await self._await_server(
                self._move_client.send_goal_async(goal), ready, "move_group")
        except ServerLost as exc:
            return False, MoveToPosition.Result.ERROR_EXECUTION_FAILED, str(exc)
        if not handle.accepted:
            return False, MoveToPosition.Result.ERROR_NO_PLAN, "move_group rejected the goal"

        # Kept where pause and stop can reach it while planning.
        self._inflight = handle
        try:
            res = await self._await_server(handle.get_result_async(), ready, "move_group")
        except ServerLost as exc:
            return False, MoveToPosition.Result.ERROR_EXECUTION_FAILED, str(exc)
        finally:
            self._inflight = None
        val = res.result.error_code.val
        if val == MoveItErrorCodes.SUCCESS:
            if self._pb_stop or not self._pb_paused.is_set():
                # Asked for while planning: nothing has moved yet.
                return False, MoveToPosition.Result.ERROR_CANCELLED, "preempted"
            outcome, text = await self._execute(res.result.planned_trajectory.joint_trajectory)
            if outcome == "done":
                return True, MoveToPosition.Result.ERROR_NONE, "goal reached"
            if outcome == "preempted":
                return False, MoveToPosition.Result.ERROR_CANCELLED, "preempted"
            return False, MoveToPosition.Result.ERROR_EXECUTION_FAILED, text
        if val == MoveItErrorCodes.PREEMPTED:
            # Cancelled by us. The caller decides whether that was a pause to
            # replan from or a stop to give up on.
            return False, MoveToPosition.Result.ERROR_CANCELLED, "preempted"
        # NO IK IS NOT THE SAME AS NO ROOM. The IK running out of answers
        # somewhere along the path and the path asking a joint for more than it
        # has are different faults with different fixes, but MoveIt returns
        # both as "could not plan". Telling the operator to lower the sweep
        # when the posture is in the way sends them to try in vain: with a
        # 30 degree sweep the arc is almost a straight line already.
        if (val == MoveItErrorCodes.NO_IK_SOLUTION
                and req.path_type != MoveToPosition.Goal.PATH_PTP):
            culprit = self._wrist_singular()
            if culprit:
                return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                        f"no IK somewhere along the path: {culprit} is at zero "
                        "and the wrist loses an axis there. Move it off zero "
                        "and try again")
            return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                    "no IK somewhere along the path; try another plane or "
                    "another destination")

        if val in (MoveItErrorCodes.PLANNING_FAILED,
                   MoveItErrorCodes.INVALID_MOTION_PLAN,
                   MoveItErrorCodes.NO_IK_SOLUTION):
            # WITH A PATH IMPOSED, THE DESTINATION IS NOT TO BLAME. It was
            # already checked to be reachable; what does not fit is the way
            # there. Straight and arc look for no alternatives -- that rigidity
            # is what they are asked for -- so the useful thing is to say what
            # can be let go: the speed, the radius, or the path altogether.
            if req.path_type == MoveToPosition.Goal.PATH_LIN:
                return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                        "the straight path does not fit; use a free path")
            if req.path_type == MoveToPosition.Goal.PATH_CIRC:
                # Lowering the sweep opens the radius, which is what unloads the
                # joints. And if it went the long way, the short way is the
                # other way out; if it already went the short way, offering it
                # would not be a way out but going round in circles.
                if req.arc_sweep > math.pi:
                    return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                            "the arc does not fit; lower the sweep or take the short way")
                return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                        "the arc does not fit; lower the sweep")
            return False, MoveToPosition.Result.ERROR_NO_PLAN, f"planning failed ({val})"
        return (False, MoveToPosition.Result.ERROR_EXECUTION_FAILED,
                f"execution failed ({val})")

    def _complete_pose(self, req, pose, frame=None, tip=""):
        """Fill in what the request does not ask for with the posture of NOW.

        IN THE GOAL'S FRAME, and then taken to the base. "Take X to 150" in a
        work space turned with the part means along the part's X, and what is
        left where it is, is left where it is in that frame. `frame` is
        (rotation, translation) of the goal's frame in the base; None is the
        base. On return the pose is in the base frame.

        `tip` is the link the pose places, empty for the TCP. For another --
        the flange, for a goal written in MPos -- what is left out is filled
        from that link, and the result is turned into the TCP pose that puts
        that link there: the IK solves for the TCP.

        `specified` says which components the request carries. The ones it does
        not carry are not free: they stay where they are. "Take X to 150" is a
        whole instruction, and what it says about the other five is to leave
        them alone.

        It is done here and not by the caller because the arm's reading is
        here. input_router does not know how the arm stands -- and asking TF
        there would be a second source of the same truth, out of step the day
        one of the two arrives late.

        Returns False if there is nothing to copy from.
        """
        mask = list(req.specified)
        if len(mask) != 6:
            # A caller that sends no mask asks for the three positions and
            # nothing else.
            mask = [True, True, True, False, False, False]
        rf, tf = frame if frame is not None else (np.eye(3), np.zeros(3))
        other_tip = bool(tip) and tip != self._tip
        link_tcp = None
        if other_tip:
            # The TCP seen from that link, which is fixed while the tool is.
            try:
                lt = self._tf_buffer.lookup_transform(
                    tip, self._tip, rclpy.time.Time(),
                    timeout=RclDuration(seconds=0.5))
            except TransformException:
                return False
            t = lt.transform.translation
            link_tcp = (quat_to_matrix(lt.transform.rotation), np.array([t.x, t.y, t.z]))

        if not all(mask):
            cur = self._link_pose(tip) if other_tip else self._tcp_pose()
            if cur is None:
                return False
            # Where the TCP is, seen from the goal's frame.
            cur_p = rf.T @ (np.array([cur.position.x, cur.position.y,
                                      cur.position.z]) - tf)
            cur_r = rf.T @ quat_to_matrix(cur.orientation)

            if not mask[0]:
                pose.pose.position.x = float(cur_p[0])
            if not mask[1]:
                pose.pose.position.y = float(cur_p[1])
            if not mask[2]:
                pose.pose.position.z = float(cur_p[2])

            if not all(mask[3:]):
                # The angles have to come out of the quaternion to change just
                # one. If none was asked for this ends up copying the whole
                # orientation.
                asked = matrix_to_rpy(quat_to_matrix(pose.pose.orientation))
                now = matrix_to_rpy(cur_r)
                rpy = [asked[k] if mask[3 + k] else now[k] for k in range(3)]
                qx, qy, qz, qw = matrix_to_quat(rpy_to_matrix(*rpy))
                pose.pose.orientation.x = qx
                pose.pose.orientation.y = qy
                pose.pose.orientation.z = qz
                pose.pose.orientation.w = qw

        # And into the base, which is what the IK and the rest of the node
        # work in.
        p = tf + rf @ np.array([pose.pose.position.x, pose.pose.position.y,
                                pose.pose.position.z])
        r = rf @ quat_to_matrix(pose.pose.orientation)
        if link_tcp is not None:
            # From that link's pose to the TCP's.
            p = p + r @ link_tcp[1]
            r = r @ link_tcp[0]
        qx, qy, qz, qw = matrix_to_quat(r)
        pose.header.frame_id = self._base
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
            float(v) for v in p)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return True
