# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A run of consecutive moves, planned as one Pilz sequence.

The run is planned with its blends (each held to the room its corner has),
executed through execution.py, and after a pause the rest is planned again
from where the arm stopped, along the same line or circle (resume.py).

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _base _cut _exec_t0 _group _joint_names _log _pause_t _pb_paused
       _pb_stop _plan_time _seq_client _tip
WRITES _blend_cut _cut_at _fk_cache _inflight _pb_index _run_radii
CALLS  _await_server _execute _fk_position _permitted _publish_playback
       _same_server _tcp_position _wait_still
"""

import math

import numpy as np

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroupSequence
from moveit_msgs.msg import MotionSequenceItem, MotionSequenceRequest
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, PositionConstraint
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from barc_interfaces.msg import EventLog, RoutineStep

from barc_motion_controller import resume

from barc_motion_controller.server_waits import ServerLost


# How far before the pause, along the plan, the arm may be found to have
# stopped [s]. The order goes out when the pause is asked for and the arm
# stops at or after that point; the margin covers the goal starting later on
# the controller than it was accepted here.
PAUSE_LOOKBACK = 1.0

# The share of the way to its nearer neighbour a corner's blend may take:
# RoutineStep.BLEND_MAX_PERCENT, the one number routine_manager and the interface
# also hold a blend to. Half is where two neighbouring blends would touch, and
# Pilz refuses blends that touch ("Blend radius too large"): measured on this
# arm, three corners 40 mm apart blended at 20 mm fail and at 18 mm fly.
BLEND_ROOM = RoutineStep.BLEND_MAX_PERCENT / 100.0

# How much further than its blend radius the TCP may pass from a move's
# destination for the pass to count, when the destination is looked for by
# where the tool is [m]. A corner blended by Pilz is cut inside a sphere of
# that radius about the point and never leaves it by more than the planner's
# own tolerance; a pass further out is the trajectory going somewhere else.
TCP_NEAR = 0.005


class RunsMixin:
    """A run of consecutive moves, planned as one Pilz sequence."""

    # ---- Runs of moves ----

    def _arc_constraint(self, midpoint, kind="interim"):
        """The interim point, or the centre, in the form Pilz expects it.

        It does not travel as a field of its own but inside `path_constraints`,
        with the name saying which of the two it is: "interim" a point passed
        through, "center" the centre of the circle. That is the only way to
        give it, and without it a CIRC is refused.
        """
        c = Constraints()
        c.name = kind
        pc = PositionConstraint()
        pc.header.frame_id = self._base
        pc.link_name = self._tip
        pose = Pose()
        pose.position.x = float(midpoint[0])
        pose.position.y = float(midpoint[1])
        pose.position.z = float(midpoint[2])
        pose.orientation.w = 1.0
        pc.constraint_region.primitive_poses = [pose]
        pc.weight = 1.0
        c.position_constraints = [pc]
        return c

    async def _do_segment(self, steps, resolved, idx, speed, done, approach=False):
        """Fly one run of consecutive moves as a single Pilz sequence.

        Returns (ok, message). Each item takes its own planner (PTP, LIN,
        CIRC) and speed, and blends into the next one except the last. `done`
        is how many points of the lap came before the run, for the index of
        the playback. `approach` flies the first move as PTP, for a lap
        started partway (_run_once); a pause before it is reached keeps it so.

        A PAUSE HOLDS WHERE THE ARM IS, partway through the run. The plan is
        this node's, so it can say how far along it the arm got: the first
        move whose destination the trajectory had not passed is the point
        being travelled to. Play plans the rest from where the arm is: that
        move with its own type to its own destination -- a straight move on
        the same line, an arc on the same circle, asked for by its centre --
        and the ones after it blended as they were planned. Pausing again
        does the same on the new plan; how many moves are behind adds up in
        `first`.
        """
        # Where the first move starts: the beginning of its arc, if it is one.
        start = self._tcp_position()
        first, lead = 0, None
        while True:
            ok, msg, traj = await self._plan_run(steps, resolved, idx[first:], speed, lead,
                                                 approach and first == 0)
            if not ok:
                return False, msg
            if self._pb_stop:
                return False, "stopped"
            if self._cut is not None:
                # Cut while planning (a guard, a watch): nothing moved.
                self._cut_at = idx[first]
                return True, "cut"
            if not self._pb_paused.is_set():
                # Paused while planning: nothing moved, so the same plan is
                # made again on play, from the same place.
                self._pb_paused.wait()
                if self._pb_stop:
                    return False, "stopped"
                continue

            outcome, text = await self._execute(traj)
            if outcome == "done":
                return True, ""
            if self._pb_stop:
                return False, "stopped"
            if outcome == "failed":
                return False, text

            here = self._wait_still()
            passed = await self._moves_passed(
                traj, [resolved[i] for i in idx[first:]],
                list(self._run_radii), here)
            if passed is None:
                return False, "could not tell where the run paused"
            first += passed
            if self._cut is not None:
                # CUT, not paused: the move being travelled to is where it was
                # cut, and _run_once decides what comes next.
                self._cut_at = idx[min(first, len(idx) - 1)]
                return True, "cut"
            self._pb_index = done + first
            self._publish_playback()
            self._log(EventLog.LEVEL_INFO, "paused; play replans from here")
            self._pb_paused.wait()
            if self._pb_stop:
                return False, "stopped"
            if self._permitted("routine"):
                return False, "authority withdrawn mid-routine"
            if first >= len(idx):
                return True, ""
            lead, msg = await self._resume_lead(steps, resolved, idx, first, start,
                                                approach and first == 0)
            if lead is None:
                return False, msg

    async def _plan_run(self, steps, resolved, idx, speed, lead=None, approach=False):
        """Plan the moves `idx` as one blended sequence, from where the arm is.

        Returns (ok, message, trajectory). `speed` is the (velocity,
        acceleration) scaling of a point that names none. `lead`, for a run
        going on after a pause, changes its first move: the largest blend it
        may take, and for an arc how to keep to its circle (see _resume_lead).
        `approach` flies the first move as PTP (see _run_once).
        """
        if not self._seq_client.wait_for_server(timeout_sec=3.0):
            return False, "/sequence_move_group is not available", None

        radii = await self._blend_radii(steps, resolved, idx)
        # Kept for a pause, which asks where each blended corner was passed
        # (_moves_passed): the radii flown, not the ones written.
        self._run_radii = radii

        seq = MotionSequenceRequest()
        for n, i in enumerate(idx):
            s = steps[i]
            item = MotionSequenceItem()
            item.req.group_name = self._group
            item.req.allowed_planning_time = self._plan_time
            item.req.max_velocity_scaling_factor = s.point.velocity_scaling or speed[0]
            item.req.max_acceleration_scaling_factor = (
                s.point.acceleration_scaling or speed[1])
            motion = (RoutineStep.MOTION_PTP if n == 0 and approach
                      else s.motion_type)
            item.req.planner_id = {RoutineStep.MOTION_PTP: "PTP",
                                   RoutineStep.MOTION_LIN: "LIN",
                                   RoutineStep.MOTION_CIRC: "CIRC"}.get(motion, "PTP")
            item.req.pipeline_id = "pilz_industrial_motion_planner"

            c = Constraints()
            for name, pos in zip(self._joint_names, resolved[i]):
                jc = JointConstraint()
                jc.joint_name = name
                jc.position = float(pos)
                jc.tolerance_above = 0.005
                jc.tolerance_below = 0.005
                jc.weight = 1.0
                c.joint_constraints.append(jc)
            item.req.goal_constraints = [c]

            # AND THE INTERIM POINT, if the leg is an arc: Pilz refuses a CIRC
            # that does not say where it passes. Or its centre, going on after
            # a pause.
            if motion == RoutineStep.MOTION_CIRC:
                if n == 0 and lead is not None and lead.get("arc") is not None:
                    kind, point = lead["arc"]
                    item.req.path_constraints = self._arc_constraint(point, kind)
                else:
                    item.req.path_constraints = self._arc_constraint(
                        [s.aux_position.x, s.aux_position.y, s.aux_position.z])

            # The LAST item of a sequence must not blend: there is no following
            # motion to blend into, and Pilz rejects the sequence if it does.
            # Nor may a blend take more than what is left of a move cut short;
            # what is left of it under a millimetre is no blend at all.
            radius = radii[n]
            if n == 0 and lead is not None:
                radius = min(radius, lead["blend"])
                if radius < 0.001:
                    radius = 0.0
            item.blend_radius = radius
            seq.items.append(item)

        goal = MoveGroupSequence.Goal()
        goal.request = seq
        # Planned only: the trajectory is executed from here (see the module
        # docstring).
        goal.planning_options.plan_only = True
        ready = self._same_server("/sequence_move_group", self._seq_client)
        try:
            gh = await self._await_server(
                self._seq_client.send_goal_async(goal), ready, "move_group")
        except ServerLost as exc:
            return False, str(exc), None
        if not gh.accepted:
            return False, "sequence rejected by move_group", None

        self._inflight = gh
        try:
            res = await self._await_server(gh.get_result_async(), ready, "move_group")
        except ServerLost as exc:
            return False, str(exc), None
        finally:
            self._inflight = None
        val = res.result.response.error_code.val
        if val == MoveItErrorCodes.PREEMPTED:
            return False, "stopped", None
        if val != MoveItErrorCodes.SUCCESS:
            return False, f"segment failed ({val})", None
        parts = [t.joint_trajectory for t in res.result.response.planned_trajectories
                 if t.joint_trajectory.points]
        if not parts:
            return False, "move_group planned no trajectory", None
        return True, "", self._joined(parts)

    @staticmethod
    def _joined(parts):
        """One trajectory out of the pieces Pilz returns, end after end.

        A sequence in one planning group comes back as one piece; this only
        makes sure the executor never sees more than one. Each piece starts
        where the previous one ended, so that first point is left out.
        """
        out = JointTrajectory()
        out.joint_names = list(parts[0].joint_names)
        offset = 0.0
        for part in parts:
            end = offset
            for j, p in enumerate(part.points):
                if out.points and j == 0:
                    continue
                t = offset + p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
                q = JointTrajectoryPoint()
                q.positions = list(p.positions)
                q.velocities = list(p.velocities)
                q.accelerations = list(p.accelerations)
                q.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
                out.points.append(q)
                end = t
            offset = end
        return out

    async def _moves_passed(self, traj, destinations, radii, here):
        """How many of the run's moves the arm got past before it stopped.

        Returns that number, or None when the plan does not tell. Where it
        stopped along the plan is looked for from a little before the time
        the pause was asked for (PAUSE_LOOKBACK): a run may pass the same
        place twice, and the pass that counts is the one it was on. A move
        whose destination is within reach of where the arm rests counts as
        done too: going on to it would be a move of nothing, which the
        planner refuses.

        Where each destination is passed is looked for in joint space, and by
        where the tool is (TCP_NEAR beyond each blend radius, `radii`) if the
        plan does not come near one of them: the plan may reach a point in
        another posture than the one its joint values were written in.
        """
        points = [list(p.positions) for p in traj.points]
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
                 for p in traj.points]
        hint = 0.0
        if self._exec_t0 is not None and self._pause_t is not None:
            hint = (self._pause_t - self._exec_t0).nanoseconds / 1e9
        begin = next((i for i, t in enumerate(times) if t >= hint - PAUSE_LOOKBACK), 0)
        stop = resume.first_pass(points, here, begin)
        by = "joints"
        try:
            dest = resume.destination_indices(points, destinations)
        except resume.NotPassed:
            by = "TCP"
            dest = await self._tcp_destination_indices(points, destinations, radii)
            if dest is None:
                return None
        passed = resume.next_unreached(dest, stop)
        while passed < len(destinations) and max(
                abs(a - b) for a, b in zip(destinations[passed], here)) < 1e-3:
            passed += 1
        self.get_logger().info(
            f"paused at sample {stop} of {len(points)} ({times[stop]:.2f} s into the "
            f"plan, asked at {hint:.2f} s): {passed} of {len(destinations)} moves behind "
            f"(destinations by {by})")
        return passed

    async def _tcp_destination_indices(self, points, destinations, radii):
        """Where the plan passes each destination by the TCP; None if it does not tell.

        Both postures of a pose have the same TCP, so this finds a destination
        whatever posture its joint values are in. It costs a /compute_fk call
        per sample, which is why it is only the fallback.
        """
        tcp = []
        for q in list(points) + list(destinations):
            p = await self._fk_position(q)
            if p is None:
                self.get_logger().warning("no answer from /compute_fk for the paused plan")
                return None
            tcp.append(p)
        near = [r + TCP_NEAR for r in radii]
        try:
            return resume.destination_indices(tcp[:len(points)], tcp[len(points):], near)
        except resume.NotPassed as exc:
            self.get_logger().warning(f"paused plan, by the TCP: {exc}")
            return None

    async def _resume_lead(self, steps, resolved, idx, first, start, approach=False):
        """What the first move left needs to keep to its path from here.

        Returns (lead, message): the lead for _plan_run, or None and why not.
        A straight move keeps its line on its own, going from a point of it to
        the same destination; an arc gets the centre of its circle, worked
        out from the three points it was asked with (resume.resume_arc). The
        blend it may take is kept below half of what is left of it. An
        approach (`approach`, see _run_once) is a free move, and a free move
        has no path to keep.
        """
        s = steps[idx[first]]
        name = s.point.name or f"step {idx[first]}"
        here = self._tcp_position()
        goal = await self._fk_position(resolved[idx[first]])
        if here is None:
            return None, "no TF for the arm's current pose"
        if goal is None:
            return None, f"could not resume the move to '{name}': no answer from /compute_fk"
        lead = {"blend": 0.5 * float(np.linalg.norm(goal - here)), "arc": None}
        if s.motion_type != RoutineStep.MOTION_CIRC or approach:
            return lead, ""
        arc_start = (start if first == 0
                     else await self._fk_position(resolved[idx[first - 1]]))
        if arc_start is None:
            return None, f"could not resume the move to '{name}': no answer from /compute_fk"
        via = [s.aux_position.x, s.aux_position.y, s.aux_position.z]
        try:
            kind, point, left = resume.resume_arc(arc_start, via, goal, here)
        except ValueError as exc:
            return None, f"could not resume the arc to '{name}': {exc}"
        self.get_logger().info(
            f"arc to '{name}' goes on by its {kind} ({point[0]:.4f}, {point[1]:.4f}, "
            f"{point[2]:.4f}), {math.degrees(left):.1f} degrees left")
        lead["arc"] = (kind, point)
        return lead, ""

    async def _blend_radii(self, steps, resolved, idx):
        """[m] the blend each move of the run `idx` takes, in the run's order.

        A CORNER HAS ROOM FOR SO MUCH AND NO MORE. Pilz rounds a corner inside
        a sphere about the point, and two spheres of neighbouring corners may
        not overlap, nor may one reach past the point before or after: a
        little under half the way to the nearer neighbour (BLEND_ROOM) is the
        widest that always fits. That
        room is known only here, where the points are positions and not joint
        values.

          * `blend_percent` is a percentage of the way to the nearer
            neighbour, up to BLEND_MAX_PERCENT: any value of it fits, whatever
            the points are. More than the maximum is taken as the maximum,
            and said.
          * `blend_radius` is taken as written, and CUT to the room if it is
            more, with a line saying so, once per point: asked for whole, Pilz
            refuses the entire sequence, and a routine that will not start
            because one radius is 2 mm too wide is a poor answer to "round
            this corner".

        The last move of a run does not blend: there is none after it. The
        room of the first is measured from where the arm is. Without an answer
        from the kinematics the radii go as written, percentages as zero.
        """
        n_moves = len(idx)
        written = [0.0 if n == n_moves - 1 else float(steps[i].blend_radius)
                   for n, i in enumerate(idx)]
        wants = any(written) or any(steps[i].blend_percent > 0.0 for i in idx[:-1])
        if not wants:
            return written
        where = [self._tcp_position()]
        for i in idx:
            key = tuple(round(float(v), 6) for v in resolved[i])
            if key not in self._fk_cache:
                self._fk_cache[key] = await self._fk_position(resolved[i])
            where.append(self._fk_cache[key])
        if any(p is None for p in where):
            self.get_logger().warning(
                "no kinematics to measure the blends against: taken as written",
                throttle_duration_sec=10.0)
            return written
        out = []
        for n, i in enumerate(idx):
            if n == n_moves - 1:
                out.append(0.0)
                continue
            s = steps[i]
            room = BLEND_ROOM * min(float(np.linalg.norm(where[n + 1] - where[n])),
                                    float(np.linalg.norm(where[n + 2] - where[n + 1])))
            if s.blend_percent > 0.0:
                # `room` is the maximum percentage of the way: the percentage
                # asked for is of the same way.
                radius = min(1.0, s.blend_percent / RoutineStep.BLEND_MAX_PERCENT) * room
                if s.blend_percent > RoutineStep.BLEND_MAX_PERCENT and i not in self._blend_cut:
                    self._blend_cut.add(i)
                    self._log(EventLog.LEVEL_WARN,
                              f"blend at '{s.point.name}' cut from {s.blend_percent:g} to "
                              f"{RoutineStep.BLEND_MAX_PERCENT:g} %: that is the safe maximum")
            else:
                radius = float(s.blend_radius)
                # The first move's room depends on where the arm starts from,
                # which a routine does not choose: cut in silence. A corner
                # between two of the routine's own points is said.
                if radius > room + 1e-6:
                    if n > 0 and i not in self._blend_cut:
                        self._blend_cut.add(i)
                        self._log(EventLog.LEVEL_WARN,
                                  f"blend at '{s.point.name}' cut from "
                                  f"{radius * 1000.0:.0f} to {room * 1000.0:.0f} mm: its "
                                  "nearer neighbour leaves no room for more")
                    radius = room
            # Under a millimetre is no blend at all, and Pilz takes it badly.
            out.append(radius if radius >= 0.001 else 0.0)
        return out
