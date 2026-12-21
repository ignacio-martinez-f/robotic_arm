# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""ExecuteRoutine: a stored routine, flown lap after lap.

A routine is accepted only with the authority, the arm free and nothing
loaded. It is fetched and resolved whole before the first motion
(routine_loading.py), then a program counter walks its steps: runs of
moves (runs.py), tool steps, dwells and logic steps (logic_steps.py).

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _def_acc _def_vel _log _pb_state _state _tool_client _values_pub
WRITES _blend_cut _cut _cut_at _dynamic _guard _in_watch _logic _logic_failure
       _logic_timer _loop_again _moves_and_waits _paused_by _pb_actions
       _pb_ended _pb_index _pb_laps _pb_paused _pb_routine _pb_stop _pb_total
       _pb_waiting _resume_was _signals _speed _values_timer _waiting_before
       _watch_decls _watch_edges _watch_pending
CALLS  _apply_work_zeros _await_server _capture _claim _do_logic _do_segment
       _enter_watch _fetch_routine _live_segment _permitted _publish_playback
       _publish_routine_feedback _raise_routine_alarm _release _resolve_steps
       _set_playback _start_action _start_logic
"""

import time

from rclpy.action import GoalResponse

from barc_interfaces.action import ExecuteRoutine
from barc_interfaces.msg import ExecutionState
from barc_interfaces.msg import RoutineValues
from barc_interfaces.msg import EventLog, PlaybackState, RoutineStep
from barc_interfaces.srv import ToolCommand
from barc_routine_logic.expr import EvalError

from barc_motion_controller.logic import LogicError

from barc_motion_controller.server_waits import ServerLost


class RoutinesMixin:
    """ExecuteRoutine: a stored routine, flown lap after lap."""

    # ---- Routines ----

    def _accept_routine(self, goal):
        """Goal callback of execute_routine: accept it if the arm may run a routine,
        none is loaded and the arm is free."""
        why = self._permitted("routine")
        if why:
            self._log(EventLog.LEVEL_WARN, f"routine refused: {why}")
            return GoalResponse.REJECT
        if self._pb_state != PlaybackState.STATE_IDLE:
            self._log(EventLog.LEVEL_WARN, "a routine is already loaded")
            return GoalResponse.REJECT
        if not self._claim(ExecutionState.ACTIVITY_ROUTINE, goal.routine_name):
            self._log(EventLog.LEVEL_WARN, "routine refused: the arm is already busy")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def _execute_routine(self, handle):
        """Fetch the routine, resolve every point, then fly it lap after lap.

        Everything is resolved before the first motion, so a routine that cannot
        be flown is refused whole instead of stopping halfway through.
        """
        req = handle.request
        result = ExecuteRoutine.Result()
        self._pb_stop = False
        self._pb_paused.set()
        self._pb_ended = False
        self._logic_failure = None
        # How many moves and waits the routine has done (_moves_and_waits;
        # not _activity, which is who has the arm); a `while` pass that did
        # none takes at least 10 ms. Then the head of the loop a jump goes
        # back to, and whether its moves are planned segment by segment
        # (computed points, move_by).
        self._moves_and_waits = 0
        self._loop_again = None
        self._dynamic = False
        self._speed = (0.0, 0.0)
        # What cuts the motion or the wait in progress (("guard", i)
        # or ("watch", k)) and the step it cut; a watch whose steps run at
        # the next step; each watch's last value (rising edges); how deep in
        # a watch's steps; the pause a watch made, for its resume_when; the
        # guarded move in flight.
        self._cut = None
        self._cut_at = None
        self._watch_pending = None
        self._watch_edges = {}
        self._in_watch = 0
        self._paused_by = None
        self._resume_was = False
        self._guard = None
        self._watch_decls = []
        t0 = self.get_clock().now()

        try:
            fetched = await self._fetch_routine(req.routine_name, result)
            if fetched is None:
                # Said here: whoever asked sent the goal and did not wait for
                # the answer, and a routine refused before its first move would
                # otherwise only be an AUTO that blinked.
                self._log(EventLog.LEVEL_WARN, result.message)
                handle.abort()
                return result
            steps, summary, zeros, loaded = fetched

            # THE ROUTINE'S OWN ZEROS FIRST, like a G10 at the top of a CNC
            # program: its points may be written against them.
            why = await self._apply_work_zeros(req.routine_name, zeros)
            if why:
                result.error_code = ExecuteRoutine.Result.ERROR_NO_PLAN
                result.message = why
                self._log(EventLog.LEVEL_ERROR, why)
                handle.abort()
                return result

            # WHERE THE FIRST LAP STARTS: an index into the steps as load_routine
            # returns them, which is also the row an interface shows. Later
            # laps start at the first step, like a routine started from there.
            start = int(req.start_index)
            if start >= len(steps):
                result.error_code = ExecuteRoutine.Result.ERROR_EMPTY_ROUTINE
                result.message = (f"routine '{req.routine_name}' has {len(steps)} step(s), "
                                  f"none at index {start}")
                self._log(EventLog.LEVEL_WARN, result.message)
                handle.abort()
                return result

            if steps[start].scope:
                # Inside a subroutine there is no call to go back to.
                result.error_code = ExecuteRoutine.Result.ERROR_EMPTY_ROUTINE
                result.message = (f"routine '{req.routine_name}': step {start + 1} is inside "
                                  f"subroutine '{steps[start].scope}'; start it at a step of "
                                  "the points")
                self._log(EventLog.LEVEL_WARN, result.message)
                handle.abort()
                return result

            # THE SPEED OF A POINT THAT NAMES NONE: the goal's, then the routine's
            # own, then this node's default. A point's own scaling beats all
            # three (_plan_run). The routine's comes from its summary, so a file
            # that says velocity_scaling: 0.05 flies at 0.05.
            speed = (
                req.velocity_scaling or summary.velocity_scaling or self._def_vel,
                req.acceleration_scaling or summary.acceleration_scaling or self._def_acc)

            self._speed = speed
            # A routine with computed points or move_by plans each segment
            # when it starts, from where the arm is (_live_segment): what it
            # goes to may depend on what came before. The points that are
            # numbers are still resolved here first, so one that cannot be
            # reached refuses the routine before it moves.
            self._dynamic = any(
                (s.kind == RoutineStep.KIND_MOVE and s.names)
                or (s.kind == RoutineStep.KIND_LOGIC and s.op == RoutineStep.OP_MOVE_BY)
                for s in steps)

            # Resolve every move to joint values BEFORE starting. A routine that
            # cannot be flown should say so up front, with all its bad points at
            # once, instead of stopping halfway through and being discovered one
            # failure per run.
            resolved, bad = await self._resolve_steps(steps)
            if bad:
                result.success = False
                result.error_code = ExecuteRoutine.Result.ERROR_NO_PLAN
                result.message = ("routine cannot be flown: " + "; ".join(bad))
                self._log(EventLog.LEVEL_ERROR, result.message)
                handle.abort()
                return result

            # ITS SIGNALS AND ITS LOGIC, last before moving: every problem
            # found so far refused the routine without a subscription made.
            why = self._start_logic(req.routine_name, steps, loaded)
            if why:
                result.success = False
                result.error_code = ExecuteRoutine.Result.ERROR_NO_PLAN
                result.message = why
                self._log(EventLog.LEVEL_ERROR, why)
                handle.abort()
                return result

            self._pb_routine = req.routine_name
            self._pb_total = sum(1 for s in steps if s.kind == RoutineStep.KIND_MOVE)
            self._pb_laps = 0
            self._pb_actions = [(kind, idx[0], idx[-1]) for kind, idx in self._segments(steps)]
            # The blends this routine has been told about being cut (_blend_radii):
            # once per point and run of the routine, not once per lap.
            self._blend_cut = set()
            self._start_action(start)
            # Where the first lap starts, already in the first message: an
            # interface following the index would otherwise light the first
            # row for an instant on a routine started partway.
            self._pb_index = sum(1 for s in steps[:start] if s.kind == RoutineStep.KIND_MOVE)
            self._set_playback(PlaybackState.STATE_PLAYING)
            if start:
                s = steps[start]
                label = (s.point.name if s.kind == RoutineStep.KIND_MOVE
                         else s.action if s.kind == RoutineStep.KIND_TOOL else s.label)
                # Counted from 1, as an operator counts the rows of a routine:
                # start_index 3 is the fourth step.
                self._log(EventLog.LEVEL_INFO,
                          f"routine '{req.routine_name}' starts at step {start + 1}, '{label}'")

            laps = 0
            while True:
                ok, msg, idx = await self._run_once(handle, steps, resolved, speed,
                                                    start if laps == 0 else 0)
                if not ok:
                    result.success = False
                    result.message = msg
                    result.failed_at_index = idx
                    if self._logic_failure is not None:
                        # THE ROUTINE'S OWN LOGIC FAILED: a stop in the form
                        # of an alarm, with the reason.
                        step, why = self._logic_failure
                        result.error_code = ExecuteRoutine.Result.ERROR_EXECUTION_FAILED
                        result.message = (f"routine '{req.routine_name}', step '{step}': "
                                          f"{why}")
                        self._raise_routine_alarm(result.message)
                        handle.abort()
                        return result
                    st = self._state
                    result.error_code = (
                        ExecuteRoutine.Result.ERROR_ESTOP
                        if st is not None and st.estop_latched
                        else ExecuteRoutine.Result.ERROR_CANCELLED if self._pb_stop
                        else ExecuteRoutine.Result.ERROR_EXECUTION_FAILED)
                    # SAID OUT LOUD, like a goal that fails: the action result
                    # is read by nobody, and a routine that ends halfway with no
                    # line reads as a routine that finished. A stop or an estop
                    # already has its own.
                    if result.error_code == ExecuteRoutine.Result.ERROR_EXECUTION_FAILED:
                        self._log(EventLog.LEVEL_WARN,
                                  f"routine '{req.routine_name}' failed: {msg}")
                    handle.abort()
                    return result
                laps += 1
                self._pb_laps = laps
                if not req.loop or self._pb_stop or self._pb_ended:
                    break

            result.success = True
            result.error_code = ExecuteRoutine.Result.ERROR_NONE
            result.message = f"routine '{req.routine_name}' finished"
            result.points_completed = self._pb_total
            result.laps_completed = laps
            result.execution_time = (self.get_clock().now() - t0).nanoseconds / 1e9
            handle.succeed()
            self._log(EventLog.LEVEL_INFO, result.message)
            return result
        finally:
            if self._logic_timer is not None:
                self.destroy_timer(self._logic_timer)
                self._logic_timer = None
            if self._values_timer is not None:
                self.destroy_timer(self._values_timer)
                self._values_timer = None
                self._values_pub.publish(RoutineValues())
            self._guard = None
            self._cut = None
            self._watch_pending = None
            # Its subscriptions and publishers go with it, whatever ended it.
            if self._signals is not None:
                self._signals.close()
            self._signals = None
            self._logic = None
            self._pb_waiting = ""
            self._waiting_before = ""
            self._set_playback(PlaybackState.STATE_IDLE)
            self._pb_routine = ""
            self._pb_paused.set()
            self._release()

    @staticmethod
    def _segments(steps, start=0):
        """Cut the routine at every tool action and at every point that waits,
        from the step `start` on.

        Consecutive moves fly as one blended sequence; an action ends a segment
        because the arm has to be still for it, and so does a point with a
        dwell: waiting ON a point means reaching it and standing there, which
        a move blended into the next one never does. The point that waits is
        the LAST of its run, so its blend is the forced zero of every last
        item, and the wait itself is done after the run (_dwell)."""
        out, run = [], []
        for i in range(start, len(steps)):
            s = steps[i]
            if s.kind != RoutineStep.KIND_MOVE:
                if run:
                    out.append(("move", run))
                    run = []
                out.append(("tool" if s.kind == RoutineStep.KIND_TOOL else "logic", [i]))
            else:
                if s.stop_when and run:
                    out.append(("move", run))
                    run = []
                run.append(i)
                if s.point.dwell_time > 0.0 or "dwell_time" in s.names or s.stop_when:
                    out.append(("move", run))
                    run = []
        if run:
            out.append(("move", run))
        return out

    async def _run_once(self, handle, steps, resolved, speed, start=0):
        """Fly the routine once, from the step `start` on.

        A LAP STARTED PARTWAY APPROACHES WITH A FREE MOVE. A straight move or
        an arc is defined by the point before it, and the arm is not there: it
        is wherever the operator left it. So the first move of such a lap is
        flown as PTP to its own destination, and every move after it as the
        routine says. Flown as written, a straight line would run from wherever
        the arm stood, and an arc would bend through its auxiliary point on a
        circle the routine never asked for.

        A PROGRAM COUNTER WALKS THE STEPS, because a routine with logic jumps
        (a wait_until out of time goes into its on_timeout block, the end of
        the block jumps over it). Each step starts an action: a run of moves
        from there (_segment_at), a tool action or a logic step (_do_logic).
        The routine's variables start afresh with every lap.
        """
        def moves_before(i):
            return sum(1 for s in steps[:i] if s.kind == RoutineStep.KIND_MOVE)

        # The moves before `start` count as behind, so the index keeps
        # numbering the routine's points and not the lap's.
        done = moves_before(start)
        approach = start > 0
        # Every lap heads for its first point again, and so does a routine
        # started after another one: the index is the point being travelled
        # to, not the last one reached.
        self._pb_index = done
        self._publish_playback()
        if self._logic is not None:
            self._logic.reset()
        self._loop_again = None
        self._watch_edges = {}
        self._in_watch = 0
        pc = start
        while pc < len(steps) or self._watch_pending is not None:
            if self._pb_stop or handle.is_cancel_requested:
                return False, "stopped", done
            if self._watch_pending is not None:
                # A watch fired: its steps now, where the routine was cut.
                pc = self._enter_watch(pc)
                done = moves_before(pc)
                continue
            kind, idx = self._segment_at(steps, pc)

            # A pause asked for during a tool action, or at the very end of a
            # run, holds here, before the next one starts. One during a run
            # holds inside it (_do_segment).
            self._pb_paused.wait()

            if self._permitted("routine"):
                return False, "authority withdrawn mid-routine", done

            self._start_action(idx[0])
            if kind == "tool":
                ok, msg = await self._do_tool(steps[idx[0]])
                self._moves_and_waits += 1
                if not ok:
                    return False, msg, done
                pc = idx[0] + 1
                continue

            if kind == "logic":
                ok, msg, nxt = await self._do_logic(handle, steps, idx[0])
                if not ok:
                    return False, msg, done
                if nxt is None:
                    # `end`: the routine, not only the lap.
                    self._pb_ended = True
                    return True, "", done
                if nxt != idx[0] + 1:
                    done = moves_before(nxt)
                    self._pb_index = done
                    self._publish_playback()
                pc = nxt
                continue

            done = moves_before(idx[0])
            run_steps, run_resolved = steps, resolved
            computed = [i for i in idx if steps[i].names]
            if self._dynamic:
                try:
                    run_steps, run_resolved = await self._live_segment(steps, resolved, idx)
                except (LogicError, EvalError) as exc:
                    first = steps[(computed or idx)[0]]
                    self._logic_failure = (first.point.name or first.label, str(exc))
                    return False, str(exc), done
            guarded = steps[idx[0]].stop_when
            if guarded:
                self._guard = {"i": idx[0], "fired": None}
            ok, msg = await self._do_segment(run_steps, run_resolved, idx, speed, done,
                                             approach)
            guard, self._guard = self._guard, None
            cut, self._cut = self._cut, None
            self._moves_and_waits += 1
            if not ok:
                if computed and msg != "stopped" and not self._pb_stop:
                    # A computed point that cannot be planned fails the
                    # routine, as its own logic would.
                    first = steps[computed[0]]
                    self._logic_failure = (first.point.name or first.label,
                                           f"cannot be planned: {msg}")
                return False, msg, done
            approach = False
            if guarded:
                try:
                    await self._capture(steps[idx[0]], idx[0], guard)
                except (LogicError, EvalError) as exc:
                    self._logic_failure = (steps[idx[0]].point.name or steps[idx[0]].label,
                                           str(exc))
                    return False, str(exc), done
            if msg == "cut":
                # The move being travelled to is dropped: on with the step
                # after it. A guard ends its own move; a watch runs its steps
                # first (_enter_watch).
                pc = self._cut_at + 1
                if not (cut and cut[0] == "watch"):
                    self._cut_at = None
                done = moves_before(pc)
                self._pb_index = done
                self._publish_playback()
                continue
            done += len(idx)
            self._pb_index = done
            self._publish_playback()
            self._publish_routine_feedback(handle, steps, idx[-1], done)

            # The run ended on a point that waits (_segments): the wait is
            # part of the same action, after the arm has arrived.
            last = run_steps[idx[-1]].point
            if last.dwell_time > 0.0:
                self._log(EventLog.LEVEL_INFO,
                          f"waiting {last.dwell_time:g} s on '{last.name}'")
                if not self._dwell(handle, last.dwell_time):
                    return False, "stopped", done
            pc = idx[-1] + 1

        return True, "", done

    @staticmethod
    def _segment_at(steps, i):
        """The action that starts at step `i`, as _segments cuts them: a tool
        or a logic step alone, or the run of moves from `i` to the next step
        that is not a move or to the first point that waits."""
        s = steps[i]
        if s.kind == RoutineStep.KIND_TOOL:
            return "tool", [i]
        if s.kind != RoutineStep.KIND_MOVE:
            return "logic", [i]
        run = []
        for j in range(i, len(steps)):
            if steps[j].kind != RoutineStep.KIND_MOVE:
                break
            if j > i and steps[j].stop_when:
                break                # a guarded move: nothing blends into it
            run.append(j)
            if (steps[j].point.dwell_time > 0.0 or "dwell_time" in steps[j].names
                    or steps[j].stop_when):
                break
        return "move", run

    def _dwell(self, handle, seconds):
        """Stand on a point for its dwell_time. False if the routine was stopped.

        Time on hold does not count: a wait is for something to happen with
        the routine running -- a part settling, a machine beside the arm -- and
        a paused routine is not running. By the wall clock, like every other
        wait of a routine: a dwell is seconds for the operator, not of the
        simulation.
        """
        left = float(seconds)
        last = time.monotonic()
        while left > 0.0:
            if self._pb_stop or handle.is_cancel_requested:
                return False
            if self._watch_pending is not None:
                return True          # cut by a watch: its steps come next
            time.sleep(0.02)
            now = time.monotonic()
            if self._pb_paused.is_set():
                left -= now - last
            last = now
        return True

    async def _do_tool(self, step):
        """Send a tool step to tool_manager and wait for its answer; (ok, why).
        Called by the program counter for each tool step."""
        if not self._tool_client.wait_for_service(timeout_sec=3.0):
            return False, "tool_manager is not running"
        req = ToolCommand.Request()
        req.action = step.action
        req.value = step.value
        req.has_value = step.has_value
        req.wait_for_completion = step.wait_for_completion
        # Watched like a goal: an action that waits for the tool may take a
        # while, but if tool_manager dies halfway the answer never comes and
        # the routine would sit on this step for good.
        try:
            res = await self._await_server(self._tool_client.call_async(req),
                                           self._tool_client.service_is_ready,
                                           "tool_manager")
        except ServerLost as exc:
            return False, str(exc)
        if res is None:
            return False, "tool_manager did not answer"
        if not res.success:
            return False, res.message
        self._log(EventLog.LEVEL_INFO, f"tool: {res.message}")
        return True, ""
