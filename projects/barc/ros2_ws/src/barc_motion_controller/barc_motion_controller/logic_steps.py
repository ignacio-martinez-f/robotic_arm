# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A routine's logic: signals, variables, logic steps, watches and guards.

The pure state machine is logic.py and the topics are signals.py; this is
the part that touches the node: starting both, running a logic step with
the arm still, checking guards and watches on every signal message and
every LOGIC_TICK, capturing where a guarded move ended, and /routine_values.

A partial class of MotionController (motion_controller_node.py): no
constructor of its own; the node's __init__ creates every attribute.

READS  _alarm_client _base _capture_pub _cb _executing _joint_names _log
       _pb_index _pb_routine _pb_waiting _speed _tick_lock _values_pub
WRITES _cut _cut_at _guard _in_watch _logic _logic_failure _logic_timer
       _loop_again _moves_and_waits _paused_by _pb_paused _pb_stop _resume_was
       _signals _values_name _values_timer _waiting_before _watch_decls
       _watch_edges _watch_pending
CALLS  _current_positions _do_segment _dwell _fk_pose _interrupt _joints_at
       _permitted _resolve_steps _set_waiting _srv_playback _tcp_pose
"""

import copy
import math
import time

import numpy as np

from rclpy.duration import Duration as RclDuration

from barc_utils.rotations import matrix_to_rpy, quat_to_matrix, quat_to_rpy, rpy_to_matrix
from barc_interfaces.msg import RoutineValue, RoutineValues
from barc_interfaces.msg import (EventLog, RoutineCapture, RoutineStep, SystemState, WatchDecl,
                                 Waypoint)
from barc_interfaces.srv import RaiseAlarm, SetPlayback
from barc_routine_logic.expr import EvalError

from barc_motion_controller.logic import Logic, LogicError
from barc_routine_logic.show import show
from barc_motion_controller.signals import SignalManager


# How often a routine's watches and guarded move are checked besides on every
# message of its signals (conditions on tcp, time() or variables have none).
LOGIC_TICK = 0.02

# How often /routine_values goes out while a routine with logic runs [s]:
# enough to watch a pedal, not a scope.
VALUES_PERIOD = 0.2


def routine_values(routine, signals, variables):
    """The RoutineValues message: `signals` from SignalManager.snapshot(),
    `variables` the routine's (Logic.vars), in their declared order."""
    msg = RoutineValues(routine=routine)
    for name, is_pub, value in signals:
        text, known = show(value)
        msg.values.append(RoutineValue(
            kind=RoutineValue.KIND_OUT if is_pub else RoutineValue.KIND_IN,
            name=name, text=text, known=known))
    for name, value in variables.items():
        text, known = show(value)
        msg.values.append(RoutineValue(kind=RoutineValue.KIND_VARIABLE, name=name,
                                       text=text, known=known))
    return msg


class LogicStepsMixin:
    """A routine's logic: signals, variables, logic steps, watches and guards."""

    # ---- Routine logic ----

    def _start_logic(self, name, steps, loaded):
        """Subscribe and publish the routine's signals and parse its logic;
        '' when it can start, or why not. A routine with neither has nothing
        to start."""
        if not (loaded.signal_decls or loaded.variable_decls or loaded.watch_decls
                or any(s.kind == RoutineStep.KIND_LOGIC or s.names or s.stop_when
                       for s in steps)):
            return ""
        manager = SignalManager(self, loaded.signal_decls, self._joint_names, self._cb,
                                on_message=self._logic_tick)
        problems, notes = manager.check()
        logic = Logic(steps, loaded.signal_decls, loaded.variable_decls, manager, self._tcp_now,
                      watches=loaded.watch_decls)
        problems += logic.problems
        if problems:
            return "routine cannot run: " + "; ".join(problems)
        manager.start()
        for note in notes:
            self._log(EventLog.LEVEL_WARN, note)
        n_sub = sum(1 for d in loaded.signal_decls if d.direction == d.DIR_SUB)
        if loaded.signal_decls:
            self._log(EventLog.LEVEL_INFO,
                      f"routine '{name}' reads {n_sub} signal(s) and writes "
                      f"{len(loaded.signal_decls) - n_sub}")
        logic.start_clock()
        self._watch_decls = list(loaded.watch_decls)
        self._signals, self._logic = manager, logic
        self._values_name = name
        self._values_timer = self.create_timer(VALUES_PERIOD, self._publish_values,
                                               callback_group=self._cb)
        self._publish_values()
        if self._watch_decls or any(s.stop_when for s in steps):
            # Besides every message: conditions on tcp, time() or the
            # variables change without one.
            self._logic_timer = self.create_timer(LOGIC_TICK, self._logic_tick,
                                                  callback_group=self._cb)
        return ""

    def _tcp_now(self):
        """Where the arm is now, as a routine's pose: the TCP in the base
        frame (TF), roll/pitch/yaw in degrees, the joints in radians."""
        pose = self._tcp_pose()
        joints = self._current_positions()
        if pose is None or joints is None:
            return None
        roll, pitch, yaw = (math.degrees(a) for a in quat_to_rpy(pose.orientation))
        out = {"x": pose.position.x, "y": pose.position.y, "z": pose.position.z,
               "roll": roll, "pitch": pitch, "yaw": yaw,
               "stamp": self.get_clock().now().nanoseconds / 1e9, "hit": None}
        for n, q in enumerate(joints[:6]):
            out[f"j{n + 1}"] = float(q)
        return out

    def _raise_routine_alarm(self, detail):
        """The routine failed: halt, power kept, with the reason."""
        self._log(EventLog.LEVEL_ERROR, detail)
        if not self._alarm_client.service_is_ready():
            self._log(EventLog.LEVEL_ERROR,
                      "mode_manager is not answering: the routine's failure raised no alarm")
            return
        req = RaiseAlarm.Request()
        req.cause = SystemState.ALARM_ROUTINE_FAILED
        req.severity = SystemState.SEVERITY_HALT
        req.detail = detail
        self._alarm_client.call_async(req)

    async def _do_logic(self, handle, steps, i):
        """Run the logic step `i`: (ok, why, the next step, or None for
        `end`). With the arm still, between motions, like a tool step.
        A failure of the routine's own logic is kept in _logic_failure, and
        _execute_routine raises the alarm for it."""
        s = steps[i]
        R = RoutineStep
        nxt = i + 1
        try:
            if s.op == R.OP_WAIT:
                seconds = self._logic.seconds(i, "wait")
                self._set_waiting(f"{seconds:g} s")
                self._moves_and_waits += 1
                if not self._dwell(handle, seconds):
                    return False, "stopped", None
                if self._watch_pending is not None:
                    self._cut_at = i
            elif s.op == R.OP_WAIT_UNTIL:
                return self._wait_until(handle, s, i)
            elif s.op == R.OP_SET:
                self._logic.do_set(i)
            elif s.op == R.OP_PUBLISH:
                self._logic.do_publish(i)
            elif s.op == R.OP_READ_POSE:
                self._logic.do_read_pose(i)
            elif s.op == R.OP_END:
                self._log(EventLog.LEVEL_INFO,
                          f"routine '{self._pb_routine}' ends at '{s.label or i + 1}'")
                return True, "", None
            elif s.op == R.OP_FAIL:
                raise LogicError(s.text or "fail")
            elif s.op == R.OP_JUMP:
                nxt = s.jump_to
                if (0 <= nxt < i and steps[nxt].kind == R.KIND_LOGIC
                        and steps[nxt].op == R.OP_LOOP):
                    # Back to the head of its loop: the next pass, counted.
                    self._loop_again = nxt
            elif s.op == R.OP_BRANCH:
                ok, _ = self._logic.condition(i)
                if not ok:
                    nxt = s.jump_to
            elif s.op == R.OP_LOOP:
                again = self._loop_again == i
                self._loop_again = None
                what, n = self._logic.loop(i, again, self._moves_and_waits)
                if what == "in":
                    if n > 0.0:
                        time.sleep(n)
                else:
                    if what == "max":
                        # Not a failure: what keeps the condition true may be
                        # the cell, not the routine.
                        self._log(EventLog.LEVEL_INFO,
                                  f"'{s.label}': {n} pass(es), its max_passes: the loop "
                                  "ends and the routine goes on")
                    nxt = s.jump_to
            elif s.op == R.OP_CALL:
                nxt = self._logic.do_call(i)
            elif s.op == R.OP_RETURN:
                nxt = self._logic.do_return(i)
                if self._logic.left_watch:
                    self._in_watch = max(0, self._in_watch - 1)
            elif s.op == R.OP_PAUSE:
                # As the Pause button: held at the top of the next step.
                self._log(EventLog.LEVEL_INFO, "the routine pauses itself: Play resumes")
                self._srv_playback(SetPlayback.Request(command=SetPlayback.Request.CMD_PAUSE),
                                   SetPlayback.Response())
            elif s.op == R.OP_MOVE_BY:
                return await self._move_by(handle, s, i)
            else:
                raise LogicError("this step cannot run")
        except (LogicError, EvalError) as exc:
            self._logic_failure = (s.label or f"step {i + 1}", str(exc))
            return False, str(exc), None
        finally:
            self._set_waiting("")
        return True, "", nxt

    def _wait_until(self, handle, s, i):
        """Hold still until the step's condition is true; (ok, why, next).

        Checked every 20 ms. Time on hold does not count toward the timeout,
        as in a dwell: a paused routine is not waiting. Out of time, it goes
        into the on_timeout block, or fails with no block. The signals that
        were unknown while it waited are said once each: a wait that never ends
        because a topic is silent should say so, not look like a wait for a
        value."""
        self._set_waiting(s.condition)
        seconds = self._logic.seconds(i, "timeout") if s.has_timeout else 0.0
        left = seconds if s.has_timeout else None
        last = time.monotonic()
        said = set()
        while True:
            if self._pb_stop or handle.is_cancel_requested:
                return False, "stopped", None
            if self._permitted("routine"):
                return False, "authority withdrawn mid-routine", None
            if self._watch_pending is not None:
                self._cut_at = i     # cut by a watch: its steps come next
                return True, "", i + 1
            if self._pb_paused.is_set():
                try:
                    ok, unknown = self._logic.condition(i)
                except EvalError as exc:
                    raise LogicError(str(exc)) from None
                if ok:
                    self._moves_and_waits += 1
                    return True, "", i + 1
                new = unknown - said
                if new:
                    self._log(EventLog.LEVEL_INFO,
                              f"waiting for '{s.condition}': {', '.join(sorted(new))} "
                              "unknown (no message yet, or stale)")
                    said |= new
            time.sleep(0.02)
            now = time.monotonic()
            if left is not None and self._pb_paused.is_set():
                left -= now - last
                if left <= 0.0:
                    if s.jump_to >= 0:
                        self._log(EventLog.LEVEL_INFO,
                                  f"'{s.condition}' did not come in {seconds:g} s: on_timeout")
                        self._moves_and_waits += 1
                        return True, "", s.jump_to
                    raise LogicError(f"waited {seconds:g} s for '{s.condition}'")
            last = now

    async def _move_by(self, handle, s, i):
        """A move_by: from where the TCP is now, by the amounts of the step,
        along the base's axes or the tool's; a segment of its own. (ok, why,
        next). One that cannot be reached or planned fails the routine."""
        d = self._logic.move_by(i)
        pose = self._tcp_pose()
        if pose is None:
            raise LogicError("where the arm is cannot be read (no TF)")
        here = np.array([pose.position.x, pose.position.y, pose.position.z])
        rot = quat_to_matrix(pose.orientation)
        step = np.array([d.get("x", 0.0), d.get("y", 0.0), d.get("z", 0.0)])
        turn = rpy_to_matrix(*(math.radians(d.get(k, 0.0)) for k in ("roll", "pitch", "yaw")))
        if s.text == "tool":
            pos, new_rot = here + rot @ step, rot @ turn
        else:
            pos, new_rot = here + step, turn @ rot
        m = RoutineStep()
        m.kind = RoutineStep.KIND_MOVE
        m.motion_type = s.motion_type
        w = m.point
        w.name = s.label or f"step {i + 1}"
        w.target_kind = Waypoint.TARGET_POSE
        w.coordinates = Waypoint.COORD_CARTESIAN
        w.has_position = w.has_orientation = True
        w.position.x, w.position.y, w.position.z = (float(v) for v in pos)
        w.orientation_rpy.x, w.orientation_rpy.y, w.orientation_rpy.z = (
            float(v) for v in matrix_to_rpy(new_rot))
        w.velocity_scaling = d.get("velocity_scaling", 0.0)
        w.acceleration_scaling = d.get("acceleration_scaling", 0.0)
        resolved, bad = await self._resolve_steps([m])
        if bad:
            raise LogicError(bad[0].split(": ", 1)[-1])
        self._moves_and_waits += 1
        if s.stop_when:
            self._guard = {"i": i, "fired": None}
        ok, msg = await self._do_segment([m], resolved, [0], self._speed, self._pb_index)
        guard, self._guard = self._guard, None
        cut, self._cut = self._cut, None
        if not ok:
            if msg == "stopped" or self._pb_stop:
                return False, msg, None
            raise LogicError(f"cannot be planned: {msg}")
        if s.stop_when:
            await self._capture(s, i, guard)
        self._cut_at = i if (msg == "cut" and cut and cut[0] == "watch") else None
        return True, "", i + 1

    def _logic_tick(self, arrived=None):
        """Check the guarded move in flight and the watches: on every message
        of a signal (`arrived`, its monotonic arrival) and every LOGIC_TICK.
        From callbacks: it only marks and interrupts; the routine's coroutine
        does the rest."""
        lg = self._logic
        if lg is None or self._pb_stop:
            return
        t = time.monotonic() if arrived is None else arrived
        with self._tick_lock:
            g = self._guard
            if g is not None and g["fired"] is None and lg.guard(g["i"]):
                g["fired"] = (t, self._joints_at(t))
                self._cut = ("guard", g["i"])
                if self._executing:
                    self._interrupt()
            for k in range(lg.watch_count):
                now = lg.watch_when(k)
                was = self._watch_edges.get(k, False)
                self._watch_edges[k] = now
                if now and not was:
                    self._fire_watch(k)
            if self._pb_paused.is_set():
                if self._paused_by is not None:
                    self._watch_unpaused()
            elif self._paused_by is not None:
                now = lg.watch_resume(self._paused_by)
                if now and not self._resume_was:
                    self._log(EventLog.LEVEL_INFO,
                              f"watch: '{self._watch_decls[self._paused_by].resume_when}', "
                              "the routine resumes")
                    self._watch_unpaused()
                    self._srv_playback(
                        SetPlayback.Request(command=SetPlayback.Request.CMD_PLAY),
                        SetPlayback.Response())
                self._resume_was = now

    def _publish_values(self):
        """/routine_values: the signals and the variables, as they are now."""
        manager, logic = self._signals, self._logic
        if manager is None or logic is None:
            return
        self._values_pub.publish(routine_values(self._values_name, manager.snapshot(),
                                                logic.vars))

    def _fire_watch(self, k):
        """A watch's condition turned true: pause, stop, or cut for its steps."""
        w = self._watch_decls[k]
        if w.action == WatchDecl.ACTION_STOP:
            self._log(EventLog.LEVEL_WARN, f"watch '{w.when}': the routine stops")
            self._pb_stop = True
            self._pb_paused.set()
            self._interrupt()
        elif w.action == WatchDecl.ACTION_PAUSE:
            if not self._pb_paused.is_set():
                return
            self._log(EventLog.LEVEL_INFO, f"watch '{w.when}': the routine pauses"
                      + (f" until '{w.resume_when}'" if w.resume_when else ""))
            self._srv_playback(SetPlayback.Request(command=SetPlayback.Request.CMD_PAUSE),
                               SetPlayback.Response())
            self._paused_by = k
            self._resume_was = self._logic.watch_resume(k) if self._logic else False
            # What it waits for, on /playback_state, as a wait_until's is.
            self._waiting_before = self._pb_waiting
            if w.resume_when:
                self._set_waiting(w.resume_when)
        else:
            # A watch's steps are not cut by another watch's: one at a time.
            if self._in_watch or self._watch_pending is not None:
                return
            self._log(EventLog.LEVEL_INFO, f"watch '{w.when}': its steps")
            self._watch_pending = k
            self._cut = ("watch", k)
            if self._executing:
                self._interrupt()

    def _watch_unpaused(self):
        """A watch's pause is over (its resume_when, or Play by hand)."""
        self._paused_by = None
        self._set_waiting(self._waiting_before)
        self._waiting_before = ""

    def _enter_watch(self, pc):
        """Run the steps of the watch that fired; where they go back to: the
        step after the one cut (its target is dropped), or the one cut itself
        with `then: resume`. The step to go on at."""
        k, self._watch_pending = self._watch_pending, None
        self._cut = None
        w = self._watch_decls[k]
        back = self._cut_at if (w.resume and self._cut_at is not None) else pc
        self._cut_at = None
        self._logic.enter_watch(back)
        self._in_watch += 1
        return w.entry

    async def _capture(self, s, i, guard):
        """The end of a guarded move: said in the log, and with `capture`,
        where the arm was when it fired (or arrived) into the variable and on
        /routine_capture."""
        name = s.point.name or s.label or f"step {i + 1}"
        fired = guard is not None and guard["fired"] is not None
        self._log(EventLog.LEVEL_INFO,
                  f"'{name}': stop_when '{s.stop_when}' "
                  + ("fired" if fired else "did not fire, the point was reached"))
        if not s.capture:
            return
        if fired:
            t, joints = guard["fired"]
        else:
            t, joints = time.monotonic(), self._current_positions()
        if joints is None:
            raise LogicError("where the arm was cannot be read (no joint states)")
        pose = await self._fk_pose(joints)
        if pose is None:
            raise LogicError("no answer from /compute_fk for the capture")
        stamp = self.get_clock().now() - RclDuration(seconds=max(0.0, time.monotonic() - t))
        roll, pitch, yaw = (math.degrees(a) for a in quat_to_rpy(pose.orientation))
        value = {"x": pose.position.x, "y": pose.position.y, "z": pose.position.z,
                 "roll": roll, "pitch": pitch, "yaw": yaw,
                 "stamp": stamp.nanoseconds / 1e9, "hit": fired}
        for n, q in enumerate(joints[:6]):
            value[f"j{n + 1}"] = float(q)
        self._logic.set_pose(s.capture, value)
        msg = RoutineCapture()
        msg.routine, msg.name, msg.hit = self._pb_routine, s.capture, fired
        msg.pose.header.frame_id = self._base
        msg.pose.header.stamp = stamp.to_msg()
        msg.pose.pose = pose
        msg.joint_names = list(self._joint_names)
        msg.joints = [float(q) for q in joints]
        self._capture_pub.publish(msg)

    async def _live_segment(self, steps, resolved, idx):
        """The run `idx` worked out now: its computed points with their
        expressions' values, and every point resolved from where the arm is.
        (steps, resolved) for _do_segment; LogicError if one cannot be."""
        live = list(steps)
        for i in idx:
            if steps[i].names:
                live[i] = self._computed_step(steps[i], i)
        res, bad = await self._resolve_steps([live[i] for i in idx])
        if bad:
            raise LogicError("; ".join(bad))
        out = dict(resolved)
        for n, i in enumerate(idx):
            out[i] = res[n]
        return live, out

    def _computed_step(self, s, i):
        """A copy of the computed point `i` with its numbers worked out."""
        vals = self._logic.point(i)
        m = copy.deepcopy(s)
        # Worked out: a point of numbers now, which _resolve_steps resolves.
        m.names, m.exprs = [], []
        w = m.point
        for name, v in vals.items():
            if name == "at":
                if any(v.get(k) is None for k in ("x", "y", "z", "roll", "pitch", "yaw")):
                    raise LogicError("its pose has no position or orientation")
                w.position.x, w.position.y, w.position.z = v["x"], v["y"], v["z"]
                w.orientation_rpy.x, w.orientation_rpy.y, w.orientation_rpy.z = (
                    math.radians(v[k]) for k in ("roll", "pitch", "yaw"))
                w.has_position = w.has_orientation = True
                w.work_frame = ""
                continue
            if not math.isfinite(v):
                raise LogicError(f"'{name}' came out {v}")
            group, _, key = name.partition(".")
            if group == "position":
                setattr(w.position, key, float(v))
            elif group == "orientation_rpy":
                setattr(w.orientation_rpy, {"roll": "x", "pitch": "y", "yaw": "z"}[key],
                        math.radians(v))
            elif group == "aux_position":
                setattr(m.aux_position, key, float(v))
            elif name in ("velocity_scaling", "acceleration_scaling"):
                if not 0.0 < v <= 1.0:
                    raise LogicError(f"'{name}' came out {v:g}: it goes above 0 up to 1")
                setattr(w, name, float(v))
            elif name in ("dwell_time", "blend_radius", "blend_percent"):
                if v < 0.0:
                    raise LogicError(f"'{name}' came out {v:g}: it goes from 0 up")
                setattr(w if name == "dwell_time" else m, name, float(v))
            else:
                raise LogicError(f"'{name}' is not a number of a point")
        return m
