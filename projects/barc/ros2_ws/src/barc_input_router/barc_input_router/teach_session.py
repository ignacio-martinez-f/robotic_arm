# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The teaching session on routine_manager's draft.

A session works on a draft that routine_manager keeps (TeachState.msg):
it is opened and closed on purpose, and what is taught goes into the
draft, after the cursor. The door decides WHETHER -- the mode, the
stop -- and routine_manager does it to the draft.

READS
  self._cli, self._state, self._teach.
WRITES
  (none)
CALLS
  self._act_goto (goals.py), self._act_tool (tool.py), self._call (door.py),
  self._log (the node).
"""

from barc_interfaces.msg import EventLog, RoutineStep, SystemState
from barc_interfaces.srv import SetMode, TeachCommand

from .arguments import _tool_request


class TeachSessionMixin:
    """The teaching session: open, close, edit the draft, rehearse it."""

    # ---- Teaching: the session ----
    def _teach_call(self, operation, then=None, **fields):
        """One TeachCommand, not awaited; `then(res)` runs if it succeeded.

        A refusal goes to the log from here. A success is logged by
        routine_manager, with what it did.
        """
        cli = self._cli["teach"]
        if not cli.service_is_ready():
            return False, "routine_manager is not answering"
        req = TeachCommand.Request()
        req.operation = operation
        for key, value in fields.items():
            setattr(req, key, value)

        def done(fut):
            res = fut.result()
            if res is None:
                self._log(EventLog.LEVEL_WARN, "teach: no answer")
            elif not res.success:
                self._log(EventLog.LEVEL_WARN, f"teaching refused: {res.message}")
            elif then is not None:
                then(res)

        cli.call_async(req).add_done_callback(done)
        return True, ""

    def _set_mode(self, mode):
        """Ask mode_manager for `mode`, not awaited. Called when a session opens or closes."""
        req = SetMode.Request()
        req.mode = mode
        self._call("set_mode", req)

    def _teaching(self):
        """None if the arm can be taught right now, else why not."""
        st = self._state
        if st is None:
            return "no system state yet"
        if st.estop_latched:
            return "the stop is latched: rearm first"
        if st.base_mode != SystemState.MODE_TEACH:
            return "the system is not in TEACH: start or resume the teaching session"
        return None

    def _act_teach_start(self, source, argument=""):
        """Open a teaching session: `teach_start`, or `teach_start routine`.

        Empty starts a new routine; a name starts on a COPY of that routine of
        the library, and a path to a .yaml file on a copy of that file,
        wherever it is. The original stays as it is until the session is
        finished. The routine's name is asked for at the end, not here.
        """
        return self._teach_call(
            TeachCommand.Request.OP_START, name=argument.strip(),
            then=lambda res: self._set_mode(SystemState.MODE_TEACH))

    def _act_teach_resume(self, source, argument=""):
        """Go on with the session: after a stop, or over a draft left on disk."""
        return self._teach_call(
            TeachCommand.Request.OP_RESUME,
            then=lambda res: self._set_mode(SystemState.MODE_TEACH))

    def _act_teach_finish(self, source, argument=""):
        """Close the session and keep the routine:
        `teach_finish name[|folder[|overwrite[|description]]]`.

        The folder is the library's unless one is given. A routine already there
        is replaced only with `overwrite`, or if it is the one the session
        started from. The description is what the routine is for.
        """
        parts = [p.strip() for p in argument.split("|", 3)]
        if not parts[0]:
            return False, "the routine name is missing"
        return self._teach_call(
            TeachCommand.Request.OP_FINISH, name=parts[0],
            folder=parts[1] if len(parts) > 1 else "",
            overwrite=len(parts) > 2 and parts[2].lower() in ("overwrite", "1", "true", "yes"),
            description=parts[3] if len(parts) > 3 else "",
            then=lambda res: self._set_mode(SystemState.MODE_IDLE))

    def _act_teach_discard(self, source, argument=""):
        """Close the session and throw the draft away, whole."""
        return self._teach_call(
            TeachCommand.Request.OP_DISCARD,
            then=lambda res: self._set_mode(SystemState.MODE_IDLE))

    def _act_teach_save(self, source, argument=""):
        """Save where the arm is as a new point, after the cursor."""
        why = self._teaching()
        if why:
            return False, why
        return self._teach_call(TeachCommand.Request.OP_SAVE_POINT, name=argument.strip())

    def _act_teach_reteach(self, source, argument=""):
        """Put where the arm is into the point under the cursor."""
        why = self._teaching()
        if why:
            return False, why
        return self._teach_call(TeachCommand.Request.OP_RETEACH)

    def _act_teach_delete(self, source, argument=""):
        """Delete the step under the cursor."""
        return self._teach_call(TeachCommand.Request.OP_DELETE)

    def _act_teach_move(self, source, argument=""):
        """Move the step under the cursor one place: `teach_move up` or `down`."""
        way = argument.strip().lower()
        if way not in ("up", "down"):
            return False, "use up or down"
        return self._teach_call(TeachCommand.Request.OP_MOVE,
                                index=-1 if way == "up" else 1)

    def _act_teach_cursor(self, source, argument=""):
        """Put the cursor on a step: `teach_cursor 3`, counted from 1."""
        raw = argument.strip()
        if not raw.isdigit() or int(raw) < 1:
            return False, "use the number of the step, from 1"
        return self._teach_call(TeachCommand.Request.OP_CURSOR, index=int(raw) - 1)

    def _act_teach_cursor_next(self, source, argument=""):
        """Move the cursor to the next step."""
        return self._teach_call(TeachCommand.Request.OP_CURSOR, index=1, relative=True)

    def _act_teach_cursor_prev(self, source, argument=""):
        """Move the cursor to the previous step."""
        return self._teach_call(TeachCommand.Request.OP_CURSOR, index=-1, relative=True)

    def _act_teach_update(self, source, argument=""):
        """Set what the point under the cursor is:
        `teach_update motion=LIN;speed=0.5;dwell=1;blend=5;name=base;desc=over the tray`.

        Every part is optional and what is left out stays as it is. `motion`
        is the kind of movement to the point: PTP or LIN. CIRC is passed on
        to the routine manager, which refuses it while teaching. `speed` is
        0..1 (0: the routine's own), `dwell` in seconds, `blend` in mm, and
        `desc` goes last: it takes the rest of the line, semicolons and all.
        """
        t = self._teach
        if t is None or not t.active:
            return False, "no teaching session is open"
        if not (0 <= t.cursor < len(t.steps)) or t.steps[t.cursor].kind != RoutineStep.KIND_MOVE:
            return False, "the cursor is not on a point"
        # From what the point is now: what the argument does not name is kept.
        cur = t.steps[t.cursor]
        step = RoutineStep()
        step.kind = RoutineStep.KIND_MOVE
        step.motion_type = cur.motion_type
        step.blend_radius = cur.blend_radius
        step.point.name = cur.point.name
        step.point.description = cur.point.description
        step.point.velocity_scaling = cur.point.velocity_scaling
        step.point.dwell_time = cur.point.dwell_time
        rest = argument
        while rest:
            key, sep, value = rest.partition("=")
            key = key.strip().lower()
            if not sep:
                return False, f"'{rest}' is not key=value"
            if key == "desc":
                step.point.description = value.strip()
                break
            value, _, rest = value.partition(";")
            value = value.strip()
            try:
                if key == "motion":
                    kinds = {"PTP": RoutineStep.MOTION_PTP, "LIN": RoutineStep.MOTION_LIN,
                             "CIRC": RoutineStep.MOTION_CIRC}
                    if value.upper() not in kinds:
                        return False, f"'{value}' is not a motion; use PTP or LIN"
                    step.motion_type = kinds[value.upper()]
                elif key == "name":
                    step.point.name = value
                elif key == "speed":
                    step.point.velocity_scaling = float(value)
                elif key == "dwell":
                    step.point.dwell_time = float(value)
                elif key == "blend":
                    step.blend_radius = float(value) / 1000.0
                else:
                    return False, (f"'{key}' is not something a point has; use motion, "
                                   "speed, dwell, blend, name or desc")
            except ValueError:
                return False, f"'{value}' is not a number, for {key}"
        return self._teach_call(TeachCommand.Request.OP_UPDATE, step=step)

    def _act_teach_blend(self, source, argument=""):
        """Join points into one movement, or split them: `teach_blend 2:5:30`.

        The steps from the first to the last, counted from 1, and how round
        the corners in between are: the blend radius as a PERCENTAGE of the
        way to the nearer neighbouring point. The value is passed on as it is
        and routine_manager clamps it at RoutineStep.BLEND_MAX_PERCENT (45).
        The arm reaches the first and the last exactly and passes the ones in
        between without stopping. 0 splits the range: every point of it is
        reached exactly again.

        A percentage and not millimetres, on purpose: whether a radius in mm
        fits depends on how far apart the points are, which nobody teaching
        has in front of them, and one too wide is not flown as asked. A
        percentage always fits.
        """
        parts = argument.split(":")
        try:
            first, last = int(parts[0]), int(parts[1])
            percent = float(parts[2].strip().rstrip("%"))
        except (IndexError, ValueError):
            return False, "use first:last:percent, the steps counted from 1"
        return self._teach_call(TeachCommand.Request.OP_BLEND, index=first - 1,
                                last=last - 1, blend_percent=percent)

    def _teach_step(self, step_by):
        """Rehearse: put the cursor one step on or back, round the ends, and
        DO that step.

        Forwards is what the routine will do: go to the point, or work the tool
        as that step says. Backwards goes to the point; a tool step is only
        walked past -- what undoes "close" is for the operator to say, not for
        this to guess.
        """
        why = self._teaching()
        if why:
            return False, why
        t = self._teach
        if t is None or not t.active or not t.steps:
            return False, "the draft is empty"
        # ROUND THE ENDS: after the last step comes the first. A routine meant
        # to run in a loop is rehearsed across the join too -- the move from
        # its last point back to its first is as much a part of it.
        target = (t.cursor + step_by) % len(t.steps)
        step = t.steps[target]

        def do(res):
            if step.kind == RoutineStep.KIND_MOVE:
                ok, said = self._act_goto("teach", f"_draft/{step.point.name}")
                if not ok:
                    self._log(EventLog.LEVEL_WARN, f"goto refused: {said}")
            elif step_by > 0:
                self._act_tool("teach", step.action + (f":{step.value:g}" if step.has_value
                                                        else ""))

        return self._teach_call(TeachCommand.Request.OP_CURSOR, index=target, then=do)

    def _act_teach_step_next(self, source, argument=""):
        """Rehearse the next step: move the cursor on and do what that step does."""
        return self._teach_step(+1)

    def _act_teach_step_prev(self, source, argument=""):
        """Rehearse backwards: move the cursor back and go to that point."""
        return self._teach_step(-1)

    def _act_teach_goto(self, source, argument=""):
        """Send the arm to the point under the cursor, to check what was taught."""
        t = self._teach
        if t is None or not t.active:
            return False, "no teaching session is open"
        if not (0 <= t.cursor < len(t.steps)):
            return False, "the draft is empty"
        step = t.steps[t.cursor]
        if step.kind != RoutineStep.KIND_MOVE or not step.point.name:
            return False, "the cursor is on a tool step: there is nowhere to go"
        # The draft is served by routine_manager under this name, like a routine.
        return self._act_goto(source, f"_draft/{step.point.name}")

    def _act_teach_tool(self, source, argument=""):
        """Work the tool AND write the step: `teach_tool`, or `teach_tool close`.

        What an operator teaching does is what the routine will do: the jaws
        close here, and the routine closes them there. The step is written only
        if the tool did it, and with the action that actually ran -- with no
        name, the one tool_manager chose.
        """
        why = self._teaching()
        if why:
            return False, why
        t = self._teach
        if t is None or not t.active:
            return False, "no teaching session is open"
        cli = self._cli["tool"]
        if not cli.service_is_ready():
            return False, "tool is not answering"
        req, why = _tool_request(argument)
        if req is None:
            return False, why

        def done(fut):
            res = fut.result()
            if res is None:
                self._log(EventLog.LEVEL_WARN, "tool: no answer")
            elif res.success:
                # The step says what ran: the action, and the value it ran
                # with (the one given, or its default).
                self._teach_call(TeachCommand.Request.OP_TOOL_STEP,
                                 action=res.action or req.action,
                                 value=float(res.value), has_value=bool(res.has_value))

        cli.call_async(req).add_done_callback(done)
        return True, ""
