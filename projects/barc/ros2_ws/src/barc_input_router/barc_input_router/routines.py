# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Teaching from the pad and running stored routines.

The TEACH toggle, the numbered points a pad saves, and the actions
that run, edit, play, pause and stop a stored routine.

READS
  self._cli, self._routine_cli, self._state.
WRITES
  self._point_n, self._seed_token, self._teach_routine.
CALLS
  self._call (door.py), self._log (the node), self._motion_refused (door.py).
"""

from barc_interfaces.action import ExecuteRoutine
from barc_interfaces.msg import EventLog, SystemState
from barc_interfaces.srv import (EditRoutine, ListRoutines, SaveWaypoint, SetLibraryPath,
                                 SetMode, SetPlayback)


class RoutinesMixin:
    """Teaching from the pad, and running and editing stored routines."""

    # ---- Teaching from the pad ----
    def _act_teach_toggle(self, source, argument=""):
        """TEACH_TOGGLE [routine]: enter TEACH, or leave it back to IDLE.

        An argument names the routine the pad teaches into. Entering seeds the
        point counter from that routine.
        """
        st = self._state
        if st is None:
            return False, "no system state yet"
        if argument:
            self._teach_routine = argument
        entering = st.base_mode != SystemState.MODE_TEACH
        req = SetMode.Request()
        req.mode = SystemState.MODE_TEACH if entering else SystemState.MODE_IDLE
        ok, why = self._call("set_mode", req)
        if ok and entering:
            # Back to zero BEFORE seeding, so every session starts counting
            # afresh from the routine itself: a counter left where the last
            # session ended would number the points of a brand-new routine p13,
            # p14, p15.
            self._point_n = 0
            self._seed_point_counter()
        return ok, why

    def _seed_point_counter(self):
        """Continue numbering where the routine left off.

        Without this a second teaching session starts at p1 again and silently
        REPLACES the points of the first: routine_manager matches points by name,
        which is what makes re-teaching a single point work at all.
        """
        cli = self._cli["list"]
        if not cli.service_is_ready():
            return
        self._seed_token += 1
        token = self._seed_token
        req = ListRoutines.Request()
        req.name_filter = self._teach_routine

        def done(fut):
            res = fut.result()
            if res is None or not res.success:
                return
            # Two conditions, each guarding against a different failure:
            #
            #   token   a later session has already asked for another seed,
            #           and this answer belongs to the earlier one: it arrives
            #           late and is wrong.
            #   != 0    somebody saved a point while the query was travelling.
            #           Seeding then winds the counter back and the next point
            #           REPLACES the one just saved: three points saved, a
            #           routine of two.
            if token != self._seed_token or self._point_n != 0:
                return
            self._point_n = next((r.point_count for r in res.routines
                                  if r.name == self._teach_routine), 0)

        cli.call_async(req).add_done_callback(done)

    def _act_save_point(self, source, argument=""):
        """SAVE_POINT [routine[:point]]: save where the arm is, only in TEACH.

        With no point name it appends the next numbered one (p1, p2, ...); with
        one it re-teaches that point. Called by the pad's save button.
        """
        st = self._state
        if st is None or st.base_mode != SystemState.MODE_TEACH:
            return False, "points are only saved in TEACH"
        # `routine:point` re-teaches a point that already exists; only the routine
        # (or nothing) appends the next one. Correcting where a point is is
        # half of teaching, and it needs a way to name the point.
        routine, _, point = argument.partition(":")
        req = SaveWaypoint.Request()
        req.routine_name = routine or self._teach_routine
        if point:
            req.point_name = point
        else:
            self._point_n += 1
            req.point_name = f"p{self._point_n}"
        req.insert_index = 0xFFFFFFFF          # append
        ok, why = self._call("save", req)
        if ok:
            self._log(EventLog.LEVEL_INFO,
                      f"point {req.point_name} saved in '{req.routine_name}'")
        return ok, why

    # ---- Running stored routines ----
    def _act_run_routine(self, source, argument=""):
        """Start a stored routine: `routine[:loop[:from[:speed[:acceleration]]]]`.

        Speed and acceleration are scaling factors in (0, 1]; either left out
        or 0 falls back on the routine's own, then on motion_controller's.

        Distinct from `play`, which RESUMES one already loaded. Starting one has
        to be an action here like everything else, or the GUI would reach past
        this node to the action server: a second hand on the arm with nothing
        arbitrating between them, which is the one thing this node is for.
        """
        if not argument:
            return False, "the routine name is missing"
        why = self._motion_refused("routine")
        if why:
            return False, why
        if not self._routine_cli.server_is_ready():
            return False, "execute_routine is not answering"
        # Cyclic playback is a real mode of operation, not a debug switch: a
        # demonstration that stops after one pass is a different thing from a
        # cell running a task.
        parts = argument.split(":")
        goal = ExecuteRoutine.Goal()
        goal.routine_name = parts[0]
        if len(parts) > 1:
            goal.loop = parts[1].lower() in ("1", "true", "yes", "loop")
        if len(parts) > 2 and parts[2].isdigit():
            goal.start_index = int(parts[2])
        if len(parts) > 3:
            try:
                goal.velocity_scaling = float(parts[3])
            except ValueError:
                return False, f"'{parts[3]}' is not a speed"
        if len(parts) > 4:
            try:
                goal.acceleration_scaling = float(parts[4])
            except ValueError:
                return False, f"'{parts[4]}' is not an acceleration"
        self._routine_cli.send_goal_async(goal)
        if goal.loop:
            self._log(EventLog.LEVEL_INFO, f"routine '{goal.routine_name}' started, cycling")
        else:
            self._log(EventLog.LEVEL_INFO, f"routine '{goal.routine_name}' started")
        return True, f"routine '{goal.routine_name}'"

    def _act_routine_edit(self, source, argument=""):
        """Edit a stored routine: `operation:routine[:point[:extra]]`.

        One action for all the operations rather than one each, because they
        take the same three arguments in different combinations and a GUI
        builds the string from a form either way. Teaching without editing means
        a single bad point costs the whole routine.

        Examples:
            delete:pick:p3          delete a point
            move:pick:p3:0          move it to index 0
            rename:pick:p3:base     rename it
            clear:pick              keep the routine, drop its points
            delete_routine:pick       delete the routine
            rename_routine:pick:place rename the routine
            declare_tool:pick:ar4_gripper   declare which tool the routine was
                                      taught with (none: no tool)
        """
        ops = {
            "delete": EditRoutine.Request.OP_DELETE_POINT,
            "move": EditRoutine.Request.OP_MOVE_POINT,
            "rename": EditRoutine.Request.OP_RENAME_POINT,
            "clear": EditRoutine.Request.OP_CLEAR_ROUTINE,
            "delete_routine": EditRoutine.Request.OP_DELETE_ROUTINE,
            "rename_routine": EditRoutine.Request.OP_RENAME_ROUTINE,
            "declare_tool": EditRoutine.Request.OP_DECLARE_TOOL,
        }
        parts = argument.split(":")
        if len(parts) < 2 or parts[0] not in ops:
            return False, ("use operation:routine[:point[:extra]], with operation one of "
                           + ", ".join(sorted(ops)))
        req = EditRoutine.Request()
        req.operation = ops[parts[0]]
        req.routine_name = parts[1]
        req.point_name = parts[2] if len(parts) > 2 else ""
        extra = parts[3] if len(parts) > 3 else ""
        if req.operation == EditRoutine.Request.OP_MOVE_POINT:
            if not extra.isdigit():
                return False, "move needs the target index"
            req.new_index = int(extra)
        elif req.operation == EditRoutine.Request.OP_DECLARE_TOOL:
            # declare_tool:routine:tool -- no point in between.
            req.point_name, req.new_name = "", parts[2] if len(parts) > 2 else ""
        else:
            req.new_name = extra
        return self._call("edit", req)

    def _act_set_library(self, source, argument=""):
        """Point routine_manager at a different routine library."""
        if not argument:
            return False, "the library path is missing"
        req = SetLibraryPath.Request()
        req.path = argument
        req.create = True     # a new folder is an ordinary case, not an error
        return self._call("library", req)

    def _act_play(self, source, argument=""):
        """PLAY: resume the routine loaded in motion_controller."""
        req = SetPlayback.Request()
        req.command = SetPlayback.Request.CMD_PLAY
        return self._call("playback", req)

    def _act_pause(self, source, argument=""):
        """PAUSE: hold the running routine where it is, to resume with `play`."""
        req = SetPlayback.Request()
        req.command = SetPlayback.Request.CMD_PAUSE
        return self._call("playback", req)

    def _act_stop(self, source, argument=""):
        """STOP: end the running routine (not the emergency stop, see `estop`)."""
        req = SetPlayback.Request()
        req.command = SetPlayback.Request.CMD_STOP
        return self._call("playback", req)
