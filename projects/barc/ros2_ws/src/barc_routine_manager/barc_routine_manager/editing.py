# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Changes to stored routines: ~/save_waypoint and ~/edit_routine.

READS   _routines  _log  _fitted  _broken
WRITES  _routines
CALLS   _refuse_broken (LibraryMixin)  _live_positions (JointsMixin)
        _teach_refusal (RoutineToolMixin)  _write (LibraryMixin)  _to_msg
        (ConversionsMixin)  _summary (ConversionsMixin)  _file_for
        (LibraryMixin)  _declare_tool (RoutineToolMixin)  MOTION_NAMES
        (ConversionsMixin)
"""

import os
from datetime import datetime

from barc_interfaces.msg import EventLog, RoutineStep, RoutineSummary
from barc_interfaces.srv import EditRoutine

from barc_routine_manager.routine import SAFE_NAME, Routine


class EditingMixin:
    """Saves a waypoint and edits stored routines."""

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def _srv_save(self, req, res):
        """~/save_waypoint: store where the arm is now as a point of a routine,
        creating the routine if it does not exist. Called by the pad."""
        if not SAFE_NAME.match(req.routine_name or ""):
            res.success, res.message = False, f"invalid routine name '{req.routine_name}'"
            return res
        if not SAFE_NAME.match(req.point_name or ""):
            res.success, res.message = False, f"invalid point name '{req.point_name}'"
            return res

        if self._refuse_broken(req.routine_name, res):
            return res
        positions, why = self._live_positions()
        if positions is None:
            res.success, res.message = False, f"cannot teach: {why}"
            return res

        routine = self._routines.get(req.routine_name)
        if routine is None:
            # A new routine is for the tool on the arm now.
            routine = Routine(name=req.routine_name, tool=self._fitted or "")
        else:
            why = self._teach_refusal(routine)
            if why:
                res.success, res.message = False, why
                return res
        # Teaching writes the SAME format a hand-written routine uses: a move step
        # with joint values. The only difference between teaching and
        # programming is which fields end up filled.
        point = {
            "name": req.point_name,
            "motion": "PTP",
            "joint_positions": [float(p) for p in positions],
            "description": req.description,
            "blend_radius": 0.0,
            "velocity_scaling": 0.0,
            "acceleration_scaling": 0.0,
            "dwell_time": 0.0,
            "taught_at": datetime.now().isoformat(timespec="seconds"),
        }

        existing = routine.index_of(req.point_name)
        if existing >= 0:
            # Re-teaching a point keeps its place in the routine and its timing:
            # the operator is correcting where it is, not what it is for.
            point["velocity_scaling"] = routine.points[existing].get("velocity_scaling", 0.0)
            point["acceleration_scaling"] = routine.points[existing].get("acceleration_scaling", 0.0)
            point["dwell_time"] = routine.points[existing].get("dwell_time", 0.0)
            routine.points[existing] = point
            done = (f"'{req.point_name}' updated at index {existing} "
                    f"in '{routine.name}'")
        elif req.insert_index >= len(routine.points):
            routine.points.append(point)
            done = (f"'{req.point_name}' appended at index "
                    f"{len(routine.points) - 1} in '{routine.name}'")
        else:
            routine.points.insert(req.insert_index, point)
            done = (f"'{req.point_name}' inserted at index {req.insert_index} "
                    f"in '{routine.name}'")

        try:
            self._write(routine)
        except Exception as exc:
            res.success, res.message = False, f"cannot write routine: {exc}"
            return res
        self._routines[routine.name] = routine

        # One whole sentence per case, never a fragment dropped into a
        # template: barc_translator matches the line as a whole.
        res.success = True
        res.message = done
        res.saved = self._to_msg(point).point
        self._log(EventLog.LEVEL_INFO, res.message)
        return res

    def _srv_edit(self, req, res):
        """Routine-level operations here, point-level ones in _edit_point.

        Every change is written to disk before the reply goes out, so a success
        means the file already holds it: the file is the truth, and a reply
        that ran ahead of it would describe a routine nobody can reload.
        """
        if self._refuse_broken(req.routine_name, res):
            return res
        routine = self._routines.get(req.routine_name)
        if routine is None:
            res.success, res.message = False, f"no routine named '{req.routine_name}'"
            return res

        op = req.operation
        # A routine with logic is not edited here, because the points of a
        # routine with blocks are not where their index says. Declaring the
        # tool rewrites programmed poses, so it is refused too.
        if routine.has_logic() and op not in (EditRoutine.Request.OP_DELETE_ROUTINE,
                                              EditRoutine.Request.OP_RENAME_ROUTINE):
            res.success = False
            res.message = (f"'{routine.name}' has logic steps: edit it in its file "
                           "(the screen does not edit logic)")
            return res
        try:
            if op == EditRoutine.Request.OP_DELETE_ROUTINE:
                path = self._file_for(routine.name)
                if os.path.exists(path):
                    os.unlink(path)
                del self._routines[routine.name]
                res.success = True
                res.message = f"routine '{routine.name}' deleted"
                self._log(EventLog.LEVEL_WARN, res.message)
                return res

            if op == EditRoutine.Request.OP_RENAME_ROUTINE:
                if not SAFE_NAME.match(req.new_name or ""):
                    res.success, res.message = False, f"invalid name '{req.new_name}'"
                    return res
                if req.new_name in self._routines or req.new_name in self._broken:
                    res.success, res.message = False, f"'{req.new_name}' already exists"
                    return res
                old_file = self._file_for(routine.name)
                del self._routines[routine.name]
                routine.name = req.new_name
                self._write(routine)
                if os.path.exists(old_file):
                    os.unlink(old_file)
                self._routines[routine.name] = routine
                res.success, res.message = True, f"routine renamed to '{routine.name}'"

            elif op == EditRoutine.Request.OP_DECLARE_TOOL:
                res = self._declare_tool(routine, (req.new_name or "").strip(), res)
                if not res.success:
                    return res

            elif op == EditRoutine.Request.OP_CLEAR_ROUTINE:
                routine.points.clear()
                self._write(routine)
                res.success, res.message = True, f"routine '{routine.name}' cleared"

            elif op == EditRoutine.Request.OP_INSERT_TOOL:
                # This is what turns a taught routine into a working one: teach the
                # positions by moving the arm, then drop the gripper actions in
                # between. Nothing here checks the action against the fitted
                # tool, since the tool may well be swapped before the routine runs.
                if not req.step.action:
                    res.success, res.message = False, "no action given"
                    return res
                step = {"action": req.step.action}
                if req.step.has_value:
                    step["value"] = float(req.step.value)
                step["wait"] = bool(req.step.wait_for_completion)
                j = min(int(req.new_index), len(routine.points))
                routine.points.insert(j, step)
                self._write(routine)
                res.success = True
                res.message = f"action '{req.step.action}' inserted at {j}"

            else:
                res = self._edit_point(req, res, routine, op)
                if not res.success:
                    return res
                self._write(routine)

        except Exception as exc:
            res.success, res.message = False, f"edit failed: {exc}"
            return res

        res.summary = self._summary(routine) if routine.name in self._routines else RoutineSummary()
        self._log(EventLog.LEVEL_INFO, res.message)
        return res

    def _edit_point(self, req, res, routine, op):
        """The point-level operations of ~/edit_routine: delete, move, rename
        and retime one point. Called by _srv_edit; the caller writes the file."""
        i = routine.index_of(req.point_name)
        if i < 0:
            res.success = False
            res.message = f"no point '{req.point_name}' in '{routine.name}'"
            return res

        if op == EditRoutine.Request.OP_DELETE_POINT:
            routine.points.pop(i)
            res.success, res.message = True, f"point '{req.point_name}' deleted"

        elif op == EditRoutine.Request.OP_MOVE_POINT:
            j = min(int(req.new_index), len(routine.points) - 1)
            routine.points.insert(j, routine.points.pop(i))
            res.success, res.message = True, f"point '{req.point_name}' moved to {j}"

        elif op == EditRoutine.Request.OP_RENAME_POINT:
            if not SAFE_NAME.match(req.new_name or ""):
                res.success, res.message = False, f"invalid name '{req.new_name}'"
                return res
            if routine.index_of(req.new_name) >= 0:
                res.success, res.message = False, f"'{req.new_name}' already in this routine"
                return res
            routine.points[i]["name"] = req.new_name
            res.success, res.message = True, f"point renamed to '{req.new_name}'"

        elif op == EditRoutine.Request.OP_UPDATE_POINT:
            # Timing only. Joint positions are re-taught through SaveWaypoint,
            # which reads them off the arm instead of trusting the caller.
            routine.points[i]["dwell_time"] = float(req.step.point.dwell_time)
            routine.points[i]["velocity_scaling"] = float(req.step.point.velocity_scaling)
            routine.points[i]["acceleration_scaling"] = float(req.step.point.acceleration_scaling)
            routine.points[i]["blend_radius"] = float(req.step.blend_radius)
            if req.step.motion_type in (RoutineStep.MOTION_PTP, RoutineStep.MOTION_LIN,
                                        RoutineStep.MOTION_CIRC):
                routine.points[i]["motion"] = {v: k for k, v in
                                             self.MOTION_NAMES.items()}[req.step.motion_type]
            res.success, res.message = True, f"point '{req.point_name}' updated"

        else:
            res.success, res.message = False, f"unknown operation {op}"

        return res
