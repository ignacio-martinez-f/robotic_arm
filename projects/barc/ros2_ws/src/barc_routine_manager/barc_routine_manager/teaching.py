# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The teaching session: its draft and cursor, ~/teach and /teach_state.

READS   _origin_name  _origin_folder  _path  _draft  _cursor  _draft_file
        _teach_pub  _log  _fitted  _routines
WRITES  _draft  _cursor  _origin_name  _origin_folder
CALLS   _live_positions (JointsMixin)  _to_msg (ConversionsMixin)
        _teach_refusal (RoutineToolMixin)  _rescan (LibraryMixin)
        _publish_catalogue (LibraryMixin)  _refresh (LibraryMixin)
        _refuse_broken (LibraryMixin)
"""

import os
import re
import tempfile
from datetime import datetime

import yaml

from barc_interfaces.msg import EventLog, RoutineStep, TeachState
from barc_interfaces.srv import TeachCommand

from barc_routine_manager.routine import SAFE_NAME, DRAFT_NAME, _read_routine, Routine


# The names this node gives to a taught point, which it keeps in order
# (_renumber). Anything else is a name somebody chose.
AUTO_NAME = re.compile(r"^[pP]\d+$")


class TeachingMixin:
    """The teaching session over a draft routine."""

    # ------------------------------------------------------------------
    # Teaching: the session and its draft
    # ------------------------------------------------------------------
    def _publish_teach(self):
        """Publish the session on /teach_state. Called at start and after
        every ~/teach call."""
        msg = TeachState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.active = self._draft is not None
        msg.pending = self._draft is None and os.path.exists(self._draft_file)
        msg.origin_name = self._origin_name
        msg.origin_folder = self._origin_folder
        msg.description = self._draft.description if self._draft is not None else ""
        msg.library_path = self._path
        msg.cursor = self._cursor if self._draft is not None else -1
        if self._draft is not None:
            msg.steps = [self._to_msg(p) for p in self._draft.points]
        self._teach_pub.publish(msg)

    def _write_file(self, data, target):
        """Write a YAML file atomically: elsewhere, then renamed (see _write)."""
        folder = os.path.dirname(target)
        os.makedirs(folder, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=folder, suffix=".tmp")
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as fh:
                yaml.safe_dump(data, fh, sort_keys=False, allow_unicode=True,
                               default_flow_style=False)
                fh.flush()
                os.fsync(fh.fileno())
            os.replace(tmp, target)
        except Exception:
            if os.path.exists(tmp):
                os.unlink(tmp)
            raise

    def _renumber(self):
        """p1, p2... by PLACE: the first point is 1 and the last is n.

        A point taught gets the next number, and then points are inserted
        before it, moved and deleted: left alone, a routine reads p1, p4, p2 and
        the number says when the point was taught, which nobody needs, instead
        of where it is. Only the names this node gives (pN) are renumbered; a
        point somebody named keeps its name, and counts for its place.
        """
        n = 0
        for p in self._draft.points:
            if p.get("action"):
                continue
            n += 1
            if AUTO_NAME.match(str(p.get("name", ""))):
                p["name"] = f"p{n}"

    def _draft_save(self):
        """The draft to disk, with what a resumed session needs besides the
        routine: where it came from and where the cursor was."""
        self._renumber()
        data = self._draft.to_yaml()
        data["origin"] = {"name": self._origin_name, "folder": self._origin_folder}
        data["cursor"] = int(self._cursor)
        self._write_file(data, self._draft_file)

    def _draft_close(self):
        """The session is over: no draft in memory and none on disk."""
        if os.path.exists(self._draft_file):
            os.unlink(self._draft_file)
        self._draft = None
        self._cursor = -1
        self._origin_name = self._origin_folder = ""

    def _next_point_name(self):
        """A pN no point of the draft has. Which one does not matter: saving
        the draft puts the numbers in order (_renumber)."""
        used = {p.get("name") for p in self._draft.points if not p.get("action")}
        n = len(self._draft.points) + 1
        while f"p{n}" in used:
            n += 1
        return f"p{n}"

    @staticmethod
    def _step_label(step):
        return (f"'{step.get('action')}' (tool)" if step.get("action")
                else f"'{step.get('name', '')}'")

    def _srv_teach(self, req, res):
        """One operation on the teaching session. See TeachCommand.srv.

        Every change is on disk before the reply goes out, like every edit of
        a routine: the draft that survives a power cut is the one last
        confirmed. The state is published after every call, refused or not,
        so a screen that asked and one that did not show the same thing.
        """
        op = req.operation
        Op = TeachCommand.Request
        try:
            self._teach(req, res, op, Op)
        except Exception as exc:
            res.success, res.message = False, f"teaching failed: {exc}"
        self._publish_teach()
        if res.success:
            self._log(EventLog.LEVEL_INFO, res.message)
        return res

    def _teach(self, req, res, op, Op):
        """Carry out one teaching operation, one branch each, filling res.
        Called by _srv_teach, which publishes the state afterwards."""
        if op == Op.OP_START:
            if self._draft is not None:
                res.success, res.message = False, "a teaching session is already open"
                return
            if os.path.exists(self._draft_file):
                res.success = False
                res.message = "an unfinished draft was left: resume it or discard it"
                return
            # For the tool on the arm now; a copy keeps its routine's, which
            # has to be the one fitted (_teach_refusal).
            draft = Routine(name=DRAFT_NAME, tool=self._fitted or "")
            self._origin_name = self._origin_folder = ""
            if req.name and (os.sep in req.name or req.name.endswith(".yaml")):
                # A FILE, wherever it is: the library is where routines are
                # kept by default, not the only place one can be. It is
                # copied from, and finishing proposes its own folder.
                path = os.path.abspath(os.path.expanduser(req.name))
                try:
                    origin = _read_routine(path)
                except ValueError as exc:
                    res.success = False
                    res.message = f"'{os.path.basename(path)}' cannot be read: {exc}"
                    return
                origin.name = origin.name or os.path.splitext(os.path.basename(path))[0]
                origin_folder = os.path.dirname(path)
            elif req.name:
                self._refresh(req.name)
                if self._refuse_broken(req.name, res):
                    return
                origin = self._routines.get(req.name)
                if origin is None:
                    res.success, res.message = False, f"no routine named '{req.name}'"
                    return
                origin_folder = self._path
            if req.name:
                why = self._teach_refusal(origin)
                if why:
                    res.success, res.message = False, why
                    return
                # A COPY: the routine itself is not touched until the session
                # is finished, and not at all if it is discarded.
                draft.tool = origin.tool
                draft.description = origin.description
                draft.velocity_scaling = origin.velocity_scaling
                draft.acceleration_scaling = origin.acceleration_scaling
                draft.points = [dict(p) for p in origin.points]
                self._origin_name, self._origin_folder = origin.name, origin_folder
            self._draft = draft
            self._cursor = len(draft.points) - 1
            self._draft_save()
            res.success = True
            res.message = (f"teaching started on a copy of '{self._origin_name}'"
                           if req.name else "teaching started on a new routine")
            return

        if op == Op.OP_RESUME:
            if self._draft is not None:
                res.success, res.message = True, "the teaching session is open"
                return
            if not os.path.exists(self._draft_file):
                res.success, res.message = False, "there is no draft to resume"
                return
            with open(self._draft_file, encoding="utf-8") as fh:
                data = yaml.safe_load(fh) or {}
            draft = Routine.from_yaml(data)
            draft.name = DRAFT_NAME
            if draft.tool is None:
                # A draft with no `tool:` takes the tool fitted.
                draft.tool = self._fitted or ""
            origin = data.get("origin") or {}
            self._origin_name = str(origin.get("name") or "")
            self._origin_folder = str(origin.get("folder") or "")
            self._draft = draft
            # Where it was left, if that still exists; else the last step.
            last = len(draft.points) - 1
            cursor = data.get("cursor")
            self._cursor = cursor if isinstance(cursor, int) and -1 < cursor <= last else last
            res.success = True
            res.message = f"teaching resumed: the draft has {len(draft.points)} step(s)"
            return

        if op == Op.OP_DISCARD:
            if self._draft is None and not os.path.exists(self._draft_file):
                res.success, res.message = False, "there is no draft to discard"
                return
            self._draft_close()
            res.success, res.message = True, "the draft was discarded"
            return

        # Everything below works on an open session.
        if self._draft is None:
            res.success, res.message = False, "no teaching session is open"
            return
        points = self._draft.points

        if op == Op.OP_SAVE_POINT or op == Op.OP_RETEACH:
            positions, why = self._live_positions()
            if positions is None:
                res.success, res.message = False, f"cannot teach: {why}"
                return
            if op == Op.OP_RETEACH:
                if not (0 <= self._cursor < len(points)) or points[self._cursor].get("action"):
                    res.success = False
                    res.message = "the cursor is not on a point: nothing to re-teach"
                    return
                # Where it is changes; its name, its place and its timing do
                # not. A programmed point becomes a taught one.
                old = points[self._cursor]
                for key in ("position", "orientation_rpy", "coordinates", "work_frame"):
                    old.pop(key, None)
                old["joint_positions"] = [float(p) for p in positions]
                old["taught_at"] = datetime.now().isoformat(timespec="seconds")
                self._draft_save()
                res.success = True
                res.message = f"point '{old.get('name', '')}' re-taught"
                return
            name = req.name or self._next_point_name()
            if not SAFE_NAME.match(name):
                res.success, res.message = False, f"invalid point name '{name}'"
                return
            if self._draft.index_of(name) >= 0:
                res.success, res.message = False, f"'{name}' is already in the draft"
                return
            point = {
                "name": name,
                "motion": "PTP",
                "joint_positions": [float(p) for p in positions],
                "description": "",
                "blend_radius": 0.0,
                "velocity_scaling": 0.0,
                "acceleration_scaling": 0.0,
                "dwell_time": 0.0,
                "taught_at": datetime.now().isoformat(timespec="seconds"),
            }
            self._cursor += 1
            points.insert(self._cursor, point)
            self._draft_save()
            res.success = True
            res.message = (f"point '{point['name']}' saved as step {self._cursor + 1} "
                           f"of {len(points)}")
            return

        if op == Op.OP_TOOL_STEP:
            if not req.action:
                res.success, res.message = False, "no tool action given"
                return
            self._cursor += 1
            step = {"action": req.action}
            if req.has_value:
                # The value the tool ran with when it was taught.
                step["value"] = float(req.value)
            step["wait"] = True
            points.insert(self._cursor, step)
            self._draft_save()
            res.success = True
            res.message = (f"tool action '{req.action}' saved as step "
                           f"{self._cursor + 1} of {len(points)}")
            return

        if op == Op.OP_CURSOR:
            if not points:
                res.success, res.message = False, "the draft is empty"
                return
            target = self._cursor + req.index if req.relative else req.index
            # It stops at the ends: on a table, the step after the last one is
            # not the first.
            self._cursor = max(0, min(len(points) - 1, target))
            self._draft_save()
            res.success = True
            res.message = (f"cursor on step {self._cursor + 1} of {len(points)}: "
                           f"{self._step_label(points[self._cursor])}")
            return

        if op == Op.OP_BLEND:
            first, last = int(req.index), int(req.last)
            if not (0 <= first <= last < len(points)):
                res.success, res.message = False, "that is not a range of steps of the draft"
                return
            span = points[first:last + 1]
            if any(p.get("action") for p in span):
                res.success = False
                res.message = ("a tool step is in the range: the arm stops for it, so the "
                               "points on either side cannot be one movement")
                return
            radius = max(0.0, float(req.blend_radius))
            # Held to the safe maximum, and SAID: an operator who asked for 60
            # and reads "45" in the table with no word about it would take it
            # for a fault.
            percent = max(0.0, float(req.blend_percent))
            if percent > RoutineStep.BLEND_MAX_PERCENT:
                self._log(EventLog.LEVEL_WARN,
                          f"{percent:g} % is more than a blend can take: "
                          f"{RoutineStep.BLEND_MAX_PERCENT:g} % of the way to the nearer point "
                          "is the safe maximum, and that is what is set")
                percent = RoutineStep.BLEND_MAX_PERCENT
            if radius <= 0.0 and percent <= 0.0:
                for p in span:
                    p["blend_radius"] = 0.0
                    p.pop("blend_percent", None)
                self._draft_save()
                res.success = True
                res.message = (f"steps {first + 1} to {last + 1} split: each point is "
                               "reached exactly")
                return
            if len(span) < 3:
                res.success = False
                res.message = ("joining takes three points or more: the first and the "
                               "last are reached exactly, and it is the ones in between "
                               "that are passed without stopping")
                return
            waits = [p.get("name", "") for p in span[1:-1]
                     if float(p.get("dwell_time", 0.0) or 0.0) > 0.0]
            if waits:
                res.success = False
                res.message = (f"'{waits[0]}' waits: a point the arm stands on cannot be "
                               "passed without stopping. Take its dwell off, or leave it "
                               "at an end of the range")
                return
            # The two ends exact, whatever they were: an end is where this
            # movement starts or finishes.
            for p in (span[0], span[-1]):
                p["blend_radius"] = 0.0
                p.pop("blend_percent", None)
            # One of the two, never both: a radius in mm, or a share of the
            # widest blend each corner has room for, which is worked out when
            # the routine runs (RoutineStep.blend_percent).
            for p in span[1:-1]:
                if percent > 0.0:
                    p["blend_radius"] = 0.0
                    p["blend_percent"] = percent
                else:
                    p["blend_radius"] = radius
                    p.pop("blend_percent", None)
            self._draft_save()
            res.success = True
            res.message = (
                f"steps {first + 1} to {last + 1} joined into one movement, rounding "
                f"each corner in between by {percent:g} % of the way to its nearer point"
                if percent > 0.0 else
                f"steps {first + 1} to {last + 1} joined into one movement, "
                f"passing within {radius * 1000.0:g} mm of the points in between")
            return

        if not (0 <= self._cursor < len(points)):
            res.success, res.message = False, "the draft is empty"
            return

        if op == Op.OP_UPDATE:
            point = points[self._cursor]
            if point.get("action"):
                res.success = False
                res.message = "the cursor is on a tool step: there is nothing to set"
                return
            new_name = req.step.point.name or point.get("name", "")
            if new_name != point.get("name"):
                if not SAFE_NAME.match(new_name):
                    res.success, res.message = False, f"invalid point name '{new_name}'"
                    return
                if self._draft.index_of(new_name) >= 0:
                    res.success, res.message = False, f"'{new_name}' is already in the draft"
                    return
                point["name"] = new_name
            if req.step.motion_type == RoutineStep.MOTION_CIRC:
                # An arc needs the point it passes through, and nothing here
                # teaches one.
                res.success = False
                res.message = ("CIRC is not offered while teaching: an arc needs the point "
                               "it passes through, and teaching does not record one")
                return
            dwell = max(0.0, float(req.step.point.dwell_time))
            blend = max(0.0, float(req.step.blend_radius))
            if dwell > 0.0 and (blend > 0.0 or float(point.get("blend_percent", 0.0) or 0.0) > 0.0):
                res.success = False
                res.message = (f"'{point['name']}' is passed without stopping, in the "
                               "middle of points joined into one movement: it cannot "
                               "wait. Split them first")
                return
            point["motion"] = "LIN" if req.step.motion_type == RoutineStep.MOTION_LIN else "PTP"
            point["description"] = req.step.point.description
            point["blend_radius"] = blend
            point["velocity_scaling"] = min(1.0, max(0.0, float(req.step.point.velocity_scaling)))
            point["dwell_time"] = max(0.0, float(req.step.point.dwell_time))
            self._draft_save()
            res.success = True
            res.message = f"point '{point['name']}' updated: {point['motion']}"
            return

        if op == Op.OP_DELETE:
            gone = points.pop(self._cursor)
            # The cursor goes to the step before, so the next point taught
            # lands where the deleted one was.
            self._cursor = max(self._cursor - 1, 0) if points else -1
            self._draft_save()
            res.success = True
            res.message = f"step {self._step_label(gone)} deleted"
            return

        if op == Op.OP_MOVE:
            target = max(0, min(len(points) - 1, self._cursor + req.index))
            if target == self._cursor:
                res.success, res.message = False, "the step is already at that end"
                return
            step = points.pop(self._cursor)
            points.insert(target, step)
            self._cursor = target
            self._draft_save()
            res.success = True
            res.message = f"step {self._step_label(step)} moved to place {target + 1}"
            return

        if op == Op.OP_FINISH:
            if not SAFE_NAME.match(req.name or ""):
                res.success, res.message = False, f"invalid routine name '{req.name}'"
                return
            if not points:
                res.success = False
                res.message = "the draft is empty: there is no routine to save; discard it"
                return
            folder = (os.path.abspath(os.path.expanduser(req.folder))
                      if req.folder else self._path)
            target = os.path.join(folder, f"{req.name}.yaml")
            if folder == os.path.abspath(self._path):
                # The file of a broken routine is the only copy of whatever it
                # held: nothing finishes over it, whatever `overwrite` says.
                self._refresh(req.name)
                if self._refuse_broken(req.name, res):
                    return
            same_as_origin = (req.name == self._origin_name
                              and os.path.abspath(self._origin_folder or "") == folder)
            if os.path.exists(target) and not (req.overwrite or same_as_origin):
                res.success = False
                res.message = f"'{req.name}' already exists in {folder}"
                return
            routine = self._draft
            routine.name = req.name
            if req.description:
                routine.description = req.description
            routine.recorded_at = datetime.now().isoformat(timespec="seconds")
            try:
                self._write_file(routine.to_yaml(), target)
            except Exception:
                routine.name = DRAFT_NAME      # still the draft: nothing was saved
                raise
            self._draft_close()
            if folder == os.path.abspath(self._path):
                self._rescan()
                self._publish_catalogue()
            res.success = True
            res.path = target
            res.message = f"routine '{req.name}' saved in {folder}: {len(points)} step(s)"
            return

        res.success, res.message = False, f"unknown teaching operation {op}"
