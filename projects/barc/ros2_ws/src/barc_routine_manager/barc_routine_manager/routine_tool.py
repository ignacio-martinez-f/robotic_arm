# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The tool a routine is for: /tool_library, /tool_state, the refusals and
OP_DECLARE_TOOL.

READS   _fitted  _library
WRITES  _library  _fitted
CALLS   _publish_catalogue (LibraryMixin)  _write (LibraryMixin)
"""

import math
import os
import shutil

from barc_routine_manager.tool_ref import NO_TOOL, declare_points


class RoutineToolMixin:
    """Follows the fitted tool and checks routines against it."""

    # ------------------------------------------------------------------
    # The tool a routine is for
    # ------------------------------------------------------------------
    def _on_tool_library(self, msg):
        """Keep the tools and their actions, and republish the catalogue.
        Called on every /tool_library message."""
        lib = {}
        for e in msg.tools:
            lib[e.name] = {
                "actions": set(e.actions), "valid": bool(e.valid),
                "args": (dict(zip(e.actions, e.action_args))
                         if len(e.action_args) == len(e.actions) else {}),
                "tcp_m": ([v / 1000.0 for v in e.tcp_mm] if len(e.tcp_mm) == 3 else None),
                "rpy_rad": ([math.radians(v) for v in e.rpy_deg] if len(e.rpy_deg) == 3
                            else [0.0, 0.0, 0.0]),
            }
        self._library = lib
        self._publish_catalogue()

    def _on_tool_state(self, msg):
        """Keep the tool fitted, and republish the catalogue when it changes.
        Called on every /tool_state message."""
        if msg.name != self._fitted:
            self._fitted = msg.name
            self._publish_catalogue()

    def _tool_problem(self, routine):
        """Why this routine cannot run with what is fitted now; '' if it can."""
        tool = routine.tool
        if tool is None:
            return "made before routines said their tool: declare it in the Routines tab"
        if tool and self._library is not None and tool not in self._library:
            return f"made for '{tool}', which is not in the tool library"
        if self._fitted is None or self._fitted == tool:
            return ""
        if not tool:
            return (f"made with no tool and '{self._fitted}' is fitted: remove it to "
                    "run this routine")
        if not self._fitted:
            return f"made for '{tool}' and no tool is fitted: fit it to run this routine"
        return (f"made for '{tool}' and '{self._fitted}' is fitted: fit '{tool}' to "
                "run this routine")

    def _teach_refusal(self, routine):
        """Why points cannot be taught into this routine now; '' if they can.

        A taught point is a posture of the arm with the tool on it: taught into
        a routine for another tool, the routine would mix the two.

        Nor into a routine with logic: the points of a routine with blocks
        are not where their index says, and a step taught by index would
        land elsewhere."""
        if routine.has_logic():
            return (f"'{routine.name}' has logic steps: edit it in its file "
                    "(the screen does not edit logic)")
        if routine.tool is None:
            return (f"'{routine.name}' does not say its tool: declare it in the "
                    "Routines tab first")
        if self._fitted is not None and self._fitted != routine.tool:
            what = f"'{routine.tool}'" if routine.tool else "no tool"
            return f"'{routine.name}' is for {what}: fit it to teach this routine"
        return ""

    def _declare_tool(self, routine, tool, res):
        """OP_DECLARE_TOOL: say the tool of a routine that has none, once."""
        if tool.lower() == NO_TOOL:
            tool = ""
        if routine.tool is not None:
            what = f"'{routine.tool}'" if routine.tool else "no tool"
            res.success = False
            res.message = (f"'{routine.name}' already says it is for {what}: make a "
                           "copy to use it with another tool")
            return res
        if tool:
            if self._library is None:
                res.success = False
                res.message = "the tool library is not known: is tool_manager running?"
                return res
            entry = self._library.get(tool)
            if entry is None:
                res.success, res.message = False, f"no tool '{tool}' in the library"
                return res
            if not entry["valid"] or entry["tcp_m"] is None:
                res.success = False
                res.message = f"'{tool}' has errors in its sheet: fix it first"
                return res
            tcp, rpy = entry["tcp_m"], entry["rpy_rad"]
        else:
            tcp, rpy = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        try:
            points, moved = declare_points(routine.points, tcp, rpy)
        except ValueError as exc:
            res.success = False
            res.message = f"'{routine.name}' cannot be declared: {exc}"
            return res
        # The file as it was, beside it: the poses are rewritten, and the
        # comments of a file written by hand do not survive a rewrite.
        backup = ""
        if routine.file and os.path.exists(routine.file):
            backup = routine.file + ".bak"
            shutil.copy2(routine.file, backup)
        routine.points = points
        routine.tool = tool
        self._write(routine)
        kept = f"; the file as it was is kept as {os.path.basename(backup)}" if backup else ""
        res.success = True
        if not tool:
            res.message = f"'{routine.name}' declared for no tool: its poses stay as they were{kept}"
        else:
            res.message = (f"'{routine.name}' declared for '{tool}': {moved} programmed "
                           f"pose(s) moved from the flange to its TCP{kept}")
        return res
