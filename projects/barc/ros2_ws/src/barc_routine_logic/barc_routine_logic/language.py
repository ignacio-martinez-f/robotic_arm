# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The words of a routine file that the header and the steps share: the logic keys,
the guard keys, the empty tables of what a later stage brings, the numbers a
point may compute, the rule for a name and the shape of a compiled step."""

import re

from barc_routine_logic import expr as E

# The logic steps, and the keys each one takes besides its own.
LOGIC_KEYS = {
    "wait": set(),
    "wait_until": {"timeout", "on_timeout"},
    "set": set(),
    "publish": set(),
    "fail": set(),
    "read_pose": set(),
    "if": {"then", "else"},
    "while": {"do", "max_passes"},
    "call": {"args", "result"},
    "return": set(),
    "move_by": {"frame", "motion", "velocity_scaling", "acceleration_scaling",
                "stop_when", "capture"},
}
# NOT WIRED IN. Nothing reads this tuple. It lists the words emit_one (steps.py)
# accepts as a step on its own; missing: emit_one testing membership in it.
BARE_WORDS = ("end", "home", "break", "continue", "return", "pause")
# A guarded move: watched during that motion only (points and move_by).
GUARD_KEYS = ("stop_when", "capture")

# NOT WIRED IN. These three tables are empty, so the "comes in stage N of
# routine logic (not built yet)" messages of steps.py and program.py never
# fire (those messages say "stage N" and "not built yet", which is history
# wording). They were meant to refuse, with the number of the part that brings
# it, a word recognised but not built. Missing: a word to list in them.
# Words recognised but not built: tables of {word: number of the part that
# brings it}. Each entry is refused at load with that number.
LATER_STEPS = {}
LATER_POINT_KEYS = {}
LATER_HEADER = {}

# The numbers of a point that may be expressions (Computed points).
POINT_NUMBERS = ("velocity_scaling", "acceleration_scaling", "blend_radius",
                 "blend_percent", "dwell_time")
POINT_GROUPS = {"position": ("x", "y", "z"),
                "orientation_rpy": ("roll", "pitch", "yaw"),
                "aux_position": ("x", "y", "z")}

NAME = re.compile(r"^[a-z_][a-z0-9_]*$")


def _is_computed(p):
    """Whether a point has an expression in one of its numbers, or `at`."""
    if "at" in p:
        return True
    if any(isinstance(p.get(k), str) for k in POINT_NUMBERS):
        return True
    for group in POINT_GROUPS:
        g = p.get(group)
        if isinstance(g, dict) and any(isinstance(v, str) for v in g.values()):
            return True
    return False


def _step(kind, **kw):
    """A compiled step: every field with its empty value, `kw` overriding."""
    s = {"kind": kind, "op": "", "condition": "", "seconds": 0.0,
         "has_timeout": False, "names": [], "exprs": [], "jump_to": -1,
         "text": "", "label": "", "depth": 0, "src": None, "scope": "",
         "motion": "", "stop_when": "", "capture": ""}
    s.update(kw)
    return s


def _name_problem(name, what):
    """Why `name` cannot name a `what` (signal, variable...), or '' if it can."""
    if not isinstance(name, str) or not NAME.match(name):
        return (f"{what} '{name}': a name is lowercase letters, digits and '_', "
                "starting with a letter")
    if name in E.RESERVED:
        return f"{what} '{name}' is a reserved word"
    return ""
