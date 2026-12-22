# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A routine file, read and compiled into the flat list of steps that runs.

routine_manager calls compile_routine() on a routine that uses signals or
logic steps. What comes out is what LoadRoutine serves: the signals and the
variables the routine declares, and its steps FLATTENED, with blocks turned
into jumps. motion_controller runs that list with a program counter:

    wait_until c (timeout, on_timeout: B)   [WAIT_UNTIL ->B] [JUMP ->after] B after
    if c: then A else B                     [BRANCH ->B] A [JUMP ->after] B after
    while c: do A                           head: [LOOP ->after] A [JUMP ->head] after
    break / continue                        [JUMP ->after] / [JUMP ->head]
    call s                                  [CALL ->entry of s]
    the points, then each subroutine        ... [JUMP ->the end] s: ... [RETURN]

A BRANCH jumps when its condition is false (or unknown); a LOOP jumps out
when its condition is false or its `max_passes` are done, which ends it as a
`break` does. A CALL pushes the return address and
the subroutine's own names; a RETURN pops them. The points end with a jump
past the last subroutine, which is the end of the lap.

Every problem is found here, at load, and said with the step it is on, so a
routine that cannot run is refused before it moves and not halfway through.
Expressions travel as text: the runner parses them again with the same module,
which costs microseconds and keeps one meaning for each.

A word the language recognises but does not build is refused with the number
of the part that brings it (the LATER_* tables of language.py), so a routine
written ahead of the code says so instead of failing oddly. Those tables are
empty, so nothing is refused that way.


WHERE THINGS ARE (the modules of this package)
  expr.py      the expression language: tokenizer, parser, checker, evaluator
  fields.py    where a signal's value is inside its ROS 2 message: read and write
  show.py      a routine's value as text, for whoever watches it run
  program.py   this file: compile_routine() and uses_logic(), the order of a compilation
  language.py  the words of a routine file shared by the header and the steps
  header.py    the header: signals, variables, subroutines, pose names, recursion
  steps.py     the steps: the class that emits the flat list with its jumps
"""

from barc_routine_logic import expr as E
from barc_routine_logic import fields as F
from barc_routine_logic.language import (
    GUARD_KEYS,
    LATER_HEADER,
    LATER_STEPS,
    LOGIC_KEYS,
    _is_computed,
    _step,
)
from barc_routine_logic.header import (
    FORBIDDEN_PUB_PREFIXES,
    FORBIDDEN_PUB_TOPICS,
    FORBIDDEN_PUB_TYPES,
    _check_recursion,
    _declare_poses,
    _read_signals,
    _read_subroutines,
    _read_variables,
    forbidden_pub,
)
from barc_routine_logic.steps import _Ctx

__all__ = ["compile_routine", "uses_logic", "forbidden_pub", "Compiled",
           "HEADER_KEYS", "FORBIDDEN_PUB_TOPICS", "FORBIDDEN_PUB_PREFIXES",
           "FORBIDDEN_PUB_TYPES"]

# The header keys this module reads, kept by routine_manager when it writes.
HEADER_KEYS = ("signals", "variables", "watch", "subroutines")


class Compiled:
    """What compile_routine() gives back."""

    def __init__(self):
        self.signals = []        # dicts: name dir topic type field stale qos value_type
        self.variables = []      # dicts: name type initial scope param
        self.steps = []          # dicts, see _step()
        self.header_problems = []
        self.step_problems = []  # (index into steps, reason)
        self.one_to_one = True   # steps[i] is the file's points[i], for editing
        self.watches = []        # dicts: when action resume_when resume entry


def uses_logic(doc):
    """Whether a routine file uses anything of this module."""
    if any(k in doc for k in HEADER_KEYS):
        return True
    for p in doc.get("points") or []:
        if isinstance(p, str):
            return True
        if isinstance(p, dict) and not p.get("action") and (
                set(p) & (set(LOGIC_KEYS) | set(LATER_STEPS) | set(GUARD_KEYS))
                or _is_computed(p)):
            return True
    return False


def compile_routine(doc, joint_names, home, resolve_type=F.value_type):
    """Read the routine `doc` (the YAML as a dict) into a Compiled.

    `home` is BARC's HOME posture [rad], which `home` steps go to.
    `resolve_type(type, field)` gives a signal's routine type; it loads the
    message class, and tests may replace it."""
    out = Compiled()
    # NOT WIRED IN. LATER_HEADER is empty, so this loop never refuses a key.
    # It was meant to refuse a header key that is recognised but not built,
    # naming the part that brings it. Missing: a key listed in LATER_HEADER.
    for key, stage in LATER_HEADER.items():
        if key in doc:
            out.header_problems.append(
                f"'{key}:' comes in stage {stage} of routine logic (not built yet)")

    env = {"tcp": E.Symbol(E.POSE)}
    pub = {}                                 # name -> signal dict
    _read_signals(doc.get("signals"), out, env, pub, resolve_type)
    _read_variables(doc.get("variables"), out, env)
    subs = _read_subroutines(doc.get("subroutines"), out, env)
    points = doc.get("points") or []
    _declare_poses(points, out, env)
    for sub in subs.values():
        _declare_poses(sub["steps"], out, env)
    raw_watch = doc.get("watch")
    if raw_watch is not None and not isinstance(raw_watch, list):
        out.header_problems.append("'watch:' is a list of {when, do}")
        raw_watch = None
    for w in raw_watch or []:
        if isinstance(w, dict) and isinstance(w.get("do"), list):
            _declare_poses(w["do"], out, env)
    _check_recursion(subs, out)

    ctx = _Ctx(out, env, pub, joint_names, home, subs)
    ctx.emit(points, 0, "step ")
    watches = ctx.read_watches(raw_watch or [])
    if subs or any(w["action"] == "steps" for w in watches):
        # The points end with a jump past the subroutines and the steps of
        # the watches: the end of the lap.
        out.one_to_one = False
        last = ctx.add(_step("logic", op="JUMP", label="(end of the points)"))
        for name, sub in subs.items():
            ctx.enter(name, sub)
            sub["entry"] = len(out.steps)
            ctx.emit(sub["steps"], 1, f"{name} > step ")
            ctx.add(_step("logic", op="RETURN", label=f"(end of {name})", depth=1))
        ctx.enter("", None)
        for k, w in enumerate(watches):
            if w["action"] != "steps":
                continue
            # Reached only when the watch fires, like a call: its RETURN goes
            # back to where the routine was cut (motion_controller).
            ctx.in_watch = True
            w["entry"] = len(out.steps)
            ctx.emit(w["do"], 1, f"watch {k} > do ")
            ctx.add(_step("logic", op="RETURN", label=f"(end of watch {k})", depth=1))
            ctx.in_watch = False
        out.steps[last]["jump_to"] = len(out.steps)
    for w in watches:
        w.pop("do", None)
    out.watches = watches
    for i, name in ctx.calls:
        if name in subs:
            out.steps[i]["jump_to"] = subs[name]["entry"]
    return out
