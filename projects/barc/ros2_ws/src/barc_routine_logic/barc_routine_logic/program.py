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
`break` does (the owner, 2026-12-04). A CALL pushes the return address and
the subroutine's own names; a RETURN pops them. The points end with a jump
past the last subroutine, which is the end of the lap.

Every problem is found here, at load, and said with the step it is on, so a
routine that cannot run is refused before it moves and not halfway through.
Expressions travel as text: the runner parses them again with the same module,
which costs microseconds and keeps one meaning for each.

What a later stage brings (watch, guarded moves, pause) is recognised and
refused with the stage that brings it, so a routine written ahead of the code
says so instead of failing oddly.
"""

import re

from barc_routine_logic import expr as E
from barc_routine_logic import fields as F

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
BARE_WORDS = ("end", "home", "break", "continue", "return", "pause")
# A guarded move: watched during that motion only (points and move_by).
GUARD_KEYS = ("stop_when", "capture")
# A reaction of the `watch:` header.
WATCH_KEYS = {"when", "do", "then", "resume_when", "description"}
# The keys whose value is a list of steps.
BLOCK_KEYS = ("then", "else", "do", "on_timeout")

# What the plan's later stages bring: recognised, refused with their stage.
LATER_STEPS = {}
LATER_POINT_KEYS = {}
LATER_HEADER = {}

# The numbers of a point that may be expressions (Computed points).
POINT_NUMBERS = ("velocity_scaling", "acceleration_scaling", "blend_radius",
                 "blend_percent", "dwell_time")
POINT_GROUPS = {"position": ("x", "y", "z"),
                "orientation_rpy": ("roll", "pitch", "yaw"),
                "aux_position": ("x", "y", "z")}
MOVE_BY_AXES = ("x", "y", "z", "roll", "pitch", "yaw")
MOVE_BY_FRAMES = ("base", "tool")
MOVE_BY_MOTIONS = ("LIN", "PTP")

# The header keys this module reads, kept by routine_manager when it writes.
HEADER_KEYS = ("signals", "variables", "watch", "subroutines")
SUB_KEYS = {"params", "locals", "returns", "steps", "description"}
RETURN_TYPES = (E.NUM, E.BOOL, E.STR, E.POSE)

# Topics a routine may never write: BARC's own command and state paths. The
# runner adds the topics BARC's nodes listen to when the routine starts.
FORBIDDEN_PUB_TOPICS = ("/estop_button", "/jog_step", "/joint_states",
                        "/robot_description", "/clock", "/tf", "/tf_static")
FORBIDDEN_PUB_PREFIXES = ("/arm_", "/ui/", "/barc/")
FORBIDDEN_PUB_TYPES = ("barc_interfaces/", "arm_interfaces/")

QOS_NAMES = ("reliable", "best_effort", "latched")
NAME = re.compile(r"^[a-z_][a-z0-9_]*$")

SIGNAL_KEYS = {"sub", "pub", "type", "field", "stale", "qos"}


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


def _step(kind, **kw):
    s = {"kind": kind, "op": "", "condition": "", "seconds": 0.0,
         "has_timeout": False, "names": [], "exprs": [], "jump_to": -1,
         "text": "", "label": "", "depth": 0, "src": None, "scope": "",
         "motion": "", "stop_when": "", "capture": ""}
    s.update(kw)
    return s


def compile_routine(doc, joint_names, home, resolve_type=F.value_type):
    """Read the routine `doc` (the YAML as a dict) into a Compiled.

    `home` is BARC's HOME posture [rad], which `home` steps go to.
    `resolve_type(type, field)` gives a signal's routine type; it loads the
    message class, and tests may replace it."""
    out = Compiled()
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


# ----------------------------------------------------------------------------
# The header
# ----------------------------------------------------------------------------
def _name_problem(name, what):
    if not isinstance(name, str) or not NAME.match(name):
        return (f"{what} '{name}': a name is lowercase letters, digits and '_', "
                "starting with a letter")
    if name in E.RESERVED:
        return f"{what} '{name}' is a reserved word"
    return ""


def _read_signals(raw, out, env, pub, resolve_type):
    if raw is None:
        return
    if not isinstance(raw, dict):
        out.header_problems.append("'signals:' is a list of name: {sub|pub, type, ...}")
        return
    for name, d in raw.items():
        why = _name_problem(name, "signal")
        if why:
            out.header_problems.append(why)
            continue
        if not isinstance(d, dict):
            out.header_problems.append(f"signal '{name}': write it as {{sub: /topic, type: ...}}")
            continue
        extra = set(d) - SIGNAL_KEYS
        if extra:
            out.header_problems.append(
                f"signal '{name}': unknown key(s) {', '.join(sorted(map(str, extra)))}")
            continue
        if ("sub" in d) == ("pub" in d):
            out.header_problems.append(f"signal '{name}': it says 'sub' or 'pub', one of the two")
            continue
        direction = "sub" if "sub" in d else "pub"
        topic = d[direction]
        if not isinstance(topic, str) or not re.match(r"^/[A-Za-z0-9_/]+$", topic):
            out.header_problems.append(
                f"signal '{name}': '{topic}' is not a topic (an absolute name, '/a/b')")
            continue
        type_name = d.get("type")
        if not isinstance(type_name, str):
            out.header_problems.append(f"signal '{name}': 'type' is missing")
            continue
        if direction == "pub":
            why = forbidden_pub(topic, type_name)
            if why:
                out.header_problems.append(f"signal '{name}': {why}")
                continue
        field = d.get("field") or ""
        try:
            vtype = resolve_type(type_name, field)
        except F.FieldError as exc:
            out.header_problems.append(f"signal '{name}': {exc}")
            continue
        stale = d.get("stale", 0.0)
        if stale is None:
            stale = 0.0
        if isinstance(stale, bool) or not isinstance(stale, (int, float)) or stale < 0:
            out.header_problems.append(f"signal '{name}': 'stale' is seconds, a number")
            continue
        if stale and direction == "pub":
            out.header_problems.append(f"signal '{name}': 'stale' is for signals it reads")
            continue
        qos = d.get("qos", "reliable")
        if qos not in QOS_NAMES:
            out.header_problems.append(
                f"signal '{name}': qos '{qos}' is not one of {', '.join(QOS_NAMES)}")
            continue
        sig = {"name": name, "dir": direction, "topic": topic, "type": type_name,
               "field": F.default_field(type_name, field), "stale": float(stale),
               "qos": qos, "value_type": vtype}
        out.signals.append(sig)
        if direction == "sub":
            env[name] = E.Symbol(vtype, sub=True)
        else:
            pub[name] = sig


def forbidden_pub(topic, type_name):
    """Why a routine may not write `topic`; '' if it may."""
    if type_name.startswith(FORBIDDEN_PUB_TYPES):
        return (f"a routine does not write BARC's own messages ({type_name}): "
                "no signal arms the arm, releases a stop or changes a mode")
    if topic in FORBIDDEN_PUB_TOPICS or topic.startswith(FORBIDDEN_PUB_PREFIXES):
        return f"{topic} is one of BARC's own topics: a routine does not write it"
    return ""


def _literal_type(v):
    """The type a literal initial value fixes; None if it is not one."""
    if isinstance(v, bool):
        return E.BOOL
    if isinstance(v, (int, float)):
        return E.NUM
    if isinstance(v, str):
        return E.STR
    return None


def _read_variables(raw, out, env):
    if raw is None:
        return
    if not isinstance(raw, dict):
        out.header_problems.append("'variables:' is name: initial value, ...")
        return
    for name, v in raw.items():
        why = _name_problem(name, "variable")
        if why:
            out.header_problems.append(why)
            continue
        if name in env:
            out.header_problems.append(f"'{name}' is both a signal and a variable")
            continue
        t = _literal_type(v)
        if t is None:
            out.header_problems.append(
                f"variable '{name}': its initial value is a number, true/false or text")
            continue
        out.variables.append({"name": name, "type": t, "initial": E.literal(v),
                              "scope": "", "param": False})
        env[name] = E.Symbol(t)


def _read_subroutines(raw, out, env):
    """The `subroutines:` header: name -> {params, locals, returns, steps},
    params and locals as [(name, type, initial text)]. Their names go in
    `out.variables` with the subroutine as scope."""
    subs = {}
    if raw is None:
        return subs
    if not isinstance(raw, dict):
        out.header_problems.append("'subroutines:' is name: {params, steps, ...}")
        return subs
    for name, d in raw.items():
        why = _name_problem(name, "subroutine")
        if why:
            out.header_problems.append(why)
            continue
        if name in env:
            out.header_problems.append(f"'{name}' is both a subroutine and a signal or variable")
            continue
        if not isinstance(d, dict):
            out.header_problems.append(f"subroutine '{name}': write it as {{params, steps}}")
            continue
        extra = set(d) - SUB_KEYS
        if extra:
            out.header_problems.append(
                f"subroutine '{name}': unknown key(s) {', '.join(sorted(map(str, extra)))}")
            continue
        steps = d.get("steps")
        if not isinstance(steps, list):
            out.header_problems.append(f"subroutine '{name}': 'steps' is a list of steps")
            continue
        returns = d.get("returns") or ""
        if returns and returns not in RETURN_TYPES:
            out.header_problems.append(
                f"subroutine '{name}': 'returns' is one of {', '.join(RETURN_TYPES)}")
            continue
        sub = {"params": [], "locals": [], "returns": returns, "steps": steps,
               "entry": -1}
        ok = True
        seen = set()
        for group, is_param in (("params", True), ("locals", False)):
            raw_group = d.get(group) or {}
            if not isinstance(raw_group, dict):
                out.header_problems.append(f"subroutine '{name}': '{group}' is name: value, ...")
                ok = False
                continue
            for n, v in raw_group.items():
                why = _name_problem(n, "parameter" if is_param else "local")
                if why:
                    out.header_problems.append(f"subroutine '{name}': {why}")
                    ok = False
                    continue
                if n in seen:
                    out.header_problems.append(
                        f"subroutine '{name}': '{n}' is both a parameter and a local")
                    ok = False
                    continue
                t = _literal_type(v)
                if t is None:
                    out.header_problems.append(
                        f"subroutine '{name}': '{n}' starts as a number, true/false or "
                        "text, which fixes its type")
                    ok = False
                    continue
                seen.add(n)
                sub[group].append((n, t, E.literal(v)))
                out.variables.append({"name": n, "type": t, "initial": E.literal(v),
                                      "scope": name, "param": is_param})
        if ok:
            subs[name] = sub
    return subs


def _walk(points):
    """Every step of a list and of the blocks inside it."""
    for p in points or []:
        yield p
        if isinstance(p, dict):
            for key in BLOCK_KEYS:
                if isinstance(p.get(key), list):
                    yield from _walk(p[key])


def _declare_poses(points, out, env):
    """The names `read_pose` writes are pose variables, declared by being
    written: known to every expression of the routine, unknown until read."""
    for p in _walk(points):
        if not isinstance(p, dict) or p.get("action"):
            continue
        for key in ("read_pose", "capture"):
            name = p.get(key)
            if name is None or _name_problem(name, "pose"):
                continue            # said on the step
            if env.get(name) is None:
                env[name] = E.Symbol(E.POSE)
                out.variables.append({"name": name, "type": E.POSE, "initial": "",
                                      "scope": "", "param": False})


def _check_recursion(subs, out):
    """A subroutine may call others, never itself, directly or through
    another: a call can never nest without end."""
    calls = {}
    for name, sub in subs.items():
        calls[name] = [p["call"] for p in _walk(sub["steps"])
                       if isinstance(p, dict) and isinstance(p.get("call"), str)]
    state = {}

    def visit(name, path):
        state[name] = "open"
        for c in calls.get(name, []):
            if c not in subs:
                continue
            if state.get(c) == "open":
                loop = path[path.index(c):] + [c]
                out.header_problems.append(
                    f"subroutine '{c}' calls itself ({' > '.join(loop)}): "
                    "recursion is not allowed")
                subs[c]["recursive"] = True
            elif c not in state:
                visit(c, path + [c])
        state[name] = "done"

    for name in subs:
        if name not in state:
            visit(name, [name])


# ----------------------------------------------------------------------------
# The steps
# ----------------------------------------------------------------------------
class _Ctx:
    def __init__(self, out, env, pub, joint_names, home, subs):
        self.out, self.pub, self.subs = out, pub, subs
        self.joint_names, self.home = joint_names, list(home)
        self.routine_env = env
        self.env = env
        self.scope = ""          # the subroutine being compiled; '' the points
        self.sub = None
        self.loops = []          # [{"head": i, "breaks": [j, ...]}], innermost last
        self.calls = []          # (index of a CALL, subroutine)
        self.in_watch = False    # compiling the steps of a watch

    def read_watches(self, raw):
        """The `watch:` header: [{when, action, resume_when, resume, do}],
        action pause / stop / steps. Its conditions read the routine's names."""
        out = []
        for k, w in enumerate(raw):
            where = f"watch {k}"
            if not isinstance(w, dict):
                self.out.header_problems.append(f"{where}: write it as {{when: ..., do: [...]}}")
                continue
            extra = set(w) - WATCH_KEYS
            if extra:
                self.out.header_problems.append(
                    f"{where}: unknown key(s) {', '.join(sorted(map(str, extra)))}")
                continue
            if "when" not in w:
                self.out.header_problems.append(f"{where}: 'when' is missing")
                continue
            when = self._header_condition(where, "when", w["when"])
            do = w.get("do")
            if not isinstance(do, list) or not do:
                self.out.header_problems.append(f"{where}: 'do' is a list: [pause], [stop] "
                                                "or steps")
                continue
            action = ("pause" if do == ["pause"] else "stop" if do == ["stop"]
                      else "steps")
            resume_when = ""
            if "resume_when" in w:
                if action != "pause":
                    self.out.header_problems.append(f"{where}: 'resume_when' goes with "
                                                    "do: [pause]")
                    continue
                resume_when = self._header_condition(where, "resume_when", w["resume_when"])
            resume = False
            if "then" in w:
                if w["then"] != "resume" or action != "steps":
                    self.out.header_problems.append(
                        f"{where}: 'then' is 'resume', after steps of its own")
                    continue
                resume = True
            if when is None or resume_when is None:
                continue
            out.append({"when": when, "action": action, "resume_when": resume_when,
                        "resume": resume, "entry": -1, "do": do})
        return out

    def _header_condition(self, where, key, cond):
        if isinstance(cond, bool):
            return E.literal(cond)
        try:
            E.compile_expr(cond, self.routine_env, E.BOOL)
        except (E.ExprError, TypeError) as exc:
            self.out.header_problems.append(f"{where}: '{key}': {self._why(exc, cond)}")
            return None
        return cond

    def _guard(self, i, step, label, p):
        """`stop_when` and `capture` on a move: a guarded move. False after
        saying why not."""
        if "capture" in p and "stop_when" not in p:
            self.problem(i, label, "'capture' goes with 'stop_when'")
            return False
        if "stop_when" not in p:
            return True
        cond = self._condition(i, label, p["stop_when"])
        if not cond:
            return False
        step["stop_when"] = cond
        if "capture" in p:
            name = p["capture"]
            why = _name_problem(name, "capture")
            sym = self.env.get(name)
            if why:
                self.problem(i, label, why)
                return False
            if sym is None or sym.type != E.POSE or sym.sub:
                self.problem(i, label, f"'{name}' is already a {sym.type if sym else '?'} "
                             "signal or variable")
                return False
            step["capture"] = name
        step["label"] += f" (stop_when {cond})"
        return True

    def enter(self, name, sub):
        """Compile the steps that follow as subroutine `name`'s ('' the
        points): its parameters and locals first, then the routine's names."""
        self.scope, self.sub, self.loops = name, sub, []
        self.env = dict(self.routine_env)
        for n, t, _ in (sub["params"] + sub["locals"]) if sub else ():
            self.env[n] = E.Symbol(t)

    def add(self, step):
        step["scope"] = self.scope
        self.out.steps.append(step)
        return len(self.out.steps) - 1

    def problem(self, index, label, reason):
        self.out.step_problems.append((index, f"'{label}': {reason}"))

    def emit(self, points, depth, prefix):
        if not isinstance(points, list):
            self.out.header_problems.append("'points:' is a list of steps")
            return
        for i, p in enumerate(points):
            self.emit_one(p, depth, f"{prefix}{i}")

    def emit_block(self, p, key, depth, label):
        """The steps of block `key`, one level deeper."""
        self.emit(p.get(key) or [], depth + 1, f"{label} > {key} ")

    def emit_one(self, p, depth, label):
        if isinstance(p, str):
            word = p.strip()
            if word == "end":
                self.add(_step("logic", op="END", label="end", depth=depth))
            elif word == "home":
                src = {"name": "home", "motion": "PTP",
                       "joint_positions": [float(v) for v in self.home]}
                self.add(_step("move", src=src, label="home", depth=depth, home=True))
            elif word in ("break", "continue"):
                self.emit_loop_jump(word, depth, label)
            elif word == "return":
                self.emit_return({"return": None}, depth, label, [])
            elif word == "pause":
                self.add(_step("logic", op="PAUSE", label="pause", depth=depth))
            else:
                i = self.add(_step("logic", op="NONE", label=word, depth=depth))
                stage = LATER_STEPS.get(word)
                self.problem(i, word, f"comes in stage {stage} of routine logic (not built yet)"
                             if stage else "is not a step")
            return
        if not isinstance(p, dict):
            i = self.add(_step("logic", op="NONE", label=str(p), depth=depth))
            self.problem(i, label, "a step is a point, an action or a logic step")
            return
        if p.get("action"):
            self.add(_step("tool", src=p, label=str(p["action"]), depth=depth))
            return
        logic = [k for k in p if k in LOGIC_KEYS]
        later = [k for k in p if k in LATER_STEPS]
        if later:
            i = self.add(_step("logic", op="NONE", label=later[0], depth=depth))
            self.problem(i, p.get("name") or later[0],
                         f"'{later[0]}' comes in stage {LATER_STEPS[later[0]]} of routine "
                         "logic (not built yet)")
            return
        if not logic:
            self.emit_point(p, depth, label)
            return
        if len(logic) > 1:
            i = self.add(_step("logic", op="NONE", label=logic[0], depth=depth))
            self.problem(i, label, f"one step does one thing: {', '.join(logic)}")
            return
        key = logic[0]
        allowed = {key, "description"} | LOGIC_KEYS[key]
        extra = [k for k in p if k not in allowed]
        getattr(self, f"emit_{key}")(p, depth, label, extra)

    def _extra(self, i, label, extra):
        later = [k for k in extra if k in LATER_POINT_KEYS]
        if later:
            self.problem(i, label, f"'{later[0]}' comes in stage "
                         f"{LATER_POINT_KEYS[later[0]]} of routine logic (not built yet)")
            return True
        if extra:
            self.problem(i, label, f"unknown key(s) here: {', '.join(map(str, extra))}")
            return True
        return False

    # -- numbers that may be expressions -------------------------------------
    def _number(self, i, label, what, v, low=None, above=None, high=None):
        """The text of a number that may be an expression; None after saying
        why not. A literal is checked here against its range; an expression
        when it is worked out."""
        if isinstance(v, bool) or v is None:
            self.problem(i, label, f"'{what}' is a number or an expression")
            return None
        if isinstance(v, (int, float)):
            v = float(v)
            if ((low is not None and v < low) or (above is not None and v <= above)
                    or (high is not None and v > high)):
                rng = (f"above {above:g}" if above is not None else f"from {low:g}")
                if high is not None:
                    rng += f" up to {high:g}"
                self.problem(i, label, f"'{what}' is {v:g}: it goes {rng}")
                return None
            return E.literal(v)
        if isinstance(v, str):
            try:
                E.compile_expr(v, self.env, E.NUM)
            except E.ExprError as exc:
                self.problem(i, label, f"'{what}': " + self._why(exc, v))
                return None
            return v
        self.problem(i, label, f"'{what}' is a number or an expression")
        return None

    # -- a point ------------------------------------------------------------
    def emit_point(self, p, depth, label):
        name = p.get("name") or label
        step = _step("move", src=p, label=str(name), depth=depth)
        i = self.add(step)
        if not self._guard(i, step, name, p):
            return
        if "stop_when" in p:
            step["src"] = {k: v for k, v in p.items() if k not in GUARD_KEYS}
        joints = p.get("joint_positions")
        if isinstance(joints, list) and any(isinstance(v, str) for v in joints):
            self.problem(i, name, "a joint value is a number: computed joints are not in "
                         "the language (move to a pose, or use 'at' with a captured pose)")
            return
        if not _is_computed(p):
            return
        # A COMPUTED POINT: what is an expression travels in names/exprs, and
        # the point itself with 0 in its place, filled in when it is planned.
        src = {k: v for k, v in p.items() if k not in ("at",) + GUARD_KEYS}
        names, exprs = [], []
        if "at" in p:
            clash = [k for k in ("position", "orientation_rpy", "joint_positions",
                                 "work_frame", "coordinates") if p.get(k)]
            if clash:
                self.problem(i, name, f"'at' gives the whole pose: not with {', '.join(clash)}")
                return
            try:
                E.compile_expr(p["at"], self.env, E.POSE)
            except E.ExprError as exc:
                self.problem(i, name, "'at': " + self._why(exc, p["at"]))
                return
            names.append("at")
            exprs.append(p["at"])
            src["position"] = {"x": 0.0, "y": 0.0, "z": 0.0}
            src["orientation_rpy"] = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}
        system = str(p.get("coordinates", "CARTESIAN")).upper()
        if system != "CARTESIAN":
            self.problem(i, name, f"a computed point is cartesian, not {system}")
            return
        for k in POINT_NUMBERS:
            if isinstance(p.get(k), str):
                text = self._number(i, name, k, p[k])
                if text is None:
                    return
                names.append(k)
                exprs.append(text)
                src[k] = 0.0
        for group, keys in POINT_GROUPS.items():
            g = p.get(group)
            if not isinstance(g, dict):
                continue
            g2 = dict(g)
            for k, v in g.items():
                if k not in keys or not isinstance(v, str):
                    continue
                text = self._number(i, name, f"{group}.{k}", v)
                if text is None:
                    return
                names.append(f"{group}.{k}")
                exprs.append(text)
                g2[k] = 0.0
            src[group] = g2
        step["src"] = src
        step["names"], step["exprs"] = names, exprs

    # -- the logic steps ----------------------------------------------------
    def emit_wait(self, p, depth, label, extra):
        s = p["wait"]
        step = _step("logic", op="WAIT", depth=depth, label=f"wait {s}")
        i = self.add(step)
        if self._extra(i, label, extra):
            return
        text = self._number(i, label, "wait", s, low=0.0)
        if text is None:
            return
        if isinstance(s, str):
            step["exprs"] = [text]
            step["label"] = f"wait {s} s"
        else:
            step["seconds"] = float(s)
            step["label"] = f"wait {float(s):g} s"

    def emit_wait_until(self, p, depth, label, extra):
        cond = p["wait_until"]
        step = _step("logic", op="WAIT_UNTIL", depth=depth, label=f"wait_until {cond}")
        i = self.add(step)
        if self._extra(i, label, extra):
            return
        step["condition"] = self._condition(i, label, cond)
        timeout = p.get("timeout")
        on_timeout = p.get("on_timeout")
        if timeout is not None:
            text = self._number(i, label, "timeout", timeout, above=0.0)
            if text is None:
                return
            step["has_timeout"] = True
            if isinstance(timeout, str):
                step["exprs"] = [text]
                step["label"] += f" (timeout {timeout} s)"
            else:
                step["seconds"] = float(timeout)
                step["label"] += f" (timeout {float(timeout):g} s)"
        if on_timeout is None:
            return
        if timeout is None:
            self.problem(i, label, "'on_timeout' needs a 'timeout'")
            return
        if not isinstance(on_timeout, list) or not on_timeout:
            self.problem(i, label, "'on_timeout' is a list of steps")
            return
        # [WAIT_UNTIL -> T] [JUMP -> after] T: [on_timeout steps] after:
        self.out.one_to_one = False
        j = self.add(_step("logic", op="JUMP", depth=depth, label="(on_timeout: skip)"))
        step["jump_to"] = len(self.out.steps)
        self.emit_block(p, "on_timeout", depth, label)
        self.out.steps[j]["jump_to"] = len(self.out.steps)

    def _condition(self, i, label, cond):
        """The text of a boolean expression, '' after saying why not."""
        if isinstance(cond, bool):
            return E.literal(cond)
        if not isinstance(cond, str):
            self.problem(i, label, f"'{cond}' is not a condition")
            return ""
        try:
            E.compile_expr(cond, self.env, E.BOOL)
        except E.ExprError as exc:
            self.problem(i, label, self._why(exc, cond))
            return ""
        return cond

    def emit_if(self, p, depth, label, extra):
        cond = p["if"]
        step = _step("logic", op="BRANCH", depth=depth, label=f"if {cond}")
        i = self.add(step)
        if self._extra(i, label, extra):
            return
        step["condition"] = self._condition(i, label, cond)
        then, other = p.get("then"), p.get("else")
        if not isinstance(then, list):
            self.problem(i, label, "'if' needs 'then: [steps]'")
            return
        if other is not None and not isinstance(other, list):
            self.problem(i, label, "'else' is a list of steps")
            return
        # [BRANCH -> B] then [JUMP -> after] B: else after:
        self.out.one_to_one = False
        self.emit_block(p, "then", depth, label)
        if other:
            j = self.add(_step("logic", op="JUMP", depth=depth, label="(else: skip)"))
            step["jump_to"] = len(self.out.steps)
            self.emit_block(p, "else", depth, label)
            self.out.steps[j]["jump_to"] = len(self.out.steps)
        else:
            step["jump_to"] = len(self.out.steps)

    def emit_while(self, p, depth, label, extra):
        cond = p["while"]
        step = _step("logic", op="LOOP", depth=depth, label=f"while {cond}")
        i = self.add(step)
        if self._extra(i, label, extra):
            return
        step["condition"] = self._condition(i, label, cond)
        body = p.get("do")
        if not isinstance(body, list):
            self.problem(i, label, "'while' needs 'do: [steps]'")
            return
        if "max_passes" in p:
            m = p["max_passes"]
            if isinstance(m, (int, float)) and not isinstance(m, bool) and m != int(m):
                self.problem(i, label, f"'max_passes' is a whole number, not {m}")
                return
            text = self._number(i, label, "max_passes", m, low=1.0)
            if text is None:
                return
            step["exprs"] = [text]
            step["label"] += f" (max_passes {m})"
        # head: [LOOP -> after] body [JUMP -> head] after:
        self.out.one_to_one = False
        self.loops.append({"head": i, "breaks": []})
        self.emit_block(p, "do", depth, label)
        loop = self.loops.pop()
        self.add(_step("logic", op="JUMP", depth=depth, label="(while: again)", jump_to=i))
        after = len(self.out.steps)
        step["jump_to"] = after
        for j in loop["breaks"]:
            self.out.steps[j]["jump_to"] = after

    def emit_loop_jump(self, word, depth, label):
        i = self.add(_step("logic", op="JUMP", depth=depth, label=word))
        if not self.loops:
            self.problem(i, label, f"'{word}' is only inside a 'while'"
                         + (" of the same subroutine" if self.scope else ""))
            self.out.steps[i]["op"] = "NONE"
            return
        if word == "break":
            self.loops[-1]["breaks"].append(i)
        else:
            self.out.steps[i]["jump_to"] = self.loops[-1]["head"]

    def emit_call(self, p, depth, label, extra):
        name = p["call"]
        step = _step("logic", op="CALL", depth=depth, label=f"call {name}")
        i = self.add(step)
        if self._extra(i, label, extra):
            return
        sub = self.subs.get(name) if isinstance(name, str) else None
        if sub is None:
            self.problem(i, label, f"there is no subroutine '{name}'"
                         + (" (see the header's problems)" if isinstance(name, str) else ""))
            return
        self.out.one_to_one = False
        params = {n: t for n, t, _ in sub["params"]}
        args = p.get("args") or {}
        if not isinstance(args, dict):
            self.problem(i, label, "'args' is {parameter: value, ...}")
            return
        for n, v in args.items():
            if n not in params:
                self.problem(i, label, f"'{name}' has no parameter '{n}'"
                             + (f" (it has {', '.join(params)})" if params else ""))
                return
            text = self._value(i, label, n, params[n], v)
            if text is None:
                return
            step["names"].append(n)
            step["exprs"].append(text)
        result = p.get("result")
        if result is not None:
            if not sub["returns"]:
                self.problem(i, label, f"'{name}' returns nothing: no 'result' to keep")
                return
            sym = self.env.get(result) if isinstance(result, str) else None
            if sym is None or sym.sub or result == "tcp":
                self.problem(i, label, f"'result': '{result}' is not a variable of the routine")
                return
            if sym.type != sub["returns"]:
                self.problem(i, label, f"'result': '{result}' is a {sym.type}, '{name}' "
                             f"returns a {sub['returns']}")
                return
            step["text"] = result
        self.calls.append((i, name))

    def emit_return(self, p, depth, label, extra):
        v = p["return"]
        step = _step("logic", op="RETURN", depth=depth,
                     label="return" if v is None else f"return {v}")
        i = self.add(step)
        if self._extra(i, label, extra):
            return
        if self.sub is None:
            self.problem(i, label, "'return' is only inside a subroutine ('end' ends the "
                         "routine)" + (": a watch's steps end by themselves"
                                       if self.in_watch else ""))
            return
        want = self.sub["returns"]
        if v is None:
            if want:
                self.problem(i, label, f"'{self.scope}' returns a {want}: say which")
            return
        if not want:
            self.problem(i, label, f"'{self.scope}' returns nothing (no 'returns' in its "
                         "header)")
            return
        text = self._value(i, label, "return", want, v)
        if text is not None:
            step["exprs"] = [text]

    def emit_move_by(self, p, depth, label, extra):
        body = p["move_by"]
        step = _step("logic", op="MOVE_BY", depth=depth, label="move_by")
        i = self.add(step)
        if self._extra(i, label, extra):
            return
        if not isinstance(body, dict) or not body:
            self.problem(i, label, "'move_by' is {x, y, z, roll, pitch, yaw}: the ones given")
            return
        odd = [k for k in body if k not in MOVE_BY_AXES]
        if odd:
            self.problem(i, label, f"'move_by' takes {', '.join(MOVE_BY_AXES)}, not "
                         f"{', '.join(map(str, odd))}")
            return
        shown = []
        for k in MOVE_BY_AXES:
            if k in body:
                text = self._number(i, label, k, body[k])
                if text is None:
                    return
                step["names"].append(k)
                step["exprs"].append(text)
                shown.append(f"{k} {body[k]}")
        for k in ("velocity_scaling", "acceleration_scaling"):
            if k in p:
                text = self._number(i, label, k, p[k], above=0.0, high=1.0)
                if text is None:
                    return
                step["names"].append(k)
                step["exprs"].append(text)
        frame = p.get("frame", "base")
        if frame not in MOVE_BY_FRAMES:
            self.problem(i, label, f"'frame' is {' or '.join(MOVE_BY_FRAMES)}, not '{frame}'")
            return
        motion = str(p.get("motion", "LIN")).upper()
        if motion not in MOVE_BY_MOTIONS:
            self.problem(i, label, f"'motion' is {' or '.join(MOVE_BY_MOTIONS)} here, not "
                         f"'{p.get('motion')}'")
            return
        step["text"], step["motion"] = frame, motion
        step["label"] = f"move_by {', '.join(shown)}" + (" (tool)" if frame == "tool" else "")
        self._guard(i, step, label, p)

    def emit_set(self, p, depth, label, extra):
        body = p["set"]
        step = _step("logic", op="SET", depth=depth, label="set")
        i = self.add(step)
        if self._extra(i, label, extra):
            return
        if not isinstance(body, dict) or not body:
            self.problem(i, label, "'set' is {variable: value, ...}")
            return
        for name, v in body.items():
            sym = self.env.get(name)
            if sym is None or sym.sub or name == "tcp":
                what = ("a signal it reads" if sym is not None and sym.sub
                        else "read-only" if name == "tcp"
                        else "a signal: publish writes it" if name in self.pub
                        else "not a variable of the routine")
                self.problem(i, label, f"'{name}' is {what}")
                continue
            text = self._value(i, label, name, sym.type, v)
            if text is not None:
                step["names"].append(name)
                step["exprs"].append(text)
        step["label"] = "set " + ", ".join(step["names"])

    def emit_publish(self, p, depth, label, extra):
        body = p["publish"]
        step = _step("logic", op="PUBLISH", depth=depth, label="publish")
        i = self.add(step)
        if self._extra(i, label, extra):
            return
        if not isinstance(body, dict) or not body:
            self.problem(i, label, "'publish' is {signal: value, ...}")
            return
        for name, v in body.items():
            sig = self.pub.get(name)
            if sig is None:
                what = ("a signal it reads, not one it writes" if name in self.env
                        and self.env[name].sub else "not a 'pub' signal of the routine")
                self.problem(i, label, f"'{name}' is {what}")
                continue
            text = self._value(i, label, name, sig["value_type"], v)
            if text is not None:
                step["names"].append(name)
                step["exprs"].append(text)
        step["label"] = "publish " + ", ".join(step["names"])

    def emit_fail(self, p, depth, label, extra):
        why = p["fail"]
        i = self.add(_step("logic", op="FAIL", depth=depth, label=f"fail: {why}"))
        if self._extra(i, label, extra):
            return
        if not isinstance(why, str) or not why.strip():
            self.problem(i, label, "'fail' takes the reason, as text")
            return
        self.out.steps[i]["text"] = why.strip()

    def emit_read_pose(self, p, depth, label, extra):
        name = p["read_pose"]
        i = self.add(_step("logic", op="READ_POSE", depth=depth, label=f"read_pose {name}"))
        if self._extra(i, label, extra):
            return
        why = _name_problem(name, "pose")
        if why:
            self.problem(i, label, why)
            return
        sym = self.env.get(name)
        if sym is None or sym.type != E.POSE or sym.sub:
            self.problem(i, label, f"'{name}' is already a {sym.type if sym else '?'} "
                         "signal or variable")
            return
        self.out.steps[i]["names"] = [name]

    # -- values -------------------------------------------------------------
    def _value(self, i, label, name, want, v):
        """The expression text that gives `name` (of type `want`) the YAML
        value `v`, by the README's rule; None after saying why not."""
        where = f"'{name}': "
        if isinstance(v, dict):
            if set(v) != {"expr"}:
                self.problem(i, label, f"{where}a value is a literal or {{expr: ...}}")
                return None
            v = v["expr"]
            literal_text = False
        else:
            literal_text = want == E.STR and isinstance(v, str)
        if literal_text:
            return E.literal(v)
        if isinstance(v, bool) or isinstance(v, (int, float)):
            got = E.BOOL if isinstance(v, bool) else E.NUM
            if got != want:
                self.problem(i, label, f"{where}it is a {want}, given a {got}")
                return None
            return E.literal(v)
        try:
            E.compile_expr(v, self.env, want)
        except E.ExprError as exc:
            self.problem(i, label, where + self._why(exc, v))
            return None
        return v

    def _why(self, exc, text):
        """The checker's reason, better worded when the expression reads a
        signal the routine only writes."""
        try:
            names = E.parse(text).names()
        except E.ExprError:
            names = set()
        written = sorted(n for n in names if n in self.pub)
        if written:
            return (f"'{written[0]}' is a signal the routine writes, not one it reads "
                    "(declare a 'sub' to read it)")
        return str(exc)
