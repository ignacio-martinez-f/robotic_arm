"""A routine file, read and compiled into the flat list of steps that runs.

routine_manager calls compile_routine() on a routine that uses signals or
logic steps. What comes out is what LoadRoutine serves: the signals and the
variables the routine declares, and its steps FLATTENED, with blocks turned
into jumps (a `wait_until` with `on_timeout` jumps over its block when the
condition comes, into it when the time runs out). motion_controller runs that
list with a program counter.

Every problem is found here, at load, and said with the step it is on, so a
routine that cannot run is refused before it moves and not halfway through.
Expressions travel as text: the runner parses them again with the same module,
which costs microseconds and keeps one meaning for each.

What a later stage brings (if/while, subroutines, computed points, watch,
guarded moves) is recognised and refused with the stage that brings it, so a
routine written ahead of the code says so instead of failing oddly.
"""

import re

from barc_routine_logic import expr as E
from barc_routine_logic import fields as F

# The steps of this stage, and the keys each one takes besides its own.
LOGIC_KEYS = {
    "wait": set(),
    "wait_until": {"timeout", "on_timeout"},
    "set": set(),
    "publish": set(),
    "fail": set(),
    "read_pose": set(),
}
BARE_WORDS = ("end", "home")

# What the plan's later stages bring: recognised, refused with their stage.
LATER_STEPS = {"if": 2, "while": 2, "break": 2, "continue": 2, "call": 2,
               "return": 2, "move_by": 2, "pause": 3}
LATER_POINT_KEYS = {"at": 2, "stop_when": 3, "capture": 3}
LATER_HEADER = {"subroutines": 2, "watch": 3}

# The keys a point's number may sit under, which from stage 2 may hold an
# expression: refused as text until then.
POINT_NUMBERS = ("velocity_scaling", "acceleration_scaling", "blend_radius",
                 "blend_percent", "dwell_time")

# The header keys this module reads, kept by routine_manager when it writes.
HEADER_KEYS = ("signals", "variables", "watch", "subroutines")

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
        self.variables = []      # dicts: name type initial (expression text)
        self.steps = []          # dicts, see _step()
        self.header_problems = []
        self.step_problems = []  # (index into steps, reason)
        self.one_to_one = True   # steps[i] is the file's points[i], for editing


def uses_logic(doc):
    """Whether a routine file uses anything of this module."""
    if any(k in doc for k in HEADER_KEYS):
        return True
    for p in doc.get("points") or []:
        if isinstance(p, str):
            return True
        if isinstance(p, dict) and not p.get("action") and (
                set(p) & (set(LOGIC_KEYS) | set(LATER_STEPS) | set(LATER_POINT_KEYS))):
            return True
    return False


def _step(kind, **kw):
    s = {"kind": kind, "op": "", "condition": "", "seconds": 0.0,
         "has_timeout": False, "names": [], "exprs": [], "jump_to": -1,
         "text": "", "label": "", "depth": 0, "src": None}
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
    points = doc.get("points") or []
    _declare_poses(points, out, env)

    ctx = _Ctx(out, env, pub, joint_names, home)
    ctx.emit(points, 0, "")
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
        if isinstance(v, bool):
            t = E.BOOL
        elif isinstance(v, (int, float)):
            t = E.NUM
        elif isinstance(v, str):
            t = E.STR
        else:
            out.header_problems.append(
                f"variable '{name}': its initial value is a number, true/false or text")
            continue
        out.variables.append({"name": name, "type": t, "initial": E.literal(v)})
        env[name] = E.Symbol(t)


def _declare_poses(points, out, env):
    """The names `read_pose` writes are pose variables, declared by being
    written: known to every expression of the routine, unknown until read."""
    for p in _walk(points):
        if isinstance(p, dict) and "read_pose" in p and not p.get("action"):
            name = p["read_pose"]
            if _name_problem(name, "pose"):
                continue            # said on the step
            sym = env.get(name)
            if sym is None:
                env[name] = E.Symbol(E.POSE)
                out.variables.append({"name": name, "type": E.POSE, "initial": ""})


def _walk(points):
    for p in points or []:
        yield p
        if isinstance(p, dict) and isinstance(p.get("on_timeout"), list):
            yield from _walk(p["on_timeout"])


# ----------------------------------------------------------------------------
# The steps
# ----------------------------------------------------------------------------
class _Ctx:
    def __init__(self, out, env, pub, joint_names, home):
        self.out, self.env, self.pub = out, env, pub
        self.joint_names, self.home = joint_names, list(home)

    def add(self, step):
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

    def emit_one(self, p, depth, path):
        label = f"step {path.replace('.on_timeout.', ' > ')}"
        if isinstance(p, str):
            word = p.strip()
            if word == "end":
                self.add(_step("logic", op="END", label="end", depth=depth))
            elif word == "home":
                src = {"name": "home", "motion": "PTP",
                       "joint_positions": [float(v) for v in self.home]}
                self.add(_step("move", src=src, label="home", depth=depth, home=True))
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
        if extra:
            self.problem(i, label, f"unknown key(s) here: {', '.join(map(str, extra))}")
            return True
        return False

    # -- a point ------------------------------------------------------------
    def emit_point(self, p, depth, label):
        i = self.add(_step("move", src=p, label=str(p.get("name") or label), depth=depth))
        name = p.get("name") or label
        for key, stage in LATER_POINT_KEYS.items():
            if key in p:
                self.problem(i, name, f"'{key}' comes in stage {stage} of routine logic "
                             "(not built yet)")
                return
        texts = [k for k in POINT_NUMBERS if isinstance(p.get(k), str)]
        for group in ("position", "orientation_rpy", "aux_position"):
            g = p.get(group)
            if isinstance(g, dict):
                texts += [f"{group}.{k}" for k, v in g.items() if isinstance(v, str)]
        if texts:
            self.problem(i, name, f"{', '.join(texts)}: expressions in a point come in "
                         "stage 2 of routine logic (not built yet)")

    # -- the logic steps ----------------------------------------------------
    def emit_wait(self, p, depth, label, extra):
        s = p["wait"]
        i = self.add(_step("logic", op="WAIT", depth=depth, label=f"wait {s}"))
        if self._extra(i, label, extra):
            return
        if isinstance(s, str):
            self.problem(i, label, "an expression in 'wait' comes in stage 2 of routine "
                         "logic: give the seconds as a number")
        elif isinstance(s, bool) or not isinstance(s, (int, float)) or s < 0:
            self.problem(i, label, "'wait' is seconds, a number from 0 up")
        else:
            self.out.steps[i]["seconds"] = float(s)
            self.out.steps[i]["label"] = f"wait {float(s):g} s"

    def emit_wait_until(self, p, depth, label, extra):
        cond = p["wait_until"]
        step = _step("logic", op="WAIT_UNTIL", depth=depth, label=f"wait_until {cond}")
        i = self.add(step)
        if self._extra(i, label, extra):
            return
        try:
            E.compile_expr(cond, self.env, E.BOOL)
            step["condition"] = cond if isinstance(cond, str) else E.literal(cond)
        except E.ExprError as exc:
            self.problem(i, label, self._why(exc, cond))
        timeout = p.get("timeout")
        on_timeout = p.get("on_timeout")
        if timeout is not None:
            if isinstance(timeout, str):
                self.problem(i, label, "an expression in 'timeout' comes in stage 2: give "
                             "the seconds as a number")
                return
            if isinstance(timeout, bool) or not isinstance(timeout, (int, float)) or timeout <= 0:
                self.problem(i, label, "'timeout' is seconds, a number above 0")
                return
            step["has_timeout"] = True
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
        self.emit(on_timeout, depth + 1, f"{label.split()[-1]}.on_timeout.")
        self.out.steps[j]["jump_to"] = len(self.out.steps)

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
