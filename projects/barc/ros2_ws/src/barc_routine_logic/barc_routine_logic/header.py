# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Reading the header of a routine file: the `signals:` and `variables:` blocks,
the `subroutines:` block, the names of the poses and the check that no
subroutine calls itself."""

import re

from barc_routine_logic import expr as E
from barc_routine_logic import fields as F
from barc_routine_logic.language import _name_problem

# The keys whose value is a list of steps.
BLOCK_KEYS = ("then", "else", "do", "on_timeout")

SUB_KEYS = {"params", "locals", "returns", "steps", "description"}
RETURN_TYPES = (E.NUM, E.BOOL, E.STR, E.POSE)

# Topics a routine may never write: BARC's own command and state paths. The
# runner adds the topics BARC's nodes listen to when the routine starts.
FORBIDDEN_PUB_TOPICS = ("/estop_button", "/jog_step", "/joint_states",
                        "/robot_description", "/clock", "/tf", "/tf_static")
FORBIDDEN_PUB_PREFIXES = ("/arm_", "/ui/", "/barc/")
FORBIDDEN_PUB_TYPES = ("barc_interfaces/", "arm_interfaces/")

QOS_NAMES = ("reliable", "best_effort", "latched")

SIGNAL_KEYS = {"sub", "pub", "type", "field", "stale", "qos"}


# ----------------------------------------------------------------------------
# The header
# ----------------------------------------------------------------------------
def _read_signals(raw, out, env, pub, resolve_type):
    """Read the `signals:` block into out.signals, declare each name in `env`
    and each `pub` signal in `pub`. Called once by compile_routine()."""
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
    """Read the `variables:` block into out.variables and declare each name in
    `env`, its type taken from the initial value. Called once by compile_routine()."""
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
        """Depth-first walk of the calls of `name`; `path` is the chain so far."""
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
