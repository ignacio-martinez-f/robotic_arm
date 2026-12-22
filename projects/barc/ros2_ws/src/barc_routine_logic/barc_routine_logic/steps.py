# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Turning the steps of a routine into the flat list that runs, with its jumps.

WHY ONE FILE
  This is one class because its emitters share the state of
  one compilation: `out` (what is built), `env` (the names in scope), `loops`,
  `calls` and `scope`. Each emitter reads and changes that state, so dividing
  the class would pass it around or split one compilation across files.
"""

from barc_routine_logic import expr as E
from barc_routine_logic.language import (
    GUARD_KEYS,
    LATER_POINT_KEYS,
    LATER_STEPS,
    LOGIC_KEYS,
    POINT_GROUPS,
    POINT_NUMBERS,
    _is_computed,
    _name_problem,
    _step,
)

# A reaction of the `watch:` header.
WATCH_KEYS = {"when", "do", "then", "resume_when", "description"}

MOVE_BY_AXES = ("x", "y", "z", "roll", "pitch", "yaw")
MOVE_BY_FRAMES = ("base", "tool")
MOVE_BY_MOTIONS = ("LIN", "PTP")


# ----------------------------------------------------------------------------
# The steps
# ----------------------------------------------------------------------------
class _Ctx:
    """The state of one compilation: the flat list being built, the names in
    scope, the open loops and calls. compile_routine() makes one and calls
    emit() on the points, the subroutines and the steps of the watches.
    """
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
        """Every step of the list `points`, in order. `prefix` starts each label."""
        if not isinstance(points, list):
            self.out.header_problems.append("'points:' is a list of steps")
            return
        for i, p in enumerate(points):
            self.emit_one(p, depth, f"{prefix}{i}")

    def emit_block(self, p, key, depth, label):
        """The steps of block `key`, one level deeper."""
        self.emit(p.get(key) or [], depth + 1, f"{label} > {key} ")

    def emit_one(self, p, depth, label):
        """One step `p` of the file (a word, a point, an action or a logic step),
        sent to its emitter. Called by emit() for each item of a list of steps."""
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
                # NOT WIRED IN (the LATER_STEPS branch). LATER_STEPS is empty,
                # so a bare word is always "not a step". The branch was meant
                # to refuse a recognised word that is not built yet, naming
                # the part that will bring it. Missing: a word listed in
                # LATER_STEPS.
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
        # NOT WIRED IN. LATER_STEPS is empty, so `later` is always empty. This
        # branch was meant to refuse a keyed step whose key is recognised but
        # not built yet. Missing: a key listed in LATER_STEPS.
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
        # NOT WIRED IN. LATER_POINT_KEYS is empty, so `later` is always empty.
        # This branch was meant to refuse a point key that is recognised but
        # not built yet, naming the part that will bring it. Missing: a key
        # listed in LATER_POINT_KEYS.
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
        """A point: a plain move, or a computed one whose expressions travel in
        names/exprs. Called by emit_one() for a step with no logic key."""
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
        """`wait: seconds` (a number or an expression), as one WAIT step."""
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
        """`wait_until: condition`, with its optional timeout and the steps of
        `on_timeout`, as a WAIT_UNTIL that jumps to them when it times out."""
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
        """`if` with `then` and optional `else`, as a BRANCH and its jumps."""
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
        """`while` with `do` and optional `max_passes`, as a LOOP, its body and a
        jump back; the `break`s of the body are filled in once its end is known."""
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
        """`break` or `continue` as a JUMP; a problem when no `while` of the same
        subroutine is open."""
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
        """`call` of a subroutine with its `args` and optional `result`. The jump
        to the subroutine's entry is filled in at the end (see `calls`)."""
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
        """`return`, bare or with a value, as a RETURN; only inside a subroutine,
        and its value must match the subroutine's `returns`."""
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
        """`move_by`: a relative move in the base or tool frame, each axis a
        number or an expression, as one MOVE_BY step."""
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
        """`set`: assigns values to variables of the routine, as one SET step."""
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
        """`publish`: writes values to the routine's `pub` signals, as one PUBLISH
        step."""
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
        """`read_pose`: keeps the pose of the tool in a pose name, as a READ_POSE
        step."""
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
        value `v`, by the rule that a value is a literal or `{expr: ...}`; None after saying why not."""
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
