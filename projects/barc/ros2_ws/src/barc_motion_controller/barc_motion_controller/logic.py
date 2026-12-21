# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The state of a routine's logic while it runs: its variables, its signals,
its expressions parsed once, and its call stack.

motion_controller's program counter walks the steps; for a logic step it asks
this class to decide (a condition, a loop), to compute (set, a computed
number), to write (publish), to remember a pose (read_pose) or to enter and
leave a subroutine (call, return). Nothing here moves the arm or waits: the
node does that, with its stop, pause and authority checks around it.

The expressions arrive as text in RoutineStep (routine_manager compiled them
with barc_routine_logic) and are parsed AGAIN here with the same module, at
the start of the routine, each with the names of its own scope (the routine's,
plus a subroutine's parameters and locals): a text that no longer parses, or
no longer fits its types, refuses the routine before it moves, like any other
problem.
"""

import time

from barc_interfaces.msg import RoutineStep, SignalDecl
from barc_routine_logic import expr as E

TYPES = {SignalDecl.VALUE_BOOLEAN: E.BOOL, SignalDecl.VALUE_NUMBER: E.NUM,
         SignalDecl.VALUE_STRING: E.STR, SignalDecl.VALUE_POSE: E.POSE}

# A pass of a `while` that neither moves nor waits takes at least this long
# [s], so a loop that only computes cannot spin the node.
MIN_PASS = 0.010

MOVE_BY_NAMES = ("x", "y", "z", "roll", "pitch", "yaw", "velocity_scaling",
                 "acceleration_scaling")


class LogicError(RuntimeError):
    """A logic step could not go on: the routine fails, with this reason."""


class _Frame:
    """One call: the subroutine's own names, where to go back, and the
    counters of its loops."""

    def __init__(self, scope="", back=-1, result="", watch=False):
        self.scope, self.back, self.result = scope, back, result
        self.watch = watch       # the steps of a watch, not a call
        self.locals = {}
        self.loops = {}          # head -> [passes, activity mark, time of the pass]


class Logic:
    """The logic steps of one routine, run on the node side: conditions, loops,
    variables, subroutine calls, watches and guards. Built at the start of the
    routine and driven by the program counter in logic_steps.py and
    routines.py."""

    def __init__(self, steps, signals, variables, manager, tcp_reader,
                 clock=time.monotonic, watches=()):
        """`manager` reads and writes the signals (signals.SignalManager);
        `tcp_reader()` gives where the arm is now as a pose dict, or None;
        `watches` the routine's WatchDecl."""
        self._steps = steps
        self._manager = manager
        self._tcp = tcp_reader
        self._clock = clock
        self._signal_types = {s.name: TYPES[s.value_type] for s in signals}
        self._decls = [v for v in variables if not v.scope]
        self.env = {"tcp": E.Symbol(E.POSE)}
        for s in signals:
            if s.direction == SignalDecl.DIR_SUB:
                self.env[s.name] = E.Symbol(TYPES[s.value_type], sub=True)
        for v in self._decls:
            self.env[v.name] = E.Symbol(TYPES[v.type])
        # Each subroutine's names: the routine's, then its own over them.
        self._envs = {"": self.env}
        self._scoped = {}                  # scope -> [(name, initial tree)]
        self.problems = []
        self._initial = {}
        for v in variables:
            env = self._envs.setdefault(v.scope, dict(self.env)) if v.scope else None
            tree = None
            if v.initial:
                try:
                    tree = E.compile_expr(v.initial, {}, TYPES[v.type])
                except E.ExprError as exc:
                    self.problems.append(f"variable '{v.name}': {exc}")
            if v.scope:
                env[v.name] = E.Symbol(TYPES[v.type])
                self._scoped.setdefault(v.scope, []).append((v.name, tree))
            elif tree is not None:
                self._initial[v.name] = tree
        self._cond = {}
        self._exprs = {}
        self._guards = {}                  # step -> its stop_when
        self._watches = []                 # (when, resume_when or None)
        for k, w in enumerate(watches):
            try:
                self._watches.append((
                    E.compile_expr(w.when, self.env, E.BOOL),
                    E.compile_expr(w.resume_when, self.env, E.BOOL) if w.resume_when else None))
            except E.ExprError as exc:
                self.problems.append(f"watch {k}: {exc}")
        self.left_watch = False            # the last RETURN ended a watch's steps
        for i, s in enumerate(steps):
            label = s.label or f"step {i + 1}"
            try:
                self._parse(i, s)
            except E.ExprError as exc:
                self.problems.append(f"'{label}': {exc}")
        self.vars = {}
        self._frames = [_Frame()]
        self._t0 = clock()

    def _parse(self, i, s):
        """Compile the expressions of step `i` against the names of its scope and keep
        them for run time; raises ExprError when one does not fit."""
        R = RoutineStep
        env = self._envs.get(s.scope)
        if env is None:
            raise E.ExprError(f"its subroutine '{s.scope}' is not declared")
        paired = s.kind == R.KIND_MOVE or s.op in (R.OP_SET, R.OP_PUBLISH, R.OP_CALL,
                                                   R.OP_MOVE_BY)
        if paired and len(s.names) != len(s.exprs):
            raise E.ExprError("names and values do not pair up")
        if s.stop_when:
            self._guards[i] = E.compile_expr(s.stop_when, env, E.BOOL, "'stop_when': ")
        if s.capture and (s.capture not in env or env[s.capture].type != E.POSE):
            raise E.ExprError(f"'{s.capture}' is not a pose variable")
        if s.kind == R.KIND_MOVE:
            if s.exprs:
                self._exprs[i] = [E.compile_expr(t, env, E.POSE if n == "at" else E.NUM,
                                                 f"'{n}': ")
                                  for n, t in zip(s.names, s.exprs)]
            return
        if s.kind != R.KIND_LOGIC:
            return
        if s.op in (R.OP_WAIT_UNTIL, R.OP_BRANCH, R.OP_LOOP):
            self._cond[i] = E.compile_expr(s.condition, env, E.BOOL)
        if s.op in (R.OP_WAIT, R.OP_WAIT_UNTIL, R.OP_LOOP, R.OP_MOVE_BY):
            self._exprs[i] = [E.compile_expr(t, env, E.NUM) for t in s.exprs]
        elif s.op in (R.OP_SET, R.OP_PUBLISH):
            trees = []
            for name, text in zip(s.names, s.exprs):
                want = (env[name].type if s.op == R.OP_SET and name in env
                        else self._signal_types.get(name))
                if want is None:
                    raise E.ExprError(f"'{name}' is not declared")
                trees.append(E.compile_expr(text, env, want, f"'{name}': "))
            self._exprs[i] = trees
        elif s.op == R.OP_CALL:
            callee = self._callee(i)
            cenv = self._envs.get(callee, {})
            trees = []
            for name, text in zip(s.names, s.exprs):
                sym = cenv.get(name)
                if sym is None or name not in dict(self._scoped.get(callee, [])):
                    raise E.ExprError(f"'{callee}' has no parameter '{name}'")
                trees.append(E.compile_expr(text, env, sym.type, f"'{name}': "))
            self._exprs[i] = trees
            if s.text and s.text not in env:
                raise E.ExprError(f"'{s.text}' is not a variable here")
        elif s.op == R.OP_RETURN:
            self._exprs[i] = [E.compile_expr(t, env) for t in s.exprs]
        elif s.op == R.OP_NONE:
            raise E.ExprError("this step cannot run")

    def _callee(self, i):
        j = self._steps[i].jump_to
        if not 0 <= j < len(self._steps):
            raise E.ExprError("its subroutine is not in the routine")
        return self._steps[j].scope

    def reset(self):
        """The variables to their starting values: at the start of every lap.
        A pose is unknown until it is read."""
        self._frames = [_Frame()]
        self.vars = {}
        for v in self._decls:
            tree = self._initial.get(v.name)
            self.vars[v.name] = E.evaluate(tree, self.lookup) if tree is not None else None

    def start_clock(self):
        self._t0 = self._clock()

    @property
    def depth(self):
        """How many calls deep the routine is (0: in its points)."""
        return len(self._frames) - 1

    def lookup(self, name):
        """The current value of a name: time(), a variable, tcp or a signal;
        UNKNOWN when it has none yet."""
        if name == "time()":
            return self._clock() - self._t0
        frame = self._frames[-1]
        for table in (frame.locals, self.vars):
            if name in table:
                v = table[name]
                return E.UNKNOWN if v is None else v
        if name == "tcp":
            pose = self._tcp()
            return E.UNKNOWN if pose is None else pose
        return self._manager.value(name)

    def _assign(self, name, value):
        frame = self._frames[-1]
        (frame.locals if name in frame.locals else self.vars)[name] = value

    # -- the steps ----------------------------------------------------------
    def condition(self, i):
        """(true or false, the signals that were unknown) of the step's
        condition: unknown reads false where it appears."""
        unknown = set()
        ok = E.condition(self._cond[i], self.lookup, unknown)
        return ok, unknown

    def number(self, i, k=0, what=""):
        """The value of the step's k-th expression, a number."""
        try:
            return E.value(self._exprs[i][k], self.lookup)
        except E.EvalError as exc:
            raise LogicError(f"{what}{exc}") from None

    def seconds(self, i, what):
        """The seconds of a wait or a timeout: its literal, or its expression
        worked out now."""
        s = self._steps[i]
        if not s.exprs:
            return s.seconds
        v = self.number(i, 0, f"'{what}': ")
        if v < 0 or (what == "timeout" and v <= 0):
            raise LogicError(f"'{what}' came out {v:g} s: it is "
                             + ("above 0" if what == "timeout" else "from 0 up"))
        return v

    def loop(self, i, again, activity):
        """The head of a `while`, reached by falling into it (`again` False)
        or by its own jump back. ("in", 0), ("out", 0), or ("max", passes);
        "in" may come with the seconds to sleep first, the floor of a pass
        that neither moved nor waited (`activity` counts the node's moves
        and waits)."""
        frame = self._frames[-1]
        now = self._clock()
        mark = frame.loops.get(i)
        if not again or mark is None:
            mark = frame.loops[i] = [0, activity, now]
        sleep = 0.0
        if again and mark[1] == activity:
            sleep = max(0.0, MIN_PASS - (now - mark[2]))
        if self._steps[i].exprs:
            top = self.number(i, 0, "'max_passes': ")
            if mark[0] >= top:
                return "max", mark[0]
        ok, _ = self.condition(i)
        if not ok:
            return "out", 0
        mark[0] += 1
        mark[1], mark[2] = activity, now + sleep
        return "in", sleep

    def do_set(self, i):
        s = self._steps[i]
        for name, tree in zip(s.names, self._exprs[i]):
            self._assign(name, self._value(tree, name))

    def do_publish(self, i):
        s = self._steps[i]
        for name, tree in zip(s.names, self._exprs[i]):
            self._manager.publish(name, self._value(tree, name))

    def do_read_pose(self, i):
        name = self._steps[i].names[0]
        pose = self._tcp()
        if pose is None:
            raise LogicError("where the arm is cannot be read (no TF)")
        self._assign(name, pose)

    def do_call(self, i):
        """Enter the subroutine: its parameters from the arguments (worked out
        here, in the caller's names) or their defaults, its locals afresh.
        Gives the step to go on at."""
        s = self._steps[i]
        callee = self._callee(i)
        if len(self._frames) > 64:
            raise LogicError("calls nest too deep")
        names = {}
        for name, tree in self._scoped.get(callee, []):
            names[name] = E.evaluate(tree, self.lookup) if tree is not None else None
        for name, tree in zip(s.names, self._exprs[i]):
            names[name] = self._value(tree, name)
        frame = _Frame(callee, i + 1, s.text)
        frame.locals = names
        self._frames.append(frame)
        return s.jump_to

    def do_return(self, i):
        """Leave the subroutine, its value (if it gives one) into the
        caller's result. Gives the step to go on at."""
        s = self._steps[i]
        if len(self._frames) < 2:
            raise LogicError("'return' outside a subroutine")
        value = self._value(self._exprs[i][0], "return") if s.exprs else None
        frame = self._frames.pop()
        self.left_watch = frame.watch
        if frame.result:
            if value is None:
                raise LogicError(f"'{frame.scope}' ended without 'return <value>', and its "
                                 f"result goes into '{frame.result}'")
            self._assign(frame.result, value)
        return frame.back

    def enter_watch(self, back):
        """Run a watch's steps, in the routine's names, as a call that goes
        back to `back` when they end."""
        self._frames.append(_Frame("", back, "", watch=True))

    def _quiet(self, tree):
        """A condition checked from a callback: false on unknown, and false
        too (not an exception) on a value that cannot be worked out."""
        try:
            return bool(E.condition(tree, self.lookup))
        except E.EvalError:
            return False

    def watch_when(self, k):
        return self._quiet(self._watches[k][0])

    def watch_resume(self, k):
        tree = self._watches[k][1]
        return tree is not None and self._quiet(tree)

    @property
    def watch_count(self):
        return len(self._watches)

    def guard(self, i):
        """Whether the guarded move `i` must stop now."""
        tree = self._guards.get(i)
        return tree is not None and self._quiet(tree)

    def set_pose(self, name, pose):
        self._assign(name, pose)

    def move_by(self, i):
        """The amounts of a move_by, worked out now: {name: number}."""
        s = self._steps[i]
        out = {}
        for k, name in enumerate(s.names):
            if name not in MOVE_BY_NAMES:
                raise LogicError(f"'move_by' does not take '{name}'")
            out[name] = self.number(i, k, f"'{name}': ")
        for k in ("velocity_scaling", "acceleration_scaling"):
            if k in out and not 0.0 < out[k] <= 1.0:
                raise LogicError(f"'{k}' came out {out[k]:g}: it goes above 0 up to 1")
        return out

    def point(self, i):
        """The numbers of a computed point, worked out now: {name: value}, a
        pose dict for "at"."""
        s = self._steps[i]
        out = {}
        for k, name in enumerate(s.names):
            try:
                out[name] = E.value(self._exprs[i][k], self.lookup)
            except E.EvalError as exc:
                raise LogicError(f"'{name}': {exc}") from None
        return out

    def _value(self, tree, name):
        try:
            return E.value(tree, self.lookup)
        except E.EvalError as exc:
            raise LogicError(f"'{name}': {exc}") from None
