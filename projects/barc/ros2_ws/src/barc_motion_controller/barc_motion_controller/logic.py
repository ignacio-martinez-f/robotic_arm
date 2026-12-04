"""The state of a routine's logic while it runs: its variables, its signals,
its expressions, parsed once.

motion_controller's program counter walks the steps; for a logic step it asks
this class to decide (a condition), to compute (set), to write (publish) or
to remember a pose (read_pose). Nothing here moves the arm or waits: the node
does that, with its stop, pause and authority checks around it.

The expressions arrive as text in RoutineStep (routine_manager compiled them
with barc_routine_logic) and are parsed AGAIN here with the same module, at
the start of the routine: a text that no longer parses, or no longer fits its
types, refuses the routine before it moves, like any other problem.
"""

import time

from barc_interfaces.msg import RoutineStep, SignalDecl
from barc_routine_logic import expr as E

TYPES = {SignalDecl.VALUE_BOOLEAN: E.BOOL, SignalDecl.VALUE_NUMBER: E.NUM,
         SignalDecl.VALUE_STRING: E.STR, SignalDecl.VALUE_POSE: E.POSE}


class LogicError(RuntimeError):
    """A logic step could not go on: the routine fails, with this reason."""


class Logic:
    def __init__(self, steps, signals, variables, manager, tcp_reader,
                 clock=time.monotonic):
        """`manager` reads and writes the signals (signals.SignalManager);
        `tcp_reader()` gives where the arm is now as a pose dict, or None."""
        self._steps = steps
        self._manager = manager
        self._tcp = tcp_reader
        self._clock = clock
        self._signal_types = {s.name: TYPES[s.value_type] for s in signals}
        self._decls = list(variables)
        self.env = {"tcp": E.Symbol(E.POSE)}
        for s in signals:
            if s.direction == SignalDecl.DIR_SUB:
                self.env[s.name] = E.Symbol(TYPES[s.value_type], sub=True)
        for v in variables:
            self.env[v.name] = E.Symbol(TYPES[v.type])
        self.problems = []
        self._cond = {}
        self._exprs = {}
        self._initial = {}
        for v in variables:
            if v.initial:
                try:
                    self._initial[v.name] = E.compile_expr(v.initial, {}, TYPES[v.type])
                except E.ExprError as exc:
                    self.problems.append(f"variable '{v.name}': {exc}")
        for i, s in enumerate(steps):
            if s.kind != RoutineStep.KIND_LOGIC:
                continue
            label = s.label or f"step {i + 1}"
            try:
                if s.op == RoutineStep.OP_WAIT_UNTIL:
                    self._cond[i] = E.compile_expr(s.condition, self.env, E.BOOL)
                elif s.op in (RoutineStep.OP_SET, RoutineStep.OP_PUBLISH):
                    if len(s.names) != len(s.exprs):
                        raise E.ExprError("names and values do not pair up")
                    trees = []
                    for name, text in zip(s.names, s.exprs):
                        want = (self.env[name].type if s.op == RoutineStep.OP_SET
                                and name in self.env else self._signal_types.get(name))
                        if want is None:
                            raise E.ExprError(f"'{name}' is not declared")
                        trees.append(E.compile_expr(text, self.env, want, f"'{name}': "))
                    self._exprs[i] = trees
                elif s.op == RoutineStep.OP_NONE:
                    raise E.ExprError("this step cannot run")
            except E.ExprError as exc:
                self.problems.append(f"'{label}': {exc}")
        self.vars = {}
        self._t0 = clock()

    def reset(self):
        """The variables to their starting values: at the start of every lap
        (the owner, 2026-12-03). A pose is unknown until it is read."""
        self.vars = {}
        for v in self._decls:
            tree = self._initial.get(v.name)
            self.vars[v.name] = E.evaluate(tree, self.lookup) if tree is not None else None

    def start_clock(self):
        self._t0 = self._clock()

    def lookup(self, name):
        if name == "time()":
            return self._clock() - self._t0
        if name in self.vars:
            v = self.vars[name]
            return E.UNKNOWN if v is None else v
        if name == "tcp":
            pose = self._tcp()
            return E.UNKNOWN if pose is None else pose
        return self._manager.value(name)

    # -- the steps ----------------------------------------------------------
    def condition(self, i):
        """(true or false, the signals that were unknown) of a wait_until."""
        unknown = set()
        ok = E.condition(self._cond[i], self.lookup, unknown)
        return ok, unknown

    def do_set(self, i):
        s = self._steps[i]
        for name, tree in zip(s.names, self._exprs[i]):
            self.vars[name] = self._value(tree, name)

    def do_publish(self, i):
        s = self._steps[i]
        for name, tree in zip(s.names, self._exprs[i]):
            self._manager.publish(name, self._value(tree, name))

    def do_read_pose(self, i):
        name = self._steps[i].names[0]
        pose = self._tcp()
        if pose is None:
            raise LogicError("where the arm is cannot be read (no TF)")
        self.vars[name] = pose

    def _value(self, tree, name):
        try:
            return E.value(tree, self.lookup)
        except E.EvalError as exc:
            raise LogicError(f"'{name}': {exc}") from None
