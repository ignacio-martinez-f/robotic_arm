# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The expression language of routines: parse, check, evaluate.

A small language, NOT Python: nothing here reaches `eval`. An expression reads
signals, variables, poses and the time, and computes a value; it cannot call
anything, import anything or write anything. The grammar, the types and the
rule for unknown values are written for the operator in
docs/en/packages/barc_routine_manager.md ("Expressions"); this module is that
text in code, and the tests hold the two together.

WHY ONE FILE
  The tokenizer, the parser, the checker and the evaluator share one tree type
  (`Node`) and one set of tables (types, functions, keywords). Other packages
  use the module as one namespace (`from barc_routine_logic import expr as E`:
  `E.compile_expr`, `E.Symbol`, `E.RESERVED`, `E.UNKNOWN`...), so dividing it
  would break that import or split a type across files.

Three steps, kept apart because they happen at different times:

  parse(text)            -> a tree, or ExprError (at load)
  check(tree, env)       -> its type, or ExprError (at load)
  evaluate(tree, lookup) -> a value, UNKNOWN, or EvalError (while running)

UNKNOWN VALUES. A signal with no message yet, or stale, evaluates to UNKNOWN.
UNKNOWN does not reach a decision as a third truth value: the comparison or
boolean reference it appears in is false, RIGHT WHERE IT APPEARS. So
`not deadman` is true when the dead-man is lost, and a watch on it fires. An
UNKNOWN that reaches a number or a string the routine needs (a value to
publish, a coordinate) is an EvalError: there is nothing to fall back on.
"""

import math

BOOL = "boolean"
NUM = "number"
STR = "string"
POSE = "pose"

# What a pose holds, and the type of each field.
POSE_FIELDS = {
    "x": NUM, "y": NUM, "z": NUM,
    "roll": NUM, "pitch": NUM, "yaw": NUM,
    "j1": NUM, "j2": NUM, "j3": NUM, "j4": NUM, "j5": NUM, "j6": NUM,
    "stamp": NUM, "hit": BOOL,
}

# The functions, by name: (minimum args, maximum args or None).
FUNCTIONS = {
    "known": (1, 1), "abs": (1, 1), "floor": (1, 1), "ceil": (1, 1),
    "sqrt": (1, 1), "round": (1, 2), "min": (2, None), "max": (2, None),
    "clamp": (3, 3), "pow": (2, 2), "hypot": (2, 2),
    "sin": (1, 1), "cos": (1, 1), "tan": (1, 1),
    "asin": (1, 1), "acos": (1, 1), "atan2": (2, 2),
    "deg": (1, 1), "rad": (1, 1), "str": (1, 2),
    "contains": (2, 2), "startswith": (2, 2), "time": (0, 0),
}

KEYWORDS = {"and", "or", "not", "true", "false", "pi"}

# Every word a signal, a variable, a pose or a subroutine may not be called:
# the language's own words (see "Expressions" in
# docs/en/packages/barc_routine_manager.md), the functions and the keywords.
RESERVED = KEYWORDS | set(FUNCTIONS) | {
    "if", "then", "else", "elif", "while", "do", "max_passes", "break",
    "continue", "wait", "wait_until", "timeout", "on_timeout", "set",
    "publish", "home", "end", "fail", "pause", "call", "args", "result",
    "return", "subroutines", "params", "locals", "returns", "move_by",
    "frame", "read_pose", "at", "tcp", "watch", "when", "resume_when",
    "stop_when", "capture", "expr", "signals", "variables",
}


class ExprError(ValueError):
    """The expression cannot be used: its text or its types. Found at load."""


class EvalError(RuntimeError):
    """The expression could not give a value while running."""


class _Unknown:
    """The value of a signal nobody has heard from lately."""

    _instance = None

    def __new__(cls):
        if cls._instance is None:
            cls._instance = super().__new__(cls)
        return cls._instance

    def __repr__(self):
        return "UNKNOWN"

    def __bool__(self):
        # Never used as a truth value by accident: the evaluator turns it into
        # False on purpose, where the rule says.
        raise TypeError("UNKNOWN has no truth value")


UNKNOWN = _Unknown()


# ----------------------------------------------------------------------------
# Tokens
# ----------------------------------------------------------------------------
_OPS2 = ("==", "!=", "<=", ">=")
_OPS1 = "<>+-*/%(),."


def _tokens(text):
    """(kind, value, column) for each token; kind is num, str, name or op."""
    out = []
    i, n = 0, len(text)
    while i < n:
        c = text[i]
        if c.isspace():
            i += 1
            continue
        start = i
        if c.isdigit() or (c == "." and i + 1 < n and text[i + 1].isdigit()):
            while i < n and text[i].isdigit():
                i += 1
            if i < n and text[i] == ".":
                i += 1
                while i < n and text[i].isdigit():
                    i += 1
            if i < n and text[i] in "eE":
                j = i + 1
                if j < n and text[j] in "+-":
                    j += 1
                if j < n and text[j].isdigit():
                    i = j
                    while i < n and text[i].isdigit():
                        i += 1
            out.append(("num", float(text[start:i]), start))
            continue
        if c.isalpha() or c == "_":
            while i < n and (text[i].isalnum() or text[i] == "_"):
                i += 1
            out.append(("name", text[start:i], start))
            continue
        if c in "\"'":
            quote, i, chars = c, i + 1, []
            while True:
                if i >= n:
                    raise ExprError(f"text opened at column {start + 1} is never closed")
                ch = text[i]
                if ch == "\\" and i + 1 < n and text[i + 1] in "\"'\\":
                    chars.append(text[i + 1])
                    i += 2
                    continue
                if ch == quote:
                    i += 1
                    break
                chars.append(ch)
                i += 1
            out.append(("str", "".join(chars), start))
            continue
        if text[i:i + 2] in _OPS2:
            out.append(("op", text[i:i + 2], start))
            i += 2
            continue
        if c in _OPS1:
            out.append(("op", c, start))
            i += 1
            continue
        if c == "=":
            raise ExprError(f"'=' at column {start + 1}: compare with '=='")
        raise ExprError(f"'{c}' at column {start + 1} is not part of the language")
    out.append(("end", None, n))
    return out


# ----------------------------------------------------------------------------
# The tree
# ----------------------------------------------------------------------------
class Node:
    """One node of an expression. `kind` says which; `type` is set by check()."""

    __slots__ = ("kind", "value", "args", "type")

    def __init__(self, kind, value=None, args=()):
        self.kind = kind        # lit, name, field, not, neg, bin, call
        self.value = value
        self.args = tuple(args)
        self.type = None

    def names(self):
        """Every name the expression reads (signals, variables, poses)."""
        out = set()
        if self.kind in ("name", "field"):
            out.add(self.value if self.kind == "name" else self.value[0])
        for a in self.args:
            out |= a.names()
        return out


class _Parser:
    """Recursive-descent parser: one method per level of precedence, from
    `or` down to a primary. parse() makes one per text."""
    def __init__(self, text):
        self.text = text
        self.toks = _tokens(text)
        self.i = 0

    def peek(self):
        return self.toks[self.i]

    def take(self):
        t = self.toks[self.i]
        self.i += 1
        return t

    def accept(self, kind, value=None):
        t = self.peek()
        if t[0] == kind and (value is None or t[1] == value):
            self.i += 1
            return t
        return None

    def expect(self, value):
        t = self.peek()
        if t[0] == "op" and t[1] == value:
            self.i += 1
            return t
        raise ExprError(f"expected '{value}' at column {t[2] + 1}, found "
                        f"{self._show(t)}")

    @staticmethod
    def _show(t):
        if t[0] == "end":
            return "the end"
        if t[0] == "str":
            return f'"{t[1]}"'
        if t[0] == "num":
            return f"{t[1]:g}"
        return f"'{t[1]}'"

    def parse(self):
        if self.peek()[0] == "end":
            raise ExprError("the expression is empty")
        node = self.or_expr()
        t = self.peek()
        if t[0] != "end":
            raise ExprError(f"unexpected {self._show(t)} at column {t[2] + 1}")
        return node

    def or_expr(self):
        node = self.and_expr()
        while self.accept("name", "or"):
            node = Node("bin", "or", (node, self.and_expr()))
        return node

    def and_expr(self):
        node = self.not_expr()
        while self.accept("name", "and"):
            node = Node("bin", "and", (node, self.not_expr()))
        return node

    def not_expr(self):
        if self.accept("name", "not"):
            return Node("not", None, (self.not_expr(),))
        return self.comparison()

    def comparison(self):
        """A sum, optionally compared with a second one; comparisons do not chain."""
        node = self.sum()
        t = self.peek()
        if t[0] == "op" and t[1] in ("==", "!=", "<", "<=", ">", ">="):
            self.i += 1
            node = Node("bin", t[1], (node, self.sum()))
            t2 = self.peek()
            if t2[0] == "op" and t2[1] in ("==", "!=", "<", "<=", ">", ">="):
                raise ExprError(f"comparisons do not chain (column {t2[2] + 1}): "
                                "write 'a < b and b < c'")
        return node

    def sum(self):
        node = self.product()
        while True:
            t = self.peek()
            if t[0] == "op" and t[1] in "+-" and len(t[1]) == 1:
                self.i += 1
                node = Node("bin", t[1], (node, self.product()))
            else:
                return node

    def product(self):
        node = self.unary()
        while True:
            t = self.peek()
            if t[0] == "op" and t[1] in ("*", "/", "%"):
                self.i += 1
                node = Node("bin", t[1], (node, self.unary()))
            else:
                return node

    def unary(self):
        if self.accept("op", "-"):
            return Node("neg", None, (self.unary(),))
        return self.primary()

    def primary(self):
        """A literal, a parenthesised expression, a function call, a name or a
        `name.field`."""
        t = self.take()
        kind, value, col = t
        if kind == "num":
            return Node("lit", value)
        if kind == "str":
            return Node("lit", value)
        if kind == "op" and value == "(":
            node = self.or_expr()
            self.expect(")")
            return node
        if kind == "name":
            if value == "true":
                return Node("lit", True)
            if value == "false":
                return Node("lit", False)
            if value == "pi":
                return Node("lit", math.pi)
            if value in ("and", "or", "not"):
                raise ExprError(f"'{value}' at column {col + 1} needs something "
                                "before it")
            if value in FUNCTIONS:
                self.expect("(")
                args = []
                if not self.accept("op", ")"):
                    args.append(self.or_expr())
                    while self.accept("op", ","):
                        args.append(self.or_expr())
                    self.expect(")")
                lo, hi = FUNCTIONS[value]
                if len(args) < lo or (hi is not None and len(args) > hi):
                    want = (f"{lo}" if lo == hi else f"{lo} or more" if hi is None
                            else f"{lo} to {hi}")
                    raise ExprError(f"{value}() takes {want} argument(s), "
                                    f"given {len(args)}")
                return Node("call", value, args)
            if self.peek()[0] == "op" and self.peek()[1] == "(":
                raise ExprError(f"'{value}' is not a function")
            if self.accept("op", "."):
                f = self.take()
                if f[0] != "name":
                    raise ExprError(f"a field name after '{value}.' at column "
                                    f"{f[2] + 1}")
                return Node("field", (value, f[1]))
            return Node("name", value)
        raise ExprError(f"unexpected {self._show(t)} at column {col + 1}")


def parse(text):
    """The tree of an expression, or ExprError saying what is wrong and where."""
    if isinstance(text, bool):
        return Node("lit", text)
    if isinstance(text, (int, float)):
        return Node("lit", float(text))
    if not isinstance(text, str):
        raise ExprError(f"{text!r} is not an expression")
    return _Parser(text).parse()


# ----------------------------------------------------------------------------
# Types
# ----------------------------------------------------------------------------
class Symbol:
    """What a name stands for, as check() needs to know it."""

    __slots__ = ("type", "sub")

    def __init__(self, type_, sub=False):
        self.type = type_
        self.sub = sub          # a signal the routine reads: known() applies


def _lit_type(v):
    if isinstance(v, bool):
        return BOOL
    if isinstance(v, float):
        return NUM
    return STR


def check(node, env):
    """Set the type of every node and return the expression's; ExprError if
    the types do not fit. `env` maps each name to a Symbol."""
    k = node.kind
    if k == "lit":
        node.type = _lit_type(node.value)
    elif k == "name":
        sym = env.get(node.value)
        if sym is None:
            raise ExprError(f"'{node.value}' is not a signal or a variable of the routine")
        node.type = sym.type
    elif k == "field":
        name, field = node.value
        sym = env.get(name)
        if sym is None:
            raise ExprError(f"'{name}' is not a signal or a variable of the routine")
        if sym.type != POSE:
            raise ExprError(f"'{name}' is a {sym.type}, it has no field '{field}'")
        if field not in POSE_FIELDS:
            raise ExprError(f"a pose has no field '{field}' (it has "
                            f"{', '.join(POSE_FIELDS)})")
        node.type = POSE_FIELDS[field]
    elif k == "not":
        _want(node.args[0], env, BOOL, "'not'")
        node.type = BOOL
    elif k == "neg":
        _want(node.args[0], env, NUM, "'-'")
        node.type = NUM
    elif k == "bin":
        op = node.value
        a, b = node.args
        if op in ("and", "or"):
            _want(a, env, BOOL, f"'{op}'")
            _want(b, env, BOOL, f"'{op}'")
            node.type = BOOL
        elif op in ("==", "!="):
            ta, tb = check(a, env), check(b, env)
            if ta != tb:
                raise ExprError(f"'{op}' compares a {ta} with a {tb}")
            if ta == POSE:
                raise ExprError(f"poses are not compared with '{op}': compare their fields")
            node.type = BOOL
        elif op in ("<", "<=", ">", ">="):
            _want(a, env, NUM, f"'{op}'")
            _want(b, env, NUM, f"'{op}'")
            node.type = BOOL
        elif op == "+":
            ta, tb = check(a, env), check(b, env)
            if ta == tb == NUM:
                node.type = NUM
            elif ta == tb == STR:
                node.type = STR
            else:
                raise ExprError(f"'+' adds two numbers or joins two strings, not a {ta} "
                                f"and a {tb} (str() turns a number into text)")
        else:
            _want(a, env, NUM, f"'{op}'")
            _want(b, env, NUM, f"'{op}'")
            node.type = NUM
    elif k == "call":
        node.type = _check_call(node, env)
    else:  # pragma: no cover - the parser makes no other kind
        raise ExprError(f"unknown node {k}")
    return node.type


def _want(node, env, type_, where):
    got = check(node, env)
    if got != type_:
        raise ExprError(f"{where} takes a {type_}, given a {got}")


def _check_call(node, env):
    """The type of a function call, after checking its arguments. Called by
    check() for a `call` node."""
    fn, args = node.value, node.args
    if fn == "known":
        a = args[0]
        if a.kind != "name" or a.value not in env or not env[a.value].sub:
            raise ExprError("known() takes the name of a signal the routine reads")
        check(a, env)
        return BOOL
    if fn == "time":
        return NUM
    if fn == "str":
        t = check(args[0], env)
        if t not in (NUM, BOOL):
            raise ExprError(f"str() takes a number or a boolean, given a {t}")
        if len(args) == 2:
            if t != NUM:
                raise ExprError("str(x, decimals) takes a number")
            _want(args[1], env, NUM, "str()'s decimals")
        return STR
    if fn in ("contains", "startswith"):
        for a in args:
            _want(a, env, STR, f"{fn}()")
        return BOOL
    for a in args:
        _want(a, env, NUM, f"{fn}()")
    return NUM


def compile_expr(text, env, want=None, where=""):
    """parse + check, with `want` the type the place needs. The tree, or
    ExprError with the place in front."""
    try:
        node = parse(text)
        got = check(node, env)
    except ExprError as exc:
        raise ExprError(f"{where}{exc}") from None
    if want is not None and got != want:
        raise ExprError(f"{where}'{text}' is a {got}, a {want} is needed here")
    return node


# ----------------------------------------------------------------------------
# Evaluation
# ----------------------------------------------------------------------------
def evaluate(node, lookup, unknowns=None):
    """The value of `node`. `lookup(name)` gives a variable's or a signal's
    value, a pose as a dict, or UNKNOWN; `lookup("time()")` the seconds since
    the routine started. The names that were UNKNOWN are added to `unknowns`
    (a set) when given, for the log. May return UNKNOWN; see the module text."""
    k = node.kind
    if k == "lit":
        return node.value
    if k == "name":
        v = lookup(node.value)
        if v is UNKNOWN and unknowns is not None:
            unknowns.add(node.value)
        return v
    if k == "field":
        name, field = node.value
        v = lookup(name)
        if v is UNKNOWN or v is None or v.get(field) is None:
            if unknowns is not None:
                unknowns.add(name)
            return UNKNOWN
        return v[field]
    if k == "not":
        return not _truth(evaluate(node.args[0], lookup, unknowns))
    if k == "neg":
        v = evaluate(node.args[0], lookup, unknowns)
        return UNKNOWN if v is UNKNOWN else -v
    if k == "bin":
        return _binary(node, lookup, unknowns)
    if k == "call":
        return _call(node, lookup, unknowns)
    raise EvalError(f"unknown node {k}")  # pragma: no cover


def _truth(v):
    """A boolean where a decision is made: UNKNOWN is false, right here."""
    return False if v is UNKNOWN else bool(v)


def _binary(node, lookup, unknowns):
    """The value of a binary node. `and`/`or` turn UNKNOWN into false; a
    comparison with UNKNOWN is false; arithmetic with UNKNOWN is UNKNOWN."""
    op = node.value
    a, b = node.args
    if op == "and":
        return _truth(evaluate(a, lookup, unknowns)) and _truth(evaluate(b, lookup, unknowns))
    if op == "or":
        return _truth(evaluate(a, lookup, unknowns)) or _truth(evaluate(b, lookup, unknowns))
    va = evaluate(a, lookup, unknowns)
    vb = evaluate(b, lookup, unknowns)
    if op in ("==", "!=", "<", "<=", ">", ">="):
        if va is UNKNOWN or vb is UNKNOWN:
            return False
        return {"==": va == vb, "!=": va != vb, "<": va < vb, "<=": va <= vb,
                ">": va > vb, ">=": va >= vb}[op]
    if va is UNKNOWN or vb is UNKNOWN:
        return UNKNOWN
    if op == "+":
        return va + vb
    if op == "-":
        return va - vb
    if op == "*":
        return va * vb
    if vb == 0:
        raise EvalError("division by zero" if op == "/" else "remainder of a division by zero")
    if op == "/":
        return va / vb
    return va % vb             # Python's: the sign of the divisor


def _call(node, lookup, unknowns):
    """The value of a function call. Called by evaluate() for a `call` node."""
    fn, args = node.value, node.args
    if fn == "known":
        return lookup(args[0].value) is not UNKNOWN
    if fn == "time":
        return lookup("time()")
    vals = [evaluate(a, lookup, unknowns) for a in args]
    if fn in ("contains", "startswith"):
        if any(v is UNKNOWN for v in vals):
            return False
        return (vals[1] in vals[0]) if fn == "contains" else vals[0].startswith(vals[1])
    if any(v is UNKNOWN for v in vals):
        return UNKNOWN
    try:
        return _FN[fn](*vals)
    except (ValueError, OverflowError) as exc:
        raise EvalError(f"{fn}() of {', '.join(_show(v) for v in vals)}: {exc}") from None


def _show(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, float):
        return f"{v:g}"
    return repr(v)


def _round(x, d=0.0):
    # Halves away from zero, as people round, not Python's to-the-even.
    f = 10.0 ** int(d)
    return math.copysign(math.floor(abs(x) * f + 0.5) / f, x)


def _sqrt(x):
    if x < 0:
        raise ValueError("no square root of a negative number")
    return math.sqrt(x)


def _asin(x):
    if not -1.0 <= x <= 1.0:
        raise ValueError("outside [-1, 1]")
    return math.degrees(math.asin(x))


def _acos(x):
    if not -1.0 <= x <= 1.0:
        raise ValueError("outside [-1, 1]")
    return math.degrees(math.acos(x))


def _to_text(v, d=None):
    if isinstance(v, bool):
        return "true" if v else "false"
    if d is not None:
        return f"{v:.{max(0, int(d))}f}"
    return f"{v:g}"


_FN = {
    "abs": abs,
    "floor": lambda x: float(math.floor(x)),
    "ceil": lambda x: float(math.ceil(x)),
    "sqrt": _sqrt,
    "round": _round,
    "min": lambda *v: min(v),
    "max": lambda *v: max(v),
    "clamp": lambda x, lo, hi: max(lo, min(hi, x)),
    "pow": lambda a, b: float(math.pow(a, b)),
    "hypot": math.hypot,
    "sin": lambda a: math.sin(math.radians(a)),
    "cos": lambda a: math.cos(math.radians(a)),
    "tan": lambda a: math.tan(math.radians(a)),
    "asin": _asin,
    "acos": _acos,
    "atan2": lambda y, x: math.degrees(math.atan2(y, x)),
    "deg": math.degrees,
    "rad": math.radians,
    "str": _to_text,
}


def condition(node, lookup, unknowns=None):
    """Evaluate a condition: UNKNOWN at the top is false too."""
    return _truth(evaluate(node, lookup, unknowns))


def value(node, lookup):
    """Evaluate a value the routine needs (to publish, to set): an UNKNOWN
    here has nothing to fall back on, so it is an EvalError naming the
    signal."""
    unknowns = set()
    v = evaluate(node, lookup, unknowns)
    if v is UNKNOWN:
        names = ", ".join(sorted(unknowns)) or "a value"
        raise EvalError(f"{names} unknown (no message yet, or stale)")
    return v


def literal(v):
    """The expression text that gives the YAML value `v` back."""
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (int, float)):
        return repr(float(v))
    s = str(v).replace("\\", "\\\\").replace('"', '\\"')
    return f'"{s}"'
