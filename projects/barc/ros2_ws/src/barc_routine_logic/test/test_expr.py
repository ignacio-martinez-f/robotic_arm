# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The expression language, as "Expressions" in
docs/en/packages/barc_routine_manager.md writes it."""

import math

import pytest

from barc_routine_logic import expr as E

ENV = {
    "deadman": E.Symbol(E.BOOL, sub=True),
    "front": E.Symbol(E.NUM, sub=True),
    "seen": E.Symbol(E.STR, sub=True),
    "count": E.Symbol(E.NUM),
    "touched": E.Symbol(E.BOOL),
    "here": E.Symbol(E.POSE),
    "tcp": E.Symbol(E.POSE),
}


def run(text, values=None, cond=False):
    values = dict(values or {})
    node = E.compile_expr(text, ENV)
    look = (lambda n: values.get(n, E.UNKNOWN))
    return E.condition(node, look) if cond else E.evaluate(node, look)


def test_precedence_and_arithmetic():
    assert run("1 + 2 * 3") == 7
    assert run("(1 + 2) * 3") == 9
    assert run("-2 * -3") == 6
    assert run("7 % 3") == 1
    assert run("-7 % 3") == 2            # the sign of the divisor
    assert run("1.5e3 / 10") == 150
    assert run("not true or true") is True
    assert run("true and not false") is True


def test_comparisons_do_not_chain():
    with pytest.raises(E.ExprError, match="do not chain"):
        E.parse("0 < count < 1")


def test_types_are_checked_at_load():
    """Each ill-typed expression is refused at load, with its reason."""
    for bad, why in [("count + seen", "'\\+' adds"), ("deadman + 1", "'\\+' adds"),
                     ("count and true", "'and' takes a boolean"),
                     ("seen < 3", "'<' takes a number"),
                     ("here == tcp", "poses are not compared"),
                     ("count == true", "compares a number with a boolean"),
                     ("here.q", "no field 'q'"), ("count.x", "has no field"),
                     ("nobody", "not a signal or a variable"),
                     ("known(count)", "known\\(\\) takes"),
                     ("sqrt('a')", "sqrt\\(\\) takes a number")]:
        with pytest.raises(E.ExprError, match=why):
            E.compile_expr(bad, ENV)


def test_wanted_type():
    with pytest.raises(E.ExprError, match="a boolean is needed"):
        E.compile_expr("count + 1", ENV, E.BOOL)


def test_syntax_errors_say_where():
    for bad in ["count +", "(count", "count = 1", "count $ 2", "'open", "", "abs(1, 2)",
                "foo(1)", "and true"]:
        with pytest.raises(E.ExprError):
            E.parse(bad)


def test_unknown_is_false_where_it_appears():
    # The table of unknown values in that page, with deadman and front unknown.
    assert run("deadman", cond=True) is False
    assert run("not deadman", cond=True) is True
    assert run("front < 0.5", cond=True) is False
    assert run("not (front < 0.5)", cond=True) is True
    assert run("known(deadman)") is False
    assert run("known(deadman)", {"deadman": False}) is True
    assert run("deadman or touched", {"touched": True}, cond=True) is True
    assert run("contains(seen, 'x')", cond=True) is False


def test_unknown_in_a_needed_value_is_an_error():
    node = E.compile_expr("front * 2", ENV)
    with pytest.raises(E.EvalError, match="front unknown"):
        E.value(node, lambda n: E.UNKNOWN)


def test_strings():
    assert run('"z=" + str(1.25, 1)') == "z=1.2" or run('"z=" + str(1.25, 1)') == "z=1.3"
    assert run("str(true)") == "true"
    assert run("str(3)") == "3"
    assert run("seen == 'banana amarilla'", {"seen": "banana amarilla"}) is True
    assert run("contains(seen, 'ban')", {"seen": "banana"}) is True
    assert run("startswith(seen, 'ana')", {"seen": "banana"}) is False
    assert run(r'"a\"b"') == 'a"b'


def test_functions():
    """The built-in functions give their documented values."""
    assert run("abs(-2)") == 2
    assert run("round(2.5)") == 3 and run("round(-2.5)") == -3
    assert run("round(1.2345, 2)") == pytest.approx(1.23)
    assert run("min(3, 1, 2)") == 1 and run("max(3, 1, 2)") == 3
    assert run("clamp(5, 0, 1)") == 1
    assert run("pow(2, 10)") == 1024
    assert run("hypot(3, 4)") == 5
    assert run("sin(90)") == pytest.approx(1.0)
    assert run("atan2(1, 1)") == pytest.approx(45.0)
    assert run("deg(pi)") == pytest.approx(180.0)
    assert run("rad(180)") == pytest.approx(math.pi)
    assert run("floor(1.7) + ceil(1.2)") == 3
    assert run("time()", {"time()": 4.0}) == 4.0


def test_runtime_errors():
    for text, why in [("1 / 0", "division by zero"), ("1 % 0", "division by zero"),
                      ("sqrt(-1)", "square root"), ("asin(2)", "outside")]:
        with pytest.raises(E.EvalError, match=why):
            run(text)


def test_pose_fields():
    pose = {"x": 0.3, "z": 0.1, "hit": True, "y": None}
    assert run("here.z * 1000", {"here": pose}) == pytest.approx(100.0)
    assert run("here.hit", {"here": pose}) is True
    assert run("here.y > 0", {"here": pose}, cond=True) is False      # not carried
    assert run("tcp.z > 0", cond=True) is False                       # not read


def test_names_and_literals():
    assert E.parse("a and b.x or known(c)").names() == {"a", "b", "c"}
    for v in [True, False, 3, 2.5, "text", 'say "hi"']:
        node = E.parse(E.literal(v))
        assert E.evaluate(node, lambda n: None) == (float(v) if isinstance(v, int)
                                                     and not isinstance(v, bool) else v)


def test_reserved_words_include_functions():
    assert {"if", "while", "known", "tcp", "pi", "abs"} <= E.RESERVED
