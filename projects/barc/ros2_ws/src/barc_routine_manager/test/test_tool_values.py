# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""routine_manager: a tool step's value against its action's argument."""

from barc_interfaces.msg import ToolArg

from barc_routine_manager.routine_manager_node import _value_problem


def arg(**kw):
    m = ToolArg()
    for k, v in kw.items():
        setattr(m, k, v)
    return m


def test_values():
    mm = arg(has_arg=True, unit="mm", min=0.0, max=29.0, has_default=True,
             default_value=20.0)
    need = arg(has_arg=True, unit="%", min=0.0, max=100.0)
    none = arg()
    assert _value_problem("close_to", mm, 22) == ""
    assert _value_problem("close_to", mm, None) == ""
    assert "outside" in _value_problem("close_to", mm, 35)
    assert "not a number" in _value_problem("close_to", mm, "much")
    assert "needs a value" in _value_problem("close_pct", need, None)
    assert _value_problem("open", none, None) == ""
    # the 0.0 every step carried before actions had arguments
    assert _value_problem("open", none, 0.0) == ""
    assert "takes no value" in _value_problem("open", none, 10)
    # the library does not say: nothing to check against
    assert _value_problem("open", None, 10) == ""
