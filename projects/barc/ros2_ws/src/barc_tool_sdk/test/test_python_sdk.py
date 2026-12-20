# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The Python SDK on its own: what it asks of a tool, and what it turns results into.

The contract as BARC sees it -- the action, the state, the stop, cancelling --
is tested on the examples, in both languages, in barc_tool_examples.
"""

import pytest

from barc_tool_sdk import BarcTool
from barc_tool_sdk.barc_tool import _named_values


def test_on_estop_is_mandatory():
    class NoStop(BarcTool):
        pass

    # The check comes before anything of ROS is touched, so no init is needed:
    # forgetting on_estop fails at once, not on the first stop.
    with pytest.raises(TypeError, match="on_estop"):
        NoStop("no_stop")


def test_results_become_named_values():
    values = _named_values({
        "torque": (1.21, "N·m"),
        "turns": 6,
        "gripped": True,
        "part": "M4 screw",
        "label": ("ok", ""),
    })
    by_name = {v.name: v for v in values}
    assert by_name["torque"].value == pytest.approx(1.21)
    assert by_name["torque"].unit == "N·m"
    assert by_name["turns"].value == 6.0 and by_name["turns"].unit == ""
    assert by_name["gripped"].value == 1.0
    assert by_name["part"].text == "M4 screw" and by_name["part"].value == 0.0
    assert by_name["label"].text == "ok"
    assert [v.name for v in values] == ["torque", "turns", "gripped", "part", "label"]


def test_no_results_is_no_values():
    assert _named_values(None) == []
    assert _named_values({}) == []


def test_actions_are_found_by_their_decorator():
    class Two(BarcTool):
        @BarcTool.action("open")
        def opening(self, goal):
            return None

        @BarcTool.action("close")
        def closing(self, goal):
            return None

        def helper(self):
            return None

        def on_estop(self):
            pass

    names = sorted(getattr(getattr(Two, a), "_barc_action", "")
                   for a in dir(Two) if getattr(getattr(Two, a, None), "_barc_action", None))
    assert names == ["close", "open"]
