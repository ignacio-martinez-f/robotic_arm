# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The tool's own action (toggle): a tool on pins goes by where its outputs are.

A gripper starts with its jaw never set, which stands at the low end of its
range -- closed, where Gazebo spawns the jaws -- so the first press opens it.
"""

import threading

from barc_tool_manager import tool_schema as schema
from barc_tool_manager.motion import _Motion
from barc_tool_manager.tool_manager_node import ToolManager

GRIPPER = {
    "outputs": {"jaw": {"signal": "servo", "range": [0, 29], "unit": "mm", "speed": 70}},
    "actions": {
        "open": {"set": {"jaw": 29}},
        "close": {"set": {"jaw": 0}},
        "close_to": {"arg": {"unit": "mm", "default": 20}, "set": {"jaw": "arg"}},
        "toggle": ["close", "open"],
    },
}


def manager(spec, out=None, last=""):
    """A ToolManager with only what _own_action reads: no node, no ROS."""
    tm = ToolManager.__new__(ToolManager)
    tm._fitted, tm._spec = "g", spec
    tm._out = dict(out or {})
    tm._last_action = last
    tm._stop_count = 0
    return tm


def own(tm):
    actions = {k: v for k, v in tm._spec["actions"].items() if k != "toggle"}
    name, why = tm._own_action(actions)
    assert why is None
    return name


def at(value):
    return _Motion(value, value, 0.0)


def test_a_gripper_never_set_is_closed_and_opens_first():
    assert own(manager(GRIPPER)) == "open"


def test_it_goes_by_where_the_jaw_is_not_by_the_last_action():
    assert own(manager(GRIPPER, {"jaw": at(0.0)})) == "open"
    assert own(manager(GRIPPER, {"jaw": at(29.0)})) == "close"
    # set by hand half way, or by another action: closing changes something
    assert own(manager(GRIPPER, {"jaw": at(12.0)}, last="close")) == "close"
    # off (no pulse): at the low end, as never set
    assert own(manager(GRIPPER, {"jaw": None}, last="open")) == "open"


def test_an_external_tool_goes_by_its_last_action():
    ext = dict(GRIPPER, driver={"type": "external", "node": "/g"})
    assert own(manager(ext)) == "close"
    assert own(manager(ext, last="close")) == "open"
    assert own(manager(ext, last="open")) == "close"


SQUEEZER = {
    "outputs": {"jaw": {"signal": "servo", "range": [0, 27.7], "unit": "mm", "speed": 30,
                        "pulse_us": [500, 1166],
                        "calibration": [[500, 0.0], [611, 2.0], [722, 9.0], [1166, 27.7]]}},
    "actions": {
        "open": {"set": {"jaw": 27.7}},
        "close": {"set": {"jaw": 0}, "then": {"jaw": 2.0}},
        "grip": {"arg": {"unit": "mm", "default": 20}, "set": {"jaw": "arg"},
                 "squeeze_us": {"jaw": -166}},
        "toggle": ["close", "open"],
    },
}


def test_close_goes_by_where_it_ends_not_where_it_starts():
    # close ends at 2 mm (its then): a jaw at 2 is closed, one at 0 is not
    assert own(manager(SQUEEZER, {"jaw": at(2.0)})) == "open"
    assert own(manager(SQUEEZER, {"jaw": at(0.0)})) == "close"


def test_an_action_runs_set_then_and_squeeze_in_order():
    tm = manager(SQUEEZER)
    sent = []
    tm._lock = threading.Lock()
    tm._busy = False
    tm._set_outputs = lambda t: sent.append(dict(t))
    tm._move_time = lambda t: 0.0
    tm._sleep = lambda s: None
    tm._settle_gz = lambda: None
    tm._publish_state = lambda: None
    tm._log = lambda level, msg: None
    ok, _msg = tm._run("close", SQUEEZER["actions"]["close"],
                       [{"jaw": 0}, {"jaw": 2.0}])
    assert ok and sent == [{"jaw": 0.0}, {"jaw": 2.0}]
    sent.clear()
    ok, _msg = tm._run("grip", SQUEEZER["actions"]["grip"], [{"jaw": 24.0}])
    # 24 mm, then the pulse pushed on 166 us
    cal = schema.Calibration(SQUEEZER["outputs"]["jaw"]["calibration"])
    assert ok and len(sent) == 2 and sent[0] == {"jaw": 24.0}
    assert abs(cal.to_raw(sent[1]["jaw"]) - (cal.to_raw(24.0) - 166)) < 1e-6
