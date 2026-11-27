"""The tool's own action (toggle): a tool on pins goes by where its outputs are.

A gripper starts with its jaw never set, which stands at the low end of its
range -- closed, where Gazebo spawns the jaws -- so the first press opens it.
"""

from barc_tool_manager.tool_manager_node import ToolManager, _Motion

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
