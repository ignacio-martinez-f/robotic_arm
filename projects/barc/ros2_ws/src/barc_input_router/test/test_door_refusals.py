# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The door answers no, with the reason, when what it holds says a motion cannot go.

A motion request -- jog, joint, home, goto, move, run_routine -- is refused at
~/ui_action when the allow_* flag of its kind is down in /system_state, when no
port is open, or when the port is open and the arm is not answering. The
reason names what to do: the mode picks the words, the flags decide. What only
motion_controller knows is not looked at here.

The real InputRouter, without spin: the latched states are handed to the
callbacks by hand, and nothing is sent because the refusals come first. In a
domain of its own, so a second /input_router never shows up in a live graph.
"""

import pytest
import rclpy

from barc_interfaces.msg import JogStep, LinkState, SystemState
from barc_input_router.input_router_node import InputRouter


ISOLATED_DOMAIN = 102

MOTIONS = [("jog", "+y:15"), ("jog", "+x+y:5"), ("joint", "j3:10"), ("home", ""),
           ("goto", "demo/P1"), ("move", "cart:100,200,300"), ("run_routine", "demo")]


class _Sent:
    """Stands in for the /jog_step publisher and keeps what went out."""

    def __init__(self):
        self.steps = []

    def publish(self, msg):
        self.steps.append(msg)


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = InputRouter()
    assert node.context.get_domain_id() == ISOLATED_DOMAIN
    node._jog_pub = _Sent()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _link(node, phase=LinkState.PHASE_CONNECTED, port=LinkState.SIM):
    msg = LinkState()
    msg.port = port
    msg.phase = phase
    node._on_link(msg)


def _state(node, mode=SystemState.MODE_IDLE, jog=True, goal=True, routine=True,
           detail=""):
    """Hand the node a /system_state with the given mode and allow_* flags."""
    msg = SystemState()
    msg.mode = mode
    msg.base_mode = SystemState.MODE_IDLE
    msg.allow_jog, msg.allow_goal, msg.allow_routine = jog, goal, routine
    msg.alarm_detail = detail
    msg.link_ok = True
    msg.active_frame = "base_link"
    msg.work_origin_set = True
    node._on_state(msg)


def test_every_motion_is_refused_in_arrived(node):
    _link(node)
    _state(node, SystemState.MODE_ARRIVED, jog=False, goal=False, routine=False)
    for action, argument in MOTIONS:
        ok, why = node._run(action, "gui", argument)
        assert not ok, action
        assert why == "the arm has just arrived: wait until it is IDLE again", action
    assert node._jog_pub.steps == []


def test_no_port_is_said_before_the_mode(node):
    # No /link_state yet is no port, as mode_manager reads it.
    _state(node, SystemState.MODE_NO_PORT, jog=False, goal=False, routine=False)
    assert node._run("jog", "gui", "+y:15") == (
        False, "no port is open: choose one and open it first")
    _link(node, LinkState.PHASE_NO_PORT, LinkState.PORT_NONE)
    for action, argument in MOTIONS:
        ok, why = node._run(action, "gui", argument)
        assert (ok, why) == (False, "no port is open: choose one and open it first"), action
    assert node._jog_pub.steps == []


def test_a_port_without_an_arm_says_which_phase(node):
    _state(node, SystemState.MODE_DISCONNECTED, jog=False, goal=False, routine=False)
    for phase, why in (
            (LinkState.PHASE_CONNECTING, "the arm is not connected yet: wait for CONNECTED"),
            (LinkState.PHASE_LINK_LOST, "the link to the arm is lost: wait for it to "
                                        "come back, or close the port"),
            (LinkState.PHASE_FAILED, "the connection gave up: close the port and open "
                                     "it again")):
        _link(node, phase)
        assert node._run("goto", "gui", "demo/P1") == (False, why)


def test_link_state_ahead_of_system_state_refuses(node):
    # /link_state already says the link is lost and the /system_state derived
    # from it has not arrived: the flag that is about to fall is not trusted.
    _state(node)
    _link(node, LinkState.PHASE_LINK_LOST)
    ok, _ = node._run("jog", "gui", "+y:15")
    assert not ok
    assert node._jog_pub.steps == []


def test_the_reason_follows_the_mode(node):
    """Each blocked mode gives its own sentence."""
    _link(node)
    _state(node, SystemState.MODE_ESTOP, jog=False, goal=False, routine=False)
    assert node._run("jog", "gui", "+x") == (False, "the stop is latched: rearm first")
    _state(node, SystemState.MODE_ALARM, jog=False, goal=False, routine=False,
           detail="joint_2 encoder not reading")
    assert node._run("home", "gui") == (
        False, "alarm active: joint_2 encoder not reading")
    _state(node, SystemState.MODE_MOVE, jog=False, goal=True, routine=False)
    assert node._run("jog", "gui", "+x") == (False, "the arm is busy with a goal")
    _state(node, SystemState.MODE_TEACH, jog=True, goal=True, routine=False)
    assert node._run("run_routine", "gui", "demo") == (
        False, "routines do not run in TEACH: leave TEACH first")


def test_allowed_jog_goes_out(node):
    _link(node)
    _state(node)
    ok, why = node._run("jog", "gui", "+y:15")
    assert ok, why
    assert len(node._jog_pub.steps) == 1
    assert abs(node._jog_pub.steps[0].linear.y - 0.015) < 1e-9


def test_a_peripheral_jog_without_port_is_dropped(node):
    _state(node, SystemState.MODE_NO_PORT, jog=False, goal=False, routine=False)
    node._on_peripheral_jog(JogStep(), "/gamepad_driver/jog")
    assert node._jog_pub.steps == []
    _link(node)
    _state(node)
    node._holder = ""
    node._on_peripheral_jog(JogStep(), "/gamepad_driver/jog")
    assert len(node._jog_pub.steps) == 1


def test_what_is_not_motion_is_not_gated(node):
    # Changing the jog step moves nothing: no port is needed for it.
    assert node._run("set_jog_step", "gui", "5") == (True, "5 mm")


def test_the_tool_is_changed_only_in_idle_or_disabled(node):
    """Fitting a tool is refused in every mode but IDLE and DISABLED."""
    _link(node)
    for mode in (SystemState.MODE_ARRIVED, SystemState.MODE_UNREACHABLE,
                 SystemState.MODE_ALARM, SystemState.MODE_TEACH,
                 SystemState.MODE_NO_PORT, SystemState.MODE_DISCONNECTED):
        _state(node, mode, jog=False, goal=False, routine=False)
        why = node._tool_refused(changing=True)
        assert why == "the tool is changed only with the arm IDLE or DISABLED", mode
        # Working the fitted tool by hand is another matter: not gated here.
        assert node._tool_refused() is None, mode
    _state(node, SystemState.MODE_IDLE)
    assert node._tool_refused(changing=True) is None
    _state(node, SystemState.MODE_DISABLED, jog=False, goal=False, routine=False)
    assert node._tool_refused(changing=True) is None      # drives off: the safest


def test_the_tool_is_not_changed_with_the_stop_latched(node):
    """With the stop latched the tool is not changed, but is worked by hand."""
    _link(node)
    msg = SystemState()
    msg.mode = SystemState.MODE_ESTOP
    msg.estop_latched = True
    node._on_state(msg)
    assert node._tool_refused(changing=True) == \
        "the stop is latched: release it first, then change the tool"
    # Worked by hand, yes: the stop stops the tool, it does not lock it --
    # the gripper may be opened from BARC.
    assert node._tool_refused() is None


class _Recorder:
    """Stands in for tool_manager's ~/command and ~/set_tool: keeps the calls."""

    def __init__(self):
        self.requests = []

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.requests.append(request)

        class _Future:
            def add_done_callback(self, cb):
                pass
        return _Future()


def test_with_the_stop_latched_the_tool_is_worked_by_hand_not_changed(node):
    """The tool actions reach tool_manager; set_tool is refused before it."""
    _link(node)
    msg = SystemState()
    msg.mode = SystemState.MODE_ESTOP
    msg.estop_latched = True
    node._on_state(msg)
    node._cli["tool"] = _Recorder()
    node._cli["set_tool"] = _Recorder()
    assert node._run("tool", "gui", "open")[0]
    assert node._run("tool", "gui", "")[0]                 # the tool's own action
    assert node._run("tool_set", "gui", "jaw=25")[0]
    assert len(node._cli["tool"].requests) == 3
    ok, why = node._run("set_tool", "gui", "ar4_gripper")
    assert not ok and "release it first" in why
    assert node._cli["set_tool"].requests == []


def test_the_tool_is_changed_disarmed_whatever_drivers_are_on(node):
    """DISABLED with any set of drivers on, or IDLE, allows changing the tool."""
    # Changing the tool is allowed disarmed (none, some or all six drivers by
    # hand, J2, J3 and J5 holding after a stop released) or IDLE.
    _link(node)
    for drives, by_hand in ((0, False), (0b010110, False), (0b010110, True), (63, True)):
        msg = SystemState()
        msg.mode = SystemState.MODE_DISABLED
        msg.drives, msg.drivers_by_hand = drives, by_hand
        node._on_state(msg)
        assert node._tool_refused(changing=True) is None, (drives, by_hand)
    msg = SystemState()
    msg.mode = SystemState.MODE_IDLE
    msg.drives_enabled, msg.drives = True, 63
    node._on_state(msg)
    assert node._tool_refused(changing=True) is None
