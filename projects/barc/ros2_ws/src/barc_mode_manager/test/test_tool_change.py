# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""TOOL_CHANGE: entered when the planner has another tool, left when it has this one.

  enter   a /tool_state whose TCP is not the planner's (at once), or an
          /execution_state MODEL_STALE (motion_controller's look)
  hold    while move_group is down being relaunched (MODEL_UNKNOWN), and while
          an OK still carries the old TCP: that OK was judged against a TF
          that had not heard of the new tool yet
  leave   an OK whose model_tcp is the fitted tool's, once link_manager has
          finished (LinkState.reloading: in the simulator the arm is spawned
          again, and its controllers come back after the planner)
  stop    outranks it, and with no port it is dropped
  alarm   one that lasts tool_change_timeout

The real ModeManager, without spin, in the isolated domain of the other tests.
"""

import pytest
import rclpy

from barc_interfaces.msg import ExecutionState, LinkState, SystemState, ToolState
from barc_mode_manager.mode_manager_node import ModeManager
from std_srvs.srv import Trigger


ISOLATED_DOMAIN = 101
GRIPPER = [0.1, 0.0, 0.0, 0.0, 0.0, 0.0]
PROBE = [0.06, 0.0, 0.0, 0.0, 0.0, 0.0]


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = ModeManager()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _phase(node, phase, port=LinkState.SIM, session=1, reloading=False):
    msg = LinkState()
    msg.phase, msg.port, msg.session = phase, port, session
    msg.reloading = reloading
    node._on_link_state(msg)


def _tool(node, name, tcp):
    msg = ToolState()
    msg.name = name
    msg.tcp_offset.x, msg.tcp_offset.y, msg.tcp_offset.z = tcp[:3]
    (msg.tcp_rotation_rpy.x, msg.tcp_rotation_rpy.y,
     msg.tcp_rotation_rpy.z) = tcp[3:]
    node._on_tool_state(msg)


def _planner(node, model, tcp=None, detail=""):
    msg = ExecutionState()
    msg.model, msg.model_detail = model, detail
    msg.model_tcp = list(tcp or [])
    node._on_execution(msg)


def _connected_with_gripper(node):
    _phase(node, LinkState.PHASE_CONNECTED)
    _tool(node, "ar4_gripper", GRIPPER)
    _planner(node, ExecutionState.MODEL_OK, GRIPPER)
    assert node._mode() == SystemState.MODE_DISABLED     # every connection starts so
    assert node._srv_enable(Trigger.Request(), Trigger.Response()).success
    assert node._srv_homed(Trigger.Request(), Trigger.Response()).success
    assert node._mode() == SystemState.MODE_IDLE


def test_a_new_tool_is_tool_change_at_once_and_ends_with_its_tcp(node):
    _connected_with_gripper(node)
    _tool(node, "probe", PROBE)
    assert node._mode() == SystemState.MODE_TOOL_CHANGE
    perms = node._permissions()
    assert not (perms.jog or perms.goal or perms.routine)
    # move_group down, then an OK that still has the gripper: held.
    _planner(node, ExecutionState.MODEL_UNKNOWN)
    assert node._mode() == SystemState.MODE_TOOL_CHANGE
    _planner(node, ExecutionState.MODEL_OK, GRIPPER)
    assert node._mode() == SystemState.MODE_TOOL_CHANGE
    _planner(node, ExecutionState.MODEL_OK, PROBE)
    assert node._mode() == SystemState.MODE_IDLE


def test_the_same_tool_again_is_no_change(node):
    _connected_with_gripper(node)
    _tool(node, "ar4_gripper", GRIPPER)
    assert node._mode() == SystemState.MODE_IDLE


def test_same_tcp_another_tool_waits_for_the_planner(node):
    # It may have another 3D model: held until the planner answers for it.
    _connected_with_gripper(node)
    _tool(node, "another_gripper", GRIPPER)
    assert node._mode() == SystemState.MODE_TOOL_CHANGE
    _planner(node, ExecutionState.MODEL_OK, GRIPPER)
    assert node._mode() == SystemState.MODE_IDLE


def test_stale_planner_enters_it_too(node):
    _connected_with_gripper(node)
    _planner(node, ExecutionState.MODEL_STALE, PROBE, "planner differs")
    assert node._mode() == SystemState.MODE_TOOL_CHANGE


def test_the_stop_outranks_it(node):
    _connected_with_gripper(node)
    _tool(node, "probe", PROBE)
    node._enter_estop("test")
    assert node._mode() == SystemState.MODE_ESTOP


def test_no_port_drops_it(node):
    _connected_with_gripper(node)
    _tool(node, "probe", PROBE)
    _phase(node, LinkState.PHASE_NO_PORT, LinkState.PORT_NONE)
    node._publish_state()
    assert not node._changing


def test_too_long_is_an_alarm(node):
    _connected_with_gripper(node)
    _tool(node, "probe", PROBE)
    node._changing_since -= node._tool_change_timeout + 1.0
    node._publish_state()
    assert node._alarm_cause == SystemState.ALARM_OTHER
    assert "did not take the fitted tool" in node._alarm_detail
    assert node._mode() == SystemState.MODE_ALARM


def test_held_while_the_stack_is_still_being_given_the_tool(node):
    _connected_with_gripper(node)
    _tool(node, "probe", PROBE)
    _phase(node, LinkState.PHASE_CONNECTED, reloading=True)
    _planner(node, ExecutionState.MODEL_OK, PROBE)
    assert node._mode() == SystemState.MODE_TOOL_CHANGE
    _phase(node, LinkState.PHASE_CONNECTED, reloading=False)
    _planner(node, ExecutionState.MODEL_OK, PROBE)
    assert node._mode() == SystemState.MODE_IDLE
