# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""DISABLE always goes through the rest posture, homed or not.

A first HOME cut by an alarm leaves the arm unhomed, and the drives would go
off where it stood. So DISABLE goes to the rest posture first in both cases:
planned once homed, unplanned (in joints, as the first HOME) before it. The
real InputRouter, without spin, in a domain of its own; the goal is caught
instead of sent.
"""

import pytest
import rclpy

from barc_interfaces.msg import LinkState, SystemState
from barc_input_router.input_router_node import InputRouter


ISOLATED_DOMAIN = 103


class _Ready:
    """Stands in for the move_to_position client: always ready."""

    def server_is_ready(self):
        return True


@pytest.fixture
def node():
    """An InputRouter that records its joint goals and service calls, linked to SIM."""
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = InputRouter()
    node._goal_cli = _Ready()
    node.sent = []
    node._send_joints = (lambda targets, what, unplanned=False, then=None:
                         node.sent.append((list(targets), unplanned, then)))
    node.calls = []
    node._call = lambda name, req: node.calls.append(name)
    link = LinkState()
    link.port = LinkState.SIM
    link.phase = LinkState.PHASE_CONNECTED
    node._on_link(link)
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _state(node, homed, mode=SystemState.MODE_IDLE):
    msg = SystemState()
    msg.mode = mode
    msg.base_mode = SystemState.MODE_IDLE
    msg.allow_jog = msg.allow_goal = msg.allow_routine = True
    msg.link_ok = True
    msg.drives_enabled = True
    msg.homed = homed
    msg.active_frame = "base_link"
    node._on_state(msg)


@pytest.mark.parametrize("homed", [True, False])
def test_disable_goes_to_the_rest_posture(node, homed):
    """The goal is the rest posture (unplanned if not homed); the drives go off after it."""
    _state(node, homed)
    ok, why = node._run("disable", "gui", "")
    assert ok, why
    assert node.calls == []                      # the drives stay on till it arrives
    assert len(node.sent) == 1
    targets, unplanned, then = node.sent[0]
    assert targets == [float(x) for x in node._rest]
    assert unplanned == (not homed)
    then()
    assert node.calls == ["disable"]


def test_disable_only_from_idle(node):
    _state(node, True, SystemState.MODE_MOVE)
    ok, why = node._run("disable", "gui", "")
    assert not ok
    assert node.sent == [] and node.calls == []
