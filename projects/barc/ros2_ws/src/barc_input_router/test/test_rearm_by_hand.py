# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""ENABLE with a driver changed by hand is the rearm, not "already enabled".

mode_manager's ~/set_driver leaves the arm armed (drives_enabled) but not
armed for work (drivers_by_hand); the door's `enable` must reach mode_manager
then, and the HOME that follows waits until the state is no longer by hand.
The real InputRouter, without spin, with ~/enable stood in for.
"""

import pytest
import rclpy

from barc_interfaces.msg import SystemState
from barc_input_router.input_router_node import InputRouter

ISOLATED_DOMAIN = 103


class _Client:
    """Stands in for mode_manager's ~/enable: counts the calls."""

    def __init__(self):
        self.calls = 0

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.calls += 1

        class _Future:
            def add_done_callback(self, cb):
                pass
        return _Future()


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = InputRouter()
    node._cli["enable"] = _Client()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _state(node, enabled, by_hand):
    msg = SystemState()
    msg.drives_enabled = enabled
    msg.drivers_by_hand = by_hand
    node._state = msg


def test_enable_when_armed_is_the_same_order(node):
    _state(node, True, False)
    ok, text = node._act_enable("gui")
    assert ok and text == "already enabled"
    assert node._cli["enable"].calls == 0


def test_enable_by_hand_is_the_rearm(node):
    _state(node, True, True)
    ok, text = node._act_enable("gui")
    assert ok and text == "enabling"
    assert node._cli["enable"].calls == 1


def test_home_waits_until_not_by_hand(node):
    sent = []
    node._act_home = lambda source: sent.append(source) or (True, "")
    _state(node, True, True)
    node._home_once_enabled(0.0)              # deadline passed: gives up, no HOME
    assert sent == []
    _state(node, True, False)
    node._home_once_enabled(0.0)
    assert sent == ["enable"]


class _Recorder(_Client):
    """Stands in for a service client: keeps the requests."""

    def __init__(self):
        super().__init__()
        self.requests = []

    def call_async(self, request):
        self.requests.append(request)
        return super().call_async(request)


def test_set_driver_goes_through_the_door(node):
    """set_driver parses jN:on|off and all:on|off, and refuses the rest."""
    rec = node._cli["set_driver"] = _Recorder()
    ok, _ = node._run("set_driver", "gui", "j3:off")
    assert ok and rec.requests[-1].joint == 3 and rec.requests[-1].on is False
    ok, _ = node._run("set_driver", "gui", "6:on")
    assert ok and rec.requests[-1].joint == 6 and rec.requests[-1].on is True
    ok, _ = node._run("set_driver", "gui", " All:OFF ")
    assert ok and rec.requests[-1].joint == 0 and rec.requests[-1].on is False
    ok, _ = node._run("set_driver", "gui", "all:on")
    assert ok and rec.requests[-1].joint == 0 and rec.requests[-1].on is True
    for bad in ("j7:on", "j3", "j3:maybe", "", "all", "all:maybe", "every:on"):
        ok, why = node._run("set_driver", "gui", bad)
        assert not ok and "jN:on|off or all:on|off" in why, bad
    assert len(rec.requests) == 4


def test_zero_joint_goes_through_the_door(node):
    rec = node._cli["zero_joint"] = _Recorder()
    ok, _ = node._run("zero_joint", "gui", "j2")
    assert ok and rec.requests[-1].joint == 2
    ok, why = node._run("zero_joint", "gui", "j0")
    assert not ok and "jN" in why
    assert len(rec.requests) == 1


def test_control_mode_goes_through_the_door(node):
    """control_mode turns closed:... into the joint mask, and refuses the rest."""
    rec = node._cli["control_mode"] = _Recorder()
    ok, _ = node._run("control_mode", "gui", "closed:j1,j2,j3,j5")
    assert ok and rec.requests[-1].closed_mask == 0b010111
    ok, _ = node._run("control_mode", "gui", " Closed: 6 , j4 ")
    assert ok and rec.requests[-1].closed_mask == 0b101000
    ok, _ = node._run("control_mode", "gui", "closed:all")
    assert ok and rec.requests[-1].closed_mask == 0b111111
    ok, _ = node._run("control_mode", "gui", "closed:none")
    assert ok and rec.requests[-1].closed_mask == 0
    for bad in ("", "closed", "closed:", "closed:j7", "closed:j1,,j2", "open:j1",
                "j1,j2", "closed:j1:on", "63"):
        ok, why = node._run("control_mode", "gui", bad)
        assert not ok and "closed:jN" in why, bad
    assert len(rec.requests) == 4
