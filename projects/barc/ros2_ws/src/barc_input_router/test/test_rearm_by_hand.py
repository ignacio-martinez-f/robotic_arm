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
