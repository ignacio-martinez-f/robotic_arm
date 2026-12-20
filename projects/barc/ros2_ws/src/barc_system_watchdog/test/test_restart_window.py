# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The expect_restart window expires, and a degraded link_manager does not stop.

Two properties of the watchdog that hide each other, and so go together, and
two more that live in the same window -- a node quiet inside it is not listed
on /active_alarms until it expires, and the window is not over until the last
node of the restart beats again:

  The window of expect_restart is measured with time.monotonic(): on the ROS
  clock a node on use_sim_time would make it last whatever Gazebo says, and
  compared with seconds since boot a wall-clock deadline would never pass. A
  window that never closes lets a core node die unreported for the rest of
  the session -- at every start from the desktop icon, where the notice
  arrives during the startup grace and nobody is seen leaving.

  A degraded link_manager is NOTICE, not BLOCK: losing the link already
  blocks through DISCONNECTED, and a BLOCK would not be cleared when its cause
  goes (it would leave ALARM with an empty /active_alarms).

No other node and no traffic are needed: the real SystemWatchdog is built and
_check is called by hand, with the heartbeats put in its dictionary. The node's
timer does not run because nobody spins, so the checks are exactly the ones the
test asks for. _raise is replaced by a record, which is what is looked at: what
would have been taken to mode_manager.

WHY A DOMAIN OF ITS OWN
  For the same reason as mode_manager/test/test_estop_qos.py: it is built and
  tested with the system up, and a second /system_watchdog in the live graph
  would publish a latched /active_alarms and a /link_ok on top of the real
  ones. The default context of THIS process is born in a separate domain, and
  DDS does not discover across domains.
"""

import time

import pytest
import rclpy
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

from barc_interfaces.msg import Heartbeat as HeartbeatMsg, SystemState
from barc_system_watchdog.system_watchdog_node import SystemWatchdog


# Different from mode_manager's 101, in case colcon tests both packages at
# once, and away from the low numbers handed out by hand.
ISOLATED_DOMAIN = 77

# Short so the test does not take long, and ample next to what a _check takes.
RESTART_GRACE = 1.0


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = SystemWatchdog()
    assert node.context.get_domain_id() == ISOLATED_DOMAIN
    # No startup grace: what is tested is what comes after it.
    node._started = time.monotonic() - node._grace - 1.0
    node.set_parameters([Parameter("restart_grace", value=RESTART_GRACE)])
    node.raised = []

    def record(cause, severity, detail, action):
        node.raised.append((cause, severity, detail))
    node._raise = record
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _beat(node, states):
    """A recent heartbeat from each node in `states` (name -> (status, detail))."""
    now = time.monotonic()
    for name, (status, detail) in states.items():
        node._beats[name] = (now, status, detail)


def _core_without(node, absent):
    return {n: (HeartbeatMsg.STATUS_OK, "") for n in node._core if n != absent}


def _check_times(node, times):
    for _ in range(times):
        _beat(node, _core_without(node, "motion_controller"))
        node._check()


def test_restart_window_expires_even_if_nobody_leaves(node):
    assert "motion_controller" in node._core

    # The notice arrives and nobody dies: a start from the desktop icon, or
    # somebody who gives notice and then kills nobody.
    res = node._srv_expect_restart(Trigger.Request(), Trigger.Response())
    assert res.success

    # The end of the window is on the clock it is compared with. On the ROS
    # clock this would be about 1.8e9 s minus the time since boot.
    left = node._restart_until - time.monotonic()
    assert 0.0 < left <= RESTART_GRACE

    # While it lasts, an absent motion_controller is seen but not raised.
    _check_times(node, node._debounce + 1)
    assert node._restarting(time.monotonic())
    assert node.raised == []

    # Past the deadline, the window closes by itself...
    time.sleep(RESTART_GRACE + 0.2)
    assert not node._restarting(time.monotonic())

    # ...and the same absent node is an alarm again, after the debounce.
    _check_times(node, node._debounce)
    assert node.raised, "past restart_grace, an absent core node does not alarm"
    cause, severity, detail = node.raised[-1]
    assert cause == SystemState.ALARM_OTHER
    assert severity == SystemState.SEVERITY_BLOCK
    assert detail == "not running: motion_controller"


def test_quiet_node_inside_the_window_is_not_listed(node):
    """A node restarted on purpose is not "stopped responding" until the window expires."""
    published = []
    node._publish_alarms = lambda active: published.append(
        [detail for _, _, detail, _ in active])
    states = {n: (HeartbeatMsg.STATUS_OK, "") for n in node._core}
    states["tool_manager"] = (HeartbeatMsg.STATUS_OK, "")
    _beat(node, states)
    # tool_manager killed by a clock restart: its last beat is old.
    stale = time.monotonic() - node._hb_timeout - 1.0
    node._beats["tool_manager"] = (stale, HeartbeatMsg.STATUS_OK, "")

    node._srv_expect_restart(Trigger.Request(), Trigger.Response())
    _beat(node, {n: (HeartbeatMsg.STATUS_OK, "") for n in node._core})
    node._check()
    assert published[-1] == [], "a node quiet inside the window is listed"

    # Past the deadline it is listed again, with its usual words.
    time.sleep(RESTART_GRACE + 0.2)
    _beat(node, {n: (HeartbeatMsg.STATUS_OK, "") for n in node._core})
    node._check()
    assert published[-1] == ["stopped responding: tool_manager"]


def test_window_waits_for_the_last_node_back(node):
    """The first node back does not close the window on the one still starting."""
    node.set_parameters([Parameter("restart_grace", value=30.0)])
    everybody = {n: (HeartbeatMsg.STATUS_OK, "") for n in node._core}
    everybody["tool_manager"] = (HeartbeatMsg.STATUS_OK, "")
    _beat(node, everybody)
    node._srv_expect_restart(Trigger.Request(), Trigger.Response())

    # A degraded node is not a departure: the window stays, not "over".
    _beat(node, dict(everybody, motion_controller=(
        HeartbeatMsg.STATUS_DEGRADED, "no /system_state: nobody is authorising")))
    node._check()
    _beat(node, everybody)
    node._check()
    assert node._restarting(time.monotonic()), "closed with nobody gone"

    # Both killed; motion_controller back, still settling, and tool_manager's
    # last beat 2 s old: younger than the heartbeat timeout, older than a
    # beat and a half.
    published = []
    node._publish_alarms = lambda active: published.append(
        [detail for _, _, detail, _ in active])
    now = time.monotonic()
    node._beats["motion_controller"] = (now - node._hb_timeout - 1.0,
                                        HeartbeatMsg.STATUS_OK, "")
    node._check()
    assert node._restart_began
    _beat(node, {n: s for n, s in everybody.items() if n != "tool_manager"})
    _beat(node, {"motion_controller": (
        HeartbeatMsg.STATUS_DEGRADED, "no /system_state: nobody is authorising")})
    node._beats["tool_manager"] = (time.monotonic() - 2.0,
                                   HeartbeatMsg.STATUS_OK, "")
    node._check()
    assert node._restarting(time.monotonic()), "closed before tool_manager was back"
    # Neither the restarted node settling nor the one still starting is listed.
    assert published[-1] == []

    # tool_manager beats again: now it is over.
    _beat(node, everybody)
    node._check()
    assert not node._restarting(time.monotonic())
    assert node.raised == []


def test_degraded_link_manager_alone_is_a_notice(node):
    states = {n: (HeartbeatMsg.STATUS_OK, "") for n in node._core}
    states["link_manager"] = (HeartbeatMsg.STATUS_DEGRADED,
                              "move_group closed, relaunching")
    _beat(node, states)

    cause, severity, detail, _ = node._check_nodes(time.monotonic())
    assert cause == SystemState.ALARM_OTHER
    assert severity == SystemState.SEVERITY_NOTICE
    assert detail == "link_manager: move_group closed, relaunching"

    # And what reaches mode_manager is that NOTICE, which does not go to
    # MODE_ALARM.
    for _ in range(node._debounce):
        _beat(node, states)
        node._check()
    assert node.raised[-1][1] == SystemState.SEVERITY_NOTICE


def test_degraded_other_node_still_blocks(node):
    states = {n: (HeartbeatMsg.STATUS_OK, "") for n in node._core}
    states["link_manager"] = (HeartbeatMsg.STATUS_DEGRADED, "no link")
    states["motion_controller"] = (HeartbeatMsg.STATUS_DEGRADED, "stuck")
    _beat(node, states)
    assert node._check_nodes(time.monotonic())[1] == SystemState.SEVERITY_BLOCK

    states["link_manager"] = (HeartbeatMsg.STATUS_OK, "")
    _beat(node, states)
    assert node._check_nodes(time.monotonic())[1] == SystemState.SEVERITY_BLOCK
