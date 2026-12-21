# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""An on-demand node stopped on request raises nothing; one that dies, NOTICE.

The pad is switched on and off from the interface's Utilities menu, through
gamepad.sh, while the rest of the system runs. Both ends of that are a
heartbeat that stops, and only the notice on ~/expect_stop/<node> tells them
apart:

  Announced, the silence is forgotten before the heartbeat timeout could call
  it silent: /active_alarms stays empty and nothing reaches mode_manager, and
  the node is watched again from its first beat when it is switched back on.

  Unannounced, it died on its own: listed and raised as "stopped responding",
  NOTICE, which blocks nothing -- the pad holds no privilege over the arm.

  Never switched on, it is not missing: only a core node is.

Built like test_restart_window.py: the real SystemWatchdog in a domain of its
own, _check called by hand with the heartbeats put in its dictionary, and
_raise replaced by a record of what would have been taken to mode_manager.
"""

import time

import pytest
import rclpy
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

from barc_interfaces.msg import Heartbeat as HeartbeatMsg, SystemState
from barc_system_watchdog.notices import BACK_FRESH
from barc_system_watchdog.system_watchdog_node import SystemWatchdog


# Away from test_restart_window.py's 77 and mode_manager's 101, in case colcon
# runs them at once.
ISOLATED_DOMAIN = 78

PAD = "gamepad_driver"


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = SystemWatchdog()
    assert node.context.get_domain_id() == ISOLATED_DOMAIN
    # No startup grace: what is tested is what comes after it.
    node._started = time.monotonic() - node._grace - 1.0
    node.set_parameters([Parameter("restart_grace", value=2.0)])
    node.raised = []
    node.published = []

    def record(cause, severity, detail, action):
        node.raised.append((cause, severity, detail))
    node._raise = record

    def keep(active):
        node.published.append(list(active))
    node._publish_alarms = keep
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _beat(node, names, age=0.0):
    """A heartbeat from each of `names`, `age` seconds old."""
    at = time.monotonic() - age
    for name in names:
        node._beats[name] = (at, HeartbeatMsg.STATUS_OK, "")


def _checks(node, times, pad_age=None):
    """`times` checks with the core beating, and the pad `pad_age` s quiet."""
    for _ in range(times):
        _beat(node, node._core)
        if pad_age is not None:
            node._beats[PAD] = (time.monotonic() - pad_age,
                                HeartbeatMsg.STATUS_OK, "")
        node._check()


def test_the_pad_is_on_demand_by_default(node):
    assert PAD in node._on_demand
    assert PAD not in node._optional
    assert PAD in node._expected


def test_never_switched_on_is_not_missing(node):
    _checks(node, node._debounce + 1)
    assert node.raised == []
    assert node.published[-1] == []


def test_stopped_on_request_raises_nothing(node):
    _checks(node, 2, pad_age=0.0)

    res = node._srv_expect_stop(PAD, Trigger.Response())
    assert res.success

    # The pad goes quiet: first a moment, then past the heartbeat timeout, as
    # a real stop would look check after check. The first check past
    # BACK_FRESH forgets it, before it could read as silent.
    node._beats[PAD] = (time.monotonic() - BACK_FRESH - 0.1,
                        HeartbeatMsg.STATUS_OK, "")
    _checks(node, 1)
    assert PAD not in node._beats
    assert PAD not in node._stopping

    _checks(node, node._debounce + 2)
    assert node.raised == []
    assert all(alarms == [] for alarms in node.published)

    # Switched on again, it is watched again from its first beat...
    _checks(node, 2, pad_age=0.0)
    assert node.raised == []
    # ...so a death after that, with no notice, is reported.
    _checks(node, node._debounce, pad_age=node._hb_timeout + 1.0)
    assert node.raised, "a pad that dies after being switched back on is not reported"


def test_dying_on_its_own_is_a_notice(node):
    _checks(node, 2, pad_age=0.0)

    _checks(node, node._debounce, pad_age=node._hb_timeout + 1.0)
    assert node.raised, "a pad that dies with no notice is not reported"
    cause, severity, detail = node.raised[-1]
    assert cause == SystemState.ALARM_OTHER
    assert severity == SystemState.SEVERITY_NOTICE
    assert detail == f"stopped responding: {PAD}"
    assert node.published[-1], "the dead pad is not listed on /active_alarms"


def test_a_notice_with_no_stop_expires(node):
    """An announced stop that never happens leaves the node watched as ever."""
    _checks(node, 1, pad_age=0.0)
    node._srv_expect_stop(PAD, Trigger.Response())
    assert PAD in node._stopping

    time.sleep(node.get_parameter("restart_grace").value + 0.2)
    _checks(node, 1, pad_age=0.0)
    assert PAD not in node._stopping
    assert PAD in node._beats

    _checks(node, node._debounce, pad_age=node._hb_timeout + 1.0)
    assert node.raised
    assert node.raised[-1][1] == SystemState.SEVERITY_NOTICE


def test_a_core_node_cannot_be_on_demand():
    # The way launch_barc.sh hands the list over: on the command line.
    rclpy.init(args=["--ros-args", "-p",
                     f"on_demand_nodes:=[input_router,{PAD}]"],
               domain_id=ISOLATED_DOMAIN)
    try:
        node = SystemWatchdog()
        try:
            assert node._on_demand == [PAD]
            assert "input_router" in node._core
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()
