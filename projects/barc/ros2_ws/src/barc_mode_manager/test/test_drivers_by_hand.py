"""The arm's drivers one by one, and the arming's gate on the real arm.

  real arm      the arming waits for /arm_readiness (arm_control's): the
                firmware known, its contract this BARC's, no failing check;
                the simulator does not wait for it
  by hand       one driver on or off, armed and still: SystemState.drives
                changes, every motion is refused until the next arming,
                which turns every driver on again
  disarmed      every driver off; by hand refused

The real ModeManager, without spin, in the isolated domain of the other tests.
"""

import pytest
import rclpy

from barc_interfaces.msg import ArmReadiness, ExecutionState, LinkState, SystemState
from barc_interfaces.srv import SetDriver
from barc_mode_manager.mode_manager_node import ModeManager
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

ISOLATED_DOMAIN = 102
ALL = 63


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = ModeManager()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _connect(node, port=LinkState.USB):
    msg = LinkState()
    msg.phase, msg.port, msg.session = LinkState.PHASE_CONNECTED, port, 1
    node._on_link_state(msg)
    node._on_link_ok(Bool(data=True))


def _ready(node, ready=True, reason=""):
    node._on_readiness(ArmReadiness(ready=ready, reason=reason))


def _call(srv):
    return srv(Trigger.Request(), Trigger.Response())


def _driver(node, joint, on):
    return node._srv_set_driver(SetDriver.Request(joint=joint, on=on), SetDriver.Response())


def _perms(node):
    p = node._permissions()
    return (p.jog, p.goal, p.routine)


def test_the_real_arm_is_armed_only_when_ready(node):
    _connect(node)
    res = _call(node._srv_enable)
    assert not res.success and "has not said" in res.message
    _ready(node, False, "arming checklist: a stop is latched")
    res = _call(node._srv_enable)
    assert not res.success and "a stop is latched" in res.message
    _ready(node)
    assert _call(node._srv_enable).success
    assert node._drives_mask() == ALL


def test_the_simulator_does_not_wait_for_readiness(node):
    _connect(node, LinkState.SIM)
    assert _call(node._srv_enable).success


def test_one_driver_by_hand_refuses_motion_until_the_rearm(node):
    _connect(node)
    _ready(node)
    assert not _driver(node, 3, False).success                # disarmed: all off
    assert node._drives_mask() == 0
    _call(node._srv_enable)
    _call(node._srv_homed)
    assert _perms(node) == (True, True, True)

    res = _driver(node, 3, False)
    assert res.success
    assert node._drives_mask() == ALL & ~0b000100
    assert node._by_hand
    assert _perms(node) == (False, False, False)
    assert _driver(node, 3, True).success                     # on again, still by hand
    assert node._drives_mask() == ALL and node._by_hand
    assert _perms(node) == (False, False, False)

    assert _call(node._srv_enable).success                    # the rearm
    assert not node._by_hand and node._drives_mask() == ALL
    assert not node._homed                                    # HOME first again


def test_by_hand_needs_a_still_armed_real_arm(node):
    _connect(node, LinkState.SIM)
    _call(node._srv_enable)
    assert not _driver(node, 1, False).success                # simulator
    _connect(node)
    _ready(node)
    _call(node._srv_enable)
    node._activity = ExecutionState.ACTIVITY_GOAL
    res = _driver(node, 1, False)
    assert not res.success and "moving" in res.message
    node._activity = ExecutionState.ACTIVITY_NONE
    assert not _driver(node, 7, False).success                # no such joint


def test_disarming_turns_every_driver_off_and_forgets_by_hand(node):
    _connect(node)
    _ready(node)
    _call(node._srv_enable)
    _driver(node, 2, False)
    assert _call(node._srv_disable).success
    assert node._drives_mask() == 0 and not node._by_hand
    assert node._mode() == SystemState.MODE_DISABLED


def test_the_rearm_checks_like_the_arming(node):
    # Arming and rearming are one protocol: an arm armed at the stop is
    # energised again by the rearm, so the real arm waits for the check.
    _connect(node)
    _ready(node)
    assert _call(node._srv_enable).success
    node._enter_estop("test")
    # The latched stop alone fails "stop": that is what the rearm releases.
    node._on_readiness(ArmReadiness(ready=False, firmware_known=True, contract_ok=True,
                                    checks_failed=["stop"], reason="arming checklist: "
                                    "a stop is latched"))
    node._on_readiness(ArmReadiness(ready=False, firmware_known=True, contract_ok=True,
                                    checks_failed=["stop", "tilt"],
                                    reason="arming checklist: the arm is tilted past its "
                                    "limit; a stop is latched"))
    res = _call(node._srv_rearm)
    assert not res.success and "tilted" in res.message
    assert node._estop_latched()                              # the stop stays
    node._on_readiness(ArmReadiness(ready=False, firmware_known=True, contract_ok=True,
                                    checks_failed=["stop"], reason="x"))
    assert _call(node._srv_rearm).success
    assert node._enabled and not node._homed


def test_a_disarmed_arm_rearms_without_the_check(node):
    # Nothing is energised by that rearm: the check comes with the arming.
    _connect(node)
    node._enter_estop("test")
    _ready(node, False, "arming checklist: the arm is tilted past its limit")
    assert _call(node._srv_rearm).success
    assert not node._enabled
