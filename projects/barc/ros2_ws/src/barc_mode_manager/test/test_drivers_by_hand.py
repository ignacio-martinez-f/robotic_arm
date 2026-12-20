# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The stop's sequence, the arming's gate on the real arm, and the drivers one
by one (the owner, 2026-11-30).

  stop          every driver but J2, J3 and J5 cut by the firmware; motion refused
  release       the stop released, the arm DISABLED (rearm_due if it was armed)
  rearm         the arming again: the check, every driver on, HOME first
  real arm      the arming waits for /arm_readiness (arm_control's): the
                firmware known, its contract this BARC's, no failing check;
                the simulator does not wait for it
  by hand       one driver on or off with the arm still and no stop, armed or
                disarmed: the arm DISABLED with that mask until it is armed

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
HOLD = 0b010110          # J2, J3 and J5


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


def _ready(node, ready=True, reason="", drives=0):
    node._on_readiness(ArmReadiness(ready=ready, reason=reason, drives=drives))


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


def test_releasing_the_stop_leaves_the_arm_disarmed_and_the_rearm_is_the_arming(node):
    _connect(node)
    _ready(node)
    _call(node._srv_enable)
    _call(node._srv_homed)
    node._enter_estop("test")
    assert not node._enabled and node._drives_mask() == 0
    assert _call(node._srv_rearm).success                     # the stop released
    assert node._mode() == SystemState.MODE_DISABLED
    assert not node._enabled and node._rearm_due
    assert _perms(node) == (False, False, False)
    # The rearm: the arming's protocol, the check included.
    _ready(node, False, "arming checklist: the arm is tilted past its limit")
    res = _call(node._srv_enable)
    assert not res.success and "tilted" in res.message
    _ready(node)
    assert _call(node._srv_enable).success
    assert node._enabled and not node._homed and not node._rearm_due
    assert node._drives_mask() == ALL


def test_a_stop_on_a_disarmed_arm_is_no_rearm(node):
    _connect(node)
    node._enter_estop("test")
    assert _call(node._srv_rearm).success
    assert not node._rearm_due and not node._enabled


def test_one_driver_by_hand_from_armed_leaves_it_disarmed(node):
    _connect(node)
    _ready(node)
    _call(node._srv_enable)
    _call(node._srv_homed)
    assert _perms(node) == (True, True, True)
    assert _driver(node, 3, False).success
    assert not node._enabled and node._by_hand
    assert node._drives_mask() == ALL & ~0b000100
    assert node._mode() == SystemState.MODE_DISABLED
    assert _perms(node) == (False, False, False)
    assert _driver(node, 3, True).success                     # on again, still by hand
    assert node._drives_mask() == ALL and not node._enabled
    assert _call(node._srv_enable).success                    # armed: all on, HOME first
    assert node._enabled and not node._by_hand and not node._homed


def test_after_a_stop_the_drivers_start_from_what_the_firmware_holds(node):
    # Released, J2, J3 and J5 keep holding the arm; by hand starts from them.
    _connect(node)
    _ready(node)
    _call(node._srv_enable)
    node._enter_estop("test")
    res = _driver(node, 2, False)
    assert not res.success and "release it first" in res.message
    _call(node._srv_rearm)
    _ready(node, drives=HOLD)
    assert _driver(node, 2, False).success
    assert node._drives_mask() == 0b010100                    # J3 and J5 still holding
    assert _driver(node, 1, True).success
    assert node._drives_mask() == 0b010101


def test_by_hand_needs_a_still_real_arm(node):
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


def test_every_driver_off_by_hand_armed_or_disarmed(node):
    # "Desenergizar todos": joint 0, off; the same rules and result as one.
    _connect(node)
    _ready(node)
    _call(node._srv_enable)
    _call(node._srv_homed)
    res = _driver(node, 0, False)
    assert res.success and res.message == "every driver de-energised"
    assert node._drives_mask() == 0 and node._by_hand and not node._enabled
    assert node._mode() == SystemState.MODE_DISABLED
    assert _perms(node) == (False, False, False)
    assert _driver(node, 0, False).success                    # again: still none
    assert node._drives_mask() == 0
    # Disarmed after a stop, J2, J3 and J5 holding: they go off too.
    node._enter_estop("test")
    assert not _driver(node, 0, False).success                # the stop latched
    _call(node._srv_rearm)
    _ready(node, drives=HOLD)
    assert _driver(node, 0, False).success and node._drives_mask() == 0
    # Moving: refused.
    node._activity = ExecutionState.ACTIVITY_GOAL
    assert "moving" in _driver(node, 0, False).message
    node._activity = ExecutionState.ACTIVITY_NONE
    # Arming from there is the rearm: every driver on, HOME first.
    assert _call(node._srv_enable).success
    assert node._enabled and not node._by_hand and node._drives_mask() == ALL


def test_every_driver_on_by_hand_is_not_armed(node):
    # Energised is not armed (the owner, 2026-12-01): all six on by hand
    # leave the arm DISABLED, no motion, and the arming stays enable's.
    _connect(node)
    _ready(node)
    res = _driver(node, 0, True)
    assert res.success and res.message == "every driver energised"
    assert node._drives_mask() == ALL and node._by_hand and not node._enabled
    assert node._mode() == SystemState.MODE_DISABLED
    assert _perms(node) == (False, False, False)
    # The same one by one.
    _driver(node, 0, False)
    for joint in range(1, 7):
        assert _driver(node, joint, True).success
    assert node._drives_mask() == ALL and node._by_hand and not node._enabled
    assert _perms(node) == (False, False, False)
    # From armed: the same, DISABLED by hand.
    assert _call(node._srv_enable).success
    assert node._enabled and not node._by_hand
    assert _driver(node, 0, True).success
    assert not node._enabled and node._by_hand and node._drives_mask() == ALL
    # The arming stays the arming: every driver on, armed, HOME first.
    assert _call(node._srv_enable).success
    assert node._enabled and not node._homed and not node._by_hand


def test_disarming_turns_every_driver_off_and_forgets_by_hand(node):
    _connect(node)
    _ready(node)
    _call(node._srv_enable)
    _driver(node, 2, False)
    _call(node._srv_enable)
    assert _call(node._srv_disable).success
    assert node._drives_mask() == 0 and not node._by_hand
    assert node._mode() == SystemState.MODE_DISABLED


def _button(node, down):
    node._on_estop_button(Bool(data=down))


def test_the_button_stops_and_its_release_releases(node):
    # The physical stop: pressed, the system stops; released, the stop is
    # released and the arm stays disarmed. Arming it again is the rearm.
    _connect(node)
    _ready(node)
    _call(node._srv_enable)
    _button(node, True)
    assert node._estop_latched() and node._mode() == SystemState.MODE_ESTOP
    res = _call(node._srv_rearm)
    assert not res.success and "release the emergency button" in res.message
    _button(node, False)
    assert not node._estop_latched()
    assert node._mode() == SystemState.MODE_DISABLED and node._rearm_due
    assert _call(node._srv_enable).success                    # the rearm


def test_the_button_takes_command_of_a_virtual_stop(node):
    # Virtual first, then the button: the button takes command, and its
    # release releases the whole stop.
    _connect(node)
    node._enter_estop("test")
    assert node._estop_sw
    _button(node, True)
    assert not node._estop_sw and node._estop_latched()
    _button(node, False)
    assert not node._estop_latched()


def test_a_virtual_stop_is_ignored_while_the_button_holds(node):
    _connect(node)
    _button(node, True)
    node._enter_estop("test")
    assert not node._estop_sw
    _button(node, False)
    assert not node._estop_latched()


def test_a_virtual_stop_is_released_by_its_own_release(node):
    _connect(node)
    node._enter_estop("test")
    assert _call(node._srv_rearm).success
    assert not node._estop_latched()


def test_a_silent_stop_latches_like_any_stop(node):
    # The CAN bus silent: the firmware stopped without cutting a driver;
    # here it is a stop all the same, released and then rearmed.
    _connect(node)
    _ready(node, drives=ALL)
    _call(node._srv_enable)
    node._on_readiness(ArmReadiness(ready=False, stop=8, drives=ALL,
                                    reason="arming checklist: the CAN bus to the "
                                    "encoders' node is down"))
    assert node._estop_latched() and "CAN bus" in node._status
    assert _call(node._srv_rearm).success                     # released
    assert not node._estop_latched() and node._rearm_due
    res = _call(node._srv_enable)                             # the bus still down
    assert not res.success and "CAN bus" in res.message
    _ready(node, drives=ALL)
    assert _call(node._srv_enable).success


def test_a_silent_stop_on_the_simulator_means_nothing(node):
    _connect(node, LinkState.SIM)
    node._on_readiness(ArmReadiness(stop=4))
    assert not node._estop_latched()


def test_a_joint_that_does_not_follow_is_a_silent_stop(node):
    _connect(node)
    _ready(node, drives=ALL)
    _call(node._srv_enable)
    node._on_readiness(ArmReadiness(ready=False, stop=16, drives=ALL, reason="x"))
    assert node._estop_latched() and "does not follow" in node._status


def _lose_link(node, session=1):
    msg = LinkState()
    msg.phase, msg.port, msg.session = LinkState.PHASE_LINK_LOST, LinkState.USB, session
    node._on_link_state(msg)
    node._on_link_ok(Bool(data=False))


def test_a_lost_link_keeps_j2_j3_and_j5_holding(node):
    # 2026-12-15: a "drives off" after a one-second link loss dropped the arm.
    _connect(node)
    _ready(node, drives=ALL)
    _call(node._srv_enable)
    _call(node._srv_homed)
    _lose_link(node)
    assert not node._enabled and not node._homed
    assert node._drives_mask() == HOLD                       # disarmed, still holding
    _connect(node)                                            # back, the same session
    assert node._drives_mask() == HOLD
    msg = LinkState()
    msg.phase, msg.port, msg.session = LinkState.PHASE_CONNECTED, LinkState.USB, 2
    node._on_link_state(msg)                                  # a new session
    assert node._drives_mask() == HOLD
    _ready(node, drives=HOLD)
    assert _call(node._srv_enable).success                    # the arming, all six
    assert node._drives_mask() == ALL


def test_a_lost_link_holds_only_what_was_on(node):
    _connect(node)
    _ready(node)
    _lose_link(node)                                          # disarmed: nothing on
    assert node._drives_mask() == 0
    _connect(node)
    _ready(node)
    assert _driver(node, 3, True).success                     # J3 alone, by hand
    _lose_link(node)
    assert node._drives_mask() == 0b000100


def test_a_lost_link_on_the_simulator_turns_them_off(node):
    _connect(node, LinkState.SIM)
    _call(node._srv_enable)
    msg = LinkState()
    msg.phase, msg.port, msg.session = LinkState.PHASE_LINK_LOST, LinkState.SIM, 1
    node._on_link_state(msg)
    node._on_link_ok(Bool(data=False))
    assert node._drives_mask() == 0
