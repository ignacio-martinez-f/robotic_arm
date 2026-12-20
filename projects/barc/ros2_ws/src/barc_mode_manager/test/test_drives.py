# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The drives: DISABLED at every connection, ENABLE, the first HOME, DISABLE.

  connect     DISABLED, nothing authorised
  enable      IDLE, only a goal (the first HOME) until ~/homed
  homed       everything, as before this existed
  stop        drives off (J2, J3 and J5 hold, the firmware's); releasing it leaves
              the arm DISABLED, and arming it again is the rearm (rearm_due);
              a new session or a lost port disarm it too (on the real arm J2, J3
              and J5 keep holding: test_drivers_by_hand.py)
  disable     DISABLED; refused while the arm moves

The real ModeManager, without spin, in the isolated domain of the other tests.
"""

import pytest
import rclpy

from barc_interfaces.msg import ExecutionState, LinkState, SystemState
from barc_interfaces.srv import RaiseAlarm, SetMode
from barc_mode_manager.mode_manager_node import ModeManager
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

ISOLATED_DOMAIN = 101


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = ModeManager()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _phase(node, phase, port=LinkState.SIM, session=1):
    msg = LinkState()
    msg.phase, msg.port, msg.session = phase, port, session
    node._on_link_state(msg)
    node._on_link_ok(Bool(data=phase == LinkState.PHASE_CONNECTED))


def _call(srv, node):
    return srv(Trigger.Request(), Trigger.Response())


def _perms(node):
    p = node._permissions()
    return (p.jog, p.goal, p.routine)


def test_a_connection_starts_disabled_and_enable_wants_home_first(node):
    _phase(node, LinkState.PHASE_CONNECTED)
    assert node._mode() == SystemState.MODE_DISABLED
    assert _perms(node) == (False, False, False)
    assert _call(node._srv_enable, node).success
    assert node._mode() == SystemState.MODE_IDLE
    assert _perms(node) == (False, True, False)      # only the first HOME
    assert _call(node._srv_homed, node).success
    assert _perms(node) == (True, True, True)
    assert _call(node._srv_enable, node).success     # again: the same order
    assert node._homed


def test_enable_is_refused_without_arm_with_the_stop_and_with_an_alarm(node):
    assert not _call(node._srv_enable, node).success          # no port
    _phase(node, LinkState.PHASE_CONNECTED)
    node._enter_estop("test")
    res = _call(node._srv_enable, node)
    assert not res.success and "rearm" in res.message
    assert _call(node._srv_rearm, node).success
    assert node._mode() == SystemState.MODE_DISABLED          # rearmed: still off
    req = RaiseAlarm.Request()
    req.cause, req.severity, req.detail = (SystemState.ALARM_TILT,
                                           SystemState.SEVERITY_HALT, "x")
    node._srv_raise_alarm(req, RaiseAlarm.Response())
    assert not _call(node._srv_enable, node).success


def test_the_stop_a_new_session_and_a_lost_port_turn_them_off(node):
    _phase(node, LinkState.PHASE_CONNECTED)
    for cut in (lambda: node._enter_estop("test"),
                lambda: _phase(node, LinkState.PHASE_CONNECTED, session=7),
                lambda: _phase(node, LinkState.PHASE_LINK_LOST, session=7)):
        if node._estop_latched():
            _call(node._srv_rearm, node)
        _phase(node, LinkState.PHASE_CONNECTED, session=node._link_state.session)
        assert _call(node._srv_enable, node).success
        _call(node._srv_homed, node)
        cut()
        assert not node._enabled and not node._homed


def test_disable_waits_for_the_arm_to_stop(node):
    _phase(node, LinkState.PHASE_CONNECTED)
    _call(node._srv_enable, node)
    _call(node._srv_homed, node)
    node._activity = ExecutionState.ACTIVITY_GOAL
    assert not _call(node._srv_disable, node).success
    node._activity = ExecutionState.ACTIVITY_NONE
    assert _call(node._srv_disable, node).success
    assert node._mode() == SystemState.MODE_DISABLED
    assert not _call(node._srv_homed, node).success          # off: nothing to home


def test_teach_wants_the_drives_on_and_the_first_home(node):
    _phase(node, LinkState.PHASE_CONNECTED)
    req = SetMode.Request()
    req.mode = SystemState.MODE_TEACH
    assert not node._srv_set_mode(req, SetMode.Response()).success
    _call(node._srv_enable, node)
    assert not node._srv_set_mode(req, SetMode.Response()).success


def test_a_released_stop_leaves_the_arm_disarmed_and_names_the_rearm(node):
    """Released, the arm is DISABLED (the owner, 2026-11-30): arming it again
    is the rearm, the first arming's protocol, its HOME the first again
    (unplanned, no soft limits). A new session in between forgets the name."""
    _phase(node, LinkState.PHASE_CONNECTED)
    _call(node._srv_enable, node)
    _call(node._srv_homed, node)
    node._enter_estop("test")
    assert node._mode() == SystemState.MODE_ESTOP and not node._enabled
    res = _call(node._srv_rearm, node)
    assert res.success and "DISABLED" in res.message
    assert node._mode() == SystemState.MODE_DISABLED and node._rearm_due
    assert _perms(node) == (False, False, False)
    assert _call(node._srv_enable, node).success              # the rearm
    assert node._enabled and not node._homed and not node._rearm_due
    assert _perms(node) == (False, True, False)               # only that HOME
    # Stopped armed, but the port came back as a new session: no rearm due.
    node._enter_estop("test")
    _phase(node, LinkState.PHASE_CONNECTED, session=2)
    res = _call(node._srv_rearm, node)
    assert res.success and "DISABLED" in res.message
    assert node._mode() == SystemState.MODE_DISABLED
    assert not node._rearm_due


def _alarm(node, cause):
    req = RaiseAlarm.Request()
    req.cause, req.severity, req.detail = cause, SystemState.SEVERITY_HALT, "x"
    node._srv_raise_alarm(req, RaiseAlarm.Response())


def test_a_joint_that_did_not_follow_does_not_block_the_release(node):
    """The owner, 2026-12-07: the firmware's silent stop for a joint that did
    not follow raises ALARM_ENCODER_MISMATCH, and only the stop's release
    makes the firmware forget the joint. The release clears that alarm with
    it; any other blocking alarm still has to be cleared first."""
    _phase(node, LinkState.PHASE_CONNECTED, port=LinkState.USB)
    _call(node._srv_enable, node)
    node._enter_estop("silent stop: a joint does not follow its order")
    _alarm(node, SystemState.ALARM_ENCODER_MISMATCH)
    res = _call(node._srv_rearm, node)
    assert res.success and "DISABLED" in res.message
    assert node._alarm_cause == SystemState.ALARM_NONE
    assert node._mode() == SystemState.MODE_DISABLED
    # Another cause still blocks the release, and stays.
    node._enter_estop("test")
    _alarm(node, SystemState.ALARM_TILT)
    res = _call(node._srv_rearm, node)
    assert not res.success and "clear_alarm" in res.message
    assert node._alarm_cause == SystemState.ALARM_TILT and node._estop_latched()
