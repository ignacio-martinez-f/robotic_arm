# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The pure alarm rules, tested on their own, with no node and no rclpy spin."""

from arm_interfaces.msg import ArmFault
from barc_interfaces.msg import Heartbeat as HeartbeatMsg, SystemState

from barc_system_watchdog.alarm_rules import (arm_fault_alarm,
                                              joint_limit_alarm, nodes_alarm)

NAMES = ["joint_1", "joint_2"]
LOWER = [-1.0, -1.0]
UPPER = [1.0, 1.0]
MARGIN = 0.1


def _fault(code, joint=0):
    msg = ArmFault()
    msg.fault = code
    msg.joint = joint
    return msg


# ---- arm_fault_alarm ----
def test_no_fault_is_no_alarm():
    assert arm_fault_alarm(None) is None


def test_driver_fault_names_the_joint():
    cause, _severity, detail, _action = arm_fault_alarm(
        _fault(ArmFault.FAULT_DRIVER, 3))
    assert cause == SystemState.ALARM_DRIVER_FAULT
    assert "(joint_3)" in detail


def test_critical_tilt_deenergises():
    _cause, severity, _detail, _action = arm_fault_alarm(
        _fault(ArmFault.FAULT_TILT_CRITICAL))
    assert severity == SystemState.SEVERITY_DEENERGISE


def test_unknown_fault_is_other():
    cause, _severity, _detail, _action = arm_fault_alarm(_fault(250))
    assert cause == SystemState.ALARM_OTHER


# ---- joint_limit_alarm ----
def test_joint_inside_the_margin_is_no_alarm():
    joints = {"joint_1": 1.05, "joint_2": -1.05}
    assert joint_limit_alarm(joints, NAMES, LOWER, UPPER, MARGIN) is None


def test_joint_outside_its_travel_names_the_joint():
    joints = {"joint_1": 0.0, "joint_2": 1.5}
    cause, _severity, detail, _action = joint_limit_alarm(
        joints, NAMES, LOWER, UPPER, MARGIN)
    assert cause == SystemState.ALARM_JOINT_LIMIT
    assert "joint_2" in detail


def test_joint_absent_from_the_readings_is_skipped():
    joints = {"joint_2": 0.0}
    assert joint_limit_alarm(joints, NAMES, LOWER, UPPER, MARGIN) is None


# ---- nodes_alarm ----
CORE = ["motion_controller", "mode_manager", "link_manager"]
OPTIONAL = ["tool_manager"]
EXPECTED = CORE + OPTIONAL
NOW = 100.0


def _beats(**by_name):
    """Beats of the nodes given as name=(age_s, status, detail)."""
    return {name: (NOW - age, status, detail)
            for name, (age, status, detail) in by_name.items()}


def _ok(age=0.1):
    return (age, HeartbeatMsg.STATUS_OK, "")


def _degraded(detail="slow"):
    return (0.1, HeartbeatMsg.STATUS_DEGRADED, detail)


def _call(beats, restarted=None):
    return nodes_alarm(EXPECTED, CORE, beats, NOW, 3.0, "", restarted)


def test_silent_motion_controller_halts():
    beats = _beats(motion_controller=_ok(10.0), mode_manager=_ok(),
                   link_manager=_ok(), tool_manager=_ok())
    _cause, severity, _detail, _action = _call(beats)
    assert severity == SystemState.SEVERITY_HALT


def test_never_seen_core_node_blocks():
    beats = _beats(motion_controller=_ok(), mode_manager=_ok(),
                   tool_manager=_ok())
    _cause, severity, detail, _action = _call(beats)
    assert severity == SystemState.SEVERITY_BLOCK
    assert detail == "not running: link_manager"


def test_never_seen_optional_node_is_no_alarm():
    beats = _beats(motion_controller=_ok(), mode_manager=_ok(),
                   link_manager=_ok())
    assert _call(beats) is None


def test_only_link_manager_degraded_is_a_notice():
    beats = _beats(motion_controller=_ok(), mode_manager=_ok(),
                   link_manager=_degraded(), tool_manager=_ok())
    _cause, severity, _detail, _action = _call(beats)
    assert severity == SystemState.SEVERITY_NOTICE


def test_silent_node_is_not_listed_while_it_restarts():
    beats = _beats(motion_controller=_ok(10.0), mode_manager=_ok(),
                   link_manager=_ok(), tool_manager=_ok())
    assert _call(beats, restarted={"motion_controller"}) is None
