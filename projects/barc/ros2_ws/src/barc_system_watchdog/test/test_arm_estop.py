# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The emergency stop's way to the arm, and what the log says about it.

Over USB and WiFi the order goes to arm_control's ~/estop, the only node that
talks to the firmware; with the simulator there is nothing to send it to. The
line is what an operator reads to know whether the drives were cut, so each
outcome has its own: sent, not answered, and the simulator's.

As in test_restart_window.py: the real SystemWatchdog, callbacks called by
hand, in a separate domain so as not to show up in the live graph. Here it is
spun, with a stand-in for arm_control, because the order is a real call.
"""

import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor

from barc_interfaces.msg import EventLog, LinkState, SystemState
from barc_interfaces.srv import RaiseAlarm
from std_srvs.srv import SetBool
from barc_system_watchdog.system_watchdog_node import (ARM_ESTOP_TIMEOUT,
                                                  SystemWatchdog)


# The same as the other tests of this package: they run in the same process,
# one after the other, and each closes its context when it ends.
ISOLATED_DOMAIN = 77


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = SystemWatchdog()
    assert node.context.get_domain_id() == ISOLATED_DOMAIN
    node.logs = []
    node._log = lambda level, text: node.logs.append((level, text))
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _port(node, port):
    msg = LinkState()
    msg.phase = LinkState.PHASE_CONNECTED
    msg.port = port
    node._on_link_state(msg)
    node.logs.clear()


def _arm_control(orders):
    """A stand-in for arm_control's ~/estop that notes every order."""
    arm = rclpy.create_node("arm_control")

    def serve(req, res):
        orders.append(req.data)
        res.success = True
        return res

    arm.create_service(SetBool, "~/estop", serve)
    return arm


def _mode_manager():
    """A stand-in for mode_manager's raise_alarm that takes every alarm."""
    mm = rclpy.create_node("mode_manager")

    def serve(req, res):
        res.success = True
        return res

    mm.create_service(RaiseAlarm, "~/raise_alarm", serve)
    return mm


def _state(estop_sw=False, severity=SystemState.SEVERITY_HALT):
    msg = SystemState()
    msg.estop_sw = estop_sw
    msg.alarm_severity = severity
    return msg


def _spin_until(executor, done, timeout):
    end = time.monotonic() + timeout
    while not done() and time.monotonic() < end:
        executor.spin_once(timeout_sec=0.05)
    return done()


def test_simulator_only_says_it(node):
    _port(node, LinkState.SIM)
    node._command_arm_estop(True)
    assert node.logs == [(EventLog.LEVEL_WARN,
                          "[sim] would be sent to the arm: STOP (no firmware "
                          "connected)")]


def test_no_arm_control_is_said_at_once(node):
    _port(node, LinkState.USB)
    node._command_arm_estop(True)
    assert node.logs == [(EventLog.LEVEL_WARN,
                          "STOP not sent to the arm over USB: arm_control did "
                          "not answer; the motion is held through "
                          "motion_controller")]


def test_stop_and_release_reach_arm_control(node):
    orders = []
    arm = _arm_control(orders)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(arm)
    try:
        _port(node, LinkState.WIFI)
        assert _spin_until(executor, node._arm_estop_cli.service_is_ready, 5.0)

        node._command_arm_estop(True)
        assert _spin_until(executor, lambda: node.logs, 5.0)
        assert orders == [True]
        assert node.logs == [(EventLog.LEVEL_WARN, "STOP sent to the arm over WiFi")]

        node.logs.clear()
        node._command_arm_estop(False)
        assert _spin_until(executor, lambda: node.logs, 5.0)
        assert orders == [True, False]
        assert node.logs == [(EventLog.LEVEL_INFO,
                              "stop release sent to the arm over WiFi")]

        # And nothing more once the timeout has passed: one line per order.
        _spin_until(executor, lambda: False, ARM_ESTOP_TIMEOUT + 0.3)
        assert len(node.logs) == 1
    finally:
        executor.shutdown()
        arm.destroy_node()


def test_arm_control_that_does_not_answer(node):
    # There, but not turning: its service is in the graph and nobody spins it.
    orders = []
    arm = _arm_control(orders)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        _port(node, LinkState.USB)
        assert _spin_until(executor, node._arm_estop_cli.service_is_ready, 5.0)

        node._command_arm_estop(False)
        assert _spin_until(executor, lambda: node.logs, ARM_ESTOP_TIMEOUT + 2.0)
        assert orders == []
        assert node.logs == [(EventLog.LEVEL_WARN,
                              "stop release not sent to the arm over USB: "
                              "arm_control did not answer; the arm stays "
                              "stopped: stop and rearm again")]
    finally:
        executor.shutdown()
        arm.destroy_node()


def test_stop_put_on_before_the_port_reaches_the_arm(node):
    # The stop is latched with no port; the port opens later. Only the edge of
    # estop_sw would never send it: the arm would come up energised under a
    # latched stop.
    orders = []
    arm = _arm_control(orders)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(arm)
    try:
        node._on_state(_state(estop_sw=True))
        assert orders == []

        _port(node, LinkState.USB)
        assert _spin_until(executor, lambda: orders, 5.0)
        assert orders == [True]
        assert _spin_until(executor, lambda: node.logs, 2.0)
        assert node.logs == [(EventLog.LEVEL_WARN, "STOP sent to the arm over USB")]

        # Once answered, it is not sent again.
        _spin_until(executor, lambda: False, 1.5)
        assert orders == [True]
    finally:
        executor.shutdown()
        arm.destroy_node()


def test_power_cut_is_released_when_its_alarm_goes(node):
    orders = []
    arm = _arm_control(orders)
    mm = _mode_manager()
    executor = SingleThreadedExecutor()
    for n in (node, arm, mm):
        executor.add_node(n)
    try:
        _port(node, LinkState.WIFI)
        assert _spin_until(executor, lambda: (
            node._arm_estop_cli.service_is_ready()
            and node._alarm_cli.service_is_ready()), 5.0)

        node._raise(SystemState.ALARM_TILT, SystemState.SEVERITY_DEENERGISE,
                    "THE BASE IS TIPPING", "stand clear")
        assert _spin_until(executor, lambda: orders, 5.0)
        assert orders == [True]

        # A state from before mode_manager took the alarm releases nothing.
        node._on_state(_state())
        node._on_state(_state(severity=SystemState.SEVERITY_DEENERGISE))
        _spin_until(executor, lambda: False, 0.3)
        assert orders == [True]

        # The alarm cleared: the arm is released.
        node.logs.clear()
        node._on_state(_state())
        assert _spin_until(executor, lambda: len(orders) == 2, 5.0)
        assert orders == [True, False]
        assert _spin_until(executor, lambda: node.logs, 2.0)
        assert node.logs == [(EventLog.LEVEL_INFO,
                              "stop release sent to the arm over WiFi")]
    finally:
        executor.shutdown()
        arm.destroy_node()
        mm.destroy_node()


def test_power_cut_under_a_stop_waits_for_the_rearm(node):
    orders = []
    arm = _arm_control(orders)
    mm = _mode_manager()
    executor = SingleThreadedExecutor()
    for n in (node, arm, mm):
        executor.add_node(n)
    try:
        _port(node, LinkState.USB)
        assert _spin_until(executor, lambda: (
            node._arm_estop_cli.service_is_ready()
            and node._alarm_cli.service_is_ready()), 5.0)

        node._on_state(_state(estop_sw=True))
        node._raise(SystemState.ALARM_TILT, SystemState.SEVERITY_DEENERGISE,
                    "THE BASE IS TIPPING", "stand clear")
        assert _spin_until(executor, lambda: len(orders) == 2, 5.0)
        node._on_state(_state(True, SystemState.SEVERITY_DEENERGISE))

        # The alarm goes, the stop stays: nothing is released.
        node._on_state(_state(estop_sw=True))
        _spin_until(executor, lambda: False, 0.3)
        assert orders == [True, True]

        # The rearm releases it.
        node._on_state(_state())
        assert _spin_until(executor, lambda: len(orders) == 3, 5.0)
        assert orders == [True, True, False]
    finally:
        executor.shutdown()
        arm.destroy_node()
        mm.destroy_node()


def test_the_drives_go_with_whether_they_are_the_arming(node):
    # Energised is not armed (the owner, 2026-12-01): all six on by hand go
    # to arm_control as the same mask, not armed.
    sent = []
    node._command_arm_drives = lambda mask, armed=False: sent.append((mask, armed))
    armed = _state()
    armed.drives, armed.drives_enabled = 63, True
    node._on_state(armed)
    by_hand = _state()
    by_hand.drives, by_hand.drivers_by_hand = 63, True
    node._on_state(by_hand)
    node._on_state(by_hand)                                  # no change: nothing
    off = _state()
    node._on_state(off)
    assert sent == [(63, True), (63, False), (0, False)]
