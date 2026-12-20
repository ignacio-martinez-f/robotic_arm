# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The arm's fault belongs to the session: it is forgotten on leaving CONNECTED.

After a Close nobody says FAULT_NONE -- the port is gone -- so a fault kept
with no expiry would stay in /active_alarms in NO_PORT and be raised again
every few checks, also on reconnecting. It is forgotten on LEAVING CONNECTED,
and only then: a CONNECTING that is republished as its detail advances does
not wipe a fault the arm reported while the link was being made.

As in test_restart_window.py: the real SystemWatchdog, no spin, callbacks
called by hand, in a separate domain so as not to show up in the live graph.
"""

import pytest
import rclpy

from arm_interfaces.msg import ArmFault
from barc_interfaces.msg import LinkState, SystemState
from barc_system_watchdog.system_watchdog_node import SystemWatchdog


# The same as test_restart_window.py: both run in the same process, one after
# the other, and each closes its context when it ends.
ISOLATED_DOMAIN = 77


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = SystemWatchdog()
    assert node.context.get_domain_id() == ISOLATED_DOMAIN
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _phase(node, phase, port=LinkState.SIM):
    msg = LinkState()
    msg.phase = phase
    msg.port = port
    node._on_link_state(msg)


def _encoder_j2(node):
    f = ArmFault()
    f.fault = ArmFault.FAULT_ENCODER_LOST
    f.joint = 2
    node._on_arm_fault(f)


def test_close_forgets_the_arm_fault(node):
    _phase(node, LinkState.PHASE_CONNECTING)
    _phase(node, LinkState.PHASE_CONNECTED)
    _encoder_j2(node)
    node._joints = {"joint_2": 3.0}      # outside its travel
    assert node._check_arm_fault()[0] == SystemState.ALARM_ENCODER_LOST

    # Close: DISCONNECTING arrives with port NONE.
    _phase(node, LinkState.PHASE_DISCONNECTING, LinkState.PORT_NONE)
    assert node._arm_fault is None
    assert node._check_arm_fault() is None
    # And the old joint does not keep raising JOINT_LIMIT with no port either.
    assert node._check_joint_limits() is None

    _phase(node, LinkState.PHASE_NO_PORT, LinkState.PORT_NONE)
    assert node._check_arm_fault() is None


def test_link_lost_forgets_it_too(node):
    _phase(node, LinkState.PHASE_CONNECTED)
    _encoder_j2(node)
    _phase(node, LinkState.PHASE_LINK_LOST)
    assert node._check_arm_fault() is None


def test_fault_reported_while_connecting_survives_the_next_connecting(node):
    _phase(node, LinkState.PHASE_NO_PORT, LinkState.PORT_NONE)
    _phase(node, LinkState.PHASE_CONNECTING)
    _encoder_j2(node)
    # link_manager republishes CONNECTING with another detail: nothing is left.
    _phase(node, LinkState.PHASE_CONNECTING)
    _phase(node, LinkState.PHASE_CONNECTED)
    assert node._check_arm_fault()[0] == SystemState.ALARM_ENCODER_LOST


def test_fault_words_name_the_joint(node):
    # Contract 2: the joint travels as a number, the words are this node's.
    f = ArmFault()
    f.fault = ArmFault.FAULT_DRIVER
    f.joint = 3
    node._arm_fault = f
    cause, severity, detail, action = node._check_arm_fault()
    assert cause == SystemState.ALARM_DRIVER_FAULT
    assert detail == "driver de-energised for no reason (joint_3)"
