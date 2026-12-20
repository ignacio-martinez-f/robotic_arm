# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What a requested Close takes with it, what it leaves, and that a notice does not latch.

Both decide when an alarm stops standing without anybody calling clear_alarm:

  Close    on reaching NO_PORT from DISCONNECTING or FAILED each alarm follows
           its source: the arm's (encoders, limits, homing, tilt, driver, at
           any severity) and the port stack's (link_manager) are dropped; the
           system's (a core node down, an invalid routine) stay, also when a
           notice covers them. A lost encoder that outlived the Close would
           come back on reconnecting as DISCONNECTED -> ALARM with
           /active_alarms empty. The stop stays ALWAYS: that is what must
           never break, and so it goes first.

  Notice   a NOTICE does not latch: it is withdrawn as soon as /active_alarms
           stops carrying its cause, a tilt raised as a notice included. The
           one thing a notice does not withdraw is the latched system alarm
           it covers.

The real ModeManager, without spin: the callbacks are called by hand with the
messages a real session sends. In the domain of test_estop_qos.py, for the same
reason as there: a second /mode_manager in the live graph would fight the real
one.
"""

import pytest
import rclpy
from std_srvs.srv import Trigger

from barc_interfaces.msg import ActiveAlarms, Alarm, LinkState, SystemState
from barc_interfaces.srv import RaiseAlarm
from barc_mode_manager.mode_manager_node import ModeManager


ISOLATED_DOMAIN = 101


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = ModeManager()
    assert node.context.get_domain_id() == ISOLATED_DOMAIN
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _phase(node, phase, port=LinkState.SIM, session=1):
    msg = LinkState()
    msg.phase = phase
    msg.port = port
    msg.session = session
    node._on_link_state(msg)


def _connect(node, session=1):
    _phase(node, LinkState.PHASE_CONNECTING, session=session - 1)
    _phase(node, LinkState.PHASE_CONNECTED, session=session)


def _close(node, session=1):
    _phase(node, LinkState.PHASE_DISCONNECTING, LinkState.PORT_NONE, session)
    _phase(node, LinkState.PHASE_NO_PORT, LinkState.PORT_NONE, session)


def _raise(node, cause, severity, detail="x"):
    req = RaiseAlarm.Request()
    req.cause, req.severity, req.detail = cause, severity, detail
    assert node._srv_raise_alarm(req, RaiseAlarm.Response()).success


def _listed(node, *alarms):
    msg = ActiveAlarms()
    for cause, severity in alarms:
        a = Alarm()
        a.cause, a.severity = cause, severity
        msg.alarms.append(a)
    node._on_active_alarms(msg)


def test_close_drops_encoder_and_keeps_the_stop(node):
    _connect(node)
    _raise(node, SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT,
           "no encoder reading (joint_2)")
    node._srv_estop(Trigger.Request(), Trigger.Response())
    assert node._mode() == SystemState.MODE_ALARM

    _close(node)
    assert node._mode() == SystemState.MODE_NO_PORT
    assert node._alarm_cause == SystemState.ALARM_NONE
    assert node._estop_latched() and node._estop_sw

    # Reopening shows no ALARM: it shows the stop, which only rearm lowers.
    _connect(node, session=2)
    assert node._mode() == SystemState.MODE_ESTOP
    assert node._estop_latched()


def test_close_without_stop_returns_to_disabled(node):
    _connect(node)
    _raise(node, SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT)
    _close(node)
    _connect(node, session=2)
    assert node._mode() == SystemState.MODE_DISABLED
    assert node._alarm_cause == SystemState.ALARM_NONE


def test_close_from_failed_too(node):
    _connect(node)
    _raise(node, SystemState.ALARM_JOINT_LIMIT, SystemState.SEVERITY_HALT)
    _phase(node, LinkState.PHASE_LINK_LOST)
    _phase(node, LinkState.PHASE_FAILED)
    _phase(node, LinkState.PHASE_NO_PORT, LinkState.PORT_NONE)
    assert node._alarm_cause == SystemState.ALARM_NONE


@pytest.mark.parametrize("cause, severity", [
    # Every arm alarm goes, tilt, driver and any de-energise included.
    (SystemState.ALARM_TILT, SystemState.SEVERITY_HALT),
    (SystemState.ALARM_TILT, SystemState.SEVERITY_DEENERGISE),
    (SystemState.ALARM_DRIVER_FAULT, SystemState.SEVERITY_HALT),
    (SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_DEENERGISE),
    (SystemState.ALARM_ENCODER_BUS, SystemState.SEVERITY_HALT),
    (SystemState.ALARM_ENCODER_MISMATCH, SystemState.SEVERITY_HALT),
    (SystemState.ALARM_HOMING_FAILED, SystemState.SEVERITY_BLOCK),
])
def test_close_drops_the_arm_alarms(node, cause, severity):
    _connect(node)
    _raise(node, cause, severity)
    _close(node)
    assert node._alarm_cause == SystemState.ALARM_NONE
    _connect(node, session=2)
    assert node._mode() == SystemState.MODE_DISABLED


def test_a_tilt_goes_on_close_and_the_stop_stays(node):
    # What must not break: the alarm follows its source, the stop follows the
    # operator's decision.
    _connect(node)
    _raise(node, SystemState.ALARM_TILT, SystemState.SEVERITY_DEENERGISE,
           "THE BASE IS TIPPING")
    node._srv_estop(Trigger.Request(), Trigger.Response())
    _close(node)
    assert node._alarm_cause == SystemState.ALARM_NONE
    assert node._estop_latched() and node._estop_sw
    _connect(node, session=2)
    assert node._mode() == SystemState.MODE_ESTOP


def test_a_tilt_covered_by_a_stack_notice_goes_on_close(node):
    # Both sources, the arm and the stack, go with the port: whichever is on
    # show does not matter.
    _connect(node)
    _raise(node, SystemState.ALARM_TILT, SystemState.SEVERITY_HALT)
    _raise(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_NOTICE,
           "link_manager: move_group closed, relaunching")
    _listed(node)
    _close(node)
    assert node._alarm_cause == SystemState.ALARM_NONE


@pytest.mark.parametrize("cause, severity, detail", [
    (SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK,
     "not running: motion_controller"),
    (SystemState.ALARM_OTHER, SystemState.SEVERITY_HALT,
     "stopped answering: motion_controller"),
    (SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK,
     "no /system_state"),
    # An invalid routine does not depend on the port: it survives the Close.
    (SystemState.ALARM_ROUTINE_INVALID, SystemState.SEVERITY_BLOCK,
     "the routine holds points out of reach"),
])
def test_system_alarms_do_not_go_with_the_port(node, cause, severity, detail):
    _connect(node)
    _raise(node, cause, severity, detail)
    _close(node)
    assert node._alarm_cause == cause
    assert node._alarm_detail == detail
    _connect(node, session=2)
    assert node._mode() == SystemState.MODE_ALARM


def test_a_dead_node_covered_by_an_arm_notice_stays(node):
    # The arm notice overwrites cause and detail (the severity stays BLOCK):
    # without the mark it would read as a TILT and the Close would drop it,
    # with the core node still not running.
    _connect(node)
    _raise(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK,
           "not running: motion_controller")
    _raise(node, SystemState.ALARM_TILT, SystemState.SEVERITY_NOTICE,
           "the base is off level")
    _listed(node, (SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK))
    _close(node)
    assert node._alarm_cause != SystemState.ALARM_NONE
    assert node._blocking()


def test_a_notice_does_not_withdraw_the_system_alarm_it_covers(node):
    # Same cause (ALARM_OTHER): raise_alarm takes the notice's severity and
    # the alarm reads NOTICE. Neither the notice going away nor a Close takes
    # the dead node underneath with it.
    _connect(node)
    _raise(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_HALT,
           "stopped answering: motion_controller")
    _raise(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_NOTICE,
           "link_manager: move_group closed, relaunching")
    assert node._alarm_severity == SystemState.SEVERITY_NOTICE
    _listed(node)
    assert node._alarm_cause == SystemState.ALARM_OTHER
    _close(node)
    assert node._alarm_cause == SystemState.ALARM_OTHER


def test_clear_alarm_removes_the_system_mark(node):
    _connect(node)
    _raise(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK,
           "not running: motion_controller")
    node._srv_clear_alarm(Trigger.Request(), Trigger.Response())
    _raise(node, SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT)
    _close(node)
    assert node._alarm_cause == SystemState.ALARM_NONE


def test_a_system_notice_stays_on_close_but_does_not_latch(node):
    # An optional node going quiet: a system notice. The port does not fix
    # it, so the Close does not drop it; but it is still a notice, and it
    # goes on its own when the watchdog stops listing it.
    _connect(node)
    _raise(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_NOTICE,
           "stopped answering: barc_gui")
    _close(node)
    assert node._alarm_cause == SystemState.ALARM_OTHER
    _listed(node)
    assert node._alarm_cause == SystemState.ALARM_NONE


def test_link_lost_drops_nothing(node):
    _connect(node)
    _raise(node, SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT)
    _phase(node, LinkState.PHASE_LINK_LOST)
    _phase(node, LinkState.PHASE_CONNECTING)
    _phase(node, LinkState.PHASE_CONNECTED, session=2)
    assert node._mode() == SystemState.MODE_ALARM


def test_a_notice_does_not_latch(node):
    _connect(node)
    node._enabled = node._homed = True     # drives on, so TEACH can show
    node._base = SystemState.MODE_TEACH
    _raise(node, SystemState.ALARM_OTHER, SystemState.SEVERITY_NOTICE,
           "link_manager: move_group closed, relaunching")
    # While the watchdog lists it, it stays.
    _listed(node, (SystemState.ALARM_OTHER, SystemState.SEVERITY_NOTICE))
    assert node._alarm_cause == SystemState.ALARM_OTHER
    assert node._mode() == SystemState.MODE_TEACH

    # As soon as it is not listed, it goes on its own, without clear_alarm
    # and without touching the base state.
    _listed(node)
    assert node._alarm_cause == SystemState.ALARM_NONE
    assert node._base == SystemState.MODE_TEACH


def test_a_tilt_notice_does_not_latch(node):
    # A tilt raised as a notice is a notice like any other.
    _connect(node)
    _raise(node, SystemState.ALARM_TILT, SystemState.SEVERITY_NOTICE,
           "the base is off level")
    _listed(node, (SystemState.ALARM_TILT, SystemState.SEVERITY_NOTICE))
    assert node._alarm_cause == SystemState.ALARM_TILT
    _listed(node)
    assert node._alarm_cause == SystemState.ALARM_NONE


def test_a_halt_does_latch(node):
    _connect(node)
    _raise(node, SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT)
    _listed(node)
    assert node._alarm_cause == SystemState.ALARM_ENCODER_LOST
    assert node._mode() == SystemState.MODE_ALARM
    node._srv_clear_alarm(Trigger.Request(), Trigger.Response())
    assert node._alarm_cause == SystemState.ALARM_NONE
