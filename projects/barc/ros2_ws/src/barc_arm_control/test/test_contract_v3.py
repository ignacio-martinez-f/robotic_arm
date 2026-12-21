# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""arm_control's side of the contract's version 3 (arm_interfaces): the control mode.

~/set_control_mode refuses what the firmware would refuse anyway (the arm
armed or moving) and what it cannot ask yet (no FirmwareInfo, another
contract, no EncoderState); otherwise it publishes ControlMode with a growing
seq and answers from the EncoderState that reports that seq, or after its
timeout. /arm_encoders relays the EncoderState whole, the modes with it.

The real ArmControl, no spin but for the timeout: the service's coroutine is
driven by hand, the firmware's answer fed to _on_encoders.
"""

import time

import pytest
import rclpy

from arm_interfaces.msg import Drives, EncoderState, ExecStatus, FirmwareInfo
from barc_interfaces.msg import EventLog
from barc_interfaces.srv import SetControlMode, SetDrives

from barc_arm_control import readiness, zero_and_mode
from barc_arm_control.arm_control_node import ArmControl
from barc_arm_control.zero_and_mode import mode_words

ISOLATED_DOMAIN = 77


class Sink:
    """Stands in for a publisher: keeps what would have gone out."""

    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


def _info(contract=readiness.CONTRACT_VERSION):
    return FirmwareInfo(board=FirmwareInfo.BOARD_CENTRAL, variant=FirmwareInfo.VARIANT_HW,
                        version_major=0, version_minor=1, version_patch=0,
                        contract_version=contract, transport=FirmwareInfo.TRANSPORT_USB)


def _status(drives=Drives.DRIVES_NONE, state=ExecStatus.STATE_IDLE):
    return ExecStatus(ring_capacity=400, free_slots=400, drives=drives, state=state)


def _encoders(mode_seq=0, mode_result=EncoderState.MODE_NONE, closed=0, active=0):
    return EncoderState(valid=0b111111, closed_loop=closed, closed_active=active,
                        mode_seq=mode_seq, mode_result=mode_result)


@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = ArmControl()
    for name in ("_drives_pub", "_readiness_pub", "_tool_config_pub", "_encoders_pub",
                 "_mode_pub", "_console_pub", "_console_out_pub", "_estop_pub",
                 "_command_pub"):
        setattr(node, name, Sink())
    node.logs = []
    node._log = lambda level, text: node.logs.append((level, text))
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _ready(node):
    """A firmware of this contract, its encoders reported, the arm disarmed and still."""
    node._on_info(_info())
    node._on_status(_status())
    node._on_encoders(_encoders())


def _start(node, mask):
    """Call ~/set_control_mode and run it up to its wait: (coroutine, answer or None)."""
    res = SetControlMode.Response()
    coro = node._srv_set_control_mode(SetControlMode.Request(closed_mask=mask), res)
    try:
        coro.send(None)
    except StopIteration as done:
        return None, done.value
    return coro, None


def _finish(coro):
    try:
        coro.send(None)
    except StopIteration as done:
        return done.value
    raise AssertionError("the service is still waiting")


def test_mode_words():
    assert mode_words(0) == "every joint open loop"
    assert mode_words(0b111111) == "every joint closed loop"
    assert mode_words(0b010111) == "closed loop J1, J2, J3, J5; open loop J4, J6"


def test_refused_before_the_firmware_spoke(node):
    _, res = _start(node, 0b111111)
    assert not res.success and "has not said who it is" in res.message
    node._on_info(_info(contract=2))
    _, res = _start(node, 0b111111)
    assert not res.success and "speaks contract 2" in res.message
    node._on_info(_info())
    _, res = _start(node, 0b111111)
    assert not res.success and "has not reported its encoders" in res.message
    assert node._mode_pub.sent == []
    refusals = [(level, text) for level, text in node.logs if text.startswith("control mode")]
    assert len(refusals) == 3 and all(level == EventLog.LEVEL_WARN for level, _ in refusals)


def test_refused_armed_or_moving(node):
    _ready(node)
    node._srv_set_drives(SetDrives.Request(mask=Drives.DRIVES_ALL, armed=True),
                         SetDrives.Response())
    _, res = _start(node, 0b000001)
    assert not res.success and res.message == \
        "control mode refused: the arm is armed, disarm it first"
    # All six on by hand: energised is not armed, BARC lets it through.
    node._srv_set_drives(SetDrives.Request(mask=Drives.DRIVES_ALL, armed=False),
                         SetDrives.Response())
    node._on_status(_status(drives=Drives.DRIVES_ALL))
    coro, res = _start(node, 0b000001)
    assert res is None and node._mode_pub.sent[-1].closed_mask == 0b000001
    coro.close()
    node._mode_pub.sent.clear()
    node._srv_set_drives(SetDrives.Request(mask=Drives.DRIVES_NONE), SetDrives.Response())
    node._on_status(_status(state=ExecStatus.STATE_PLAYING))
    _, res = _start(node, 0b000001)
    assert not res.success and "moving" in res.message
    assert node._mode_pub.sent == []
    # J2, J3 and J5 holding after a stop is not armed: the firmware accepts it.
    node._on_status(_status(drives=0b010110))
    coro, res = _start(node, 0b000001)
    assert res is None and coro is not None
    coro.close()


def test_sent_and_answered_done(node):
    _ready(node)
    coro, _ = _start(node, 0b010111)
    sent = node._mode_pub.sent
    assert len(sent) == 1 and sent[0].closed_mask == 0b010111
    seq = sent[0].seq
    # Another seq's answer is not this one's.
    node._on_encoders(_encoders(mode_seq=seq - 1, mode_result=EncoderState.MODE_DONE))
    assert seq in node._mode_waiting                          # still waiting
    node._on_encoders(_encoders(mode_seq=seq, mode_result=EncoderState.MODE_DONE,
                                closed=0b010111, active=0b000111))
    res = _finish(coro)
    assert res.success
    assert res.message == "control mode saved: closed loop J1, J2, J3, J5; open loop J4, J6"
    assert node.logs[-1] == (EventLog.LEVEL_INFO, res.message)
    # The relay carries the modes whole, to the GUI.
    relayed = node._encoders_pub.sent[-1]
    assert relayed.closed_loop == 0b010111 and relayed.closed_active == 0b000111
    # The next order has a higher seq: the firmware ignores one not above.
    coro, _ = _start(node, 0)
    assert node._mode_pub.sent[-1].seq > seq
    coro.close()


def test_answered_refused(node):
    _ready(node)
    coro, _ = _start(node, 0b111111)
    seq = node._mode_pub.sent[-1].seq
    node._on_encoders(_encoders(mode_seq=seq, mode_result=EncoderState.MODE_REFUSED_ARMED))
    res = _finish(coro)
    assert not res.success
    assert res.message == "control mode refused: the arm is moving"
    coro, _ = _start(node, 0b111111)
    seq = node._mode_pub.sent[-1].seq
    node._on_encoders(_encoders(mode_seq=seq, mode_result=EncoderState.MODE_REFUSED_FLASH))
    res = _finish(coro)
    assert not res.success and res.message.endswith("the board could not write its flash")
    assert node.logs[-1][0] == EventLog.LEVEL_WARN


def test_zero_at_rest_armed_or_not_refused_while_moving(node):
    """A zero is set with the arm holding its posture: armed or not, it is
    refused only while the arm moves."""
    from barc_interfaces.srv import ZeroJoint
    node._zero_pub = Sink()
    # Armed and still: sent, the board obeys.
    node._srv_set_drives(SetDrives.Request(mask=Drives.DRIVES_ALL, armed=True),
                         SetDrives.Response())
    coro = node._srv_zero_joint(ZeroJoint.Request(joint=2), ZeroJoint.Response())
    coro.send(None)
    assert node._zero_pub.sent[-1].joint == 2
    coro.close()
    node._zero_pub.sent.clear()
    # Moving: refused here, nothing sent.
    node._on_status(_status(state=ExecStatus.STATE_PLAYING))
    coro = node._srv_zero_joint(ZeroJoint.Request(joint=2), ZeroJoint.Response())
    try:
        coro.send(None)
        raise AssertionError("it should have answered at once")
    except StopIteration as done:
        res = done.value
    assert not res.success and \
        res.message == "J2 zero refused: the arm is moving, wait until it is still"
    assert node._zero_pub.sent == []
    # Disarmed (all six on by hand) and still: sent.
    node._srv_set_drives(SetDrives.Request(mask=Drives.DRIVES_ALL, armed=False),
                         SetDrives.Response())
    node._on_status(_status(drives=Drives.DRIVES_ALL))
    coro = node._srv_zero_joint(ZeroJoint.Request(joint=3), ZeroJoint.Response())
    coro.send(None)
    assert node._zero_pub.sent[-1].joint == 3
    coro.close()


def test_timeout(node, monkeypatch):
    monkeypatch.setattr(zero_and_mode, "MODE_TIMEOUT", 0.05)
    _ready(node)
    coro, _ = _start(node, 0b000011)
    deadline = time.monotonic() + 2.0
    while node._mode_waiting and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    res = _finish(coro)
    assert not res.success
    assert res.message.startswith("control mode: the arm did not answer in")
    assert node._mode_waiting == {}
