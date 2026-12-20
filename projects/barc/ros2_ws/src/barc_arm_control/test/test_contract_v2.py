# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""arm_control's side of the contract's version 2 (arm_interfaces).

The readiness (readiness.py, pure), and the node: the drives as a mask and
their repetition, /arm_readiness on the firmware's word, the relays of the
tool and the console, and the tool's configuration sent again to a new
session.
"""

import pytest
import rclpy

from arm_interfaces.msg import (ConsoleLine, Drives, ExecStatus, FirmwareInfo,
                                ToolConfig)
from barc_interfaces.msg import EventLog
from barc_interfaces.srv import SetDrives
from std_msgs.msg import String

from barc_arm_control import readiness
from barc_arm_control.arm_control_node import ArmControl

ISOLATED_DOMAIN = 79


class Sink:
    """Stands in for a publisher: keeps what would have gone out."""

    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


def _info(contract=readiness.CONTRACT_VERSION):
    return FirmwareInfo(board=FirmwareInfo.BOARD_CENTRAL, variant=FirmwareInfo.VARIANT_MOCK,
                        version_major=0, version_minor=1, version_patch=0,
                        contract_version=contract, transport=FirmwareInfo.TRANSPORT_USB)


def _status(checks=0, drives=Drives.DRIVES_NONE, stop=ExecStatus.STOP_NONE):
    return ExecStatus(ring_capacity=400, free_slots=400, checks_failed=checks,
                      drives=drives, stop=stop)


# ── readiness.py ─────────────────────────────────────────────────────────

def test_words():
    assert readiness.stop_words(ExecStatus.STOP_NONE) == ""
    assert readiness.stop_words(ExecStatus.STOP_BOTH) == "physical button and host stop"
    assert readiness.stop_words(ExecStatus.STOP_CAN_SILENT) == "CAN bus silent 3 s"
    assert readiness.stop_words(ExecStatus.STOP_HOST | 128) == "host stop and stop code 128"
    assert readiness.driver_words(Drives.DRIVES_ALL) == "all"
    assert readiness.driver_words(0) == "none"
    assert readiness.driver_words(0b000110) == "J2, J3"
    assert readiness.check_names(ExecStatus.CHECK_CAN | ExecStatus.CHECK_TILT) == ["can", "tilt"]
    assert readiness.check_names(1 << 20) == [f"check {1 << 20}"]
    assert readiness.firmware_words(_info()) == f"PCB-Central 0.1.0 mock, USB, contract " \
                                                f"{readiness.CONTRACT_VERSION}"


def test_judge():
    ready, reason, _ = readiness.judge(None, _status(), True)
    assert not ready and "has not said who it is" in reason
    ready, reason, _ = readiness.judge(_info(contract=1), _status(), True)
    assert not ready and "contract 1" in reason
    ready, reason, _ = readiness.judge(_info(), _status(), False)
    assert not ready and reason == "no status from the arm"
    ready, reason, checks = readiness.judge(
        _info(), _status(checks=ExecStatus.CHECK_STOP | ExecStatus.CHECK_CONFIG), True)
    assert not ready and checks == ["config", "stop"]
    assert "a stop is latched" in reason
    assert readiness.judge(_info(), _status(), True) == (True, "", [])


# ── The node ─────────────────────────────────────────────────────────────

@pytest.fixture
def node():
    rclpy.init(domain_id=ISOLATED_DOMAIN)
    node = ArmControl()
    for name in ("_drives_pub", "_readiness_pub", "_tool_config_pub",
                 "_console_pub", "_console_out_pub", "_estop_pub", "_command_pub"):
        setattr(node, name, Sink())
    node.logs = []
    node._log = lambda level, text: node.logs.append((level, text))
    yield node
    node.destroy_node()
    rclpy.shutdown()


def _set_drives(node, mask):
    res = node._srv_set_drives(SetDrives.Request(mask=mask), SetDrives.Response())
    assert res.success
    return res


def test_drives_are_a_mask_repeated_while_any_is_on(node):
    _set_drives(node, Drives.DRIVES_ALL)
    sent = node._drives_pub.sent
    assert sent[-1].mask == Drives.DRIVES_ALL
    seq = sent[-1].seq
    node._repeat_estop()
    assert sent[-1].mask == Drives.DRIVES_ALL and sent[-1].seq == seq   # same order
    _set_drives(node, 0b111011)                                         # J3 off by hand
    assert sent[-1].mask == 0b111011 and sent[-1].seq > seq
    _set_drives(node, Drives.DRIVES_NONE)
    count = len(sent)
    node._repeat_estop()
    assert len(sent) == count                                           # none on: quiet


def test_the_last_order_is_repeated_while_the_arm_holds_a_driver(node):
    """The owner, 2026-12-07: after a stop the host's order is NONE but the
    arm keeps J2, J3 and J5 on. The last order goes again, the same seq (the
    firmware only confirms it), so the host is not found silent 3 s after
    the stop's release."""
    _set_drives(node, Drives.DRIVES_ALL)
    _set_drives(node, Drives.DRIVES_NONE)
    sent = node._drives_pub.sent
    seq, count = sent[-1].seq, len(sent)
    node._on_status(_status(drives=0b010110))                          # J2, J3, J5 holding
    node._repeat_estop()
    assert len(sent) == count + 1
    assert sent[-1].mask == Drives.DRIVES_NONE and sent[-1].seq == seq  # nothing new
    node._on_status(_status(drives=Drives.DRIVES_NONE))
    count = len(sent)
    node._repeat_estop()
    assert len(sent) == count                                           # none on: quiet


def test_readiness_follows_the_firmware(node):
    pub = node._readiness_pub.sent
    node._publish_readiness()
    assert pub[-1].ready is False and not pub[-1].firmware_known
    node._on_info(_info())
    node._on_status(_status(checks=ExecStatus.CHECK_STOP))
    assert pub[-1].firmware_known and pub[-1].contract_ok
    assert pub[-1].checks_failed == ["stop"] and not pub[-1].ready
    count = len(pub)
    node._on_status(_status(checks=ExecStatus.CHECK_STOP))
    assert len(pub) == count                                            # only on a change
    node._on_status(_status(drives=Drives.DRIVES_ALL))
    assert pub[-1].ready and pub[-1].reason == "" and pub[-1].drives == Drives.DRIVES_ALL


def test_another_contract_is_never_ready(node):
    node._on_info(_info(contract=1))
    node._on_status(_status())
    msg = node._readiness_pub.sent[-1]
    assert not msg.ready and not msg.contract_ok and msg.contract_version == 1
    assert any("will not be armed" in text for _, text in node.logs)


def test_tool_config_goes_again_to_a_new_session(node):
    config = ToolConfig(seq=7)
    node._on_tool_config(config)
    assert node._tool_config_pub.sent == [config]
    node._on_info(_info())
    assert node._tool_config_pub.sent == [config, config]


def test_console_relay(node):
    node._on_console_in(String(data="show"))
    line = node._console_pub.sent[-1]
    assert line.length == 4 and bytes(line.text[:4]) == b"show" and line.seq == 1
    long_cmd = "x" * 200
    node._on_console_in(String(data=long_cmd))
    assert node._console_pub.sent[-1].length == ConsoleLine.MAX_LENGTH
    out = ConsoleLine(seq=1, length=2)
    out.text = list(b"ok") + [0] * (ConsoleLine.MAX_LENGTH - 2)
    node._on_console_out(out)
    assert node._console_out_pub.sent[-1].data == "ok"
    assert node.logs == []                      # an answer: not the event log


def _line(text, seq=0):
    out = ConsoleLine(seq=seq, length=len(text))
    out.text = list(text.encode()) + [0] * (ConsoleLine.MAX_LENGTH - len(text))
    return out


def test_the_firmware_own_lines_go_to_the_event_log(node):
    node._on_console_out(_line("node: J2 zero set (button)"))
    node._on_console_out(_line("J4 does not follow its order (6.1 deg apart): silent stop"))
    node._on_console_out(_line("node: E1+E3 is not a valid combination"))
    assert node.logs == [
        (EventLog.LEVEL_INFO, "node: J2 zero set (button)"),
        (EventLog.LEVEL_WARN, "J4 does not follow its order (6.1 deg apart): silent stop"),
        (EventLog.LEVEL_WARN, "node: E1+E3 is not a valid combination"),
    ]
    # And on the console as well.
    assert node._console_out_pub.sent[-1].data == "node: E1+E3 is not a valid combination"
