# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Whether the real arm may be armed, from what its firmware reports.

Pure functions over the contract's messages (arm_interfaces; the version
this BARC speaks is FirmwareInfo.CONTRACT_VERSION), so that arm_control's node
only wires them and the tests need no ROS graph:

  stop_words(stop)        ExecStatus.stop's bits, in words
  driver_words(mask)      a drives mask (bit j = joint_(j+1)), in words
  check_names(mask)       ExecStatus.checks_failed, named
  firmware_words(info)    FirmwareInfo, in one line
  judge(info, status, fresh)
                          (ready, reason, checks): may the arm be armed?

What it does not decide: whether to arm. mode_manager refuses the arming
with `reason`; the firmware refuses Drives on its own as well.
"""

from arm_interfaces.msg import Drives, ExecStatus, FirmwareInfo

CONTRACT_VERSION = FirmwareInfo.CONTRACT_VERSION

# ExecStatus.stop's sources, in the order they are named.
STOP_SOURCES = (
    (ExecStatus.STOP_BUTTON, "physical button"),
    (ExecStatus.STOP_HOST, "host stop"),
    (ExecStatus.STOP_HOST_SILENT, "host silent 3 s"),
    (ExecStatus.STOP_CAN_SILENT, "CAN bus silent 3 s"),
    (ExecStatus.STOP_FOLLOWING, "a joint does not follow"),
)

# ExecStatus.checks_failed's checks, by the name the GUI shows.
CHECKS = (
    (ExecStatus.CHECK_CAN, "can"),
    (ExecStatus.CHECK_NODE, "node"),
    (ExecStatus.CHECK_ENCODERS, "encoders"),
    (ExecStatus.CHECK_DRIVERS, "drivers"),
    (ExecStatus.CHECK_TILT, "tilt"),
    (ExecStatus.CHECK_CONFIG, "config"),
    (ExecStatus.CHECK_STOP, "stop"),
)

# What each check failing means, for the reason.
CHECK_TEXT = {
    "can": "the CAN bus to the encoders' node is down",
    "node": "the encoders' node speaks another CAN protocol",
    "encoders": "an encoder is not reading",
    "drivers": "the drivers are not in the state ordered",
    "tilt": "the arm is tilted past its limit",
    "config": "the board's configuration is not valid: save it again",
    "stop": "a stop is latched",
}

# Joints of the arm [count]: the width of a drives mask.
JOINTS = 6
# FirmwareInfo's board, variant and transport codes, in words.
BOARDS = {FirmwareInfo.BOARD_CENTRAL: "PCB-Central"}
VARIANTS = {FirmwareInfo.VARIANT_HW: "hw", FirmwareInfo.VARIANT_MOCK: "mock"}
TRANSPORTS = {FirmwareInfo.TRANSPORT_USB: "USB", FirmwareInfo.TRANSPORT_WIFI: "WiFi"}


def stop_words(stop):
    """ExecStatus.stop in words, '' for STOP_NONE."""
    words = [text for bit, text in STOP_SOURCES if stop & bit]
    known = 0
    for bit, _ in STOP_SOURCES:
        known |= bit
    if stop & ~known:
        words.append(f"stop code {stop & ~known}")
    return " and ".join(words)


def driver_words(mask):
    """A drives mask in words: 'all', 'none' or the joints, e.g. 'J2, J3'."""
    mask &= Drives.DRIVES_ALL
    if mask == Drives.DRIVES_ALL:
        return "all"
    if mask == Drives.DRIVES_NONE:
        return "none"
    return ", ".join(f"J{j + 1}" for j in range(JOINTS) if mask & (1 << j))


def check_names(mask):
    """ExecStatus.checks_failed as names; an unknown bit as 'check N' (N = its value)."""
    names = [name for bit, name in CHECKS if mask & bit]
    known = 0
    for bit, _ in CHECKS:
        known |= bit
    rest = mask & ~known
    bit = 1
    while rest:
        if rest & bit:
            names.append(f"check {bit}")
            rest &= ~bit
        bit <<= 1
    return names


def firmware_words(info):
    """FirmwareInfo in one line, e.g. 'PCB-Central 0.1.0 mock, USB, contract 3'."""
    board = BOARDS.get(info.board, f"board {info.board}")
    variant = VARIANTS.get(info.variant, f"variant {info.variant}")
    transport = TRANSPORTS.get(info.transport, f"transport {info.transport}")
    return (f"{board} {info.version_major}.{info.version_minor}.{info.version_patch} "
            f"{variant}, {transport}, contract {info.contract_version}")


def judge(info, status, fresh):
    """May the arm be armed? (ready, reason, failing check names).

    info    the session's FirmwareInfo, or None if it has not said who it is
    status  the last ExecStatus, or None
    fresh   whether that status is recent (the link speaks)
    """
    if info is None:
        return False, "the arm's firmware has not said who it is (no FirmwareInfo)", []
    if info.contract_version != CONTRACT_VERSION:
        return False, (f"the arm's firmware speaks contract {info.contract_version}, "
                       f"this BARC speaks {CONTRACT_VERSION}: flash a matching firmware"), []
    if status is None or not fresh:
        return False, "no status from the arm", []
    checks = check_names(status.checks_failed)
    if checks:
        texts = [CHECK_TEXT.get(c, c) for c in checks]
        return False, "arming checklist: " + "; ".join(texts), checks
    return True, "", []
