# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Pin the messages to the layout the arm's firmware was built with.

The host and the firmware each compile their own copy of these definitions:
the host from this package, the firmware inside its micro-ROS build. Nothing
compares the two at run time. The micro-ROS agent matches topics by type NAME,
so a field that moves, grows or changes type here still connects, and the
firmware reads the new bytes with the old layout: positions land in the wrong
joint, or an index is read out of a float. Nothing raises; the arm moves
wrong.

So a change to the wire layout has to be a decision, taken together with a
rebuild of the firmware, and this test is where that decision is written
down. Comments and constants' explanations are free to change; the fields,
their order, their types and the constants' values are not.
"""

from pathlib import Path

from rosidl_adapter.parser import parse_message_file


PACKAGE = Path(__file__).resolve().parent.parent

# THE CONTRACT'S VERSION. Raise it, here and in FirmwareInfo.msg, with every
# change of FIELDS or CONSTANTS below: the firmware reports the version it
# was built with, and BARC refuses to arm one of another version.
#   1  2026-11-27  TrajectoryChunk, ExecStatus, ExecCommand, Estop, Drives
#   2  2026-11-29  firmware Stage 3: Drives per driver (a mask), ExecStatus
#                  drives mask, the silences in `stop` and the arming
#                  checklist; FirmwareInfo; ArmFault moved in with fixed
#                  sizes; the console; the encoders and their zero; the
#                  tool's configuration, outputs and status; and, before
#                  any firmware with it was flashed (2026-11-30), the silent
#                  stop of a joint that does not follow (STOP_FOLLOWING,
#                  FAULT_FOLLOWING)
#   3  2026-12-01  firmware Stage 7: the control mode per joint (ControlMode;
#                  EncoderState closed_loop, closed_active, mode_seq,
#                  mode_result), chosen in BARC's Status tab
CONTRACT_VERSION = 3

# (type, name) in wire order.
FIELDS = {
    "TrajectoryChunk": [
        ("uint32", "trajectory_id"),
        ("uint32", "first_index"),
        ("uint16", "period_ms"),
        ("bool", "last"),
        ("uint8", "count"),
        ("float32[192]", "position"),
        ("float32[192]", "velocity"),
    ],
    "ExecStatus": [
        ("uint32", "trajectory_id"),
        ("uint32", "executed_index"),
        ("uint32", "loaded_index"),
        ("uint16", "free_slots"),
        ("uint16", "ring_capacity"),
        ("uint8", "state"),
        ("uint8", "error"),
        ("uint16", "period_ms"),
        ("uint8", "stop"),
        ("uint8", "drives"),
        ("uint32", "checks_failed"),
    ],
    "ExecCommand": [
        ("uint8", "command"),
        ("uint32", "trajectory_id"),
    ],
    "Estop": [
        ("bool", "engage"),
        ("uint32", "seq"),
    ],
    "Drives": [
        ("uint8", "mask"),
        ("uint32", "seq"),
    ],
    "FirmwareInfo": [
        ("uint8", "board"),
        ("uint8", "variant"),
        ("uint8", "version_major"),
        ("uint8", "version_minor"),
        ("uint8", "version_patch"),
        ("uint16", "contract_version"),
        ("uint8", "transport"),
        ("uint16", "can_protocol_version"),
    ],
    "ArmFault": [
        ("uint8", "fault"),
        ("uint8", "joint"),
    ],
    "ConsoleLine": [
        ("uint32", "seq"),
        ("uint8", "length"),
        ("uint8[96]", "text"),
    ],
    "EncoderState": [
        ("float32[6]", "angle"),
        ("uint8", "valid"),
        ("uint32", "zero_seq"),
        ("uint8", "zero_result"),
        ("uint8", "closed_loop"),
        ("uint8", "closed_active"),
        ("uint32", "mode_seq"),
        ("uint8", "mode_result"),
    ],
    "ZeroJoint": [
        ("uint8", "joint"),
        ("uint32", "seq"),
    ],
    "ControlMode": [
        ("uint8", "closed_mask"),
        ("uint32", "seq"),
    ],
    "ToolConfig": [
        ("uint8[10]", "mode"),
        ("uint16[10]", "frequency_hz"),
        ("uint16[10]", "raw_min"),
        ("uint16[10]", "raw_max"),
        ("uint8[10]", "on_estop"),
        ("uint16[10]", "estop_value"),
        ("uint8[10]", "on_can_loss"),
        ("uint16[10]", "can_loss_value"),
        ("uint8[10]", "safe_mode"),
        ("uint16[10]", "safe_value"),
        ("uint32", "seq"),
    ],
    "ToolOutputs": [
        ("uint16[10]", "value"),
        ("uint16", "mask"),
        ("uint32", "seq"),
    ],
    "ToolStatus": [
        ("uint16[10]", "value"),
        ("uint32", "config_seq"),
        ("uint32", "outputs_seq"),
        ("uint8", "situation"),
    ],
}

CONSTANTS = {
    "TrajectoryChunk": {
        "SAMPLES_PER_CHUNK": 32,
        "JOINT_COUNT": 6,
    },
    "ExecStatus": {
        "STATE_IDLE": 0,
        "STATE_FILLING": 1,
        "STATE_PLAYING": 2,
        "STATE_STOPPING": 3,
        "STATE_HOLDING": 4,
        "ERROR_NONE": 0,
        "ERROR_UNDERRUN": 1,
        "ERROR_STOPPED": 2,
        "ERROR_ESTOP": 3,
        "ERROR_REJECTED": 4,
        "STOP_NONE": 0,
        "STOP_BUTTON": 1,
        "STOP_HOST": 2,
        "STOP_BOTH": 3,
        "STOP_HOST_SILENT": 4,
        "STOP_CAN_SILENT": 8,
        "STOP_FOLLOWING": 16,
        "CHECK_CAN": 1,
        "CHECK_NODE": 2,
        "CHECK_ENCODERS": 4,
        "CHECK_DRIVERS": 8,
        "CHECK_TILT": 16,
        "CHECK_CONFIG": 32,
        "CHECK_STOP": 64,
    },
    "ExecCommand": {
        "COMMAND_STOP": 0,
        "COMMAND_CLEAR": 1,
    },
    "Estop": {},
    "Drives": {
        "DRIVES_NONE": 0,
        "DRIVES_ALL": 63,
    },
    "FirmwareInfo": {
        "CONTRACT_VERSION": CONTRACT_VERSION,
        "BOARD_CENTRAL": 1,
        "VARIANT_HW": 1,
        "VARIANT_MOCK": 2,
        "TRANSPORT_USB": 1,
        "TRANSPORT_WIFI": 2,
    },
    "ArmFault": {
        "FAULT_NONE": 0,
        "FAULT_TILT_WARN": 1,
        "FAULT_TILT_CRITICAL": 2,
        "FAULT_ENCODER_LOST": 3,
        "FAULT_ENCODER_BUS": 4,
        "FAULT_DRIVER": 5,
        "FAULT_FOLLOWING": 6,
    },
    "ConsoleLine": {
        "MAX_LENGTH": 96,
    },
    "EncoderState": {
        "ZERO_NONE": 0,
        "ZERO_DONE": 1,
        "ZERO_REFUSED_ARMED": 2,
        "ZERO_REFUSED_ENCODER": 3,
        "ZERO_REFUSED_CAN": 4,
        "ZERO_REFUSED_JOINT": 5,
        "MODE_NONE": 0,
        "MODE_DONE": 1,
        "MODE_REFUSED_ARMED": 2,
        "MODE_REFUSED_FLASH": 3,
    },
    "ZeroJoint": {},
    "ControlMode": {},
    "ToolConfig": {
        "PORTS": 10,
        "MODE_OFF": 0,
        "MODE_DIGITAL_OUT": 1,
        "MODE_SERVO": 2,
        "MODE_PWM": 3,
        "MODE_DIGITAL_IN": 4,
        "MODE_PWM_IN": 5,
        "MODE_FREQUENCY_IN": 6,
        "ACTION_HOLD": 0,
        "ACTION_VALUE": 1,
        "ACTION_OFF": 2,
    },
    "ToolOutputs": {},
    "ToolStatus": {
        "SITUATION_NORMAL": 0,
        "SITUATION_ESTOP": 1,
        "SITUATION_CAN_LOSS": 2,
        "SITUATION_SAFE_MODE": 3,
    },
}


def _parse(name):
    return parse_message_file(
        PACKAGE.name, str(PACKAGE / "msg" / f"{name}.msg"))


def test_only_the_contract_messages():
    # Every message is one more thing the firmware has to compile and handle;
    # one belongs in the contract only on purpose.
    found = sorted(p.stem for p in (PACKAGE / "msg").glob("*.msg"))
    assert found == sorted(FIELDS), (
        f"msg/ holds {found}, the contract is {sorted(FIELDS)}")


def test_fields_in_wire_order():
    for name, expected in FIELDS.items():
        spec = _parse(name)
        actual = [(str(f.type), f.name) for f in spec.fields]
        assert actual == expected, (
            f"{name}.msg changed its wire layout.\n"
            f"  contract: {expected}\n"
            f"  file:     {actual}\n"
            "The firmware decodes the old layout until it is rebuilt with "
            "this package.")


def test_constants():
    for name, expected in CONSTANTS.items():
        spec = _parse(name)
        actual = {c.name: c.value for c in spec.constants}
        assert actual == expected, (
            f"{name}.msg constants changed.\n"
            f"  contract: {expected}\n"
            f"  file:     {actual}")


def test_every_field_has_a_fixed_size():
    # micro-ROS allocates statically: a string or a sequence would need a
    # bound and a buffer reserved for it on the firmware side, and a message
    # whose size varies is one that can stop fitting.
    for name in FIELDS:
        for field in _parse(name).fields:
            assert field.type.is_primitive_type(), (
                f"{name}.{field.name} is not a primitive")
            assert field.type.type != "string", (
                f"{name}.{field.name} is a string")
            if field.type.is_array:
                assert field.type.array_size and \
                    not field.type.is_upper_bound, (
                        f"{name}.{field.name} is not a fixed-size array")


def test_chunk_arrays_hold_whole_samples():
    # The arrays are SAMPLES_PER_CHUNK samples of JOINT_COUNT joints, flat.
    # rosidl cannot size an array with a constant, so the 192 is written out
    # and this is what keeps it honest.
    spec = _parse("TrajectoryChunk")
    constants = {c.name: c.value for c in spec.constants}
    size = constants["SAMPLES_PER_CHUNK"] * constants["JOINT_COUNT"]
    for field in spec.fields:
        if field.type.is_array:
            assert field.type.array_size == size, (
                f"TrajectoryChunk.{field.name} holds "
                f"{field.type.array_size} values, {size} expected")


def test_stop_values_are_bits():
    # The firmware latches the button and the host's stop apart and reports
    # them in one field; BOTH is the two together, so either side can be
    # tested with a mask and released without touching the other.
    constants = {c.name: c.value for c in _parse("ExecStatus").constants}
    assert constants["STOP_BUTTON"] & constants["STOP_HOST"] == 0
    assert (constants["STOP_BUTTON"] | constants["STOP_HOST"]
            == constants["STOP_BOTH"])


def _constants(name):
    return {c.name: c.value for c in _parse(name).constants}


def _bits_apart(values):
    seen = 0
    for v in values:
        assert v > 0 and v & (v - 1) == 0, f"{v} is not one bit"
        assert seen & v == 0, f"{v} repeats a bit"
        seen |= v


def test_stop_sources_are_distinct_bits():
    c = _constants("ExecStatus")
    _bits_apart([c["STOP_BUTTON"], c["STOP_HOST"],
                 c["STOP_HOST_SILENT"], c["STOP_CAN_SILENT"], c["STOP_FOLLOWING"]])


def test_checks_are_distinct_bits():
    c = _constants("ExecStatus")
    _bits_apart([v for k, v in c.items() if k.startswith("CHECK_")])


def test_drive_masks_cover_the_joints():
    joints = _constants("TrajectoryChunk")["JOINT_COUNT"]
    c = _constants("Drives")
    assert c["DRIVES_NONE"] == 0
    assert c["DRIVES_ALL"] == (1 << joints) - 1


def test_sizes_follow_their_constants():
    # rosidl cannot size an array with a constant: the numbers are written
    # out, and this keeps them equal to the constants that name them.
    joints = _constants("TrajectoryChunk")["JOINT_COUNT"]
    for field in _parse("EncoderState").fields:
        if field.type.is_array:
            assert field.type.array_size == joints, f"EncoderState.{field.name}"
    ports = _constants("ToolConfig")["PORTS"]
    for name in ("ToolConfig", "ToolOutputs", "ToolStatus"):
        for field in _parse(name).fields:
            if field.type.is_array:
                assert field.type.array_size == ports, f"{name}.{field.name}"
    text = [f for f in _parse("ConsoleLine").fields if f.name == "text"][0]
    assert text.type.array_size == _constants("ConsoleLine")["MAX_LENGTH"]


def test_tool_masks_fit():
    # ToolOutputs.mask is a uint16: one bit per port.
    assert _constants("ToolConfig")["PORTS"] <= 16
