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
        ("bool", "energised"),
    ],
    "ExecCommand": [
        ("uint8", "command"),
        ("uint32", "trajectory_id"),
    ],
    "Estop": [
        ("bool", "engage"),
        ("uint32", "seq"),
    ],
    # 2026-11-27: the drives' order, not in the firmware yet (Drives.msg).
    "Drives": [
        ("bool", "on"),
        ("uint32", "seq"),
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
    },
    "ExecCommand": {
        "COMMAND_STOP": 0,
        "COMMAND_CLEAR": 1,
    },
    "Estop": {},
    "Drives": {},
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
