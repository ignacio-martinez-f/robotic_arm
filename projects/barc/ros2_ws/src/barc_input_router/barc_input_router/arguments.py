# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Reading the operator's argument strings: units and joint and tool syntax.

The operator writes `j3`, `closed:j1,j2,j5`, `close_to:22`; the actions need
numbers, masks and requests. These functions do that reading and nothing
else.

Pure: no rclpy, no node, nothing to start. Tested on its own by
test/test_arguments.py.
"""

from barc_interfaces.srv import ToolCommand


# One degree in radians. The operator speaks degrees and the actions speak
# radians; the conversion happens on this side of the door, once.
DEG = 0.017453292519943295


def _joint_number(text):
    """'j3' or '3' -> 3; None unless 1..6."""
    text = text[1:] if text.startswith("j") else text
    try:
        n = int(text)
    except ValueError:
        return None
    return n if 1 <= n <= 6 else None


def _closed_mask(text):
    """'closed:j1,j2,j5' -> 0b010011; 'closed:all' -> 63; 'closed:none' -> 0.

    The joints named run closed loop and the rest open loop: the whole mask,
    never a change of one joint, so the order says everything the board will
    keep. None for anything else (a joint out of 1..6, an empty list).
    """
    word, sep, joints = text.strip().lower().partition(":")
    if word != "closed" or not sep:
        return None
    joints = joints.strip()
    if joints == "all":
        return 0b111111
    if joints == "none":
        return 0
    mask = 0
    for item in joints.split(","):
        n = _joint_number(item.strip())
        if n is None:
            return None
        mask |= 1 << (n - 1)
    return mask


def _tool_request(argument):
    """(ToolCommand request, '') for `action[:value]`, or (None, why).

    No action: the tool's own. A value only after a colon, so an action's
    name may never be read as a number.
    """
    action, colon, value = (argument or "").strip().partition(":")
    req = ToolCommand.Request()
    req.action = action.strip()
    req.wait_for_completion = True
    if colon:
        try:
            req.value = float(value.strip())
        except ValueError:
            return None, f"'{value.strip()}' is not a value: use action:number, e.g. close_to:22"
        req.has_value = True
    return req, ""
