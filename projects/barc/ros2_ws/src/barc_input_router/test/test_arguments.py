# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Tests of the pure argument readers of barc_input_router.arguments.

No rclpy and no node: only the functions that turn the operator's strings into
joint numbers, closed-loop masks and tool requests.
"""

from barc_input_router.arguments import _closed_mask, _joint_number, _tool_request


def test_joint_number_accepts_j_prefix_and_bare_number():
    assert _joint_number("j3") == 3
    assert _joint_number("3") == 3


def test_joint_number_rejects_out_of_range_and_text():
    assert _joint_number("j0") is None
    assert _joint_number("j7") is None
    assert _joint_number("x") is None


def test_closed_mask_of_named_joints():
    assert _closed_mask("closed:j1,j2,j5") == 0b010011


def test_closed_mask_all_and_none():
    assert _closed_mask("closed:all") == 63
    assert _closed_mask("closed:none") == 0


def test_closed_mask_rejects_what_is_not_a_mask():
    assert _closed_mask("open:j1") is None
    assert _closed_mask("closed:j9") is None
    assert _closed_mask("closed:") is None


def test_tool_request_action_only():
    req, why = _tool_request("close")
    assert why == ""
    assert req.action == "close"
    assert req.has_value is False


def test_tool_request_with_value():
    req, why = _tool_request("close_to:22")
    assert why == ""
    assert req.action == "close_to"
    assert req.value == 22.0
    assert req.has_value is True


def test_tool_request_with_bad_value():
    req, why = _tool_request("close_to:x")
    assert req is None
    assert why


def test_tool_request_empty_is_the_tools_own_action():
    req, why = _tool_request("")
    assert why == ""
    assert req.action == ""
