# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A routine's tool on disk, and its poses moved from the flange to the TCP."""

import math

import pytest

from barc_routine_manager.tool_ref import declare_points, read_tool, write_tool

GRIPPER = ([0.1, 0.0, 0.0], [0.0, 0.0, 0.0])
TAUGHT = {"name": "inicio", "joint_positions": [0.0] * 6}
PITCHED = {"roll": 0.0, "pitch": 90.0, "yaw": 0.0}


def test_tool_key():
    assert read_tool({}) is None
    assert read_tool({"tool": "none"}) == ""
    assert read_tool({"tool": None}) == ""
    assert read_tool({"tool": "ar4_gripper"}) == "ar4_gripper"
    assert write_tool("") == "none"
    assert write_tool("ar4_gripper") == "ar4_gripper"


def test_taught_points_and_actions_are_left_alone():
    steps = [TAUGHT, {"action": "open", "value": 0.0, "wait": True}]
    out, moved = declare_points(steps, *GRIPPER)
    assert out == steps and moved == 0


def test_a_pose_moves_along_its_tool_axis():
    # Pitched 90 degrees down, the flange's x points along -z of the base.
    steps = [{"name": "arriba", "position": {"x": 0.4, "y": 0.0, "z": 0.3},
              "orientation_rpy": PITCHED}]
    out, moved = declare_points(steps, *GRIPPER)
    assert moved == 1
    assert out[0]["position"] == pytest.approx({"x": 0.4, "y": 0.0, "z": 0.2})
    assert out[0]["orientation_rpy"] == PITCHED
    assert steps[0]["position"]["z"] == 0.3          # the input is not touched


def test_an_inherited_orientation_and_the_arc_aux():
    steps = [{"name": "arriba", "position": {"x": 0.4, "y": 0.0, "z": 0.3},
              "orientation_rpy": PITCHED},
             {"name": "bajada", "motion": "LIN", "position": {"x": 0.4, "y": 0.0, "z": 0.25}},
             {"name": "arco", "motion": "CIRC", "position": {"x": 0.35, "y": 0.0, "z": 0.3},
              "aux_position": {"x": 0.3, "y": 0.0, "z": 0.25}}]
    out, moved = declare_points(steps, *GRIPPER)
    assert moved == 3
    assert "orientation_rpy" not in out[1]
    assert out[1]["position"]["z"] == pytest.approx(0.15)
    assert out[2]["aux_position"]["z"] == pytest.approx(0.15)


def test_cylindrical_stays_cylindrical():
    steps = [{"name": "aprox", "coordinates": "CYLINDRICAL",
              "position": {"rho": 0.3, "phi": 90.0, "z": 0.25},
              "orientation_rpy": {"roll": 0.0, "pitch": 0.0, "yaw": 90.0}}]
    out, _ = declare_points(steps, *GRIPPER)
    # Facing +y, the tool reaches 0.1 further out along the same radius.
    assert out[0]["position"]["rho"] == pytest.approx(0.4)
    assert out[0]["position"]["phi"] == pytest.approx(90.0)


def test_a_turned_tcp_turns_the_written_orientation():
    tcp = ([0.0, 0.0, 0.05], [0.0, math.radians(30.0), 0.0])
    steps = [{"name": "a", "position": {"x": 0.4, "y": 0.0, "z": 0.3},
              "orientation_rpy": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}}]
    out, _ = declare_points(steps, *tcp)
    assert out[0]["orientation_rpy"]["pitch"] == pytest.approx(30.0)
    assert out[0]["position"]["z"] == pytest.approx(0.35)


def test_orientation_after_a_taught_point_is_refused():
    steps = [TAUGHT, {"name": "descenso", "position": {"x": 0.3, "y": 0.1, "z": 0.1}}]
    with pytest.raises(ValueError, match="'descenso' takes its orientation"):
        declare_points(steps, *GRIPPER)


def test_spherical_is_refused():
    steps = [{"name": "s", "coordinates": "SPHERICAL", "position": {"r": 0.4},
              "orientation_rpy": PITCHED}]
    with pytest.raises(ValueError, match="SPHERICAL"):
        declare_points(steps, *GRIPPER)
