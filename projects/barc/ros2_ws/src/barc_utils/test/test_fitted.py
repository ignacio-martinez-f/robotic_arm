# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The fitted tool's file: what move_group is started with."""

import os

from barc_utils.fitted import (SIM_NAMES, SRDF_NAME, URDF_NAME, moveit_mappings,
                               planner_model, read_fitted, sim_model, write_fitted)
from barc_utils.tool_model import model_id


def test_round_trip(tmp_path):
    path = str(tmp_path / "fitted_tool.yaml")
    write_fitted("ar4_gripper", [0.1, 0.0, 0.02], [0.0, 0.5, 0.0], path=path)
    got = read_fitted(path)
    assert got == {"name": "ar4_gripper", "tcp_m": [0.1, 0.0, 0.02],
                   "tcp_rpy_rad": [0.0, 0.5, 0.0], "model": ""}
    assert moveit_mappings(path) == {"tcp_xyz": "0.100000 0.000000 0.020000",
                                     "tcp_rpy": "0.000000 0.500000 0.000000"}


def test_no_tool_is_an_empty_name(tmp_path):
    path = str(tmp_path / "fitted_tool.yaml")
    write_fitted("", [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], path=path)
    assert read_fitted(path)["name"] == ""


def test_missing_or_broken_file_is_the_flange(tmp_path):
    missing = str(tmp_path / "nothing.yaml")
    assert read_fitted(missing) is None
    assert moveit_mappings(missing) == {"tcp_xyz": "0.000000 0.000000 0.000000",
                                        "tcp_rpy": "0.000000 0.000000 0.000000"}
    broken = tmp_path / "broken.yaml"
    broken.write_text("tcp_m: [1, 2]\n")
    assert read_fitted(str(broken)) is None
    broken.write_text("name: [unclosed\n")
    assert read_fitted(str(broken)) is None


def test_a_model_goes_to_xacro_as_copies_named_by_their_fingerprint(tmp_path):
    path = str(tmp_path / "fitted_tool.yaml")
    urdf, srdf = '<robot name="g"><link name="g_base"/></robot>', '<robot name="g"/>'
    mid = write_fitted("g", [0.05, 0, 0], [0, 0, 0], path=path, planner=(urdf, srdf))
    assert mid == model_id(urdf, srdf)
    assert read_fitted(path)["model"] == mid
    copies = str(tmp_path / "copies")
    urdf_map, srdf_map, got = planner_model(path, copies=copies)
    assert got == mid
    assert urdf_map["tcp_xyz"] == "0.050000 0.000000 0.000000"
    assert open(urdf_map["tool_urdf"]).read() == urdf
    assert open(srdf_map["tool_srdf"]).read() == srdf
    assert os.path.dirname(urdf_map["tool_urdf"]) == copies

    # The tool taken off: its files go, and the planner gets the TCP alone.
    assert write_fitted("", [0, 0, 0], [0, 0, 0], path=path) == ""
    assert not os.path.exists(str(tmp_path / URDF_NAME))
    assert not os.path.exists(str(tmp_path / SRDF_NAME))
    urdf_map, srdf_map, got = planner_model(path, copies=copies)
    assert (got, srdf_map, "tool_urdf" in urdf_map) == ("", {}, False)


def test_a_model_named_but_missing_is_none(tmp_path):
    path = str(tmp_path / "fitted_tool.yaml")
    write_fitted("g", [0, 0, 0], [0, 0, 0], path=path, planner=("<robot/>", "<robot/>"))
    os.unlink(str(tmp_path / URDF_NAME))
    assert planner_model(path, copies=str(tmp_path / "c"))[2] == ""


def test_the_simulators_files(tmp_path):
    path = str(tmp_path / "fitted_tool.yaml")
    sim = ('<robot name="g"/>', '<robot name="g"/>',
           "tool_controller:\n  ros__parameters:\n    joints: [a_joint, b_joint]\n")
    write_fitted("g", [0, 0, 0], [0, 0, 0], path=path, planner=("<robot/>", "<robot/>"), sim=sim)
    mappings, joints = sim_model(path, copies=str(tmp_path / "c"))
    assert set(mappings) == {"tool_urdf", "tool_control", "tool_controllers"}
    assert open(mappings["tool_controllers"]).read() == sim[2]
    assert joints == ["a_joint", "b_joint"]
    # taken off: the files go and Gazebo gets the bare arm
    write_fitted("", [0, 0, 0], [0, 0, 0], path=path)
    assert not any(os.path.exists(str(tmp_path / n)) for n in SIM_NAMES)
    assert sim_model(path, copies=str(tmp_path / "c")) == ({}, [])
