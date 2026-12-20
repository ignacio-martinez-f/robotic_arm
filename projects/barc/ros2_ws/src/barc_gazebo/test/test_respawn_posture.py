# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A simulated arm spawned again for a tool change comes back where it was.

The real arm does not move when its tool is changed. An arm spawned again at
its zeros had its wrist straight, and BARC, which still took it as armed and
homed, could not jog it (no IK, -31). sim_respawn.launch.py reads the old
arm's joints and the new one starts with them: initial_value on each joint's
position state, from the xacro argument initial_joints.
"""

import importlib.util
import os
import xml.etree.ElementTree as ET

import xacro

SRC = os.environ.get("BARC_GAZEBO_DIR", os.path.join(os.path.dirname(__file__), ".."))


def _sim_arm():
    spec = importlib.util.spec_from_file_location(
        "sim_arm", os.path.join(SRC, "launch", "sim_arm.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _initial_values(mappings):
    xml = xacro.process_file(os.path.join(SRC, "urdf", "arm.gazebo.xacro"),
                             mappings=mappings).toxml()
    out = {}
    for joint in ET.fromstring(xml).iter("joint"):
        for state in joint.findall("state_interface"):
            if state.get("name") != "position":
                continue
            for param in state.findall("param"):
                if param.get("name") == "initial_value":
                    out[joint.get("name")] = float(param.text)
    return out


def test_the_joints_go_into_the_model():
    assert _initial_values({}) == {f"joint_{i}": 0.0 for i in range(1, 7)}
    where = [0.5, 0.3, 0.1, -0.2, 0.25, 1.0]
    got = _initial_values({"initial_joints": " ".join(map(str, where))})
    assert got == {f"joint_{i}": v for i, v in zip(range(1, 7), where)}


def test_the_joints_are_taken_from_a_joint_state_in_order():
    sim_arm = _sim_arm()
    names = ["joint_3", "gripper_jaw", "joint_1", "joint_2", "joint_6", "joint_5", "joint_4"]
    pos = [0.3, 0.02, 0.1, 0.2, 0.6, 0.5, 0.4]
    assert sim_arm.initial_joints(names, pos) == (
        "0.100000 0.200000 0.300000 0.400000 0.500000 0.600000")
    # One arm joint missing: no posture, the arm starts at its zeros.
    assert sim_arm.initial_joints(names[:-1], pos[:-1]) is None
