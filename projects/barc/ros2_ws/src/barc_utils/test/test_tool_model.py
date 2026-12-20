# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""tool_model: a tool URDF checked, frozen for the planner, moved for the view."""

import xml.etree.ElementTree as ET

import numpy as np
import pytest

from barc_utils.tool_model import (MOUNT_JOINT, ModelError, ToolModel, arm_links,
                                   empty_view, model_id)

GRIPPER = """<?xml version="1.0"?>
<robot name="g">
  <link name="g_base">
    <visual><geometry><mesh filename="meshes/base.stl" scale="0.001 0.001 0.001"/></geometry>
    </visual>
    <collision><geometry><box size="0.04 0.04 0.02"/></geometry></collision>
  </link>
  <link name="g_jaw_1"><collision><geometry><box size="0.01 0.01 0.01"/></geometry>
  </collision></link>
  <link name="g_jaw_2"/>
  <joint name="g_jaw_1_joint" type="prismatic">
    <parent link="g_base"/><child link="g_jaw_1"/>
    <origin xyz="0.05 0 0" rpy="0 0 0"/>
    <axis xyz="0 -1 0"/>
    <limit lower="0" upper="0.0145" effort="1" velocity="1"/>
  </joint>
  <joint name="g_jaw_2_joint" type="prismatic">
    <parent link="g_base"/><child link="g_jaw_2"/>
    <origin xyz="0.05 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="0" upper="0.0145" effort="1" velocity="1"/>
    <mimic joint="g_jaw_1_joint" multiplier="1" offset="0"/>
  </joint>
</robot>
"""


def write(tmp_path, text=GRIPPER, mesh=True):
    (tmp_path / "meshes").mkdir(exist_ok=True)
    if mesh:
        (tmp_path / "meshes" / "base.stl").write_text("solid x\nendsolid x\n")
    p = tmp_path / "g.urdf"
    p.write_text(text)
    return str(p)


def test_reads_and_finds_the_moving_joints(tmp_path):
    m = ToolModel(write(tmp_path), arm_links={"end_efector", "wrist"})
    assert m.root == "g_base"
    assert m.movable() == ["g_jaw_1_joint"]
    q = m.positions({"g_jaw_1_joint": 0.010})
    assert q == {"g_jaw_1_joint": 0.010, "g_jaw_2_joint": 0.010}
    # clamped to the limits
    assert m.positions({"g_jaw_1_joint": 0.5})["g_jaw_2_joint"] == pytest.approx(0.0145)


def test_meshes_become_absolute_file_uris(tmp_path):
    m = ToolModel(write(tmp_path))
    text = m.view_description("end_efector")
    assert 'file://' + str(tmp_path / "meshes" / "base.stl") in text
    assert 'filename="meshes/' not in text


def test_planner_fragment_is_frozen_open(tmp_path):
    m = ToolModel(write(tmp_path))
    root = ET.fromstring(m.planner_fragment("end_efector"))
    joints = {j.get("name"): j for j in root.findall("joint")}
    assert set(joints) == {MOUNT_JOINT, "g_jaw_1_joint", "g_jaw_2_joint"}
    assert all(j.get("type") == "fixed" for j in joints.values())
    assert joints[MOUNT_JOINT].find("parent").get("link") == "end_efector"
    xyz1 = [float(v) for v in joints["g_jaw_1_joint"].find("origin").get("xyz").split()]
    xyz2 = [float(v) for v in joints["g_jaw_2_joint"].find("origin").get("xyz").split()]
    assert xyz1 == pytest.approx([0.05, -0.0145, 0.0])
    assert xyz2 == pytest.approx([0.05, 0.0145, 0.0])
    assert not root.findall("joint/mimic")


def test_srdf_pairs(tmp_path):
    m = ToolModel(write(tmp_path))
    root = ET.fromstring(m.planner_srdf("end_efector"))
    pairs = {frozenset((d.get("link1"), d.get("link2")))
             for d in root.findall("disable_collisions")}
    links = ["g_base", "g_jaw_1", "g_jaw_2"]
    assert {frozenset((a, "end_efector")) for a in links} <= pairs
    assert frozenset(("g_jaw_1", "g_jaw_2")) in pairs
    assert len(pairs) == 3 + 3


def test_view_keeps_the_joints_and_hangs_from_the_flange(tmp_path):
    m = ToolModel(write(tmp_path))
    root = ET.fromstring(m.view_description("end_efector", xyz=(0.001, 0, 0)))
    assert root.find("link[@name='end_efector']") is not None
    types = {j.get("name"): j.get("type") for j in root.findall("joint")}
    assert types == {MOUNT_JOINT: "fixed", "g_jaw_1_joint": "prismatic",
                     "g_jaw_2_joint": "prismatic"}
    assert root.find("joint[@name='g_jaw_2_joint']/mimic").get("joint") == "g_jaw_1_joint"


def test_transforms_follow_the_outputs(tmp_path):
    m = ToolModel(write(tmp_path))
    tfs = {child: (parent, xyz, quat) for parent, child, xyz, quat
           in m.transforms("end_efector", {"g_jaw_1_joint": 0.004}, xyz=(0.002, 0, 0))}
    assert tfs["g_base"][0] == "end_efector"
    assert tfs["g_base"][1] == pytest.approx([0.002, 0, 0])
    assert tfs["g_jaw_1"][1] == pytest.approx([0.05, -0.004, 0])
    assert tfs["g_jaw_2"][1] == pytest.approx([0.05, 0.004, 0])
    assert np.allclose(np.abs(tfs["g_jaw_1"][2]), [0, 0, 0, 1])


def test_what_cannot_be_used(tmp_path):
    with pytest.raises(ModelError, match="is not there"):
        ToolModel(write(tmp_path, mesh=False))
    with pytest.raises(ModelError, match="one of the arm's"):
        ToolModel(write(tmp_path), arm_links={"g_base"})
    with pytest.raises(ModelError, match="one root"):
        ToolModel(write(tmp_path, GRIPPER.replace('<link name="g_jaw_2"/>',
                                                  '<link name="g_jaw_2"/><link name="loose"/>')))
    with pytest.raises(ModelError, match="mimics"):
        ToolModel(write(tmp_path, GRIPPER.replace('mimic joint="g_jaw_1_joint"',
                                                  'mimic joint="nope"')))
    with pytest.raises(ModelError, match="type 'floating'"):
        ToolModel(write(tmp_path, GRIPPER.replace('type="prismatic">\n    <parent link="g_base"/>'
                                                  '<child link="g_jaw_1"/>',
                                                  'type="floating">\n    <parent link="g_base"/>'
                                                  '<child link="g_jaw_1"/>')))
    with pytest.raises(ModelError, match="no file"):
        ToolModel(str(tmp_path / "missing.urdf"))
    with pytest.raises(ModelError, match="package"):
        ToolModel(write(tmp_path, GRIPPER.replace("meshes/base.stl",
                                                  "package://x/meshes/base.stl")))


def test_ids_and_helpers():
    assert model_id("a", "b") == model_id("a", "b")
    assert model_id("a", "b") != model_id("ab", "")
    assert arm_links('<robot name="a"><link name="x"/><link name="y"/></robot>') == {"x", "y"}
    assert ET.fromstring(empty_view("end_efector")).find("link").get("name") == "end_efector"


def test_the_simulators_tool(tmp_path):
    m = ToolModel(write(tmp_path))
    assert m.sim_joints() == ["g_jaw_1_joint", "g_jaw_2_joint"]
    root = ET.fromstring(m.sim_fragment("end_efector"))
    joints = {j.get("name"): j for j in root.findall("joint")}
    # free, with no mimic (the driver commands both), effort and speed kept
    assert joints["g_jaw_2_joint"].get("type") == "prismatic"
    assert joints["g_jaw_2_joint"].find("mimic") is None
    assert joints["g_jaw_1_joint"].find("limit").get("effort") == "1"
    control = ET.fromstring(m.sim_control())
    assert [j.get("name") for j in control.findall("joint")] == m.sim_joints()
    assert control.find("joint/command_interface").get("name") == "effort"
    text = m.sim_controllers()
    assert "joints: [g_jaw_1_joint, g_jaw_2_joint]" in text
    assert "joint_trajectory_controller/JointTrajectoryController" in text
    assert "command_interfaces: [effort]" in text
    assert "g_jaw_2_joint: {p:" in text
    assert "use_local_topics: true" in text


INERTIAL = """<?xml version="1.0"?>
<robot name="h">
  <link name="h_base"/>
  <link name="h_jaw">
    <inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="0.02"/>
      <inertia ixx="1e-6" ixy="0" ixz="0" iyy="1e-6" iyz="0" izz="2e-6"/></inertial>
  </link>
  <link name="h_pad">
    <inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="0.01"/>
      <inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0"/></inertial>
  </link>
  <link name="h_arm">
    <inertial><origin xyz="0.1 0 0" rpy="0 0 0"/><mass value="0.05"/>
      <inertia ixx="1e-5" ixy="0" ixz="0" iyy="1e-5" iyz="0" izz="3e-5"/></inertial>
  </link>
  <joint name="h_jaw_joint" type="prismatic">
    <parent link="h_base"/><child link="h_jaw"/><axis xyz="0 1 0"/>
    <limit lower="0" upper="0.01" effort="5" velocity="1"/>
  </joint>
  <joint name="h_pad_joint" type="fixed">
    <parent link="h_jaw"/><child link="h_pad"/><origin xyz="0 0 0.02" rpy="0 0 0"/>
  </joint>
  <joint name="h_arm_joint" type="revolute">
    <parent link="h_base"/><child link="h_arm"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="5" velocity="1"/>
  </joint>
</robot>
"""


def test_the_simulated_servo_is_tuned_to_what_it_moves(tmp_path):
    from barc_utils import tool_model as tm
    m = ToolModel(write(tmp_path, INERTIAL, mesh=False))
    # prismatic: the child and what hangs from it
    assert m.moving_inertia("h_jaw_joint") == pytest.approx(0.03)
    # revolute: about the axis, the com 0.1 m off it (parallel axis)
    assert m.moving_inertia("h_arm_joint") == pytest.approx(3e-5 + 0.05 * 0.01)
    omega = tm.SIM_OMEGA_T / tm.SIM_CONTROL_PERIOD
    g = m.sim_gains("h_jaw_joint")
    assert g["p"] == pytest.approx(0.03 * omega ** 2)
    assert g["d"] == pytest.approx(2 * tm.SIM_ZETA * 0.03 * omega)
    # the squeeze: an integral well under the loop, clamped at SIM_SQUEEZE or
    # the joint's effort limit, whichever is less
    assert g["i"] == pytest.approx(g["p"] * omega / tm.SIM_I_SLOWER)
    assert g["i_clamp"] == min(tm.SIM_SQUEEZE["prismatic"], 5.0)
    assert m.sim_gains("h_arm_joint")["i_clamp"] == tm.SIM_SQUEEZE["revolute"]
    # stable at the controller's rate: omega well under 2 per period
    assert omega * tm.SIM_CONTROL_PERIOD < 1.0
    assert tm.SIM_I_SLOWER >= 3.0
    # and on a link with no <inertial>, the floor, never zero
    bare = ToolModel(write(tmp_path))
    assert bare.moving_inertia("g_jaw_2_joint") == tm.SIM_MIN_MASS
    assert bare.sim_gains("g_jaw_2_joint")["p"] > 0
    text = m.sim_controllers()
    p = float(f"{g['p']:.6g}")
    assert f"h_jaw_joint: {{p: {p!r}, i: " in text
    assert "i_clamp_max: 2.0, i_clamp_min: -2.0, antiwindup_strategy: legacy}" in text
    # a weak joint squeezes no harder than its effort limit
    weak = ToolModel(write(tmp_path, INERTIAL.replace('effort="5"', 'effort="0.5"'), mesh=False))
    assert weak.sim_gains("h_jaw_joint")["i_clamp"] == 0.5


def test_the_period_is_the_controller_managers():
    """SIM_CONTROL_PERIOD is barc_gazebo's update_rate, when the file is here."""
    import os
    from barc_utils import tool_model as tm
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(here, "..", "..", "barc_gazebo", "config", "controllers.yaml")
    if not os.path.isfile(path):
        pytest.skip("barc_gazebo is not beside barc_utils")
    import yaml
    with open(path) as f:
        rate = yaml.safe_load(f)["controller_manager"]["ros__parameters"]["update_rate"]
    assert tm.SIM_CONTROL_PERIOD == pytest.approx(1.0 / rate)


def test_a_joint_and_its_mimics_share_their_gains(tmp_path):
    """The two jaws squeeze alike, from the lighter: a part held centred."""
    heavy = GRIPPER.replace(
        '<link name="g_jaw_2"/>',
        '<link name="g_jaw_2"><inertial><mass value="0.02"/>'
        '<inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0"/></inertial></link>')
    m = ToolModel(write(tmp_path, heavy))
    assert m.moving_inertia("g_jaw_1_joint") < m.moving_inertia("g_jaw_2_joint")
    assert m.sim_gains("g_jaw_1_joint") == m.sim_gains("g_jaw_2_joint")
    from barc_utils import tool_model as tm
    omega = tm.SIM_OMEGA_T / tm.SIM_CONTROL_PERIOD
    assert m.sim_gains("g_jaw_1_joint")["p"] == pytest.approx(tm.SIM_MIN_MASS * omega ** 2)


def test_gazebo_is_sent_off_the_limits(tmp_path):
    """A servo sent onto its stop would push into it for good (the integral)."""
    from barc_utils import tool_model as tm
    m = ToolModel(write(tmp_path))
    margin = tm.SIM_LIMIT_MARGIN * 0.0145
    assert m.sim_target("g_jaw_1_joint", 0.0145) == pytest.approx(0.0145 - margin)
    assert m.sim_target("g_jaw_1_joint", 0.0) == pytest.approx(margin)
    assert m.sim_target("g_jaw_1_joint", 0.007) == 0.007
