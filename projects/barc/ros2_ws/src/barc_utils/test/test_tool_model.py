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
