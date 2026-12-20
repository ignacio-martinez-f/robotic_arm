# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""make_tip_tool: the gripper's sheet and model with the tip."""
import xml.etree.ElementTree as ET

import pytest
import yaml

from probe_tower import tip_tool

SHEET = """# g1 -- a gripper.
# its notes

info:
  description: Una pinza
  supply_v: 5.0

mount:
  tcp_mm: [56.2, 0.0, 0.0]          # pads
  rpy_deg: [0.0, 0.0, 0.0]
  mass_kg: 0.148                    # computed

model:
  urdf: g1/g1.urdf    # the model

outputs:
  jaw:
    port: output1
    signal: servo
    pulse_us: [500, 1166]
    unit: mm
    calibration: [[500, 0.0], [1166, 27.7]]
    range: [0, 27.7]
    joint: {name: g1_jaw_joint, per_unit: 0.0005}

actions:
  open: {set: {jaw: 27.7}, description: abrir}
  grip:
    arg: {unit: mm, range: [2, 27.7], default: 20}    # the part's width
    set: {jaw: arg}
    description: apretar
  initial: open
"""

URDF = """<?xml version="1.0"?>
<robot name="g1">
  <link name="g1_base"><visual><geometry><mesh filename="meshes/base.stl"/></geometry></visual></link>
  <link name="g1_jaw"><visual><geometry><box size="0.01 0.01 0.01"/></geometry></visual></link>
  <joint name="g1_jaw_joint" type="prismatic">
    <parent link="g1_base"/><child link="g1_jaw"/>
    <axis xyz="0 -1 0"/><limit lower="0" upper="0.0145" effort="1" velocity="1"/>
  </joint>
</robot>
"""


@pytest.fixture
def library(tmp_path):
    (tmp_path / "g1" / "meshes").mkdir(parents=True)
    (tmp_path / "g1.yaml").write_text(SHEET)
    (tmp_path / "g1" / "g1.urdf").write_text(URDF)
    (tmp_path / "g1" / "meshes" / "base.stl").write_text("solid x\nendsolid x\n")
    mesh = tmp_path / "tip.stl"
    mesh.write_text("solid tip\nendsolid tip\n")
    return tmp_path, mesh


def test_sheet_and_model(library):
    lib, mesh = library
    tip_tool.make(str(lib), "g1", "g1_tip", 34.1, str(mesh))
    text = (lib / "g1_tip.yaml").read_text()
    sheet = yaml.safe_load(text)
    assert sheet["mount"]["tcp_mm"] == [90.3, 0.0, 0.0]
    assert sheet["mount"]["mass_kg"] == pytest.approx(0.148 + tip_tool.TIP_MASS_KG)
    assert sheet["model"]["urdf"] == "g1_tip/g1_tip.urdf"
    assert sheet["info"]["description"] == "Pinza AR4 con la punta del palpador"
    assert "initial" not in sheet["actions"]
    assert sheet["actions"]["grip"]["arg"]["default"] == 10
    assert sheet["actions"]["grip"]["description"] == "apretar"
    assert sheet["outputs"] == yaml.safe_load(SHEET)["outputs"]
    assert "# its notes" in text

    robot = ET.parse(lib / "g1_tip" / "g1_tip.urdf").getroot()
    meshes = [m.get("filename") for m in robot.iter("mesh")]
    assert meshes == ["../g1/meshes/base.stl", "meshes/probe_tip.stl"]
    for fn in meshes:
        assert (lib / "g1_tip" / fn).is_file()
    joint = robot.find("joint[@name='g1_tip_probe_tip_joint']")
    assert joint.find("parent").get("link") == "g1_base"
    assert joint.find("origin").get("xyz") == "0.05620 0.00000 0.00000"


def test_again_keeps_a_backup(library):
    lib, mesh = library
    tip_tool.make(str(lib), "g1", "g1_tip", 34.1, str(mesh))
    tip_tool.make(str(lib), "g1", "g1_tip", 33.4, str(mesh))
    assert yaml.safe_load((lib / "g1_tip.yaml").read_text())["mount"]["tcp_mm"][0] == 89.6
    assert len(list(lib.glob("g1_tip.yaml.*.bak"))) == 1


def test_refuses(library):
    lib, mesh = library
    with pytest.raises(ValueError):
        tip_tool.make(str(lib), "g1", "g1_tip", 3.41, str(mesh))
    with pytest.raises(FileNotFoundError):
        tip_tool.make(str(lib), "g1", "g1_tip", 34.1, str(lib / "none.stl"))
    (lib / "g1.yaml").write_text(SHEET.replace("rpy_deg: [0.0, 0.0, 0.0]", "rpy_deg: [0.0, 0.0, 90.0]"))
    with pytest.raises(ValueError):
        tip_tool.make(str(lib), "g1", "g1_tip", 34.1, str(mesh))
