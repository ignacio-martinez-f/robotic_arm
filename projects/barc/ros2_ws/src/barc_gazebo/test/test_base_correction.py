# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The arm's base correction reaches joint_1 through arm.gazebo.xacro.

The simulated arm is built from arm.gazebo.xacro, which includes barc_description's
arm.urdf.xacro; sim_arm.arm_actions passes it the xacro arguments base_x_mm,
base_y_mm and base_z_mm. If they were lost on the way, Gazebo would simulate
the CAD's arm while the planner plans on the corrected one. Needs no Gazebo.
"""

import os
import xml.etree.ElementTree as ET

import xacro

# The package's source folder [path]; CMake sets it to the sources.
SRC = os.environ.get("BARC_GAZEBO_DIR", os.path.join(os.path.dirname(__file__), ".."))


def _joint_1_origin(mappings):
    # joint_1's origin xyz [m] in the processed xacro.
    xml = xacro.process_file(os.path.join(SRC, "urdf", "arm.gazebo.xacro"),
                             mappings=mappings).toxml()
    for joint in ET.fromstring(xml).iter("joint"):
        if joint.get("name") == "joint_1":
            return [float(v) for v in joint.find("origin").get("xyz").split()]
    raise AssertionError("no joint_1 in the processed xacro")


def test_base_z_moves_joint_1_up():
    plain = _joint_1_origin({})
    moved = _joint_1_origin({"base_z_mm": "3.1"})
    assert abs(moved[2] - plain[2] - 0.0031) < 1e-9
    assert moved[0] == plain[0]
    assert moved[1] == plain[1]
