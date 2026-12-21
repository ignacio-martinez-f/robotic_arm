# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Check that the xacro's base arguments move joint_1's origin and nothing else.

The arm's base correction is arithmetic in arm.urdf.xacro (base_x_mm,
base_y_mm, base_z_mm added to joint_1's origin). The planner, the simulator
and the real arm's robot_state_publisher all expand that same arithmetic, so
if it moved anything besides joint_1, or did not give the CAD back at zero,
the three would silently disagree with the arm or with each other. Checked
here: no arguments and all-zero arguments give the same text, and a
correction changes joint_1's origin by exactly that many millimetres and no
other element or attribute.
"""
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET


def _package_dir():
    """Source directory of barc_description, handed over by CMake."""
    directory = os.environ.get("ARM_DESCRIPTION_DIR")
    assert directory, (
        "ARM_DESCRIPTION_DIR is not set, so the test cannot find the xacro.\n"
        "To run it by hand, from projects/barc/ros2_ws/src/barc_description:\n"
        "    ARM_DESCRIPTION_DIR=$PWD python3 -m pytest test/test_base_correction.py")
    return directory


def _xacro(*args):
    """The text of urdf/arm.urdf.xacro expanded with these xacro arguments."""
    # Failing instead of skipping, as in test_urdf_sync.py: a green run has to
    # mean the arithmetic was really expanded.
    xacro_bin = shutil.which("xacro")
    assert xacro_bin, (
        "xacro is not on PATH. Source the ROS 2 environment "
        "(source /opt/ros/jazzy/setup.bash). Do not skip this test.")
    result = subprocess.run(
        [xacro_bin, os.path.join("urdf", "arm.urdf.xacro"), *args],
        cwd=_package_dir(), capture_output=True, text=True)
    assert result.returncode == 0, "xacro failed:\n" + result.stderr
    return result.stdout


def _walk(a, b, path, joint1_origins):
    """Compare two elements; collect joint_1's origin pair instead of comparing it."""
    assert a.tag == b.tag, f"{path}: {a.tag} != {b.tag}"
    here = f"{path}/{a.tag}[{a.get('name', '')}]"
    if a.tag == "origin" and path.endswith("joint[joint_1]"):
        assert a.get("rpy") == b.get("rpy"), f"{here}: rpy changed"
        assert set(a.attrib) == set(b.attrib), f"{here}: attributes changed"
        joint1_origins.append((a.get("xyz"), b.get("xyz")))
        return
    assert a.attrib == b.attrib, f"{here}: {a.attrib} != {b.attrib}"
    assert (a.text or "").strip() == (b.text or "").strip(), f"{here}: text changed"
    assert len(a) == len(b), f"{here}: number of children changed"
    for child_a, child_b in zip(a, b):
        _walk(child_a, child_b, here, joint1_origins)


def test_zero_arguments_are_the_default():
    assert _xacro("base_x_mm:=0", "base_y_mm:=0", "base_z_mm:=0") == _xacro()


def test_a_correction_moves_joint_1_and_nothing_else():
    base = ET.fromstring(_xacro())
    moved = ET.fromstring(_xacro("base_x_mm:=1.5", "base_y_mm:=-2", "base_z_mm:=3.1"))
    origins = []
    _walk(base, moved, "", origins)
    assert len(origins) == 1, "joint_1 has exactly one origin"
    before, after = (tuple(float(v) for v in xyz.split()) for xyz in origins[0])
    for got, was, shift in zip(after, before, (0.0015, -0.002, 0.0031)):
        assert abs(got - (was + shift)) < 1e-9
