# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The base correction file: what is read, what is ignored, what is passed on.

Every test gives the reader an explicit path in tmp_path: none touches the
data folder.
"""

import pytest

from barc_utils import base_correction as bc


def _read(tmp_path, text):
    """Write text as the correction file and read it back."""
    path = tmp_path / bc.FILE_NAME
    path.write_text(text, encoding="utf-8")
    return bc.read_correction(str(path))


def test_absent_file_is_no_correction(tmp_path):
    """A missing file: zero, nothing to say."""
    assert bc.read_correction(str(tmp_path / bc.FILE_NAME)) == (bc.ZERO, "")


def test_empty_file_is_no_correction(tmp_path):
    """An empty file: zero, nothing to say."""
    assert _read(tmp_path, "") == (bc.ZERO, "")


def test_all_zeros(tmp_path):
    """Three zeros are no correction."""
    assert _read(tmp_path, "x_mm: 0\ny_mm: 0.0\nz_mm: 0\n") == (bc.ZERO, "")


def test_values_and_missing_keys(tmp_path):
    """A missing key is 0."""
    assert _read(tmp_path, "z_mm: 3.1\n") == ((0.0, 0.0, 3.1), "")
    assert _read(tmp_path, "x_mm: 1\ny_mm: -2.5\n") == ((1.0, -2.5, 0.0), "")


def test_negative_zero_is_zero(tmp_path):
    """-0 comes out as 0.0, with no sign."""
    xyz, problem = _read(tmp_path, "x_mm: -0.0\n")
    assert problem == ""
    assert repr(xyz[0]) == "0.0"


def test_malformed_yaml(tmp_path):
    """Text that is not YAML is ignored whole."""
    assert _read(tmp_path, "x_mm: [unclosed") == (bc.ZERO, "it is not valid YAML")


def test_not_a_mapping(tmp_path):
    """A list is not a mapping."""
    assert _read(tmp_path, "- 1\n") == (
        bc.ZERO, "it is not a mapping of x_mm, y_mm and z_mm")


def test_unknown_key(tmp_path):
    """A typo is refused instead of silently giving zero."""
    assert _read(tmp_path, "z: 3.1\n") == (
        bc.ZERO, "unknown key 'z'; the keys are x_mm, y_mm and z_mm")


def test_not_a_number(tmp_path):
    """A bool, a string and nan are not numbers."""
    for text, key in (("x_mm: true", "x_mm"), ("x_mm: abc", "x_mm"),
                      ("y_mm: .nan", "y_mm"), ("z_mm: .inf", "z_mm")):
        assert _read(tmp_path, text + "\n") == (bc.ZERO, f"'{key}' is not a number")


def test_out_of_range(tmp_path):
    """Beyond 20 mm either way is ignored whole; exactly 20 is accepted."""
    assert _read(tmp_path, "z_mm: 20.5\n") == (
        bc.ZERO, "z_mm is 20.5 mm, more than 20 mm")
    assert _read(tmp_path, "x_mm: 1\ny_mm: -21\n") == (
        bc.ZERO, "y_mm is -21 mm, more than 20 mm")
    assert _read(tmp_path, "z_mm: 20\n") == ((0.0, 0.0, 20.0), "")
    assert _read(tmp_path, "z_mm: -20\n") == ((0.0, 0.0, -20.0), "")


def test_unreadable_path(tmp_path):
    """A directory where the file should be: it cannot be read."""
    xyz, problem = bc.read_correction(str(tmp_path))
    assert xyz == bc.ZERO
    assert problem.startswith("it cannot be read: ")


def test_mappings_empty_at_zero(tmp_path):
    """No correction passes no argument."""
    assert bc.base_mappings(bc.ZERO) == {}
    assert bc.planner_mappings(bc.ZERO, description_dir=str(tmp_path)) == {}


def test_base_mappings():
    """All three axes are passed, zeros included."""
    assert bc.base_mappings((1.5, -2, 3.1)) == {
        "base_x_mm": "1.5", "base_y_mm": "-2.0", "base_z_mm": "3.1"}


def test_planner_mappings_add_the_arm_xacro(tmp_path):
    """The planner's xacro is told to use barc_description's arm xacro."""
    mappings = bc.planner_mappings((0.0, 0.0, 3.1), description_dir=str(tmp_path))
    assert {k: v for k, v in mappings.items() if k != "arm_urdf"} == bc.base_mappings(
        (0.0, 0.0, 3.1))
    assert mappings["arm_urdf"].replace("\\", "/") == (
        str(tmp_path).replace("\\", "/") + "/urdf/arm.urdf.xacro")


def test_arm_description_at_zero_is_the_flat_file(tmp_path):
    """Zero gives arm_no_tool.urdf exactly as it is."""
    (tmp_path / "urdf").mkdir()
    text = '<robot name="fake">\n  <link name="a"/>\n</robot>\n'
    (tmp_path / "urdf" / "arm_no_tool.urdf").write_text(text, encoding="utf-8")
    assert bc.arm_description(bc.ZERO, description_dir=str(tmp_path)) == text


def test_arm_description_with_a_correction(tmp_path):
    """A correction expands the xacro with the arguments."""
    pytest.importorskip("xacro")
    (tmp_path / "urdf").mkdir()
    (tmp_path / "urdf" / "arm.urdf.xacro").write_text(
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="fake">\n'
        '  <xacro:arg name="base_x_mm" default="0"/>\n'
        '  <xacro:arg name="base_y_mm" default="0"/>\n'
        '  <xacro:arg name="base_z_mm" default="0"/>\n'
        '  <link name="$(arg base_z_mm)"/>\n'
        '</robot>\n', encoding="utf-8")
    text = bc.arm_description((0.0, 0.0, 3.1), description_dir=str(tmp_path))
    assert 'name="3.1"' in text


def test_report_nothing_at_zero():
    """No correction and no problem: nothing to say."""
    assert bc.report(bc.ZERO, "", "/d/base_correction.yaml") is None


def test_report_values():
    """A correction in use is an info line."""
    assert bc.report((0.0, 0.0, 3.1), "", "/d/base_correction.yaml") == (
        False, "base correction from /d/base_correction.yaml: "
               "x 0 mm, y 0 mm, z 3.1 mm")


def test_report_problem():
    """An ignored file is a warning with its reason."""
    assert bc.report(bc.ZERO, "it is not valid YAML", "/d/base_correction.yaml") == (
        True, "base correction in /d/base_correction.yaml ignored, "
              "the arm model stays the CAD's: it is not valid YAML")
