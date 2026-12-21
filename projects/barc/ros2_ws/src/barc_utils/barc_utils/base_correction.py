# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The arm's base correction: where joint_1 really is, against the CAD.

The CAD puts the origin of joint_1 (the arm's base) at a fixed place in
base_link. A printed arm is built a few millimetres off it, so each
installation may say how far its own joint_1 is, in base_link's axes and in
millimetres. The value is zero in the repository; it lives in the data folder:

  ~/.local/share/barc/base_correction.yaml   (BARC_DATA_DIR moves it)

    # Where this arm's first joint really is, against the CAD model [mm].
    x_mm: 0.0
    y_mm: 0.0
    z_mm: 3.1

A missing key is 0. A missing or empty file, or three zeros, is no correction.

When the file cannot be read (other than missing), is not valid YAML, is not a
mapping, has a key other than the three, has a value that is not a finite
number, or has a value beyond 20 mm, it is ignored whole and the model stays
the CAD's. It is ignored and not clipped because a clipped or partly applied
value is a model that matches neither the CAD nor the arm: the CAD is what the
arm ran on before the file existed. 20 mm is far beyond any assembly error
(the build error of this arm is a few millimetres) and catches the mistakes
that would shift every goal: centimetres typed as millimetres, a missing
decimal point.

The file is read when a stack's launch files build the models, so a change
applies at the next stack start.

Who uses it:

  barc_description's arm.urdf.xacro holds the arithmetic, with the arguments
  base_x_mm, base_y_mm and base_z_mm (ARGS).
  The launch files that build a model pass those arguments: barc_gazebo's
  gazebo.launch.py, sim_arm.py and sim_moveit.launch.py, and barc_link_manager's
  real_stack.launch.py and sim_move_group.launch.py.
  link_manager says what it loaded in the event log (report).
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory

from barc_utils.paths import data_path

# The file's name inside the data folder.
FILE_NAME = "base_correction.yaml"
# The file's keys [mm], and the xacro arguments they become, in the same order.
KEYS = ("x_mm", "y_mm", "z_mm")
ARGS = ("base_x_mm", "base_y_mm", "base_z_mm")
# The most any axis may move [mm]: beyond it is a unit or typing mistake.
LIMIT_MM = 20.0
# No correction [mm].
ZERO = (0.0, 0.0, 0.0)


def correction_path():
    """Where the file is in the data folder."""
    return data_path(FILE_NAME)


def _load(path):
    """The file's parsed YAML, or (None, problem) when it cannot be read."""
    try:
        with open(path, encoding="utf-8") as handle:
            return yaml.safe_load(handle), ""
    except FileNotFoundError:
        return None, ""
    except OSError as exc:
        return None, f"it cannot be read: {exc.strerror or exc}"
    except yaml.YAMLError:
        return None, "it is not valid YAML"


def _is_number(value):
    """True for a finite int or float; a bool is not a number here."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    return math.isfinite(value)


def _values(data):
    """(xyz, problem) from the parsed mapping, checking keys, then values."""
    for key in data:
        if key not in KEYS:
            return ZERO, f"unknown key '{key}'; the keys are x_mm, y_mm and z_mm"
    values = []
    for key in KEYS:
        value = data.get(key, 0.0)
        if not _is_number(value):
            return ZERO, f"'{key}' is not a number"
        if abs(value) > LIMIT_MM:
            return ZERO, f"{key} is {value:g} mm, more than {LIMIT_MM:g} mm"
        # + 0.0 turns -0.0 into 0.0.
        values.append(float(value) + 0.0)
    return tuple(values), ""


def read_correction(path=None):
    """(xyz, problem): the correction [mm] and "" or why the file was ignored.

    A missing or empty file is no correction and no problem; any problem
    gives ZERO.
    """
    data, problem = _load(path or correction_path())
    if problem:
        return ZERO, problem
    if data is None:
        return ZERO, ""
    if not isinstance(data, dict):
        return ZERO, "it is not a mapping of x_mm, y_mm and z_mm"
    return _values(data)


def base_mappings(xyz):
    """The xacro arguments of the correction: {} when it is zero."""
    if tuple(xyz) == ZERO:
        return {}
    return {arg: repr(float(value)) for arg, value in zip(ARGS, xyz)}


def planner_mappings(xyz, description_dir=None):
    """The xacro args of barc_moveit_config's arm.urdf.xacro, {} at zero.

    That xacro includes the flat arm_no_tool.urdf by default and, with a
    correction, barc_description's arm.urdf.xacro plus the base arguments.
    """
    mappings = base_mappings(xyz)
    if not mappings:
        return {}
    description_dir = description_dir or get_package_share_directory("barc_description")
    mappings["arm_urdf"] = os.path.join(description_dir, "urdf", "arm.urdf.xacro")
    return mappings


def arm_description(xyz, description_dir=None):
    """The URDF text robot_state_publisher publishes for the real arm.

    At zero it is the flat arm_no_tool.urdf as it is; otherwise the arm's
    xacro expanded with the correction.
    """
    description_dir = description_dir or get_package_share_directory("barc_description")
    urdf_dir = os.path.join(description_dir, "urdf")
    if tuple(xyz) == ZERO:
        with open(os.path.join(urdf_dir, "arm_no_tool.urdf"), encoding="utf-8") as handle:
            return handle.read()
    import xacro
    document = xacro.process_file(os.path.join(urdf_dir, "arm.urdf.xacro"),
                                  mappings=base_mappings(xyz))
    return document.toprettyxml(indent="  ")


def report(xyz, problem, path):
    """None when there is nothing to say, else (is_warning, English text)."""
    if problem:
        return True, (f"base correction in {path} ignored, "
                      f"the arm model stays the CAD's: {problem}")
    if tuple(xyz) == ZERO:
        return None
    x, y, z = xyz
    return False, f"base correction from {path}: x {x:g} mm, y {y:g} mm, z {z:g} mm"
