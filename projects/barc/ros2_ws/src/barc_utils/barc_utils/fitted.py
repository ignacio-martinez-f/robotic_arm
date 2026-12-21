# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The tool on the arm, as files: what move_group is started with.

tool_manager knows which tool is fitted and publishes it on /tool_state and
its TCP on TF. move_group cannot take either: its model is a parameter read
once, when it starts, and the launch files that start it run before any topic
can be heard. So tool_manager also writes the fitted tool here, every time it
changes, and those launch files read it (planner_model) to build the model
with that TCP and, when the tool has one, its 3D model.

It is also what a tool being on the arm is across a restart: the tool stays
bolted on when BARC is closed, so the next start fits the same one
(launch_barc.sh passes no tool when this file exists).

  ~/.local/share/barc/fitted_tool.yaml   (BARC_DATA_DIR moves it with the rest)

    name: ar4_gripper          # empty: no tool
    tcp_m: [0.1, 0.0, 0.0]     # from the flange
    tcp_rpy_rad: [0.0, 0.0, 0.0]
    model: 3f2a9c0e41b7        # the planner's tool model; empty: none

  and beside it, only while the tool has a model (barc_utils.tool_model):

  fitted_tool.urdf   the tool frozen, for xacro to include into the arm
  fitted_tool.srdf   the collision pairs never to check

  and, for the simulator (sim_model), the tool with its joints free:

  fitted_tool.sim.urdf              the tool, for arm.gazebo.xacro
  fitted_tool.sim_control.urdf      its joints for the ros2_control system
  fitted_tool.sim_controllers.yaml  tool_controller and tool_state_broadcaster

`model` is the fingerprint of those two texts (tool_model.model_id). The
launch files compute it again from what they actually read and give it to
move_group as the parameter barc_tool_model, and motion_controller compares
the two: a planner started with another tool's model is relaunched even when
both tools have the same TCP.
"""

import os
import tempfile

import yaml

from barc_utils.paths import data_path
from barc_utils.tool_model import model_id

# File names inside the data folder; the fitted tool's files sit side by side.
FILE_NAME = "fitted_tool.yaml"
URDF_NAME = "fitted_tool.urdf"
SRDF_NAME = "fitted_tool.srdf"
SIM_URDF_NAME = "fitted_tool.sim.urdf"
SIM_CONTROL_NAME = "fitted_tool.sim_control.urdf"
SIM_CONTROLLERS_NAME = "fitted_tool.sim_controllers.yaml"
SIM_NAMES = (SIM_URDF_NAME, SIM_CONTROL_NAME, SIM_CONTROLLERS_NAME)
# The parameter of move_group that says which tool model it has.
MODEL_PARAM = "barc_tool_model"

# First lines of the YAML, so a person who opens it knows who writes it.
HEADER = ("# The tool on the arm, written by tool_manager on every change. "
          "move_group is\n# started with this TCP (barc_utils/fitted.py); "
          "change tools from BARC, not here.\n")


def fitted_path():
    """Where the fitted tool's YAML is: fitted_tool.yaml in the data folder."""
    return data_path(FILE_NAME)


def _beside(path, name):
    return os.path.join(os.path.dirname(path), name)


def _write_atomic(path, text):
    """Write `text` to `path` through a temporary file, so a reader never sees half."""
    folder = os.path.dirname(path)
    os.makedirs(folder, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=folder, prefix="." + os.path.basename(path) + ".")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(text)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def write_fitted(name, tcp_m, tcp_rpy_rad, path=None, planner=None, sim=None):
    """Write the fitted tool, each file atomically: a launch never reads half.

    planner: (urdf, srdf) of the tool's model for the planner
    (tool_model.planner_fragment / planner_srdf), or None when it has none.
    sim: (urdf, control, controllers) of the tool for the simulator
    (tool_model.sim_fragment / sim_control / sim_controllers), or None.
    The model goes first and the YAML last, so the YAML never names a model
    that is not written yet. Returns the model's id, empty for none.
    """
    path = path or fitted_path()
    mid = ""
    for name_, text in zip(SIM_NAMES, sim or (None, None, None)):
        if text is not None:
            _write_atomic(_beside(path, name_), text)
        else:
            try:
                os.unlink(_beside(path, name_))
            except FileNotFoundError:
                pass
    if planner:
        urdf, srdf = planner
        _write_atomic(_beside(path, URDF_NAME), urdf)
        _write_atomic(_beside(path, SRDF_NAME), srdf)
        mid = model_id(urdf, srdf)
    else:
        for extra in (URDF_NAME, SRDF_NAME):
            try:
                os.unlink(_beside(path, extra))
            except FileNotFoundError:
                pass
    data = {"name": name or "",
            "tcp_m": [round(float(v), 6) for v in tcp_m],
            "tcp_rpy_rad": [round(float(v), 6) for v in tcp_rpy_rad],
            "model": mid}
    _write_atomic(path, HEADER + yaml.safe_dump(data, default_flow_style=None,
                                                sort_keys=False))
    return mid


def read_fitted(path=None):
    """The fitted tool as written, or None when there is no file to read.

    A file that does not parse, or carries numbers that are not three, counts
    as none: the TCP falls back to the flange, and tool_manager writes the file
    again on its next fit.
    """
    path = path or fitted_path()
    try:
        with open(path, encoding="utf-8") as fh:
            data = yaml.safe_load(fh) or {}
        xyz = [float(v) for v in data.get("tcp_m", [0.0, 0.0, 0.0])]
        rpy = [float(v) for v in data.get("tcp_rpy_rad", [0.0, 0.0, 0.0])]
        if len(xyz) != 3 or len(rpy) != 3:
            return None
        return {"name": str(data.get("name") or ""), "tcp_m": xyz, "tcp_rpy_rad": rpy,
                "model": str(data.get("model") or "")}
    except (OSError, yaml.YAMLError, AttributeError, TypeError, ValueError):
        return None


def _read(path):
    try:
        with open(path, encoding="utf-8") as fh:
            return fh.read()
    except OSError:
        return None


def planner_model(path=None, copies=None):
    """(robot mappings, semantic mappings, model id) for MoveItConfigsBuilder.

        urdf_map, srdf_map, mid = planner_model()
        MoveItConfigsBuilder(...).robot_description(mappings=urdf_map)
                                  .robot_description_semantic(mappings=srdf_map)
        move_group parameters: {MODEL_PARAM: mid}

    The tool's model goes to xacro as COPIES named by their fingerprint, in
    `copies` (a temporary folder by default): xacro opens the files after this
    returns, and tool_manager may rewrite the originals in between; the copies
    are exactly the texts the fingerprint was taken of. No model, or files that
    cannot be read: the tool as a TCP alone, and an empty id.
    """
    path = path or fitted_path()
    fitted = read_fitted(path) or {"tcp_m": [0.0, 0.0, 0.0],
                                   "tcp_rpy_rad": [0.0, 0.0, 0.0], "model": ""}
    urdf_map = {"tcp_xyz": " ".join(f"{v:.6f}" for v in fitted["tcp_m"]),
                "tcp_rpy": " ".join(f"{v:.6f}" for v in fitted["tcp_rpy_rad"])}
    srdf_map = {}
    mid = ""
    if fitted["model"]:
        urdf = _read(_beside(path, URDF_NAME))
        srdf = _read(_beside(path, SRDF_NAME))
        if urdf is not None and srdf is not None:
            mid = model_id(urdf, srdf)
            folder = copies or os.path.join(tempfile.gettempdir(), "barc_tool_model")
            u = os.path.join(folder, mid + ".urdf")
            s = os.path.join(folder, mid + ".srdf")
            _write_atomic(u, urdf)
            _write_atomic(s, srdf)
            urdf_map["tool_urdf"] = u
            srdf_map["tool_srdf"] = s
    return urdf_map, srdf_map, mid


def sim_model(path=None, copies=None):
    """The fitted tool for the simulator: (xacro mappings, joints).

    mappings: tool_urdf, tool_control and tool_controllers for
    barc_gazebo's arm.gazebo.xacro, as copies like planner_model's; empty when
    the tool has no model for the simulator (no tool, or no model), and the
    arm goes into Gazebo bare. joints: the tool's joints tool_controller
    drives, empty if none move.
    """
    path = path or fitted_path()
    fitted = read_fitted(path)
    if not fitted or not fitted["name"]:
        return {}, []
    texts = [_read(_beside(path, n)) for n in SIM_NAMES]
    if any(t is None for t in texts):
        return {}, []
    mid = model_id(*texts)
    folder = copies or os.path.join(tempfile.gettempdir(), "barc_tool_model")
    keys = ("tool_urdf", "tool_control", "tool_controllers")
    exts = (".sim.urdf", ".sim_control.urdf", ".sim_controllers.yaml")
    mappings = {}
    for key, ext, text in zip(keys, exts, texts):
        out = os.path.join(folder, mid + ext)
        _write_atomic(out, text)
        mappings[key] = out
    joints = []
    for line in texts[2].splitlines():
        line = line.strip()
        if line.startswith("joints: [") and line.endswith("]"):
            joints = [j.strip() for j in line[len("joints: ["):-1].split(",") if j.strip()]
            break
    return mappings, joints


def sim_model_id(path=None):
    """The fingerprint of the fitted tool for the simulator; empty for none."""
    path = path or fitted_path()
    fitted = read_fitted(path)
    if not fitted or not fitted["name"]:
        return ""
    texts = [_read(_beside(path, n)) for n in SIM_NAMES]
    return "" if any(t is None for t in texts) else model_id(*texts)


def _gazebo_file():
    return os.path.join(tempfile.gettempdir(), "barc_tool_model", "gazebo_model")


def set_gazebo_model(mid):
    """Write down which tool the arm in Gazebo was spawned with (sim_model_id)."""
    _write_atomic(_gazebo_file(), mid or "")


def gazebo_model():
    """The tool the arm in Gazebo has (sim_model_id), or None if nobody wrote it."""
    text = _read(_gazebo_file())
    return None if text is None else text.strip()


# NOT WIRED IN. Nothing calls this outside the tests. It gives the tcp_xyz
# and tcp_rpy arguments of barc_moveit_config's arm.urdf.xacro on their own;
# the launch files that start move_group call planner_model, which returns
# them together with the SRDF arguments and the tool's model. Missing: a
# caller that needs the TCP arguments alone.
def moveit_mappings(path=None):
    """The xacro arguments of barc_moveit_config's arm.urdf.xacro for this tool."""
    return planner_model(path)[0]
