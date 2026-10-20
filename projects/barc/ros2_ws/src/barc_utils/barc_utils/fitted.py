"""The tool on the arm, as a file: what move_group is started with.

tool_manager knows which tool is fitted and publishes it on /tool_state and
its TCP on TF. move_group cannot take either: its model is a parameter read
once, when it starts, and the launch files that start it run before any topic
can be heard. So tool_manager also writes the fitted tool here, every time it
changes, and those launch files read it (moveit_mappings) to build the model
with that TCP.

It is also what a tool being on the arm is across a restart: the tool stays
bolted on when BARC is closed, so the next start fits the same one
(launch_barc.sh passes no tool when this file exists).

  ~/.local/share/barc/fitted_tool.yaml   (BARC_DATA_DIR moves it with the rest)

    name: ar4_gripper          # empty: no tool
    tcp_m: [0.1, 0.0, 0.0]     # from the flange
    tcp_rpy_rad: [0.0, 0.0, 0.0]
"""

import os
import tempfile

import yaml

from barc_utils.paths import data_path

FILE_NAME = "fitted_tool.yaml"

HEADER = ("# The tool on the arm, written by tool_manager on every change. "
          "move_group is\n# started with this TCP (barc_utils/fitted.py); "
          "change tools from BARC, not here.\n")


def fitted_path():
    return data_path(FILE_NAME)


def write_fitted(name, tcp_m, tcp_rpy_rad, path=None):
    """Write the fitted tool, atomically: a launch reading it never sees half."""
    path = path or fitted_path()
    data = {"name": name or "",
            "tcp_m": [round(float(v), 6) for v in tcp_m],
            "tcp_rpy_rad": [round(float(v), 6) for v in tcp_rpy_rad]}
    folder = os.path.dirname(path)
    os.makedirs(folder, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=folder, prefix=".fitted_tool.")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(HEADER)
            yaml.safe_dump(data, fh, default_flow_style=None, sort_keys=False)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def read_fitted(path=None):
    """The fitted tool as written, or None when there is no file to read.

    A file that does not parse, or carries numbers that are not three, counts
    as none: the TCP falls back to the flange, which is what the planner had
    before tools existed, and tool_manager writes the file again on its next
    fit.
    """
    path = path or fitted_path()
    try:
        with open(path, encoding="utf-8") as fh:
            data = yaml.safe_load(fh) or {}
        xyz = [float(v) for v in data.get("tcp_m", [0.0, 0.0, 0.0])]
        rpy = [float(v) for v in data.get("tcp_rpy_rad", [0.0, 0.0, 0.0])]
        if len(xyz) != 3 or len(rpy) != 3:
            return None
        return {"name": str(data.get("name") or ""), "tcp_m": xyz, "tcp_rpy_rad": rpy}
    except (OSError, yaml.YAMLError, AttributeError, TypeError, ValueError):
        return None


def moveit_mappings(path=None):
    """The xacro arguments of barc_moveit_config's arm.urdf.xacro for this tool.

    For MoveItConfigsBuilder(...).robot_description(mappings=...). No file, or
    one that cannot be read: the TCP on the flange.
    """
    fitted = read_fitted(path) or {"tcp_m": [0.0, 0.0, 0.0],
                                   "tcp_rpy_rad": [0.0, 0.0, 0.0]}
    return {"tcp_xyz": " ".join(f"{v:.6f}" for v in fitted["tcp_m"]),
            "tcp_rpy": " ".join(f"{v:.6f}" for v in fitted["tcp_rpy_rad"])}
