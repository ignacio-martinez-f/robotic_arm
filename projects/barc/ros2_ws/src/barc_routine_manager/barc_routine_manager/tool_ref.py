# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Which tool a routine is for, and moving its poses from the flange to that TCP.

EVERY ROUTINE SAYS ITS TOOL
  `tool: <sheet>` on disk, or `tool: none` for one made with no tool on the
  arm. Two reasons, and the first is safety: a routine is distances, and the
  same distances with another tool on the arm put that tool somewhere nobody
  checked -- a longer one into the table. So a routine runs only with its own
  tool fitted. The second is that its tool steps (`action: open`) are that
  tool's actions, the way a program calls the functions of the library it
  imports: they are checked against that sheet, fitted or not.

  Nothing checks that the tool on the arm IS the one fitted in BARC: telling
  tools apart by hardware is a project of its own, per tool design. BARC
  takes the operator's word, given when the tool is fitted.

A FILE WITH NO TOOL
  A file with no `tool:` key holds poses programmed to the flange. It does not
  run until its tool is declared, once (declare_points): the taught points need
  nothing -- joint values are the same posture whatever is bolted on -- and
  every programmed pose is moved from the flange to that tool's TCP, so the arm
  makes the movement the file was written for.

  pose_tcp = pose_flange * tcp:  p' = p + R t,  R' = R Rt

  A step that leaves its orientation out takes the one before it, so the R of
  its conversion is that one -- read from the file, which only works when the
  step before is a programmed pose: a taught point's orientation needs the
  kinematics, and the declaration refuses, saying which step to complete.
"""

import math

from barc_utils.rotations import matrix_to_rpy, rpy_to_matrix

import numpy as np

# What `tool` says on disk for a routine made with no tool on the arm.
NO_TOOL = "none"


def read_tool(data):
    """The tool a routine's YAML says: None if it says nothing, '' for none."""
    if "tool" not in data:
        return None
    value = data.get("tool")
    if value is None:
        return ""
    value = str(value).strip()
    return "" if value.lower() == NO_TOOL else value


def write_tool(tool):
    """What goes on disk for a declared tool."""
    return tool if tool else NO_TOOL


def _label(step, index):
    """How a step is named in a message: its name, else its place."""
    return f"'{step.get('name') or index + 1}'"


def _cartesian(step, label):
    """The step's position as x, y, z [m], from whichever system it is in."""
    pos = step.get("position")
    system = str(step.get("coordinates", "CARTESIAN")).upper()
    if system == "CARTESIAN":
        return np.array([float(pos.get(k, 0.0)) for k in ("x", "y", "z")]), system
    if system == "CYLINDRICAL":
        rho, phi = float(pos.get("rho", 0.0)), math.radians(float(pos.get("phi", 0.0)))
        return np.array([rho * math.cos(phi), rho * math.sin(phi),
                         float(pos.get("z", 0.0))]), system
    raise ValueError(f"{label} is in {system} coordinates, which cannot be moved "
                     "to the tool: write it in CARTESIAN and declare again")


def _write_position(step, p, system):
    """Store the point p [m] in the step, in the coordinates it came in."""
    if system == "CARTESIAN":
        step["position"] = {"x": round(float(p[0]), 5), "y": round(float(p[1]), 5),
                            "z": round(float(p[2]), 5)}
    else:
        step["position"] = {"rho": round(math.hypot(p[0], p[1]), 5),
                            "phi": round(math.degrees(math.atan2(p[1], p[0])), 4),
                            "z": round(float(p[2]), 5)}


def _rpy_deg(r):
    """The roll, pitch, yaw [deg] of an orientation_rpy dict, 0 where absent."""
    return {"roll": float(r.get("roll", 0.0)), "pitch": float(r.get("pitch", 0.0)),
            "yaw": float(r.get("yaw", 0.0))}


def _matrix(rpy_deg):
    """Rotation matrix of an rpy dict in degrees."""
    return rpy_to_matrix(math.radians(rpy_deg["roll"]), math.radians(rpy_deg["pitch"]),
                         math.radians(rpy_deg["yaw"]))


def declare_points(points, tcp_m, tcp_rpy_rad):
    """The steps with every programmed pose moved from the flange to this TCP.

    Returns (new steps, how many were moved). ValueError says which step
    cannot be moved and what to write in it. The steps given are not touched.
    """
    t = np.array([float(v) for v in tcp_m])
    rt = rpy_to_matrix(*[float(v) for v in tcp_rpy_rad])
    turned = not np.allclose(rt, np.eye(3))
    out, moved = [], 0
    last = None            # the flange orientation in force, degrees, as written
    for i, step in enumerate(points):
        step = dict(step)
        out.append(step)
        if step.get("action"):
            continue
        if step.get("joint_positions"):
            # Where it leaves the flange pointing is the kinematics' to know.
            last = None
            continue
        label = _label(step, i)
        own = step.get("orientation_rpy")
        rpy = _rpy_deg(own) if own is not None else last
        if rpy is None:
            raise ValueError(
                f"{label} takes its orientation from the step before it, which is "
                "a taught point: write its orientation_rpy and declare again")
        if step.get("position") is None:
            raise ValueError(f"{label} turns without saying where to: write its "
                             "position and declare again")
        r = _matrix(rpy)
        p, system = _cartesian(step, label)
        _write_position(step, p + r @ t, system)
        aux = step.get("aux_position")
        if aux is not None:
            a = np.array([float(aux.get(k, 0.0)) for k in ("x", "y", "z")])
            a = a + r @ t
            step["aux_position"] = {"x": round(float(a[0]), 5),
                                    "y": round(float(a[1]), 5),
                                    "z": round(float(a[2]), 5)}
        if own is not None and turned:
            roll, pitch, yaw = matrix_to_rpy(r @ rt)
            step["orientation_rpy"] = {"roll": round(math.degrees(roll), 4),
                                       "pitch": round(math.degrees(pitch), 4),
                                       "yaw": round(math.degrees(yaw), 4)}
        last = rpy
        moved += 1
    return out, moved
