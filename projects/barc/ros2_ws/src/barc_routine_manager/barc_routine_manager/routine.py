# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A routine in memory and on disk: its names, the file read, and `work_zeros:`."""

import re
from datetime import datetime

import yaml

from barc_interfaces.msg import SystemState

from barc_routine_manager.tool_ref import read_tool, write_tool
from barc_routine_logic.program import HEADER_KEYS, uses_logic


# A routine name becomes a file name, so it has to survive being one. Anything
# outside this set is refused rather than quietly mangled, which would leave the
# operator with a routine saved under a name they cannot find again.
SAFE_NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9 _.-]{0,63}$")

# The name load_routine serves the draft under, so motion_controller can go to
# one of its points like to any taught point ("_draft/p3"). NOT a SAFE_NAME,
# on purpose: no routine of the library can be called this.
DRAFT_NAME = "_draft"

ZERO_KEYS = ("x", "y", "z", "roll", "pitch", "yaw")


def _read_work_zeros(raw):
    """The routine's `work_zeros:` block, checked, or ValueError saying why.

        work_zeros:
          1: {x: 0.35, y: 0.0, z: 0.10}                  # m, base_link (BPos)
          2: {x: 0.30, y: -0.15, z: 0.05, yaw: 90}       # angles in degrees

    The angles are optional and default to base_link's axes. Read whole at
    load, so a mistake makes the routine refuse to load instead of half a
    zero being set while it runs.
    """
    if raw is None:
        return {}
    if not isinstance(raw, dict):
        raise ValueError("work_zeros must map a space number to x, y, z")
    out = {}
    for key, val in raw.items():
        try:
            space = int(key)
        except (TypeError, ValueError):
            raise ValueError(f"work_zeros: '{key}' is not a space number") from None
        if not 1 <= space <= SystemState.WORK_SPACES:
            raise ValueError(f"work_zeros: there is no space {space}; "
                             f"use 1 to {SystemState.WORK_SPACES}")
        if not isinstance(val, dict) or not all(k in val for k in "xyz"):
            raise ValueError(f"work_zeros {space}: x, y and z are required")
        extra = [k for k in val if k not in ZERO_KEYS]
        if extra:
            raise ValueError(f"work_zeros {space}: unknown key '{extra[0]}'")
        try:
            out[space] = {k: float(val.get(k, 0.0)) for k in ZERO_KEYS}
        except (TypeError, ValueError):
            raise ValueError(f"work_zeros {space}: the values must be numbers") from None
    return out


def _read_routine(path):
    """The routine a file holds, or ValueError saying why it holds none."""
    try:
        with open(path, encoding="utf-8") as fh:
            data = yaml.safe_load(fh) or {}
    except yaml.MarkedYAMLError as exc:
        # PyYAML's own text runs to four lines with the file name repeated;
        # what the operator needs is what is wrong and where.
        mark = exc.problem_mark or exc.context_mark
        what = exc.problem or exc.context or "not valid YAML"
        where = f" at line {mark.line + 1}" if mark else ""
        raise ValueError(f"{what}{where}") from exc
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(str(exc)) from exc
    if not isinstance(data, dict):
        raise ValueError("the file holds no keys, so it is not a routine")
    return Routine.from_yaml(data)


class Routine:
    """One routine in memory. Mirrors the YAML on disk one to one."""

    def __init__(self, name, description="", velocity_scaling=0.0,
                 acceleration_scaling=0.0, recorded_at=None, points=None, tool=None,
                 work_zeros=None, logic=None):
        self.name = name
        # The logic header (the HEADER_KEYS of barc_routine_logic: signals:,
        # variables:, ...), KEPT AS WRITTEN: a routine renamed or given its
        # tool here is written back with it, not stripped of what this node
        # does not edit.
        self.logic = dict(logic or {})
        # The work zeros the routine declares: space -> {x, y, z [m], roll,
        # pitch, yaw [deg]}, in base_link. Applied when it runs (WorkZero.msg).
        self.work_zeros = work_zeros or {}
        self.description = description
        # The tool it is for: a sheet's name, "" for none, None for a file
        # with no `tool:` key (tool_ref.py).
        self.tool = tool
        self.velocity_scaling = velocity_scaling
        self.acceleration_scaling = acceleration_scaling
        # None is "nobody said", which is a routine being taught right now; an
        # empty string is a file that carried no date, and that has to survive
        # as far as the summary instead of being backfilled with the moment the
        # file happened to be read, which would date every old routine to startup.
        self.recorded_at = (datetime.now().isoformat(timespec="seconds")
                            if recorded_at is None else recorded_at)
        self.points = points or []          # list of dicts
        self.mtime = 0.0                    # of the file it came from
        self.file = ""

    def to_yaml(self):
        """The routine as the dict written to its file. Called on every save."""
        data = {"name": self.name, "description": self.description}
        if self.tool is not None:
            data["tool"] = write_tool(self.tool)
        data.update({
            "velocity_scaling": float(self.velocity_scaling),
            "acceleration_scaling": float(self.acceleration_scaling),
            "recorded_at": self.recorded_at,
        })
        if self.work_zeros:
            data["work_zeros"] = self.work_zeros
        for key in HEADER_KEYS:
            if key in self.logic:
                data[key] = self.logic[key]
        data["points"] = self.points
        return data

    def has_logic(self):
        """Whether it declares signals or holds logic steps (barc_routine_logic)."""
        return uses_logic({**self.logic, "points": self.points})

    @staticmethod
    def from_yaml(d):
        """The routine a parsed YAML dict holds; ValueError if its work_zeros
        are wrong. Called on every file read and when a draft is resumed."""
        return Routine(
            name=d.get("name", ""),
            description=d.get("description", ""),
            velocity_scaling=float(d.get("velocity_scaling", 0.0) or 0.0),
            acceleration_scaling=float(d.get("acceleration_scaling", 0.0) or 0.0),
            recorded_at=d.get("recorded_at") or "",
            points=list(d.get("points", []) or []),
            tool=read_tool(d),
            work_zeros=_read_work_zeros(d.get("work_zeros")),
            logic={k: d[k] for k in HEADER_KEYS if k in d},
        )

    def index_of(self, point_name):
        """Index of a named move step. Action steps carry no name, so they are
        addressed by position and skipped here."""
        for i, p in enumerate(self.points):
            if isinstance(p, dict) and not p.get("action") and p.get("name") == point_name:
                return i
        return -1
