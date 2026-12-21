# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The routine file's entries <-> RoutineStep, WorkZero and RoutineSummary.

READS   -
WRITES  -
CALLS   _tool_problem (RoutineToolMixin)
"""

import math
from datetime import datetime

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Vector3

from barc_utils.rotations import rpy_to_quat
from barc_interfaces.msg import RoutineStep, RoutineSummary, Waypoint, WorkZero


def _time_from_iso(text):
    """The recorded_at a routine carries on disk -> builtin_interfaces/Time.

    Wall clock on purpose. recorded_at answers "when was this taught", which is
    a moment in the operator's day and has to keep that meaning across restarts
    of the simulation; stamped in sim time the whole library would date from the
    last few minutes, every time.

    Anything that is not a date becomes zero: absent, empty, or hand-written in
    a shape nobody agreed on. Zero is the honest answer there, nobody wrote it
    down. It is not logged: _watch_library rebuilds every summary every 2 s, so
    one bad date would cost a line per sweep for as long as the node runs.
    """
    if not text:
        return Time()
    try:
        # str(): a hand-written file that left the date unquoted reaches us as a
        # datetime PyYAML already parsed, not as the string this node writes.
        epoch = datetime.fromisoformat(str(text)).timestamp()
        sec = math.floor(epoch)
    except Exception:
        return Time()
    # sec is an int32 on the wire and rclpy assigns without checking: a year
    # typed as 2200 does not fail, it arrives at the subscriber as 1927. Zero
    # says "unknown", which is at least true.
    if not -2147483648 <= sec <= 2147483647:
        return Time()
    return Time(sec=sec, nanosec=int((epoch - sec) * 1e9))


class ConversionsMixin:
    """Converts YAML entries to messages and back."""

    # ------------------------------------------------------------------
    # Conversions
    # ------------------------------------------------------------------
    #  The YAML is written for people and the message for machines, so the two
    #  differ where that matters: angles are degrees on disk and radians on the
    #  wire, because nobody reasons in radians while typing a routine.
    MOTION_NAMES = {"PTP": RoutineStep.MOTION_PTP,
                    "LIN": RoutineStep.MOTION_LIN,
                    "CIRC": RoutineStep.MOTION_CIRC}
    COORD_NAMES = {"CARTESIAN": Waypoint.COORD_CARTESIAN,
                   "CYLINDRICAL": Waypoint.COORD_CYLINDRICAL,
                   "SPHERICAL": Waypoint.COORD_SPHERICAL}

    def _to_msg(self, d):
        """One YAML entry -> RoutineStep."""
        s = RoutineStep()
        if d.get("action"):
            s.kind = RoutineStep.KIND_TOOL
            s.action = str(d["action"])
            s.has_value = d.get("value") is not None
            s.value = float(d.get("value", 0.0) or 0.0)
            s.wait_for_completion = bool(d.get("wait", True))
            return s

        s.kind = RoutineStep.KIND_MOVE
        s.motion_type = self.MOTION_NAMES.get(str(d.get("motion", "PTP")).upper(),
                                              RoutineStep.MOTION_PTP)
        s.blend_radius = float(d.get("blend_radius", 0.0) or 0.0)
        s.blend_percent = float(d.get("blend_percent", 0.0) or 0.0)
        aux = d.get("aux_position")
        if aux:
            s.aux_position = Vector3(x=float(aux.get("x", 0.0)),
                                     y=float(aux.get("y", 0.0)),
                                     z=float(aux.get("z", 0.0)))

        w = s.point
        w.name = d.get("name", "")
        w.description = d.get("description", "")
        w.velocity_scaling = float(d.get("velocity_scaling", 0.0) or 0.0)
        w.acceleration_scaling = float(d.get("acceleration_scaling", 0.0) or 0.0)
        w.dwell_time = float(d.get("dwell_time", 0.0) or 0.0)

        joints = d.get("joint_positions")
        if joints:
            w.target_kind = Waypoint.TARGET_JOINTS
            w.joint_positions = [float(v) for v in joints]
            return s

        w.target_kind = Waypoint.TARGET_POSE
        w.work_frame = d.get("work_frame", "") or ""
        w.coordinates = self.COORD_NAMES.get(str(d.get("coordinates", "CARTESIAN")).upper(),
                                             Waypoint.COORD_CARTESIAN)
        pos = d.get("position")
        if pos is not None:
            w.has_position = True
            keys = (("x", "y", "z") if w.coordinates == Waypoint.COORD_CARTESIAN
                    else ("rho", "phi", "z") if w.coordinates == Waypoint.COORD_CYLINDRICAL
                    else ("r", "theta", "phi"))
            vals = [float(pos.get(k, 0.0)) for k in keys]
            # Angular components are degrees on disk.
            if w.coordinates == Waypoint.COORD_CYLINDRICAL:
                vals[1] = math.radians(vals[1])
            elif w.coordinates == Waypoint.COORD_SPHERICAL:
                vals[1] = math.radians(vals[1])
                vals[2] = math.radians(vals[2])
            w.position = Vector3(x=vals[0], y=vals[1], z=vals[2])
        rpy = d.get("orientation_rpy")
        if rpy is not None:
            w.has_orientation = True
            w.orientation_rpy = Vector3(
                x=math.radians(float(rpy.get("roll", 0.0))),
                y=math.radians(float(rpy.get("pitch", 0.0))),
                z=math.radians(float(rpy.get("yaw", 0.0))))
        return s

    @staticmethod
    def _zero_to_msg(space, z):
        """A work zero of the file (angles in degrees) -> WorkZero (radians as
        a quaternion). Called when a routine is loaded."""
        out = WorkZero()
        out.space = int(space)
        out.pose.position.x, out.pose.position.y, out.pose.position.z = (
            z["x"], z["y"], z["z"])
        qx, qy, qz, qw = rpy_to_quat(*(math.radians(z[k]) for k in ("roll", "pitch", "yaw")))
        (out.pose.orientation.x, out.pose.orientation.y,
         out.pose.orientation.z, out.pose.orientation.w) = qx, qy, qz, qw
        return out

    def _summary(self, routine):
        """A Routine -> RoutineSummary, with the tool problem it has now.
        Called for the catalogue and for the replies."""
        s = RoutineSummary()
        s.name = routine.name
        s.point_count = len(routine.points)
        s.velocity_scaling = float(routine.velocity_scaling)
        s.acceleration_scaling = float(routine.acceleration_scaling)
        s.description = routine.description
        s.recorded_at = _time_from_iso(routine.recorded_at)
        s.tool = routine.tool or ""
        s.tool_declared = routine.tool is not None
        s.tool_problem = self._tool_problem(routine)
        return s
