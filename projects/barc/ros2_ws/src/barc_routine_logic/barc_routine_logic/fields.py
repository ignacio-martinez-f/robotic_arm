# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Where a signal's value is inside its ROS 2 message.

A signal names a message type (`sensor_msgs/msg/LaserScan`) and a field path
(`ranges[0]`, `pose.position.z`). This module finds what type that field is,
reads it out of a message and writes it into a new one. It reads the message
classes' own description (`get_fields_and_field_types`), so any type installed
works, not a list of known ones.

Three message types are read or written WHOLE as a pose when a signal gives
no field: Pose and PoseStamped (position and roll/pitch/yaw) and JointState
(the six joints, by the model's joint names).
"""

import math
import re

from barc_routine_logic.expr import BOOL, NUM, POSE, STR, UNKNOWN

POSE_TYPES = ("geometry_msgs/msg/Pose", "geometry_msgs/msg/PoseStamped",
              "sensor_msgs/msg/JointState")

_NUMERIC = {"float", "double", "float32", "float64", "int8", "uint8", "int16",
            "uint16", "int32", "uint32", "int64", "uint64", "char", "long double"}

_SEGMENT = re.compile(r"([A-Za-z_][A-Za-z0-9_]*)((?:\[\d+\])*)$")


class FieldError(ValueError):
    """The type or the field does not work as a signal."""


def load_type(name):
    """The message class of `pkg/msg/Name`, or FieldError."""
    parts = (name or "").split("/")
    if len(parts) != 3 or parts[1] != "msg" or not all(parts):
        raise FieldError(f"'{name}' is not a message type (write it as pkg/msg/Name)")
    try:
        from rosidl_runtime_py.utilities import get_message
        return get_message(name)
    except (AttributeError, ModuleNotFoundError, ValueError):
        raise FieldError(f"the type '{name}' is not installed") from None


def parse_path(path):
    """'pose.position.z' / 'ranges[0]' -> [('pose', []), ('position', []),
    ('z', [])] / [('ranges', [0])]; FieldError if it does not read."""
    out = []
    for seg in (path or "").split("."):
        m = _SEGMENT.match(seg)
        if not m:
            raise FieldError(f"'{path}' is not a field path (names joined by '.', "
                             "items as [n])")
        out.append((m.group(1), [int(i) for i in re.findall(r"\[(\d+)\]", m.group(2))]))
    return out


def _strip_container(t):
    """'sequence<float, 10>' -> ('float', True); 'float[3]' -> ('float', True);
    'float' -> ('float', False)."""
    m = re.match(r"sequence<([^,>]+)(?:,\s*\d+)?>$", t)
    if m:
        return m.group(1).strip(), True
    m = re.match(r"(.+)\[\d*\]$", t)
    if m:
        return m.group(1).strip(), True
    return t, False


def _class_of(t):
    """The class of a nested message type as get_fields_and_field_types names
    it ('std_msgs/Header')."""
    pkg, _, name = t.partition("/")
    return load_type(f"{pkg}/msg/{name}")


def field_type(cls, path):
    """BOOL, NUM or STR: the type the field at `path` of `cls` gives a routine.
    FieldError if there is no such field or it is not a single value."""
    t = None
    for name, indices in parse_path(path):
        if cls is None:
            raise FieldError(f"'{path}': '{t}' has no fields")
        fields = cls.get_fields_and_field_types()
        if name not in fields:
            raise FieldError(f"{_type_name(cls)} has no field '{name}' (it has "
                             f"{', '.join(fields) or 'none'})")
        t = fields[name]
        for _ in indices:
            inner, is_container = _strip_container(t)
            if not is_container:
                raise FieldError(f"'{name}' is not a list, it takes no [n]")
            t = inner
        cls = _class_of(t) if "/" in t and not t.startswith(("sequence", "string")) else None
    base, is_container = _strip_container(t)
    if is_container:
        raise FieldError(f"'{path}' is a list: name one item, as '{path}[0]'")
    if base == "boolean":
        return BOOL
    if base in _NUMERIC:
        return NUM
    if base.startswith(("string", "wstring")):
        return STR
    if base in ("byte", "octet"):
        raise FieldError(f"'{path}' is a raw byte, not a value a routine reads")
    raise FieldError(f"'{path}' is a whole message ({base}): name one of its fields")


def _type_name(cls):
    mod = cls.__module__.split(".")[0]
    return f"{mod}/msg/{cls.__name__}"


def extract(msg, path):
    """The value at `path` of a received message, as a routine sees it
    (bool, float or str); UNKNOWN if an item is past the end of its list."""
    v = msg
    for name, indices in parse_path(path):
        v = getattr(v, name)
        for i in indices:
            if i >= len(v):
                return UNKNOWN
            v = v[i]
    if isinstance(v, bool):
        return v
    if isinstance(v, (int, float)):
        return float(v)
    if isinstance(v, bytes):
        return float(v[0]) if v else UNKNOWN
    return str(v)


def build(cls, path, value):
    """A new message of `cls` with `value` at `path` and the rest default."""
    msg = cls()
    obj = msg
    segs = parse_path(path)
    fields_cls = cls
    for n, (name, indices) in enumerate(segs):
        last = n == len(segs) - 1
        ftype = fields_cls.get_fields_and_field_types()[name]
        if not indices:
            if last:
                setattr(obj, name, _coerce(ftype, value))
            else:
                obj = getattr(obj, name)
                fields_cls = _class_of(ftype)
            continue
        # One item of a list: the list grows to hold it, with defaults before.
        seq = list(getattr(obj, name))
        inner, _ = _strip_container(ftype)
        i = indices[0]
        while len(seq) <= i:
            seq.append(_class_of(inner)() if "/" in inner else _coerce(inner, 0))
        if last:
            seq[i] = _coerce(inner, value)
            setattr(obj, name, seq)
        else:
            setattr(obj, name, seq)
            obj = getattr(obj, name)[i]
            fields_cls = _class_of(inner)
    return msg


def _coerce(ftype, value):
    base, _ = _strip_container(ftype)
    if base == "boolean":
        return bool(value)
    if base.startswith(("int", "uint")) or base in ("char", "long"):
        return int(round(value))
    if base in _NUMERIC:
        return float(value)
    return str(value)


# ----------------------------------------------------------------------------
# Whole poses
# ----------------------------------------------------------------------------
def quat_to_rpy_deg(x, y, z, w):
    """Roll, pitch, yaw [deg] of a quaternion (fixed axes X, Y, Z)."""
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    s = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(s)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def rpy_deg_to_quat(roll, pitch, yaw):
    r, p, y = (math.radians(a) / 2 for a in (roll, pitch, yaw))
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def empty_pose():
    return {k: None for k in ("x", "y", "z", "roll", "pitch", "yaw", "j1", "j2", "j3",
                              "j4", "j5", "j6", "stamp", "hit")}


def pose_of(msg, type_name, joint_names, stamp):
    """A received Pose / PoseStamped / JointState as a routine's pose; the
    fields the message does not carry are left unknown (None)."""
    p = empty_pose()
    p["stamp"] = stamp
    if type_name == "sensor_msgs/msg/JointState":
        by_name = dict(zip(msg.name, msg.position))
        for n, jn in enumerate(joint_names[:6]):
            if jn in by_name:
                p[f"j{n + 1}"] = float(by_name[jn])
        return p
    pose = msg.pose if type_name.endswith("PoseStamped") else msg
    p["x"], p["y"], p["z"] = (float(pose.position.x), float(pose.position.y),
                              float(pose.position.z))
    o = pose.orientation
    p["roll"], p["pitch"], p["yaw"] = quat_to_rpy_deg(o.x, o.y, o.z, o.w)
    return p


def pose_msg(cls, type_name, pose, joint_names, frame="base_link"):
    """A message of a pose type holding `pose` (a routine's pose dict)."""
    msg = cls()
    if type_name == "sensor_msgs/msg/JointState":
        names, pos = [], []
        for n, jn in enumerate(joint_names[:6]):
            v = pose.get(f"j{n + 1}")
            if v is not None:
                names.append(jn)
                pos.append(float(v))
        msg.name, msg.position = names, pos
        return msg
    target = msg.pose if type_name.endswith("PoseStamped") else msg
    if type_name.endswith("PoseStamped"):
        msg.header.frame_id = frame
    target.position.x = float(pose.get("x") or 0.0)
    target.position.y = float(pose.get("y") or 0.0)
    target.position.z = float(pose.get("z") or 0.0)
    q = rpy_deg_to_quat(*(float(pose.get(k) or 0.0) for k in ("roll", "pitch", "yaw")))
    (target.orientation.x, target.orientation.y, target.orientation.z,
     target.orientation.w) = q
    return msg


def value_type(type_name, field):
    """The routine type of a signal: POSE for a whole pose type with no field,
    else the field's (loading the message class). FieldError if neither."""
    if not field and type_name in POSE_TYPES:
        load_type(type_name)
        return POSE
    cls = load_type(type_name)
    path = field or ("data" if type_name.startswith("std_msgs/") else "")
    if not path:
        raise FieldError(f"'{type_name}' needs 'field': where the value is in the message")
    return field_type(cls, path)


def default_field(type_name, field):
    """The field path a signal reads or writes; '' for a whole pose."""
    if field:
        return field
    if type_name in POSE_TYPES:
        return ""
    return "data"
