# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What a world file says about its objects: the part reset_world reads.

A world is put back by removing what is in the simulator and creating again
what the file has (stack_sim.reset_world). This module is the file's half:
which objects there are, where each one goes, whether it can move, and how to
create it again. It reads the file only; Gazebo is asked nothing here, so it
is tested without a simulator.

WHAT COUNTS AS AN OBJECT
  Every top-level <model> and every top-level <include> of the <world>. A
  model nested inside another is part of it and comes back with it. The arm
  is never in the file (it is spawned), and a model called like it is left
  out so nothing here can ever touch it.

WHERE EACH ONE GOES
  Its <pose>, in the world frame, following `relative_to` through the frames
  of the world: <frame>s (whose pose is relative to `attached_to` when no
  `relative_to` is given, as SDF 1.7+ says) and the other top-level models
  and includes. A frame inside a model ("table::top") is not followed: that
  object is reported and left out, rather than put somewhere else. Poses in
  degrees (`degrees="true"`) and as quaternions
  (`rotation_format="quat_xyzw"`, seven numbers) are read too. An <include>
  with no pose takes the pose of the model in its own file.

WHAT CAN MOVE
  A model with <static>true</static>, or an include that says so or whose
  model file says so, is static: it is not removed, only put back in place
  (Gazebo's window can drag even a static model).

HOW IT IS CREATED AGAIN
  A <model> written in the world: its own XML, without its top-level pose
  (the pose goes beside it, already in the world frame, because a
  `relative_to` naming a frame of the world means nothing in a file of its
  own) and with every relative <uri> inside it made absolute from the world's
  folder, where Gazebo would have looked for it. An <include>: the file it
  names, found the way Gazebo finds it: model://NAME in the resource folders
  (barc_utils.paths.gz_resource_dirs), a relative path from the world's
  folder and then from those folders, file:// and absolute paths as they
  are. A folder is a model folder: model.config names its SDF, else
  model.sdf. An http(s) URI (Gazebo Fuel) is handed to Gazebo as it is.

WHAT IT REPORTS
  `missing`: includes whose file is not found (Gazebo does not load such a
  world; link_manager refuses to open it, naming them). `problems`:
  (object, why) for those that cannot be placed (a frame not followed, a
  cycle, a bad pose): they are left out, the rest are put back.
"""

import copy
import math
import os
import re
import xml.etree.ElementTree as ET

ARM = "arm"   # the name sim_arm.py spawns the arm with

IDENTITY = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))


class WorldObject:
    """One top-level object of a world file."""

    def __init__(self, name, static, pose, sdf="", sdf_filename=""):
        self.name = name            # '' only for an unnamed include from Fuel
        self.static = static
        self.pose = pose            # ((x, y, z), (qx, qy, qz, qw)) in the world
        self.sdf = sdf              # a <model> written in the world: its XML
        self.sdf_filename = sdf_filename   # an <include>: its file or URI

    def __repr__(self):
        return f"WorldObject({self.name!r}, static={self.static}, pose={self.pose})"


class World:
    """name, objects, missing (include URIs not found), problems ((object, why))."""

    def __init__(self, name):
        self.name = name
        self.objects = []
        self.missing = []
        self.problems = []


# ----------------------------------------------------------------------
# Reading
# ----------------------------------------------------------------------
def _parse(path):
    """The root element of an SDF file, comments out first.

    Gazebo's own parser lets a "--" stand inside a comment, which strict XML
    does not, and the shipped worlds' notes have them.
    """
    with open(path, encoding="utf-8") as fh:
        text = re.sub(r"<!--.*?-->", "", fh.read(), flags=re.S)
    text = re.sub(r"^\s*<\?xml.*?\?>", "", text, flags=re.S)
    return ET.fromstring(text)


def _is_true(el):
    """True for an element whose text is true or 1."""
    return el is not None and (el.text or "").strip().lower() in ("true", "1")


def read_world(path, resource_dirs=()):
    """World read from `path`. Raises OSError, ET.ParseError or ValueError
    only when the file itself cannot be read or has no <world>."""
    root = _parse(path)
    world_el = root.find("world")
    if world_el is None:
        raise ValueError("no <world>")
    version = root.get("version", "1.6")
    folder = os.path.dirname(os.path.abspath(path))
    world = World(world_el.get("name", "default"))

    # name -> (pose element or None, default relative_to, fallback pose)
    frames = {}
    entries = []      # (name, static, kind, element, spawn) in file order
    for el in world_el:
        if el.tag == "frame" and el.get("name"):
            frames[el.get("name")] = (el.find("pose"), el.get("attached_to") or "", IDENTITY)
        elif el.tag == "model":
            name = el.get("name") or ""
            frames[name] = (el.find("pose"), "", IDENTITY)
            entries.append((name, _is_true(el.find("static")), el,
                            {"sdf": _model_sdf(el, version, folder)}))
        elif el.tag == "include":
            uri = (el.findtext("uri") or "").strip()
            target, model = _find_include(uri, folder, resource_dirs)
            if target is None:
                world.missing.append(uri)
                continue
            name = (el.findtext("name") or "").strip()
            static = _is_true(el.find("static"))
            fallback = IDENTITY
            if model is not None:
                name = name or model.get("name", "")
                static = static or _is_true(model.find("static"))
                if model.find("pose") is not None:
                    try:
                        fallback = parse_pose(model.find("pose"))[0]
                    except ValueError as exc:
                        world.problems.append((name, str(exc)))
            if name:
                frames[name] = (el.find("pose"), "", fallback)
            entries.append((name, static, el, {"sdf_filename": target}))

    cache = {}
    for name, static, el, spawn in entries:
        if name == ARM:
            continue
        if name:
            try:
                pose = _world_pose(name, frames, cache, ())
            except ValueError as exc:
                world.problems.append((name, str(exc)))
                continue
        else:
            # An unnamed include (from Fuel) or an unnamed model: nothing can
            # name it as a frame. A problem is reported under its file, or
            # under "unnamed model".
            try:
                pose = _resolve_el(el.find("pose"), "", IDENTITY, frames, cache, ())
            except ValueError as exc:
                world.problems.append((spawn.get("sdf_filename", "unnamed model"),
                                       str(exc)))
                continue
        world.objects.append(WorldObject(name, static, pose, **spawn))
    return world


def _world_pose(name, frames, cache, stack):
    """Pose of the frame or model `name` in the world frame, following
    relative_to; cached. ValueError for a cycle, an inner frame or an unknown
    name.
    """
    if name == "world" or name == "":
        return IDENTITY
    if name in cache:
        return cache[name]
    if name in stack:
        raise ValueError("poses relative to each other in a cycle: "
                         + " -> ".join(stack + (name,)))
    if name not in frames:
        if "::" in name:
            raise ValueError(f"pose relative to {name}: frames inside a model "
                             "are not followed")
        raise ValueError(f"pose relative to {name}, which is not in the world")
    pose_el, default_rel, fallback = frames[name]
    pose = _resolve_el(pose_el, default_rel, fallback, frames, cache, stack + (name,))
    cache[name] = pose
    return pose


def _resolve_el(pose_el, default_rel, fallback, frames, cache, stack):
    """Pose in the world frame of a <pose> element: its own relative_to, else
    `default_rel`; `fallback` when there is no element.
    """
    if pose_el is None:
        local, rel = fallback, default_rel
    else:
        local, rel = parse_pose(pose_el)
        rel = rel or default_rel
    if not rel or rel == "world":
        return local
    return compose(_world_pose(rel, frames, cache, stack), local)


# ----------------------------------------------------------------------
# Poses
# ----------------------------------------------------------------------
def parse_pose(el):
    """((x, y, z), (qx, qy, qz, qw)), relative_to of a <pose> element."""
    try:
        vals = [float(v) for v in (el.text or "").split()]
    except ValueError:
        raise ValueError(f"pose '{(el.text or '').strip()}' is not numbers")
    fmt = (el.get("rotation_format") or "euler_rpy").strip()
    if fmt == "quat_xyzw":
        if len(vals) != 7:
            raise ValueError("a quat_xyzw pose needs 7 numbers")
        q = vals[3:7]
        norm = math.sqrt(sum(c * c for c in q)) or 1.0
        rot = tuple(c / norm for c in q)
    elif fmt == "euler_rpy":
        if len(vals) not in (0, 6):
            raise ValueError(f"a pose needs 6 numbers, not {len(vals)}")
        vals = vals or [0.0] * 6
        rpy = vals[3:6]
        if _is_true_attr(el.get("degrees")):
            rpy = [math.radians(a) for a in rpy]
        rot = quat_from_rpy(*rpy)
    else:
        raise ValueError(f"rotation_format {fmt} is not known")
    if not vals:
        vals = [0.0, 0.0, 0.0]
    return (tuple(vals[:3]), rot), (el.get("relative_to") or "").strip()


def _is_true_attr(value):
    """True for an attribute value of true or 1."""
    return (value or "").strip().lower() in ("true", "1")


def quat_from_rpy(roll, pitch, yaw):
    """Quaternion (x, y, z, w) of roll, pitch, yaw [rad]."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def _qmul(a, b):
    """Product of two quaternions (x, y, z, w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def _rotate(q, v):
    """The vector v rotated by the quaternion q."""
    x, y, z, _w = _qmul(_qmul(q, (v[0], v[1], v[2], 0.0)), (-q[0], -q[1], -q[2], q[3]))
    return (x, y, z)


def compose(parent, child):
    """The child's pose, given in the parent's frame, in the parent's parent."""
    (pp, pq), (cp, cq) = parent, child
    r = _rotate(pq, cp)
    return ((pp[0] + r[0], pp[1] + r[1], pp[2] + r[2]), _qmul(pq, cq))


# ----------------------------------------------------------------------
# Creating it again
# ----------------------------------------------------------------------
def _model_sdf(el, version, folder):
    """The <sdf> text that creates a world-written model again: no top-level
    pose, relative uris made absolute from `folder`.
    """
    model = copy.deepcopy(el)
    for pose in model.findall("pose"):
        model.remove(pose)
    for uri in model.iter("uri"):
        text = (uri.text or "").strip()
        if text and "://" not in text and not os.path.isabs(text):
            uri.text = os.path.normpath(os.path.join(folder, text))
    return f'<sdf version="{version}">{ET.tostring(model, encoding="unicode")}</sdf>'


def _find_include(uri, folder, resource_dirs):
    """(what to give Gazebo, the <model> element read or None).

    (None, None) when the file is not found; an http(s) URI comes back as it
    is, unread.
    """
    if not uri:
        return None, None
    if uri.startswith(("http://", "https://")):
        return uri, None
    if uri.startswith("file://"):
        uri = uri[len("file://"):]
    if uri.startswith("model://"):
        rest = uri[len("model://"):]
        candidates = [os.path.join(d, rest) for d in resource_dirs]
    elif os.path.isabs(uri):
        candidates = [uri]
    else:
        candidates = [os.path.join(folder, uri)] + [os.path.join(d, uri) for d in resource_dirs]
    for cand in candidates:
        found = model_file(cand)
        if found:
            try:
                model = _parse(found).find("model")
            except (OSError, ET.ParseError):
                model = None
            return os.path.abspath(found), model
    return None, None


def model_file(path):
    """The SDF file of `path`: itself if a file, else the model folder's."""
    if os.path.isfile(path):
        return path
    if not os.path.isdir(path):
        return ""
    config = os.path.join(path, "model.config")
    if os.path.isfile(config):
        try:
            for sdf in _parse(config).iter("sdf"):
                name = (sdf.text or "").strip()
                if name and os.path.isfile(os.path.join(path, name)):
                    return os.path.join(path, name)
        except (OSError, ET.ParseError):
            pass
    default = os.path.join(path, "model.sdf")
    return default if os.path.isfile(default) else ""
