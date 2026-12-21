# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A tool's 3D model: its URDF, read once and joined to the arm three ways.

A tool sheet may name a URDF (tool_schema, block `model`): the tool's own
links and joints, rooted at the face of the flange, +x out of it, and nothing
of the arm. It has no `tcp` link either: the TCP is the sheet's (mount), and
BARC hangs it from the flange itself.

That one file is used three times, and each use wants something different:

  THE PLANNER (move_group) needs the tool in its collision model. It cannot
  follow a jaw that moves: its model is a parameter read when it starts, and
  the only joint states it hears are the arm's. So it gets the tool FROZEN --
  every joint that moves turned into a fixed one, at the end of its travel
  that leaves the widest tool (the upper limit; a sheet's URDF is written so
  that upper is open). A planner that avoids the open gripper avoids the
  closed one too. The SRDF part says the tool's links never collide with each
  other or with the flange they are bolted to. planner_fragment() and
  planner_srdf() write both; barc_utils.fitted hands them to xacro.

  THE VIEW (RViz) needs the tool as it is at the moment, jaws where the servo has them.
  It gets the URDF with its joints intact (view_description), on a topic of
  its own, and tool_manager publishes the transforms of every joint from the
  outputs' values (transforms). The arm's own robot_state_publisher, the
  simulator's model and the real arm's are never touched: the tool is drawn
  beside the arm, not inside it.

  THE SIMULATOR (Gazebo) needs the tool in its physics, its moving joints
  driven through ros2_control. sim_fragment() is the tool with every moving
  joint free -- a mimic too, since Gazebo does not follow mimics: the driver
  commands each joint itself -- sim_control() its joints for the
  GazeboSimSystem, and sim_controllers() the controllers that drive and
  report them: tool_controller and tool_state_broadcaster (their positions,
  on its own topic, so /joint_states stays the arm's).

  tool_controller drives an EFFORT through a PID (a JointTrajectoryController
  with gains), not a position: gz_ros2_control turns a position command into
  a velocity one, which does not move these small prismatic joints.
  And an effort is what a servo is: it pushes towards where it is sent, as
  hard as it can and no harder, so a jaw closing on a part stops on it and
  squeezes it with a bounded force instead of going through it. sim_gains()
  is that servo, worked out from the mass the joint moves so that the loop
  is stable at the controller's rate; the effort limit of the joint in the
  URDF is its strength.

Meshes are written as absolute file:// paths: the model is read from the tool
library, not from a ROS package, and both move_group and RViz run on this
machine.

WHY ONE FILE
  It has one responsibility: one tool URDF, read and checked once (ToolModel
  parses the links, the joints and the tree a single time) and joined to the
  arm three ways, for the planner, the view and the simulator. The three
  joinings share those parsed joints and the helpers that move them, so
  splitting them would put the same state in several modules. Besides
  ToolModel the file holds only what its fingerprint, link-name and empty-view
  helpers need (model_id, arm_links, empty_view).

WHAT IT DOES NOT DO
  Talk to ROS, or write files. It takes a path and returns strings and
  numbers, so the tests can run it bare.
"""

import hashlib
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

from barc_utils.rotations import matrix_to_quat, matrix_to_rpy, rpy_to_matrix

# The joint that bolts the tool's root to the flange, in both models. A tool
# URDF may not use the name.
MOUNT_JOINT = "barc_tool_mount"
# The PID of each joint's effort in Gazebo, the simulated servo, is worked out
# from what the joint moves (sim_gains), not fixed: a fixed p of 2000 N/m and
# d of 10 N s/m on a 12.7 g jaw would put the loop's natural frequency at
# 400 rad/s, two radians per control period, above what the controller's rate
# allows, and the jaw would oscillate. The controller writes an effort once per period and
# Gazebo holds it until the next, so the loop is only stable well below the
# controller's rate. The gains place it there:
#   omega = SIM_OMEGA_T / SIM_CONTROL_PERIOD   the loop's natural frequency
#   p = m omega^2,  d = 2 SIM_ZETA m omega,  i = p omega / SIM_I_SLOWER
# m is the moving mass (prismatic) or the inertia about the axis (revolute)
# of the joint's child and everything hanging from it, from the URDF's
# <inertial>; a joint and its mimics take the smallest of theirs.
# SIM_CONTROL_PERIOD is the controller manager's: update_rate 200 in
# barc_gazebo/config/controllers.yaml -- change both together.
#
# A loop that slow is a soft spring: p alone squeezes a part with p times how
# far the jaw is short of where it was sent, 0.16 N for 2 mm, too little to
# hold a part in the gripper. The integral is the squeeze: while a
# part holds the jaw back it pushes harder and harder, as a servo does, up to
# SIM_SQUEEZE (the integral's clamp, in the effort's units), never more than
# the joint's effort limit. Five times slower than the loop, so a jaw moving
# freely, which follows its point closely, is not disturbed by it.
SIM_CONTROL_PERIOD = 0.005   # [s]
SIM_OMEGA_T = 0.5            # omega times the period: 0.5 is a quarter of the limit
SIM_ZETA = 1.0               # critically damped: arrives without overshoot
SIM_I_SLOWER = 5.0           # the integral's corner, this many times under omega
SIM_SQUEEZE = {"prismatic": 2.0, "revolute": 0.1, "continuous": 0.1}   # [N] or [N m]
# Where Gazebo's servo is sent is kept this fraction of the joint's travel
# inside its limits (sim_target): sent onto a limit, the jaw rests against the
# stop, its error never reaches zero and the integral keeps pushing into it.
SIM_LIMIT_MARGIN = 0.01
# Floors for a link with no <inertial>, or a tiny one, so the gains are never
# zero: [kg] and [kg m^2].
SIM_MIN_MASS = 0.005
SIM_MIN_INERTIA = 1e-6
# The friction of the parts that move (a gripper's pads) in Gazebo: a printed
# face on a printed part, high enough to hold one by squeezing it.
SIM_FRICTION = 1.5
JOINT_TYPES = ("fixed", "prismatic", "revolute", "continuous")
MOVING = ("prismatic", "revolute", "continuous")


class ModelError(Exception):
    """A tool URDF that cannot be used, with the reason in the message."""


def _vec(text, default=(0.0, 0.0, 0.0)):
    """Three finite numbers out of an attribute; `default` when it is missing."""
    if text is None:
        return list(default)
    try:
        v = [float(x) for x in text.split()]
    except ValueError:
        raise ModelError(f"'{text}' is not three numbers") from None
    if len(v) != 3 or not all(math.isfinite(x) for x in v):
        raise ModelError(f"'{text}' is not three numbers")
    return v


def _origin(el):
    o = el.find("origin")
    if o is None:
        return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    return _vec(o.get("xyz")), _vec(o.get("rpy"))


def _frame(xyz, rpy):
    m = np.eye(4)
    m[:3, :3] = rpy_to_matrix(*rpy)
    m[:3, 3] = xyz
    return m


def _axis_angle(axis, angle):
    """Rotation matrix of `angle` [rad] about `axis` (normalised here)."""
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    x, y, z = a
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def _fmt(v):
    return " ".join(f"{x:.6g}" for x in v)


class Joint:
    """One joint of the tool URDF, checked on construction; ModelError if unusable."""

    def __init__(self, el):
        self.name = el.get("name")
        self.type = el.get("type")
        if not self.name:
            raise ModelError("a joint has no name")
        if self.type not in JOINT_TYPES:
            raise ModelError(f"joint '{self.name}' is of type '{self.type}'; a tool's "
                             f"joints are {', '.join(JOINT_TYPES)}")
        p, c = el.find("parent"), el.find("child")
        self.parent = p.get("link") if p is not None else None
        self.child = c.get("link") if c is not None else None
        if not self.parent or not self.child:
            raise ModelError(f"joint '{self.name}' needs a parent and a child link")
        self.xyz, self.rpy = _origin(el)
        ax = el.find("axis")
        self.axis = _vec(ax.get("xyz") if ax is not None else None, (1.0, 0.0, 0.0))
        if self.type in MOVING and np.linalg.norm(self.axis) < 1e-9:
            raise ModelError(f"joint '{self.name}' has an axis of length zero")
        lim = el.find("limit")
        self.lower = self.upper = 0.0
        self.effort = self.velocity = 0.0
        if self.type in ("prismatic", "revolute"):
            if lim is None:
                raise ModelError(f"joint '{self.name}' needs a <limit>")
            try:
                self.lower = float(lim.get("lower", "0"))
                self.upper = float(lim.get("upper", "0"))
                self.effort = float(lim.get("effort", "0"))
                self.velocity = float(lim.get("velocity", "0"))
            except ValueError:
                raise ModelError(f"joint '{self.name}': its limits are not numbers") from None
            if self.lower > self.upper:
                raise ModelError(f"joint '{self.name}': lower limit above the upper")
        mimic = el.find("mimic")
        self.mimic = None
        if mimic is not None:
            try:
                self.mimic = (mimic.get("joint"), float(mimic.get("multiplier", "1")),
                              float(mimic.get("offset", "0")))
            except ValueError:
                raise ModelError(f"joint '{self.name}': its mimic is not numbers") from None

    def clamp(self, q):
        if self.type in ("prismatic", "revolute"):
            return min(max(q, self.lower), self.upper)
        return q

    def local(self, q):
        """parent -> child at position q, as a 4x4."""
        m = _frame(self.xyz, self.rpy)
        if self.type == "prismatic":
            move = np.eye(4)
            a = np.asarray(self.axis) / np.linalg.norm(self.axis)
            move[:3, 3] = a * q
            m = m @ move
        elif self.type in ("revolute", "continuous"):
            move = np.eye(4)
            move[:3, :3] = _axis_angle(self.axis, q)
            m = m @ move
        return m


class ToolModel:
    """One tool URDF, checked, ready to be joined to the arm."""

    def __init__(self, path, arm_links=()):
        """Read and check the URDF at `path`; `arm_links` are names it may not use.

        Meshes are rewritten to absolute file:// paths. Raises ModelError with
        the reason when the file cannot be used.
        """
        self.path = os.path.abspath(path)
        self.folder = os.path.dirname(self.path)
        try:
            tree = ET.parse(self.path)
        except FileNotFoundError:
            raise ModelError(f"no file {self.path}") from None
        except (OSError, ET.ParseError) as exc:
            raise ModelError(f"cannot read {self.path}: {exc}") from None
        robot = tree.getroot()
        if robot.tag != "robot":
            raise ModelError("the file is not a URDF: its root is not <robot>")
        self.name = robot.get("name") or "tool"
        self.links = {}
        for el in robot.findall("link"):
            name = el.get("name")
            if not name:
                raise ModelError("a link has no name")
            if name in self.links:
                raise ModelError(f"two links are called '{name}'")
            self.links[name] = el
        if not self.links:
            raise ModelError("the URDF has no links")
        self.joints = {}
        for el in robot.findall("joint"):
            j = Joint(el)
            if j.name in self.joints:
                raise ModelError(f"two joints are called '{j.name}'")
            self.joints[j.name] = j
        self.materials = robot.findall("material")
        self._check(arm_links)
        for el in self.links.values():
            self._meshes(el)

    # -- checks ---------------------------------------------------------
    def _check(self, arm_links):
        """Names free of the arm's, one tree with one root, mimics that resolve."""
        taken = set(arm_links) | {"tcp", "world"}
        for name in self.links:
            if name in taken:
                raise ModelError(f"the link '{name}' is one of the arm's: rename it, e.g. "
                                 f"with the tool's name in front")
        if MOUNT_JOINT in self.joints:
            raise ModelError(f"the joint name '{MOUNT_JOINT}' is BARC's")
        children = {}
        for j in self.joints.values():
            for link in (j.parent, j.child):
                if link not in self.links:
                    raise ModelError(f"joint '{j.name}' names a link '{link}' there is not")
            if j.child in children:
                raise ModelError(f"the link '{j.child}' hangs from two joints")
            children[j.child] = j
        roots = [n for n in self.links if n not in children]
        if len(roots) != 1:
            raise ModelError("the links must make one tree with one root; roots: "
                             + ", ".join(roots))
        self.root = roots[0]
        # Every link reached from the root, parents before children.
        self.order = []
        frontier = [self.root]
        while frontier:
            link = frontier.pop(0)
            for j in self.joints.values():
                if j.parent == link:
                    self.order.append(j)
                    frontier.append(j.child)
        if len(self.order) != len(self.joints):
            raise ModelError("some joints are not on the tree from the root")
        for j in self.joints.values():
            if j.mimic is None:
                continue
            master = self.joints.get(j.mimic[0])
            if master is None:
                raise ModelError(f"joint '{j.name}' mimics '{j.mimic[0]}', which is not there")
            if master.mimic is not None or master.type not in MOVING:
                raise ModelError(f"joint '{j.name}' mimics '{master.name}', which does not "
                                 "move on its own")

    def _meshes(self, link_el):
        """Point each mesh of the link at an existing file, as an absolute file:// path."""
        for mesh in link_el.iter("mesh"):
            fn = mesh.get("filename") or ""
            if fn.startswith("package://"):
                raise ModelError(f"mesh '{fn}': a tool's meshes are files beside its URDF, "
                                 "not in a ROS package")
            path = fn[len("file://"):] if fn.startswith("file://") else fn
            if not os.path.isabs(path):
                path = os.path.join(self.folder, path)
            path = os.path.normpath(path)
            if not os.path.isfile(path):
                raise ModelError(f"mesh '{fn}' is not there ({path})")
            mesh.set("filename", "file://" + path)

    # -- the joints ------------------------------------------------------
    def movable(self):
        """Joints that move on their own: the ones a sheet's output can drive."""
        return [j.name for j in self.order if j.type in MOVING and j.mimic is None]

    def positions(self, given=None, frozen=False):
        """Every moving joint's position: given ones (clamped), mimics followed.

        frozen: the planner's tool, every free joint at its upper limit.
        Without a value, a joint is at 0 inside its limits.
        """
        given = given or {}
        q = {}
        for j in self.order:
            if j.type not in MOVING or j.mimic is not None:
                continue
            if frozen:
                q[j.name] = j.upper if j.type in ("prismatic", "revolute") else 0.0
            else:
                q[j.name] = j.clamp(float(given.get(j.name, 0.0)))
        for j in self.order:
            if j.mimic is not None:
                master, mult, off = j.mimic
                q[j.name] = j.clamp(mult * q[master] + off)
        return q

    def transforms(self, parent_link, given=None, xyz=(0, 0, 0), rpy=(0, 0, 0)):
        """(parent, child, xyz, quat xyzw) of the mount and of every joint, for TF."""
        q = self.positions(given)
        out = [(parent_link, self.root, list(xyz), list(_quat(rpy_to_matrix(*rpy))))]
        for j in self.order:
            m = j.local(q.get(j.name, 0.0))
            out.append((j.parent, j.child, [float(v) for v in m[:3, 3]],
                        list(_quat(m[:3, :3]))))
        return out

    # -- the two models ------------------------------------------------
    def _links_xml(self):
        return [ET.tostring(el, encoding="unicode").strip() for el in self.links.values()]

    def _mount_xml(self, parent_link, xyz, rpy):
        return (f'<joint name="{MOUNT_JOINT}" type="fixed">'
                f'<parent link="{parent_link}"/><child link="{self.root}"/>'
                f'<origin xyz="{_fmt(xyz)}" rpy="{_fmt(rpy)}"/></joint>')

    def planner_fragment(self, parent_link, xyz=(0, 0, 0), rpy=(0, 0, 0)):
        """The frozen tool, a <robot> whose children xacro includes into the arm."""
        q = self.positions(frozen=True)
        parts = [ET.tostring(m, encoding="unicode").strip() for m in self.materials]
        parts += self._links_xml()
        parts.append(self._mount_xml(parent_link, xyz, rpy))
        for j in self.order:
            m = j.local(q.get(j.name, 0.0))
            parts.append(f'<joint name="{j.name}" type="fixed">'
                         f'<parent link="{j.parent}"/><child link="{j.child}"/>'
                         f'<origin xyz="{_fmt(m[:3, 3])}" '
                         f'rpy="{_fmt(_rpy(m[:3, :3]))}"/></joint>')
        return _robot(self.name, parts)

    def planner_srdf(self, parent_link):
        """The pairs never to check: the tool with itself and with the flange."""
        names = list(self.links)
        pairs = [(a, parent_link) for a in names]
        pairs += [(a, b) for i, a in enumerate(names) for b in names[i + 1:]]
        parts = [f'<disable_collisions link1="{a}" link2="{b}" reason="Adjacent"/>'
                 for a, b in pairs]
        return _robot(self.name, parts)

    def view_description(self, parent_link, xyz=(0, 0, 0), rpy=(0, 0, 0)):
        """The tool as it moves, hung from a bare flange link, for RViz."""
        parts = [ET.tostring(m, encoding="unicode").strip() for m in self.materials]
        parts.append(f'<link name="{parent_link}"/>')
        parts += self._links_xml()
        parts.append(self._mount_xml(parent_link, xyz, rpy))
        for j in self.order:
            parts.append(self._joint_xml(j))
        return _robot(self.name, parts)

    # -- the simulator ---------------------------------------------------
    def sim_target(self, name, q):
        """Where Gazebo's servo of joint `name` is sent for position q: q,
        kept SIM_LIMIT_MARGIN of its travel inside its limits."""
        j = self.joints[name]
        if j.type not in ("prismatic", "revolute") or j.upper <= j.lower:
            return q
        m = SIM_LIMIT_MARGIN * (j.upper - j.lower)
        return min(max(q, j.lower + m), j.upper - m)

    def sim_joints(self):
        """Every joint that moves, mimics included: what tool_controller commands."""
        return [j.name for j in self.order if j.type in MOVING]

    def sim_fragment(self, parent_link, xyz=(0, 0, 0), rpy=(0, 0, 0)):
        """The tool for Gazebo: links, the mount, and every moving joint free."""
        parts = [ET.tostring(m, encoding="unicode").strip() for m in self.materials]
        parts += self._links_xml()
        parts.append(self._mount_xml(parent_link, xyz, rpy))
        for j in self.order:
            parts.append(self._joint_xml(j, sim=True))
        for j in self.order:
            if j.type in MOVING:
                parts.append(f'<gazebo reference="{j.child}"><mu1>{SIM_FRICTION:g}</mu1>'
                             f'<mu2>{SIM_FRICTION:g}</mu2></gazebo>')
        return _robot(self.name, parts)

    def sim_control(self):
        """The tool's joints for the ros2_control system: an effort command each."""
        parts = []
        for j in self.order:
            if j.type not in MOVING:
                continue
            parts.append(f'<joint name="{j.name}"><command_interface name="effort"/>'
                         f'<state_interface name="position"/>'
                         f'<state_interface name="velocity"/></joint>')
        return _robot(self.name, parts)

    def _inertial(self, link):
        """(mass, com xyz, 3x3 inertia at the com in the link's frame) of a link."""
        el = self.links[link].find("inertial")
        if el is None:
            return 0.0, np.zeros(3), np.zeros((3, 3))
        xyz, rpy = _origin(el)
        m_el, i_el = el.find("mass"), el.find("inertia")
        try:
            mass = float(m_el.get("value", "0")) if m_el is not None else 0.0
            k = {n: float(i_el.get(n, "0")) if i_el is not None else 0.0
                 for n in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
        except ValueError:
            raise ModelError(f"link '{link}': its <inertial> is not numbers") from None
        tensor = np.array([[k["ixx"], k["ixy"], k["ixz"]],
                           [k["ixy"], k["iyy"], k["iyz"]],
                           [k["ixz"], k["iyz"], k["izz"]]])
        r = rpy_to_matrix(*rpy)
        return mass, np.asarray(xyz, dtype=float), r @ tensor @ r.T

    def moving_inertia(self, name):
        """What joint `name` moves, from the URDF's <inertial>: the mass [kg] of
        its child and everything hanging from it (prismatic), or their inertia
        about its axis [kg m^2] (revolute, continuous), with the joints below
        at 0. Floored at SIM_MIN_MASS / SIM_MIN_INERTIA."""
        j = self.joints[name]
        a = np.asarray(j.axis, dtype=float)
        a = a / np.linalg.norm(a)
        frames = {j.child: np.eye(4)}          # each link in the child's frame
        total = 0.0
        stack = [j.child]
        while stack:
            link = stack.pop()
            mass, com, tensor = self._inertial(link)
            f = frames[link]
            if j.type == "prismatic":
                total += mass
            else:
                r = f[:3, :3]
                c = f[:3, :3] @ com + f[:3, 3]
                total += float(a @ (r @ tensor @ r.T) @ a) + mass * float(c @ c - (a @ c) ** 2)
            for k in self.order:
                if k.parent == link:
                    frames[k.child] = f @ k.local(0.0)
                    stack.append(k.child)
        floor = SIM_MIN_MASS if j.type == "prismatic" else SIM_MIN_INERTIA
        return max(total, floor)

    def sim_gains(self, name):
        """The simulated servo's PID for joint `name`: {p, i, d, i_clamp} (see
        SIM_OMEGA_T and SIM_SQUEEZE).

        A joint and the ones that mimic it (of the same type) share their
        gains, worked out from the LIGHTEST of them: the two jaws of a gripper
        then squeeze alike and hold a part centred, where gains of their own
        would let the stiffer jaw push it towards the other. The lightest sets
        them because the damping is the term that runs out of room first
        (d T / m under about 2): gains from a heavier jaw put a lighter one
        near that limit, and it would oscillate. The heavier ones are only a
        little less damped."""
        j = self.joints[name]
        master = j.mimic[0] if j.mimic is not None else name
        group = [k.name for k in self.order
                 if k.type == j.type and (k.name == master
                                          or (k.mimic is not None and k.mimic[0] == master))]
        m = min(self.moving_inertia(n) for n in group)
        omega = SIM_OMEGA_T / SIM_CONTROL_PERIOD
        p = m * omega * omega
        squeeze = SIM_SQUEEZE[j.type]
        if j.effort > 0.0:
            squeeze = min(squeeze, j.effort)
        return {"p": p, "i": p * omega / SIM_I_SLOWER, "d": 2.0 * SIM_ZETA * m * omega,
                "i_clamp": squeeze}

    def sim_controllers(self):
        """The controllers' parameters file, for gz_ros2_control."""
        names = self.sim_joints()
        joints = ", ".join(names)
        # Floats written as floats: the controller refuses a gain read as an integer.
        gains = ""
        for n in names:
            g = {k: float(f"{v:.6g}") for k, v in self.sim_gains(n).items()}
            # legacy: the clamp bounds the integral term itself, in effort units.
            gains += (f"      {n}: {{p: {g['p']!r}, i: {g['i']!r}, d: {g['d']!r}, "
                      f"i_clamp_max: {g['i_clamp']!r}, i_clamp_min: {-g['i_clamp']!r}, "
                      "antiwindup_strategy: legacy}\n")
        return (f"# The tool's controllers in Gazebo, written by tool_manager for "
                f"'{self.name}'.\n"
                "controller_manager:\n  ros__parameters:\n"
                "    tool_controller:\n"
                "      type: joint_trajectory_controller/JointTrajectoryController\n"
                "    tool_state_broadcaster:\n"
                "      type: joint_state_broadcaster/JointStateBroadcaster\n"
                f"tool_controller:\n  ros__parameters:\n    joints: [{joints}]\n"
                "    command_interfaces: [effort]\n"
                "    state_interfaces: [position, velocity]\n"
                "    allow_partial_joints_goal: false\n"
                "    open_loop_control: false\n"
                "    gains:\n" + gains +
                f"tool_state_broadcaster:\n  ros__parameters:\n    joints: [{joints}]\n"
                "    interfaces: [position, velocity]\n"
                "    use_local_topics: true\n")

    def _joint_xml(self, j, sim=False):
        """The joint as URDF text: for the view, or for the simulator (sim=True)."""
        el = ET.Element("joint", name=j.name, type=j.type)
        ET.SubElement(el, "parent", link=j.parent)
        ET.SubElement(el, "child", link=j.child)
        ET.SubElement(el, "origin", xyz=_fmt(j.xyz), rpy=_fmt(j.rpy))
        if j.type in MOVING:
            ET.SubElement(el, "axis", xyz=_fmt(j.axis))
        if j.type in ("prismatic", "revolute"):
            # The view needs no effort or speed; the simulator's physics does:
            # the effort is how hard the joint can push (a jaw on a part).
            ET.SubElement(el, "limit", lower=f"{j.lower:.6g}", upper=f"{j.upper:.6g}",
                          effort=f"{j.effort:.6g}" if sim else "0",
                          velocity=f"{j.velocity:.6g}" if sim else "0")
        if not sim and j.mimic is not None:
            ET.SubElement(el, "mimic", joint=j.mimic[0], multiplier=f"{j.mimic[1]:.6g}",
                          offset=f"{j.mimic[2]:.6g}")
        return ET.tostring(el, encoding="unicode")


def _quat(m):
    return [float(v) for v in matrix_to_quat(m)]


def _rpy(m):
    # The URDF convention, R = Rz Ry Rx, as barc_utils.rotations has it.
    return [float(v) for v in matrix_to_rpy(m)]


def _robot(name, parts):
    return f'<?xml version="1.0"?>\n<robot name="{name}">\n  ' + "\n  ".join(parts) + "\n</robot>\n"


EMPTY_VIEW = '<?xml version="1.0"?>\n<robot name="no_tool">\n  <link name="{flange}"/>\n</robot>\n'


def empty_view(parent_link):
    """What the view draws with no model: the flange alone, which has nothing to draw."""
    return EMPTY_VIEW.format(flange=parent_link)


def model_id(*texts):
    """A short fingerprint of what the planner was given: equal texts, equal ids."""
    h = hashlib.sha1()
    for t in texts:
        h.update((t or "").encode("utf-8"))
        h.update(b"\0")
    return h.hexdigest()[:12]


def arm_links(urdf_text):
    """The link names of the arm's URDF, which a tool's may not repeat."""
    try:
        return {el.get("name") for el in ET.fromstring(urdf_text).findall("link")}
    except ET.ParseError:
        return set()
