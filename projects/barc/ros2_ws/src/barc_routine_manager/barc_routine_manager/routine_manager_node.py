# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The routine library. It stores, it serves, it never moves the arm.

routine_manager has no idea whether anything is running. That is deliberate:
motion_controller loads a routine into memory before playing it, so editing one
mid-playback changes the NEXT run instead of corrupting the one in progress, and
"who moved the arm" still has a single answer.

WHY ONE FILE PER ROUTINE
  A routine is a unit an operator thinks about, copies and throws away. One file
  each makes those operations ordinary file operations, keeps a corrupted write
  from taking the whole library with it, and leaves every routine readable and
  repairable in a text editor, which matters when a routine misbehaves.

WHY IT VALIDATES ON LOAD
  A routine is taught against the model of the day. When the model changes, points
  that were reachable stop being so, and nothing on disk records that. A joint
  limit tightened by a few degrees leaves a routine that looks fine and stalls
  halfway through, months later, for no visible reason. Checking on load turns
  that into a marked row instead of a mystery.

WHY THE LIBRARY IS SERVED ONE CALLBACK AT A TIME
  Every service and the 2 s sweep read and rewrite the same dictionary of
  routines, and the sweep empties and refills it whenever a file appears or
  vanishes. Run side by side, a service could iterate it while the sweep
  cleared it, or answer "no routine named" for a routine that was being
  reloaded. So they share one mutually exclusive group, and so does the
  heartbeat: it beats only while the library is being served, and a call
  that never ends silences it and turns into an alarm naming this node,
  instead of a service a fire-and-forget caller takes for one that
  succeeded. Every call is a few milliseconds of file reading, so queueing
  them costs nothing measurable. /joint_states has a group of its own, so a
  point taught right after a move reads where the arm is now.

WHY A BROKEN FILE IS LISTED
  A file that does not parse -- one colon too many in a hand-written
  description is enough -- would otherwise just be missing from the list, and
  a routine that vanishes reads as a routine lost. So it stays in the catalogue
  with `problem` saying why and at which line, load_routine refuses it with the
  same words, and nothing writes over it: teaching into it or editing it is
  refused, since the file on disk is the only copy of whatever it held.

WHY TEACHING WORKS ON A DRAFT
  A teaching session does not write into a routine: it writes into a draft, a
  file of its own outside the library, and the draft becomes a routine only
  when the session is finished -- which is when its name and folder are
  asked for. Discarded, it is deleted and nothing else changed. So a session
  can always be thrown away whole, teaching over an existing routine never
  leaves it half rewritten, and a session cut short (the window closed, the
  nodes stopped) is still on disk to be resumed. The session and its cursor
  live here and are published on /teach_state, so the pad and the screen
  act on the same one. See TeachState.msg.

WHY BLENDING IS JOINING POINTS, NOT A NUMBER ON ONE
  A point's blend radius, alone, does not say what it does: it rounds the
  corner AT that point, into the move after it, and only if there is one. So
  while teaching it is not set point by point: a run of consecutive points is
  JOINED into one movement (OP_BLEND). The arm reaches the first and the last
  of the run exactly and passes near the ones in between without stopping.
  Underneath it is still a radius per point -- the routine's format does not
  change -- written on the points in between, and zero on the two ends.

WHY EVERY ROUTINE SAYS ITS TOOL
  A routine is distances made for one tool, and with another on the arm the
  same distances put that one somewhere nobody checked. So each routine names
  its tool (`tool:`, `none` for no tool), runs only with that tool fitted, and
  its tool steps are checked against that tool's sheet, fitted or not, the way
  a program's calls are checked against the library it imports. Teaching
  takes the tool fitted when the session starts. A routine from before this
  rule runs only once its tool is declared, which moves its programmed poses
  from the flange to that TCP (tool_ref.py).

WHAT IT OWNS
  * the routine library on disk, one YAML file per routine
  * the teaching session: its draft and its cursor
  * teaching: SaveWaypoint reads /joint_states itself and stores where the arm
    actually is
  * editing: delete, reorder, rename, retime
  * validation: points that do not fit the current model come back marked

READS
  /joint_states        only to teach, and only while it is fresh
  /tool_library        the tools a routine can be for, and their actions
  /tool_state          the tool fitted, which a routine has to be for
  the library folder   every 2 s, so a file written by hand shows up on its own

SERVES
  ~/save_waypoint  ~/load_routine  ~/list_routines  ~/edit_routine
  ~/set_library_path  ~/teach

PUBLISHES
  /routine_catalogue     RoutineCatalogue, latched, only when the library changes
  /teach_state         TeachState, latched, on every change of the session
  /node_heartbeat, /ui/event_log

WHAT IT DOES NOT DO
  Move the arm, or know whether a routine is running.
  Decide whether a PROGRAMMED pose is reachable: that needs the kinematics,
  which motion_controller has and checks before a routine starts.
"""

import math
import os
import shutil
import re
import tempfile
import threading
from datetime import datetime

import yaml

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import JointState

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_utils.paths import resolve
from barc_utils.qos import LATCHED
from barc_utils.rotations import rpy_to_quat
from barc_interfaces.msg import (EventLog, RoutineCatalogue, RoutineStep, RoutineSummary,
                                 SignalDecl, SystemState, TeachState, ToolLibrary, ToolState,
                                 VariableDecl, WatchDecl, Waypoint, WorkZero)
from barc_interfaces.srv import TeachCommand
from barc_interfaces.srv import (EditRoutine, ListRoutines, LoadRoutine, SaveWaypoint,
                                SetLibraryPath)

from barc_routine_manager.tool_ref import NO_TOOL, declare_points, read_tool, write_tool
from barc_routine_logic import expr as logic_expr
from barc_routine_logic.program import HEADER_KEYS, compile_routine, uses_logic

# barc_routine_logic's names for a signal's value type and its QoS, to the
# numbers SignalDecl carries.
VALUE_TYPES = {logic_expr.BOOL: SignalDecl.VALUE_BOOLEAN, logic_expr.NUM: SignalDecl.VALUE_NUMBER,
               logic_expr.STR: SignalDecl.VALUE_STRING, logic_expr.POSE: SignalDecl.VALUE_POSE}
QOS_CODES = {"reliable": SignalDecl.QOS_RELIABLE, "best_effort": SignalDecl.QOS_BEST_EFFORT,
             "latched": SignalDecl.QOS_LATCHED}
LOGIC_OPS = {name: getattr(RoutineStep, f"OP_{name}") for name in (
    "NONE", "WAIT", "WAIT_UNTIL", "SET", "PUBLISH", "END", "FAIL", "READ_POSE", "JUMP",
    "BRANCH", "LOOP", "CALL", "RETURN", "MOVE_BY", "PAUSE")}
WATCH_ACTIONS = {"pause": WatchDecl.ACTION_PAUSE, "stop": WatchDecl.ACTION_STOP,
                 "steps": WatchDecl.ACTION_STEPS}

# A routine name becomes a file name, so it has to survive being one. Anything
# outside this set is refused rather than quietly mangled, which would leave the
# operator with a routine saved under a name they cannot find again.
SAFE_NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9 _.-]{0,63}$")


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


# The names this node gives to a taught point, which it keeps in order
# (_renumber). Anything else is a name somebody chose.
AUTO_NAME = re.compile(r"^[pP]\d+$")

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
        # The logic header (signals:, variables:, and what later stages
        # read), KEPT AS WRITTEN: a routine renamed or given its tool here is
        # written back with it, not stripped of what this node does not edit.
        self.logic = dict(logic or {})
        # The work zeros the routine declares: space -> {x, y, z [m], roll,
        # pitch, yaw [deg]}, in base_link. Applied when it runs (WorkZero.msg).
        self.work_zeros = work_zeros or {}
        self.description = description
        # The tool it is for: a sheet's name, "" for none, None for a file
        # from before routines said it (tool_ref.py).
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


class RoutineManager(Node):

    def __init__(self):
        super().__init__("routine_manager")

        # Where the routine YAML files live. Empty falls through to
        # BARC_ROUTINES_DIR and then the data folder (_resolve_default_path);
        # the launch file passes it, so a job kept elsewhere is one argument.
        self.declare_parameter("library_path", "")
        # The joints a taught point stores, in this order. It is the order of
        # joint_positions on disk, so it has to be the model's order too.
        self.declare_parameter("joint_names", [
            "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"])
        # [s] How old /joint_states may be when a point is taught. An older
        # reading may predate the last move, and saving it would store a place
        # the arm has already left.
        self.declare_parameter("joint_state_timeout", 2.0)
        # [rad] The travel each joint is checked against on load, in the order
        # of joint_names. A copy of the URDF limits because this node has no
        # model of its own; a routine taught against an older model is caught
        # here instead of halfway through a run.
        self.declare_parameter("joint_limits_lower", [
            -3.054326, -1.658063, -0.785398, -3.141593, -1.745329, -3.141593])
        self.declare_parameter("joint_limits_upper", [
            3.054326, 0.383972, 0.785398, 3.141593, 1.745329, 3.141593])

        g = self.get_parameter
        self._joint_names = list(g("joint_names").value)
        self._js_timeout = g("joint_state_timeout").value
        self._lower = list(g("joint_limits_lower").value)
        self._upper = list(g("joint_limits_upper").value)
        # [rad] Where a routine's `home` step goes: BARC's fixed HOME
        # posture. THE SAME VALUES AS input_router's `home_position`, which
        # is what the HOME button sends; change both together.
        self.declare_parameter("home_position",
                               [0.0, 0.0, -0.13962634, 0.0, 0.13962634, 0.0])
        self._home = list(g("home_position").value)

        self._default_path = self._resolve_default_path(g("library_path").value)
        self._migrate_routes_folder()
        self._path = self._default_path

        # Where the teaching session's draft is kept. Empty: beside the
        # library's default folder, not inside it -- a draft is in no
        # catalogue, and it must not move when the library is pointed
        # somewhere else in the middle of a session.
        self.declare_parameter("draft_file", "")
        self._draft_file = (g("draft_file").value or os.path.join(
            os.path.dirname(os.path.abspath(self._default_path)), "teach_draft.yaml"))
        # The session. `_draft` is the Routine being taught, None with no
        # session open; the origin is the routine it was copied from.
        self._draft = None
        self._cursor = -1
        self._origin_name = ""
        self._origin_folder = ""

        self._routines = {}                   # name -> Routine
        # name -> (why, mtime): files that do not hold a routine. Listed, never
        # written over (see the module docstring).
        self._broken = {}
        self._joints = {}                   # name -> position
        self._joints_stamp = None
        self._lock = threading.Lock()

        # One callback at a time on the library, the heartbeat among them (see
        # the module docstring); the arm's joints on their own.
        cb = MutuallyExclusiveCallbackGroup()
        joints_cb = MutuallyExclusiveCallbackGroup()
        self._hb = Heartbeat(self, callback_group=cb)

        # Latched: a panel that opens later gets the list at once instead of
        # sitting blank until something changes.
        self._catalogue_pub = self.create_publisher(
            RoutineCatalogue, "/routine_catalogue",
            LATCHED)
        self._catalogue_seen = None
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10,
                                 callback_group=joints_cb)
        # The tools a routine can be for, and the one fitted. None while
        # tool_manager has not spoken: nothing is judged against a library or
        # a tool nobody has seen. On the library's group: they change what
        # the catalogue says.
        self._library = None                # name -> {"actions", "valid", "tcp_m", "rpy_rad"}
        self._fitted = None
        self.create_subscription(ToolLibrary, "/tool_library", self._on_tool_library,
                                 LATCHED, callback_group=cb)
        self.create_subscription(ToolState, "/tool_state", self._on_tool_state,
                                 LATCHED, callback_group=cb)
        self._log = EventLogger(self).log

        self.create_service(SaveWaypoint, "~/save_waypoint", self._srv_save, callback_group=cb)
        self.create_service(LoadRoutine, "~/load_routine", self._srv_load, callback_group=cb)
        self.create_service(ListRoutines, "~/list_routines", self._srv_list, callback_group=cb)
        self.create_service(EditRoutine, "~/edit_routine", self._srv_edit, callback_group=cb)
        self.create_service(SetLibraryPath, "~/set_library_path", self._srv_set_path,
                            callback_group=cb)
        self.create_service(TeachCommand, "~/teach", self._srv_teach, callback_group=cb)
        self._teach_pub = self.create_publisher(TeachState, "/teach_state", LATCHED)
        self._publish_teach()

        # Every 2 s: cheap, and it is what makes a file edited by hand show up
        # in the list without anybody calling anything.
        self.create_timer(2.0, self._watch_library, callback_group=cb)
        self._publish_catalogue(force=True)

        n = self._rescan()
        self._log(EventLog.LEVEL_INFO,
                  f"routine_manager ready; library {self._path}: {n} routine(s)")

    # ------------------------------------------------------------------
    # Library location
    # ------------------------------------------------------------------
    def _migrate_routes_folder(self):
        """Routines were called routes, and their folder too: copy it once.

        Only for the data folder's own library, and only when routines/ does
        not exist yet and routes/ beside it does. The old folder is left as it
        was; the files inside need no change, nothing in them says route.
        """
        if os.path.basename(os.path.normpath(self._default_path)) != "routines":
            return
        old = os.path.join(os.path.dirname(os.path.normpath(self._default_path)), "routes")
        if os.path.exists(self._default_path) or not os.path.isdir(old):
            return
        try:
            shutil.copytree(old, self._default_path)
            self.get_logger().info(f"routes are routines now: {old} copied to "
                                   f"{self._default_path}, and left as it was")
        except OSError as exc:
            self.get_logger().error(f"cannot copy {old} to {self._default_path}: {exc}")

    def _resolve_default_path(self, param):
        """The parameter, then BARC_ROUTINES_DIR, then the data folder.

        The order barc_utils.paths.resolve() gives every library. A wrong answer
        costs more here than an empty list: the first taught waypoint CREATES
        the directory (see _write), so the operator's routines would be saved
        into a tree nobody reads while the node reports none in theirs.
        """
        return resolve(param, "BARC_ROUTINES_DIR", "routines")

    def _rescan(self):
        """Load every routine in the library. Called on start and on a path change."""
        with self._lock:
            self._routines.clear()
            self._broken.clear()
            if not os.path.isdir(self._path):
                return 0
            for fn in sorted(os.listdir(self._path)):
                if not fn.endswith(".yaml"):
                    continue
                full = os.path.join(self._path, fn)
                stem = os.path.splitext(fn)[0]
                try:
                    routine = _read_routine(full)
                    if not routine.name:
                        routine.name = stem
                    routine.mtime = os.path.getmtime(full)
                    routine.file = full
                    self._routines[routine.name] = routine
                except Exception as exc:
                    # One unreadable file must not cost the whole library,
                    # and it must not vanish from it either.
                    self._mark_broken(stem, full, exc)
            return len(self._routines)

    def _mark_broken(self, name, path, exc):
        why = str(exc)
        try:
            mtime = os.path.getmtime(path)
        except OSError:
            mtime = 0.0
        self._broken[name] = (why, mtime)
        self.get_logger().error(f"cannot read {os.path.basename(path)}: {why}")

    def _refuse_broken(self, name, res):
        """Refuse to touch a routine whose file does not read. True if refused."""
        if name not in self._broken:
            return False
        res.success = False
        res.message = f"'{name}' cannot be read: {self._broken[name][0]}"
        return True

    def _file_for(self, name):
        return os.path.join(self._path, f"{name}.yaml")

    def _publish_catalogue(self, force=False):
        """Publish the catalogue when it has actually changed.

        Compared against what was last sent rather than published on a tick: a
        latched topic that repeats itself teaches subscribers to ignore it, and
        an interface redrawing a list twice a second for no reason is worse than
        one that redraws when something happened.
        """
        summaries = self._summaries()
        fingerprint = tuple((s.name, s.point_count, s.problem, s.tool,
                             s.tool_declared, s.tool_problem) for s in summaries)
        if not force and fingerprint == self._catalogue_seen:
            return
        self._catalogue_seen = fingerprint

        msg = RoutineCatalogue()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.library_path = self._path
        msg.routines = summaries
        self._catalogue_pub.publish(msg)

    def _summaries(self):
        """Every file in the library by name, the broken ones included."""
        out = [self._summary(r) for r in self._routines.values()]
        for name, (why, _) in self._broken.items():
            s = RoutineSummary()
            s.name = name
            s.problem = why
            out.append(s)
        return sorted(out, key=lambda s: s.name)

    def _watch_library(self):
        """Notice files appearing, changing or vanishing on their own.

        Routines are meant to be written by hand as well as taught, so a catalogue
        that only updated when somebody used a service would be stale exactly
        for the operator who edited a file in a text editor and went looking for
        it in the list.
        """
        self._refresh()
        self._publish_catalogue()

    def _refresh(self, name=None):
        """Re-read from disk anything that changed underneath us.

        Routines are meant to be written by hand as well as taught, so the file is
        the truth and this cache is only a copy. Without this a routine edited in
        an editor would keep serving the version loaded at startup, and the
        operator would be debugging a file the system never read."""
        if not os.path.isdir(self._path):
            return
        on_disk = {f[:-5] for f in os.listdir(self._path) if f.endswith(".yaml")}
        known = set(self._routines) | set(self._broken)

        # A file that appeared or vanished changes the catalogue, and so does
        # a broken one written again: it may read now.
        if on_disk != known or any(
                self._mtime(self._file_for(n)) != mtime
                for n, (_, mtime) in self._broken.items()):
            self._rescan()
            return

        targets = [name] if name else list(self._routines)
        for n in targets:
            routine = self._routines.get(n)
            if routine is None:
                continue
            if self._mtime(routine.file) <= routine.mtime:
                continue
            try:
                fresh = _read_routine(routine.file)
            except Exception as exc:
                # Edited into something that does not read: the file is the
                # truth, so the copy in memory goes and the file is listed as
                # broken instead of the old version being served.
                del self._routines[n]
                self._mark_broken(os.path.splitext(os.path.basename(routine.file))[0],
                                  routine.file, exc)
                continue
            fresh.name = fresh.name or n
            fresh.mtime = self._mtime(routine.file)
            fresh.file = routine.file
            self._routines[fresh.name] = fresh
            self.get_logger().info(f"'{fresh.name}' reloaded: the file changed")

    @staticmethod
    def _mtime(path):
        try:
            return os.path.getmtime(path)
        except OSError:
            return 0.0

    def _write(self, routine):
        """Write a routine atomically.

        Straight to the file would leave a half-written routine if power drops
        mid-save, and losing a taught routine to a flicker is not acceptable when
        teaching one takes real time. Write elsewhere, then rename: the rename
        is atomic, so the file on disk is always a whole routine."""
        os.makedirs(self._path, exist_ok=True)
        target = self._file_for(routine.name)
        fd, tmp = tempfile.mkstemp(dir=self._path, suffix=".tmp")
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as fh:
                yaml.safe_dump(routine.to_yaml(), fh, sort_keys=False,
                               allow_unicode=True, default_flow_style=False)
                fh.flush()
                os.fsync(fh.fileno())
            os.replace(tmp, target)
            routine.file = target
            routine.mtime = os.path.getmtime(target)
        except Exception:
            if os.path.exists(tmp):
                os.unlink(tmp)
            raise

    # ------------------------------------------------------------------
    # Joint state
    # ------------------------------------------------------------------
    def _on_joints(self, msg: JointState):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = pos
            self._joints_stamp = self.get_clock().now()

    def _live_positions(self):
        """Current joint values, or None with a reason.

        Teaching means "save exactly where it is", so a stale reading is worse
        than no reading: it would store a position the arm left seconds ago."""
        with self._lock:
            if self._joints_stamp is None:
                return None, "no /joint_states received yet"
            age = (self.get_clock().now() - self._joints_stamp).nanoseconds / 1e9
            if age > self._js_timeout:
                return None, f"/joint_states is {age:.1f} s old"
            missing = [n for n in self._joint_names if n not in self._joints]
            if missing:
                return None, f"missing joints: {', '.join(missing)}"
            return [self._joints[n] for n in self._joint_names], ""

    # ------------------------------------------------------------------
    # Validation
    # ------------------------------------------------------------------
    def _check_step(self, d, routine=None):
        """Return a reason this step will not work, or '' if it is fine.

        Only what arithmetic can settle. Whether a PROGRAMMED pose is reachable
        needs the kinematics, which this node does not have; motion_controller
        checks those before it starts and reports them the same way."""
        if d.get("action"):
            # Against the sheet of the routine's OWN tool, fitted or not: the
            # routine runs with that one or not at all.
            tool = routine.tool if routine is not None else None
            action = str(d.get("action"))
            if tool is None:
                return ""
            if not tool:
                return f"the routine is for no tool: there is nothing to run '{action}' on"
            entry = (self._library or {}).get(tool)
            if entry is None or not entry["valid"]:
                return ""
            if action not in entry["actions"]:
                return f"'{tool}' has no action '{action}'"
            return _value_problem(action, entry["args"].get(action), d.get("value"))

        positions = d.get("joint_positions")
        if not positions:
            if d.get("position") is None and d.get("orientation_rpy") is None:
                return "says neither where to go nor how to turn"
            # The curvilinear systems are frozen: motion_controller converts
            # neither and refuses the routine when it starts. Said here, the
            # point shows as unusable before anybody presses play.
            system = str(d.get("coordinates", "CARTESIAN")).upper()
            if d.get("position") is not None and system != "CARTESIAN":
                return f"{system} coordinates are not supported"
            return ""

        if len(positions) != len(self._joint_names):
            return (f"has {len(positions)} joint values, the model has "
                    f"{len(self._joint_names)}")
        for name, q, lo, hi in zip(self._joint_names, positions, self._lower, self._upper):
            if q < lo or q > hi:
                return (f"{name} at {q * 57.2958:.1f} deg, outside "
                        f"[{lo * 57.2958:.1f}, {hi * 57.2958:.1f}]")
        return ""

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def _srv_save(self, req, res):
        if not SAFE_NAME.match(req.routine_name or ""):
            res.success, res.message = False, f"invalid routine name '{req.routine_name}'"
            return res
        if not SAFE_NAME.match(req.point_name or ""):
            res.success, res.message = False, f"invalid point name '{req.point_name}'"
            return res

        if self._refuse_broken(req.routine_name, res):
            return res
        positions, why = self._live_positions()
        if positions is None:
            res.success, res.message = False, f"cannot teach: {why}"
            return res

        routine = self._routines.get(req.routine_name)
        if routine is None:
            # A new routine is for the tool on the arm now.
            routine = Routine(name=req.routine_name, tool=self._fitted or "")
        else:
            why = self._teach_refusal(routine)
            if why:
                res.success, res.message = False, why
                return res
        # Teaching writes the SAME format a hand-written routine uses: a move step
        # with joint values. The only difference between teaching and
        # programming is which fields end up filled.
        point = {
            "name": req.point_name,
            "motion": "PTP",
            "joint_positions": [float(p) for p in positions],
            "description": req.description,
            "blend_radius": 0.0,
            "velocity_scaling": 0.0,
            "acceleration_scaling": 0.0,
            "dwell_time": 0.0,
            "taught_at": datetime.now().isoformat(timespec="seconds"),
        }

        existing = routine.index_of(req.point_name)
        if existing >= 0:
            # Re-teaching a point keeps its place in the routine and its timing:
            # the operator is correcting where it is, not what it is for.
            point["velocity_scaling"] = routine.points[existing].get("velocity_scaling", 0.0)
            point["acceleration_scaling"] = routine.points[existing].get("acceleration_scaling", 0.0)
            point["dwell_time"] = routine.points[existing].get("dwell_time", 0.0)
            routine.points[existing] = point
            done = (f"'{req.point_name}' updated at index {existing} "
                    f"in '{routine.name}'")
        elif req.insert_index >= len(routine.points):
            routine.points.append(point)
            done = (f"'{req.point_name}' appended at index "
                    f"{len(routine.points) - 1} in '{routine.name}'")
        else:
            routine.points.insert(req.insert_index, point)
            done = (f"'{req.point_name}' inserted at index {req.insert_index} "
                    f"in '{routine.name}'")

        try:
            self._write(routine)
        except Exception as exc:
            res.success, res.message = False, f"cannot write routine: {exc}"
            return res
        self._routines[routine.name] = routine

        # One whole sentence per case, never a fragment dropped into a
        # template: barc_translator matches the line as a whole.
        res.success = True
        res.message = done
        res.saved = self._to_msg(point).point
        self._log(EventLog.LEVEL_INFO, res.message)
        return res

    def _srv_load(self, req, res):
        if req.routine_name == DRAFT_NAME:
            # The draft, served like a routine: going to one of its points is
            # going to a taught point.
            if self._draft is None:
                res.success, res.message = False, "no teaching session is open"
                return res
            res.summary = self._summary(self._draft)
            res.summary.name = DRAFT_NAME
            res.steps = [self._to_msg(p) for p in self._draft.points]
            res.success = True
            res.message = f"the draft: {len(self._draft.points)} step(s)"
            return res
        self._refresh(req.routine_name)
        if self._refuse_broken(req.routine_name, res):
            res.summary.name = req.routine_name
            res.summary.problem = self._broken[req.routine_name][0]
            return res
        routine = self._routines.get(req.routine_name)
        if routine is None:
            res.success, res.message = False, f"no routine named '{req.routine_name}'"
            return res

        res.summary = self._summary(routine)
        res.work_zeros = [self._zero_to_msg(space, z)
                          for space, z in sorted(routine.work_zeros.items())]
        if routine.has_logic():
            return self._load_logic(routine, req, res)
        res.one_to_one = True
        res.steps = [self._to_msg(p) for p in routine.points]

        if not req.skip_limit_check:
            bad_idx, bad_why = [], []
            for i, p in enumerate(routine.points):
                why = self._check_step(p, routine)
                if why:
                    bad_idx.append(i)
                    label = p.get("name") or p.get("action") or i
                    bad_why.append(f"'{label}': {why}")
            res.invalid_indices = bad_idx
            res.invalid_reasons = bad_why
            if bad_idx:
                res.success = True          # it still loads, so it can be repaired
                res.message = (f"'{routine.name}' loaded with {len(bad_idx)} step(s) "
                               "that will not work")
                # NOT LOGGED. Reading is not an event: the Routines tab reads
                # every routine in the list to mark the ones that cannot run,
                # and a line per read would bury the log. The reasons travel
                # in the answer, and motion_controller says it out loud when
                # such a routine is actually asked to run.
                return res

        res.success = True
        res.message = f"'{routine.name}': {len(routine.points)} step(s)"
        return res

    def _load_logic(self, routine, req, res):
        """load_routine for a routine with signals or logic steps: compiled
        by barc_routine_logic into the flat list that runs, with what is
        wrong said per step (invalid_indices) and in the header."""
        c = compile_routine({**routine.logic, "points": routine.points},
                            self._joint_names, self._home)
        res.one_to_one = c.one_to_one
        res.header_problems = list(c.header_problems)
        for sig in c.signals:
            d = SignalDecl()
            d.name, d.topic, d.type, d.field = sig["name"], sig["topic"], sig["type"], sig["field"]
            d.direction = SignalDecl.DIR_SUB if sig["dir"] == "sub" else SignalDecl.DIR_PUB
            d.value_type = VALUE_TYPES[sig["value_type"]]
            d.stale = float(sig["stale"])
            d.qos = QOS_CODES[sig["qos"]]
            res.signal_decls.append(d)
        for var in c.variables:
            v = VariableDecl()
            v.name, v.type, v.initial = var["name"], VALUE_TYPES[var["type"]], var["initial"]
            v.scope, v.param = var["scope"], bool(var["param"])
            res.variable_decls.append(v)
        for w in c.watches:
            d = WatchDecl()
            d.when, d.action = w["when"], WATCH_ACTIONS[w["action"]]
            d.resume_when, d.resume, d.entry = w["resume_when"], bool(w["resume"]), int(w["entry"])
            res.watch_decls.append(d)

        bad = dict(c.step_problems)
        steps = []
        for i, st in enumerate(c.steps):
            if st["kind"] == "logic":
                m = RoutineStep()
                m.kind = RoutineStep.KIND_LOGIC
                m.op = LOGIC_OPS[st["op"]]
                m.condition = st["condition"]
                m.seconds = float(st["seconds"])
                m.has_timeout = bool(st["has_timeout"])
                m.names = list(st["names"])
                m.exprs = [str(e) for e in st["exprs"]]
                m.jump_to = int(st["jump_to"])
                m.text = st["text"]
                if st["motion"]:
                    m.motion_type = self.MOTION_NAMES[st["motion"]]
            else:
                # A computed point comes with 0 where its expressions go,
                # and the expressions in names/exprs.
                m = self._to_msg(st["src"])
                m.jump_to = -1
                m.names = list(st["names"])
                m.exprs = [str(e) for e in st["exprs"]]
                if not req.skip_limit_check and i not in bad:
                    why = self._check_step(st["src"], routine)
                    if why:
                        bad[i] = f"'{st['label']}': {why}"
            m.label = st["label"]
            m.depth = int(st["depth"])
            m.scope = st["scope"]
            m.stop_when, m.capture = st["stop_when"], st["capture"]
            steps.append(m)
        res.steps = steps
        res.invalid_indices = sorted(bad)
        res.invalid_reasons = [bad[i] for i in res.invalid_indices]
        res.success = True
        problems = len(res.invalid_indices) + len(res.header_problems)
        if problems:
            res.message = (f"'{routine.name}' loaded with {problems} problem(s) "
                           "that keep it from running")
        else:
            res.message = f"'{routine.name}': {len(steps)} step(s)"
        return res

    def _srv_list(self, req, res):
        self._refresh()
        res.routines = self._summaries()
        if req.name_filter:
            f = req.name_filter.lower()
            res.routines = [s for s in res.routines if f in s.name.lower()]
        res.success = True
        res.message = f"{len(res.routines)} routine(s)"
        return res

    def _srv_edit(self, req, res):
        """Routine-level operations here, point-level ones in _edit_point.

        Every change is written to disk before the reply goes out, so a success
        means the file already holds it: the file is the truth, and a reply
        that ran ahead of it would describe a routine nobody can reload.
        """
        if self._refuse_broken(req.routine_name, res):
            return res
        routine = self._routines.get(req.routine_name)
        if routine is None:
            res.success, res.message = False, f"no routine named '{req.routine_name}'"
            return res

        op = req.operation
        # Declaring the tool rewrites programmed poses, which a later stage
        # may compute: refused too, with the edits by index.
        if routine.has_logic() and op not in (EditRoutine.Request.OP_DELETE_ROUTINE,
                                              EditRoutine.Request.OP_RENAME_ROUTINE):
            res.success = False
            res.message = (f"'{routine.name}' has logic steps: edit it in its file "
                           "(the screen does not edit logic)")
            return res
        try:
            if op == EditRoutine.Request.OP_DELETE_ROUTINE:
                path = self._file_for(routine.name)
                if os.path.exists(path):
                    os.unlink(path)
                del self._routines[routine.name]
                res.success = True
                res.message = f"routine '{routine.name}' deleted"
                self._log(EventLog.LEVEL_WARN, res.message)
                return res

            if op == EditRoutine.Request.OP_RENAME_ROUTINE:
                if not SAFE_NAME.match(req.new_name or ""):
                    res.success, res.message = False, f"invalid name '{req.new_name}'"
                    return res
                if req.new_name in self._routines or req.new_name in self._broken:
                    res.success, res.message = False, f"'{req.new_name}' already exists"
                    return res
                old_file = self._file_for(routine.name)
                del self._routines[routine.name]
                routine.name = req.new_name
                self._write(routine)
                if os.path.exists(old_file):
                    os.unlink(old_file)
                self._routines[routine.name] = routine
                res.success, res.message = True, f"routine renamed to '{routine.name}'"

            elif op == EditRoutine.Request.OP_DECLARE_TOOL:
                res = self._declare_tool(routine, (req.new_name or "").strip(), res)
                if not res.success:
                    return res

            elif op == EditRoutine.Request.OP_CLEAR_ROUTINE:
                routine.points.clear()
                self._write(routine)
                res.success, res.message = True, f"routine '{routine.name}' cleared"

            elif op == EditRoutine.Request.OP_INSERT_TOOL:
                # This is what turns a taught routine into a working one: teach the
                # positions by moving the arm, then drop the gripper actions in
                # between. Nothing here checks the action against the fitted
                # tool, since the tool may well be swapped before the routine runs.
                if not req.step.action:
                    res.success, res.message = False, "no action given"
                    return res
                step = {"action": req.step.action}
                if req.step.has_value:
                    step["value"] = float(req.step.value)
                step["wait"] = bool(req.step.wait_for_completion)
                j = min(int(req.new_index), len(routine.points))
                routine.points.insert(j, step)
                self._write(routine)
                res.success = True
                res.message = f"action '{req.step.action}' inserted at {j}"

            else:
                res = self._edit_point(req, res, routine, op)
                if not res.success:
                    return res
                self._write(routine)

        except Exception as exc:
            res.success, res.message = False, f"edit failed: {exc}"
            return res

        res.summary = self._summary(routine) if routine.name in self._routines else RoutineSummary()
        self._log(EventLog.LEVEL_INFO, res.message)
        return res

    def _edit_point(self, req, res, routine, op):
        i = routine.index_of(req.point_name)
        if i < 0:
            res.success = False
            res.message = f"no point '{req.point_name}' in '{routine.name}'"
            return res

        if op == EditRoutine.Request.OP_DELETE_POINT:
            routine.points.pop(i)
            res.success, res.message = True, f"point '{req.point_name}' deleted"

        elif op == EditRoutine.Request.OP_MOVE_POINT:
            j = min(int(req.new_index), len(routine.points) - 1)
            routine.points.insert(j, routine.points.pop(i))
            res.success, res.message = True, f"point '{req.point_name}' moved to {j}"

        elif op == EditRoutine.Request.OP_RENAME_POINT:
            if not SAFE_NAME.match(req.new_name or ""):
                res.success, res.message = False, f"invalid name '{req.new_name}'"
                return res
            if routine.index_of(req.new_name) >= 0:
                res.success, res.message = False, f"'{req.new_name}' already in this routine"
                return res
            routine.points[i]["name"] = req.new_name
            res.success, res.message = True, f"point renamed to '{req.new_name}'"

        elif op == EditRoutine.Request.OP_UPDATE_POINT:
            # Timing only. Joint positions are re-taught through SaveWaypoint,
            # which reads them off the arm instead of trusting the caller.
            routine.points[i]["dwell_time"] = float(req.step.point.dwell_time)
            routine.points[i]["velocity_scaling"] = float(req.step.point.velocity_scaling)
            routine.points[i]["acceleration_scaling"] = float(req.step.point.acceleration_scaling)
            routine.points[i]["blend_radius"] = float(req.step.blend_radius)
            if req.step.motion_type in (RoutineStep.MOTION_PTP, RoutineStep.MOTION_LIN,
                                        RoutineStep.MOTION_CIRC):
                routine.points[i]["motion"] = {v: k for k, v in
                                             self.MOTION_NAMES.items()}[req.step.motion_type]
            res.success, res.message = True, f"point '{req.point_name}' updated"

        else:
            res.success, res.message = False, f"unknown operation {op}"

        return res

    # ------------------------------------------------------------------
    # Teaching: the session and its draft
    # ------------------------------------------------------------------
    def _publish_teach(self):
        msg = TeachState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.active = self._draft is not None
        msg.pending = self._draft is None and os.path.exists(self._draft_file)
        msg.origin_name = self._origin_name
        msg.origin_folder = self._origin_folder
        msg.description = self._draft.description if self._draft is not None else ""
        msg.library_path = self._path
        msg.cursor = self._cursor if self._draft is not None else -1
        if self._draft is not None:
            msg.steps = [self._to_msg(p) for p in self._draft.points]
        self._teach_pub.publish(msg)

    def _write_file(self, data, target):
        """Write a YAML file atomically: elsewhere, then renamed (see _write)."""
        folder = os.path.dirname(target)
        os.makedirs(folder, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=folder, suffix=".tmp")
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as fh:
                yaml.safe_dump(data, fh, sort_keys=False, allow_unicode=True,
                               default_flow_style=False)
                fh.flush()
                os.fsync(fh.fileno())
            os.replace(tmp, target)
        except Exception:
            if os.path.exists(tmp):
                os.unlink(tmp)
            raise

    def _renumber(self):
        """p1, p2... by PLACE: the first point is 1 and the last is n.

        A point taught gets the next number, and then points are inserted
        before it, moved and deleted: left alone, a routine reads p1, p4, p2 and
        the number says when the point was taught, which nobody needs, instead
        of where it is. Only the names this node gives (pN) are renumbered; a
        point somebody named keeps its name, and counts for its place.
        """
        n = 0
        for p in self._draft.points:
            if p.get("action"):
                continue
            n += 1
            if AUTO_NAME.match(str(p.get("name", ""))):
                p["name"] = f"p{n}"

    def _draft_save(self):
        """The draft to disk, with what a resumed session needs besides the
        routine: where it came from and where the cursor was."""
        self._renumber()
        data = self._draft.to_yaml()
        data["origin"] = {"name": self._origin_name, "folder": self._origin_folder}
        data["cursor"] = int(self._cursor)
        self._write_file(data, self._draft_file)

    def _draft_close(self):
        """The session is over: no draft in memory and none on disk."""
        if os.path.exists(self._draft_file):
            os.unlink(self._draft_file)
        self._draft = None
        self._cursor = -1
        self._origin_name = self._origin_folder = ""

    def _next_point_name(self):
        """A pN no point of the draft has. Which one does not matter: saving
        the draft puts the numbers in order (_renumber)."""
        used = {p.get("name") for p in self._draft.points if not p.get("action")}
        n = len(self._draft.points) + 1
        while f"p{n}" in used:
            n += 1
        return f"p{n}"

    @staticmethod
    def _step_label(step):
        return (f"'{step.get('action')}' (tool)" if step.get("action")
                else f"'{step.get('name', '')}'")

    def _srv_teach(self, req, res):
        """One operation on the teaching session. See TeachCommand.srv.

        Every change is on disk before the reply goes out, like every edit of
        a routine: the draft that survives a power cut is the one last
        confirmed. The state is published after every call, refused or not,
        so a screen that asked and one that did not show the same thing.
        """
        op = req.operation
        Op = TeachCommand.Request
        try:
            self._teach(req, res, op, Op)
        except Exception as exc:
            res.success, res.message = False, f"teaching failed: {exc}"
        self._publish_teach()
        if res.success:
            self._log(EventLog.LEVEL_INFO, res.message)
        return res

    def _teach(self, req, res, op, Op):
        if op == Op.OP_START:
            if self._draft is not None:
                res.success, res.message = False, "a teaching session is already open"
                return
            if os.path.exists(self._draft_file):
                res.success = False
                res.message = "an unfinished draft was left: resume it or discard it"
                return
            # For the tool on the arm now; a copy keeps its routine's, which
            # has to be the one fitted (_teach_refusal).
            draft = Routine(name=DRAFT_NAME, tool=self._fitted or "")
            self._origin_name = self._origin_folder = ""
            if req.name and (os.sep in req.name or req.name.endswith(".yaml")):
                # A FILE, wherever it is: the library is where routines are
                # kept by default, not the only place one can be. It is
                # copied from, and finishing proposes its own folder.
                path = os.path.abspath(os.path.expanduser(req.name))
                try:
                    origin = _read_routine(path)
                except ValueError as exc:
                    res.success = False
                    res.message = f"'{os.path.basename(path)}' cannot be read: {exc}"
                    return
                origin.name = origin.name or os.path.splitext(os.path.basename(path))[0]
                origin_folder = os.path.dirname(path)
            elif req.name:
                self._refresh(req.name)
                if self._refuse_broken(req.name, res):
                    return
                origin = self._routines.get(req.name)
                if origin is None:
                    res.success, res.message = False, f"no routine named '{req.name}'"
                    return
                origin_folder = self._path
            if req.name:
                why = self._teach_refusal(origin)
                if why:
                    res.success, res.message = False, why
                    return
                # A COPY: the routine itself is not touched until the session
                # is finished, and not at all if it is discarded.
                draft.tool = origin.tool
                draft.description = origin.description
                draft.velocity_scaling = origin.velocity_scaling
                draft.acceleration_scaling = origin.acceleration_scaling
                draft.points = [dict(p) for p in origin.points]
                self._origin_name, self._origin_folder = origin.name, origin_folder
            self._draft = draft
            self._cursor = len(draft.points) - 1
            self._draft_save()
            res.success = True
            res.message = (f"teaching started on a copy of '{self._origin_name}'"
                           if req.name else "teaching started on a new routine")
            return

        if op == Op.OP_RESUME:
            if self._draft is not None:
                res.success, res.message = True, "the teaching session is open"
                return
            if not os.path.exists(self._draft_file):
                res.success, res.message = False, "there is no draft to resume"
                return
            with open(self._draft_file, encoding="utf-8") as fh:
                data = yaml.safe_load(fh) or {}
            draft = Routine.from_yaml(data)
            draft.name = DRAFT_NAME
            if draft.tool is None:
                # A draft left before routines said their tool.
                draft.tool = self._fitted or ""
            origin = data.get("origin") or {}
            self._origin_name = str(origin.get("name") or "")
            self._origin_folder = str(origin.get("folder") or "")
            self._draft = draft
            # Where it was left, if that still exists; else the last step.
            last = len(draft.points) - 1
            cursor = data.get("cursor")
            self._cursor = cursor if isinstance(cursor, int) and -1 < cursor <= last else last
            res.success = True
            res.message = f"teaching resumed: the draft has {len(draft.points)} step(s)"
            return

        if op == Op.OP_DISCARD:
            if self._draft is None and not os.path.exists(self._draft_file):
                res.success, res.message = False, "there is no draft to discard"
                return
            self._draft_close()
            res.success, res.message = True, "the draft was discarded"
            return

        # Everything below works on an open session.
        if self._draft is None:
            res.success, res.message = False, "no teaching session is open"
            return
        points = self._draft.points

        if op == Op.OP_SAVE_POINT or op == Op.OP_RETEACH:
            positions, why = self._live_positions()
            if positions is None:
                res.success, res.message = False, f"cannot teach: {why}"
                return
            if op == Op.OP_RETEACH:
                if not (0 <= self._cursor < len(points)) or points[self._cursor].get("action"):
                    res.success = False
                    res.message = "the cursor is not on a point: nothing to re-teach"
                    return
                # Where it is changes; its name, its place and its timing do
                # not. A programmed point becomes a taught one.
                old = points[self._cursor]
                for key in ("position", "orientation_rpy", "coordinates", "work_frame"):
                    old.pop(key, None)
                old["joint_positions"] = [float(p) for p in positions]
                old["taught_at"] = datetime.now().isoformat(timespec="seconds")
                self._draft_save()
                res.success = True
                res.message = f"point '{old.get('name', '')}' re-taught"
                return
            name = req.name or self._next_point_name()
            if not SAFE_NAME.match(name):
                res.success, res.message = False, f"invalid point name '{name}'"
                return
            if self._draft.index_of(name) >= 0:
                res.success, res.message = False, f"'{name}' is already in the draft"
                return
            point = {
                "name": name,
                "motion": "PTP",
                "joint_positions": [float(p) for p in positions],
                "description": "",
                "blend_radius": 0.0,
                "velocity_scaling": 0.0,
                "acceleration_scaling": 0.0,
                "dwell_time": 0.0,
                "taught_at": datetime.now().isoformat(timespec="seconds"),
            }
            self._cursor += 1
            points.insert(self._cursor, point)
            self._draft_save()
            res.success = True
            res.message = (f"point '{point['name']}' saved as step {self._cursor + 1} "
                           f"of {len(points)}")
            return

        if op == Op.OP_TOOL_STEP:
            if not req.action:
                res.success, res.message = False, "no tool action given"
                return
            self._cursor += 1
            step = {"action": req.action}
            if req.has_value:
                # The value the tool ran with when it was taught.
                step["value"] = float(req.value)
            step["wait"] = True
            points.insert(self._cursor, step)
            self._draft_save()
            res.success = True
            res.message = (f"tool action '{req.action}' saved as step "
                           f"{self._cursor + 1} of {len(points)}")
            return

        if op == Op.OP_CURSOR:
            if not points:
                res.success, res.message = False, "the draft is empty"
                return
            target = self._cursor + req.index if req.relative else req.index
            # It stops at the ends: on a table, the step after the last one is
            # not the first.
            self._cursor = max(0, min(len(points) - 1, target))
            self._draft_save()
            res.success = True
            res.message = (f"cursor on step {self._cursor + 1} of {len(points)}: "
                           f"{self._step_label(points[self._cursor])}")
            return

        if op == Op.OP_BLEND:
            first, last = int(req.index), int(req.last)
            if not (0 <= first <= last < len(points)):
                res.success, res.message = False, "that is not a range of steps of the draft"
                return
            span = points[first:last + 1]
            if any(p.get("action") for p in span):
                res.success = False
                res.message = ("a tool step is in the range: the arm stops for it, so the "
                               "points on either side cannot be one movement")
                return
            radius = max(0.0, float(req.blend_radius))
            # Held to the safe maximum, and SAID: an operator who asked for 60
            # and reads "45" in the table with no word about it would take it
            # for a fault.
            percent = max(0.0, float(req.blend_percent))
            if percent > RoutineStep.BLEND_MAX_PERCENT:
                self._log(EventLog.LEVEL_WARN,
                          f"{percent:g} % is more than a blend can take: "
                          f"{RoutineStep.BLEND_MAX_PERCENT:g} % of the way to the nearer point "
                          "is the safe maximum, and that is what is set")
                percent = RoutineStep.BLEND_MAX_PERCENT
            if radius <= 0.0 and percent <= 0.0:
                for p in span:
                    p["blend_radius"] = 0.0
                    p.pop("blend_percent", None)
                self._draft_save()
                res.success = True
                res.message = (f"steps {first + 1} to {last + 1} split: each point is "
                               "reached exactly")
                return
            if len(span) < 3:
                res.success = False
                res.message = ("joining takes three points or more: the first and the "
                               "last are reached exactly, and it is the ones in between "
                               "that are passed without stopping")
                return
            waits = [p.get("name", "") for p in span[1:-1]
                     if float(p.get("dwell_time", 0.0) or 0.0) > 0.0]
            if waits:
                res.success = False
                res.message = (f"'{waits[0]}' waits: a point the arm stands on cannot be "
                               "passed without stopping. Take its dwell off, or leave it "
                               "at an end of the range")
                return
            # The two ends exact, whatever they were: an end is where this
            # movement starts or finishes.
            for p in (span[0], span[-1]):
                p["blend_radius"] = 0.0
                p.pop("blend_percent", None)
            # One of the two, never both: a radius in mm, or a share of the
            # widest blend each corner has room for, which is worked out when
            # the routine runs (RoutineStep.blend_percent).
            for p in span[1:-1]:
                if percent > 0.0:
                    p["blend_radius"] = 0.0
                    p["blend_percent"] = percent
                else:
                    p["blend_radius"] = radius
                    p.pop("blend_percent", None)
            self._draft_save()
            res.success = True
            res.message = (
                f"steps {first + 1} to {last + 1} joined into one movement, rounding "
                f"each corner in between by {percent:g} % of the way to its nearer point"
                if percent > 0.0 else
                f"steps {first + 1} to {last + 1} joined into one movement, "
                f"passing within {radius * 1000.0:g} mm of the points in between")
            return

        if not (0 <= self._cursor < len(points)):
            res.success, res.message = False, "the draft is empty"
            return

        if op == Op.OP_UPDATE:
            point = points[self._cursor]
            if point.get("action"):
                res.success = False
                res.message = "the cursor is on a tool step: there is nothing to set"
                return
            new_name = req.step.point.name or point.get("name", "")
            if new_name != point.get("name"):
                if not SAFE_NAME.match(new_name):
                    res.success, res.message = False, f"invalid point name '{new_name}'"
                    return
                if self._draft.index_of(new_name) >= 0:
                    res.success, res.message = False, f"'{new_name}' is already in the draft"
                    return
                point["name"] = new_name
            if req.step.motion_type == RoutineStep.MOTION_CIRC:
                # An arc needs the point it passes through, and nothing here
                # teaches one yet.
                res.success = False
                res.message = "CIRC is not offered while teaching: there is no way to teach its arc yet"
                return
            dwell = max(0.0, float(req.step.point.dwell_time))
            blend = max(0.0, float(req.step.blend_radius))
            if dwell > 0.0 and (blend > 0.0 or float(point.get("blend_percent", 0.0) or 0.0) > 0.0):
                res.success = False
                res.message = (f"'{point['name']}' is passed without stopping, in the "
                               "middle of points joined into one movement: it cannot "
                               "wait. Split them first")
                return
            point["motion"] = "LIN" if req.step.motion_type == RoutineStep.MOTION_LIN else "PTP"
            point["description"] = req.step.point.description
            point["blend_radius"] = blend
            point["velocity_scaling"] = min(1.0, max(0.0, float(req.step.point.velocity_scaling)))
            point["dwell_time"] = max(0.0, float(req.step.point.dwell_time))
            self._draft_save()
            res.success = True
            res.message = f"point '{point['name']}' updated: {point['motion']}"
            return

        if op == Op.OP_DELETE:
            gone = points.pop(self._cursor)
            # The cursor goes to the step before, so the next point taught
            # lands where the deleted one was.
            self._cursor = max(self._cursor - 1, 0) if points else -1
            self._draft_save()
            res.success = True
            res.message = f"step {self._step_label(gone)} deleted"
            return

        if op == Op.OP_MOVE:
            target = max(0, min(len(points) - 1, self._cursor + req.index))
            if target == self._cursor:
                res.success, res.message = False, "the step is already at that end"
                return
            step = points.pop(self._cursor)
            points.insert(target, step)
            self._cursor = target
            self._draft_save()
            res.success = True
            res.message = f"step {self._step_label(step)} moved to place {target + 1}"
            return

        if op == Op.OP_FINISH:
            if not SAFE_NAME.match(req.name or ""):
                res.success, res.message = False, f"invalid routine name '{req.name}'"
                return
            if not points:
                res.success = False
                res.message = "the draft is empty: there is no routine to save; discard it"
                return
            folder = (os.path.abspath(os.path.expanduser(req.folder))
                      if req.folder else self._path)
            target = os.path.join(folder, f"{req.name}.yaml")
            same_as_origin = (req.name == self._origin_name
                              and os.path.abspath(self._origin_folder or "") == folder)
            if os.path.exists(target) and not (req.overwrite or same_as_origin):
                res.success = False
                res.message = f"'{req.name}' already exists in {folder}"
                return
            routine = self._draft
            routine.name = req.name
            if req.description:
                routine.description = req.description
            routine.recorded_at = datetime.now().isoformat(timespec="seconds")
            try:
                self._write_file(routine.to_yaml(), target)
            except Exception:
                routine.name = DRAFT_NAME      # still the draft: nothing was saved
                raise
            self._draft_close()
            if folder == os.path.abspath(self._path):
                self._rescan()
                self._publish_catalogue()
            res.success = True
            res.path = target
            res.message = f"routine '{req.name}' saved in {folder}: {len(points)} step(s)"
            return

        res.success, res.message = False, f"unknown teaching operation {op}"

    def _srv_set_path(self, req, res):
        new_path = (os.path.abspath(os.path.expanduser(req.path))
                    if req.path else self._default_path)

        if not os.path.isdir(new_path):
            if not req.create:
                res.success = False
                res.message = f"'{new_path}' does not exist (pass create to make it)"
                res.active_path, res.routines_found = self._path, len(self._routines)
                return res
            try:
                os.makedirs(new_path, exist_ok=True)
            except Exception as exc:
                res.success, res.message = False, f"cannot create '{new_path}': {exc}"
                res.active_path, res.routines_found = self._path, len(self._routines)
                return res

        # Nothing is moved or copied: the previous library stays put, so
        # switching away and back is not destructive.
        self._path = new_path
        n = self._rescan()
        res.success = True
        res.message = f"library at {new_path}: {n} routine(s)"
        res.active_path, res.routines_found = self._path, n
        self._log(EventLog.LEVEL_INFO, res.message)
        return res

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
        out = WorkZero()
        out.space = int(space)
        out.pose.position.x, out.pose.position.y, out.pose.position.z = (
            z["x"], z["y"], z["z"])
        qx, qy, qz, qw = rpy_to_quat(*(math.radians(z[k]) for k in ("roll", "pitch", "yaw")))
        (out.pose.orientation.x, out.pose.orientation.y,
         out.pose.orientation.z, out.pose.orientation.w) = qx, qy, qz, qw
        return out

    def _summary(self, routine):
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

    # ------------------------------------------------------------------
    # The tool a routine is for
    # ------------------------------------------------------------------
    def _on_tool_library(self, msg):
        lib = {}
        for e in msg.tools:
            lib[e.name] = {
                "actions": set(e.actions), "valid": bool(e.valid),
                "args": (dict(zip(e.actions, e.action_args))
                         if len(e.action_args) == len(e.actions) else {}),
                "tcp_m": ([v / 1000.0 for v in e.tcp_mm] if len(e.tcp_mm) == 3 else None),
                "rpy_rad": ([math.radians(v) for v in e.rpy_deg] if len(e.rpy_deg) == 3
                            else [0.0, 0.0, 0.0]),
            }
        self._library = lib
        self._publish_catalogue()

    def _on_tool_state(self, msg):
        if msg.name != self._fitted:
            self._fitted = msg.name
            self._publish_catalogue()

    def _tool_problem(self, routine):
        """Why this routine cannot run with what is fitted now; '' if it can."""
        tool = routine.tool
        if tool is None:
            return "made before routines said their tool: declare it in the Routines tab"
        if tool and self._library is not None and tool not in self._library:
            return f"made for '{tool}', which is not in the tool library"
        if self._fitted is None or self._fitted == tool:
            return ""
        if not tool:
            return (f"made with no tool and '{self._fitted}' is fitted: remove it to "
                    "run this routine")
        if not self._fitted:
            return f"made for '{tool}' and no tool is fitted: fit it to run this routine"
        return (f"made for '{tool}' and '{self._fitted}' is fitted: fit '{tool}' to "
                "run this routine")

    def _teach_refusal(self, routine):
        """Why points cannot be taught into this routine now; '' if they can.

        A taught point is a posture of the arm with the tool on it: taught into
        a routine for another tool, the routine would mix the two.

        Nor into a routine with logic, until the screen edits it (stage 5 of
        routine logic): the points of a routine with blocks are not where
        their index says, and a step taught by index would land elsewhere."""
        if routine.has_logic():
            return (f"'{routine.name}' has logic steps: edit it in its file "
                    "(the screen does not edit logic)")
        if routine.tool is None:
            return (f"'{routine.name}' does not say its tool: declare it in the "
                    "Routines tab first")
        if self._fitted is not None and self._fitted != routine.tool:
            what = f"'{routine.tool}'" if routine.tool else "no tool"
            return f"'{routine.name}' is for {what}: fit it to teach this routine"
        return ""

    def _declare_tool(self, routine, tool, res):
        """OP_DECLARE_TOOL: say the tool of a routine from before, once."""
        if tool.lower() == NO_TOOL:
            tool = ""
        if routine.tool is not None:
            what = f"'{routine.tool}'" if routine.tool else "no tool"
            res.success = False
            res.message = (f"'{routine.name}' already says it is for {what}: make a "
                           "copy to use it with another tool")
            return res
        if tool:
            if self._library is None:
                res.success = False
                res.message = "the tool library is not known: is tool_manager running?"
                return res
            entry = self._library.get(tool)
            if entry is None:
                res.success, res.message = False, f"no tool '{tool}' in the library"
                return res
            if not entry["valid"] or entry["tcp_m"] is None:
                res.success = False
                res.message = f"'{tool}' has errors in its sheet: fix it first"
                return res
            tcp, rpy = entry["tcp_m"], entry["rpy_rad"]
        else:
            tcp, rpy = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        try:
            points, moved = declare_points(routine.points, tcp, rpy)
        except ValueError as exc:
            res.success = False
            res.message = f"'{routine.name}' cannot be declared: {exc}"
            return res
        # The file as it was, beside it: the poses are rewritten, and the
        # comments of a file written by hand do not survive a rewrite.
        backup = ""
        if routine.file and os.path.exists(routine.file):
            backup = routine.file + ".bak"
            shutil.copy2(routine.file, backup)
        routine.points = points
        routine.tool = tool
        self._write(routine)
        kept = f"; the file as it was is kept as {os.path.basename(backup)}" if backup else ""
        res.success = True
        if not tool:
            res.message = f"'{routine.name}' declared for no tool: its poses stay as they were{kept}"
        else:
            res.message = (f"'{routine.name}' declared for '{tool}': {moved} programmed "
                           f"pose(s) moved from the flange to its TCP{kept}")
        return res


def _value_problem(action, arg, value):
    """Why a tool step's value does not fit its action's argument; '' if it does.

    arg: the action's ToolArg, None when the library does not say. A step from
    before arguments carries value 0.0 on actions that take none: that 0 is
    not a value.
    """
    if arg is None:
        return ""
    given = value is not None
    if given:
        try:
            value = float(value)
        except (TypeError, ValueError):
            return f"'{action}': '{value}' is not a number"
    if not arg.has_arg:
        if given and value != 0.0:
            return f"'{action}' takes no value"
        return ""
    if not given:
        if not arg.has_default:
            return f"'{action}' needs a value in {arg.unit}: it has no default"
        return ""
    if not arg.min - 1e-9 <= value <= arg.max + 1e-9:
        return (f"'{action}' {value:g} {arg.unit} is outside {arg.min:g} to "
                f"{arg.max:g} {arg.unit}")
    return ""


def main(args=None):
    rclpy.init(args=args)
    node = RoutineManager()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    # A signal (Ctrl+C, stop.sh, a clock restart) ends the spin: a normal exit.
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
