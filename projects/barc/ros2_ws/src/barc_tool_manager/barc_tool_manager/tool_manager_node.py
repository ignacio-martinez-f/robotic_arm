# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The tool: the library of sheets, what is fitted, and what it is doing.

A tool is not an accessory. It decides where the working point is, and its
mass counts against what the arm can carry. Changing tools changes both the
geometry every routine was taught against and the payload the arm can lift.

THE LIBRARY IS A FOLDER OF SHEETS
  One YAML file per tool, ~/.local/share/barc/tools/<name>.yaml, made of the
  blocks tool_schema describes: info, mount, outputs, inputs, streams,
  actions. A file per tool keeps each operator's comments and layout as they
  wrote them, and makes a tool something that can be copied, mailed and
  versioned on its own. The ports a sheet may name are the arm's, in
  projects/barc/config/tool_ports.yaml. The folder is read again whenever a
  file in it changes, so a sheet edited by hand is in the library a moment
  later, checked like any other.

  A machine that had the old single tools.yaml has it turned into sheets the
  first time, and the old file is kept beside them as tools.yaml.migrated.
  One that had nothing gets the examples of projects/barc/config/tools/.

WHY THE TCP IS STATIC, AND SENT AGAIN WHEN THE TOOL CHANGES
  It goes out on /tf_static once at startup and once per change of tool, not
  on a timer. This node changes clock on every connection, and a dynamic
  transform stamped with its clock would sit on two timelines in every buffer
  that outlives the change (move_group, RViz, the GUI). A static transform
  holds for all time, so the stamp does not matter.

THE DRIVER IS SEPARATE FROM THE SHEET
  This node knows what a tool IS (its sheet) and runs what it is asked in
  PHYSICAL values. Turning those into pulses on pins is a driver's job: the
  simulated one, which keeps the outputs as they were set and reads the
  inputs as they are forced by hand (the SIM port, and no port); and the
  firmware's (USB and WiFi ports), through the same few calls: the ports'
  configuration on /arm_tool_config, each `set` as one ToolOutputs on
  /arm_tool_outputs, the inputs read from /arm_tool_status, all in RAW values
  (firmware.py; arm_control relays them to the board). The library, the
  menu and the routines do not change between the two.

  IN GAZEBO the tool is in the physics (barc_gazebo spawns the arm with the
  fitted tool, barc_utils.fitted.sim_model), and its joints are driven from
  here like a servo is: the outputs' values, at the sheet's speed, turned
  into joint positions through the outputs' `joint` and sent to
  tool_controller (/tool_controller/joint_trajectory, one point a little
  ahead: the motion is already paced here) -- a mimic joint too, which
  Gazebo does not follow by itself. What the joints actually reach comes
  back on /tool_state_broadcaster/joint_states, and that is what the 3D view
  draws: a jaw stopped by a part shows stopped. motion_controller decides
  when, this node decides what, the driver sends: the real arm's path.

THE TOOL'S 3D MODEL
  A sheet's `model` names a URDF in the library folder (barc_utils.tool_model).
  It is read and checked with the sheet: a model that cannot be used is an
  error of the sheet, and a sheet with errors cannot be fitted. When fitted it
  goes two ways. To the planner, frozen open, in the files move_group is
  started with (barc_utils.fitted), so MoveIt keeps it clear of the arm and
  the world. To the view, as it is: its description on /tool_description and
  the transform of each of its joints on /tf_static, the moving ones from the
  outputs that drive them (an output's `joint`), sent again while they move.
  Static for the reason the TCP is. A URDF edited by hand is read again when
  its sheet is saved, or when the tool is fitted again.

AN EXTERNAL TOOL (driver: external)
  has no pins: its logic runs in its own node (config/tools/README.md,
  "External tools"). Fitting it brings up its sheet's `start` entries and
  waits for its node to say ready; its actions are forwarded to that node;
  removing it brings them down. external.py; barc_tool_sdk is the node's side.

WHAT IT OWNS
  * the tool library, and checking every sheet in it
  * which tool is fitted, and the TCP: end_efector -> tcp on /tf_static
  * the fitted tool's model: for the planner, and drawn where its joints are
  * the state of the fitted tool's channels, and running its actions

SERVES
  ~/set_tool    fit a tool, or remove the fitted one
  ~/command     run an action, or set one channel by hand
  ~/edit_tool   check, save or delete a sheet; save the outputs as an action

PUBLISHES
  /tool_state    ToolState, latched, on every change and every 2 s
  /tool_library  ToolLibrary, latched, on every change of the library
  /tool_description  String, latched: the fitted tool's URDF for RViz, hung
                     from end_efector; with no model, end_efector alone
  /arm_tool_config   ToolConfig, latched: the ports for the fitted tool
  /arm_tool_outputs  ToolOutputs: each `set`, on the firmware driver
  /tf_static, /node_heartbeat, /ui/event_log

WHAT IT DOES NOT DO
  It never moves the arm and never decides when to act. motion_controller
  calls it between motion segments, because the arm has to be still to close a
  gripper on something.
"""

import math
import os
import shutil
import threading
import time

import yaml

from barc_tool_sdk import processes
from barc_tool_sdk import sheet as ext_sheet

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from barc_utils.eventlog import EventLogger
from barc_utils.fitted import fitted_path, read_fitted, write_fitted
from barc_utils.heartbeat import Heartbeat
from barc_utils.paths import repo_root, resolve
from barc_utils.qos import LATCHED
from barc_utils.rotations import rpy_to_quat
from barc_utils.tool_model import ModelError, ToolModel, arm_links, empty_view
from barc_interfaces.msg import (EventLog, LinkState, SystemState, ToolArg, ToolChannel,
                                 ToolEntry, ToolLibrary, ToolState)
from barc_interfaces.srv import EditTool, SetTool, ToolCommand
from arm_interfaces.msg import ToolConfig, ToolOutputs, ToolStatus

from barc_tool_manager import firmware
from barc_tool_manager import tool_schema as schema
from barc_tool_manager.external import ExternalTool

# The tool a machine gets when there are no examples to copy either: the
# gripper as the old library declared it, a name and a time per action.
FALLBACK_LEGACY = {
    "description": "AR4 servo gripper",
    "tcp_offset": [0.100, 0.0, 0.0], "tcp_rotation_rpy": [0.0, 0.0, 0.0],
    "mass": 0.076, "com_offset": 0.015,
    "actions": {"open": {"duration": 0.6}, "close": {"duration": 0.6}},
    "toggle": ["close", "open"],
}

# How long a set takes when nothing says, and how often an `until` looks.
DEFAULT_MOVE = 0.1
POLL = 0.05
# How close an output must be to where an action sets it for that action to
# change nothing (the toggle's choice, _already_there), in the output's unit.
TOGGLE_TOLERANCE = 1e-3
# How often /tool_state goes out while an output is on its way [s].
MOVING_PERIOD = 0.05
# In Gazebo: how often the view looks at where the tool's joints are [s], how
# old a reading may be to still be drawn [s], and how far a joint has to have
# moved to be drawn again [m or rad].
GZ_DRAW_PERIOD = 0.1
GZ_FRESH = 0.5
GZ_DRAW_STEP = 1e-4
# How far ahead the point sent to Gazebo's tool_controller is [s]: about two
# steps of a move, so the joint is never asked to jump.
GZ_LEAD = 0.1
# In Gazebo a set ends when the tool's joints are at rest -- arrived, or
# stopped on a part -- and not only when the sheet's speed says it should:
# the jaws follow through a PID and lag a little behind, and a routine that
# moved on would lift before they grip. At rest: under GZ_STILL [m/s or
# rad/s] for GZ_STILL_FOR [s]; waited at most GZ_SETTLE_MAX [s] past the
# estimated time.
GZ_STILL = 0.002
GZ_STILL_FOR = 0.1
GZ_SETTLE_MAX = 1.5
# The firmware driver: the board's status comes at 10 Hz; older than this,
# the inputs are not known any more [s].
STATUS_STALE = 1.0
# The ToolStatus situations, said once each time the board changes to one.
SITUATIONS = {
    ToolStatus.SITUATION_NORMAL: "following BARC",
    ToolStatus.SITUATION_ESTOP: "the stop holds: each output did its on_estop; the "
                                "tool can still be worked by hand from BARC",
    ToolStatus.SITUATION_CAN_LOSS: "the node lost the central: each output did its "
                                   "on_can_loss",
    ToolStatus.SITUATION_SAFE_MODE: "E1+E6 ran the tool's safe mode",
}


class _Motion:
    """An output on its way: from where it was to where it was sent.

    A servo is sent a position and gets there by itself, at its own speed: the
    pulse IS the target. Nothing reads where it is on the way, so where it is
    is worked out: from where it started, at the sheet's `speed`. That is what
    the menu shows, the real driver included -- the servo is trusted to go
    where it is sent, as fast as its sheet says.
    """

    def __init__(self, start, target, duration):
        self.start, self.target, self.duration = start, target, duration
        self.t0 = time.monotonic()

    def value(self):
        if self.duration <= 0.0:
            return self.target
        f = (time.monotonic() - self.t0) / self.duration
        if f >= 1.0:
            return self.target
        return self.start + (self.target - self.start) * max(0.0, f)

    def moving(self):
        return self.duration > 0.0 and time.monotonic() - self.t0 < self.duration


class ToolManager(Node):

    def __init__(self):
        super().__init__("tool_manager")

        # The folder of sheets. Empty falls through to BARC_TOOL_LIBRARY and
        # then the data folder's tools/; the launch file passes it.
        self.declare_parameter("library_dir", "")
        # The arm's ports. Empty: the repo's projects/barc/config/tool_ports.yaml.
        self.declare_parameter("ports_file", "")
        # The examples a new library starts with. Empty: the repo's
        # projects/barc/config/tools/.
        self.declare_parameter("examples_dir", "")
        # The tool fitted at startup; empty for none. launch_barc.sh fits
        # ar4_gripper, and the restart scripts pass the one /tool_state
        # reported, so a restart comes back with the tool that was on the arm.
        self.declare_parameter("fitted_tool", "")
        # The frame the TCP hangs from: the last link of the model.
        self.declare_parameter("flange_frame", "end_efector")
        # The frame jog and tool-relative goals resolve through TF.
        self.declare_parameter("tcp_frame", "tcp")

        g = self.get_parameter
        self._flange = g("flange_frame").value
        self._tcp_frame = g("tcp_frame").value
        self._lib_dir = resolve(g("library_dir").value, "BARC_TOOL_LIBRARY", "tools")
        barc = os.path.join(repo_root(), "projects", "barc", "config")
        self._ports_file = g("ports_file").value or os.path.join(barc, "tool_ports.yaml")
        self._examples = g("examples_dir").value or os.path.join(barc, "tools")

        self._ports = None
        self._ports_error = ""
        # name -> {"text", "sheet", "errors", "mtime"}
        self._sheets = {}
        self._dir_stamp = None
        self._fitted = None            # name, or None
        self._spec = None              # the fitted sheet, as read when fitted
        self._model = None             # its ToolModel, or None
        # The arm's links, which no tool's may repeat (barc_description).
        self._arm_links = self._read_arm_links()
        # Whether the port open is the simulator's: only there can an input be
        # forced by hand. Nothing is known before /link_state, so not.
        self._sim = False
        # Whether the port is a real arm's (USB, WiFi): the firmware driver.
        # Otherwise the simulated one.
        self._real = False
        # The firmware driver: which pin is which port (from tool_ports.yaml),
        # the numbers of what was sent, and the board's last status.
        self._indices = None
        self._cfg_seq = 0
        self._outs_seq = 0
        self._status_at = None
        self._situation = None
        # The simulated driver: outputs as set (a _Motion; None = never set,
        # or switched off), inputs as forced (physical, digital 0/1).
        self._out = {}
        self._in = {}
        self._forced = set()
        self._busy = False
        self._last_action = ""
        self._last_ok = True
        self._last_msg = ""
        self._estop = False
        # Stops seen (each latch): an action running when one latches ends
        # there, so the tool does not go on working (a screwdriver, a moving
        # tool). Afterwards the tool obeys again: the stop stops it, it does
        # not lock it (the owner, 2026-12-01).
        self._stop_count = 0
        self._mode = None      # /system_state's mode; None until it is heard
        # An external tool fitted: its node and what it started (external.py).
        # Not started before the port is known: `simulated` goes to it.
        self._ext = None
        self._port_heard = False
        self._last_values = []
        # The sheet's `initial` action (_try_initial): due when the arm is
        # ENABLED (SystemState.drives_enabled rising: the power-on protocol),
        # when a tool is fitted, and when the simulator gave the arm back after
        # a tool change (its jaws spawn at 0 again); done as soon as the port
        # is up, not reloading, the arm enabled, the stop not latched and the
        # tool free (an external one, ready).
        self._initial_due = False
        self._connected = False
        self._reloading = False
        self._enabled = False
        self._lock = threading.RLock()

        cb = ReentrantCallbackGroup()
        self._hb = Heartbeat(self, callback_group=cb)

        self._state_pub = self.create_publisher(ToolState, "/tool_state", LATCHED)
        self._lib_pub = self.create_publisher(ToolLibrary, "/tool_library", LATCHED)
        self._log = EventLogger(self).log
        # A static broadcaster, sent at startup and on every change of tool.
        # rclpy's StaticTransformBroadcaster only appends a child_frame_id it
        # has not seen and republishes the FIRST message it got for it, so
        # _publish_tcp keeps one TransformStamped for the life of the node and
        # rewrites it in place.
        self._tf = StaticTransformBroadcaster(self)
        self._tcp_msg = TransformStamped()
        self._tcp_lock = threading.Lock()
        # The model's joints, the same way: one message per child frame, kept
        # and rewritten in place. A frame of a tool that came off stays in the
        # list where it was, and nothing draws it.
        self._joint_msgs = {}
        self._view_pub = self.create_publisher(String, "/tool_description", LATCHED)
        self._view_sent = None
        # Gazebo's side of the tool: commands out, what its joints reached back.
        self._gz_cmd = self.create_publisher(JointTrajectory, "/tool_controller/joint_trajectory",
                                             10)
        self._gz_joints = {}
        self._gz_speeds = {}
        self._gz_at = 0.0
        self._gz_drawn = None
        self.create_subscription(JointState, "/tool_state_broadcaster/joint_states",
                                 self._on_gz_joints, 10, callback_group=cb)
        self.create_timer(GZ_DRAW_PERIOD, self._follow_gz, callback_group=cb)

        self.create_service(ToolCommand, "~/command", self._srv_command, callback_group=cb)
        self.create_service(SetTool, "~/set_tool", self._srv_set_tool, callback_group=cb)
        self.create_service(EditTool, "~/edit_tool", self._srv_edit, callback_group=cb)
        # The stop: each output does what its sheet says (on_estop) when it
        # latches, once; a running action ends. The firmware does the same on
        # its own; the simulated driver does it here. Afterwards the tool is
        # worked by hand as usual (~/command), stop or no stop.
        self.create_subscription(SystemState, "/system_state", self._on_state, LATCHED,
                                 callback_group=cb)
        # The port: forcing an input is the simulator's, never the real arm's.
        self.create_subscription(LinkState, "/link_state", self._on_link, LATCHED,
                                 callback_group=cb)
        # The firmware driver, through arm_control (the only node that talks
        # to the firmware): the ports' configuration, latched, which
        # arm_control sends again to every new session; each `set`; and the
        # board's ports as it has them, 10 Hz.
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._cfg_pub = self.create_publisher(ToolConfig, "/arm_tool_config", LATCHED)
        self._outs_pub = self.create_publisher(ToolOutputs, "/arm_tool_outputs", reliable)
        self.create_subscription(ToolStatus, "/arm_tool_status", self._on_tool_status,
                                 reliable, callback_group=cb)

        # What an external tool of a tool_manager that was killed left running.
        reaped = processes.reap()
        if reaped:
            self._log(EventLog.LEVEL_WARN, f"brought down {reaped} process group(s) a "
                      "previous tool_manager left running for its tool")
        self._load_ports()
        self._prepare_library()
        self._scan(force=True)
        # Nobody said: the tool that was on the arm when BARC last ran, which
        # is still bolted on (barc_utils.fitted).
        want = g("fitted_tool").value
        if not want:
            was = read_fitted()
            want = was["name"] if was else ""
        if want:
            ok, msg = self._fit(want)
            if not ok:
                self._log(EventLog.LEVEL_WARN, f"{msg}; starting with no tool")
                self._fit("")
        else:
            self._fit("")
        self.create_timer(2.0, self._tick, callback_group=cb)
        # While an output is on its way, its position goes out as it changes.
        self._was_moving = False
        self.create_timer(MOVING_PERIOD, self._animate, callback_group=cb)

        self._log(EventLog.LEVEL_INFO,
                  f"tool_manager ready; library {self._lib_dir}: {len(self._sheets)} "
                  f"tool(s), fitted: {self._fitted or 'none'}")

    # ------------------------------------------------------------------
    # The ports and the library
    # ------------------------------------------------------------------
    def _load_ports(self):
        try:
            with open(self._ports_file, encoding="utf-8") as fh:
                self._ports = schema.parse_ports(yaml.safe_load(fh))
            self._ports_error = ""
        except (OSError, ValueError, yaml.YAMLError) as exc:
            self._ports = None
            self._ports_error = f"the arm's ports cannot be read ({self._ports_file}): {exc}"
            self.get_logger().error(self._ports_error)
            return
        try:
            self._indices = firmware.port_indices(self._ports)
        except ValueError as exc:
            self._indices = None
            self.get_logger().error(f"{exc}: the firmware driver cannot configure the "
                                    "tool's ports")

    def _prepare_library(self):
        """A library folder, made from the old tools.yaml or the examples."""
        if os.path.isdir(self._lib_dir):
            return
        try:
            os.makedirs(self._lib_dir, exist_ok=True)
        except OSError as exc:
            self.get_logger().error(f"cannot create {self._lib_dir}: {exc}")
            return
        legacy = os.path.join(os.path.dirname(self._lib_dir), "tools.yaml")
        readme = os.path.join(self._examples, "README.md")
        if os.path.isfile(readme):
            shutil.copy(readme, os.path.join(self._lib_dir, "README.md"))
        if os.path.isfile(legacy):
            try:
                with open(legacy, encoding="utf-8") as fh:
                    tools = (yaml.safe_load(fh) or {}).get("tools", {}) or {}
                for name, spec in tools.items():
                    sheet = schema.migrate_legacy(spec or {})
                    self._write(name, f"# {name}: migrated from tools.yaml\n\n"
                                      + schema.dump(sheet))
                os.replace(legacy, legacy + ".migrated")
                self._log(EventLog.LEVEL_INFO,
                          f"the tool library is now one file per tool in {self._lib_dir}; "
                          f"the old tools.yaml is kept as tools.yaml.migrated")
                return
            except (OSError, yaml.YAMLError) as exc:
                self.get_logger().error(f"cannot migrate {legacy}: {exc}")
        copied = 0
        if os.path.isdir(self._examples):
            for f in sorted(os.listdir(self._examples)):
                if f.endswith(".yaml"):
                    shutil.copy(os.path.join(self._examples, f),
                                os.path.join(self._lib_dir, f))
                    copied += 1
                elif os.path.isdir(os.path.join(self._examples, f)):
                    # A sheet's 3D model: the folder beside it that its
                    # `model` names (ar4_gripper/: the URDF and its meshes).
                    shutil.copytree(os.path.join(self._examples, f),
                                    os.path.join(self._lib_dir, f))
        if not copied:
            self._write("ar4_gripper", schema.dump(schema.migrate_legacy(FALLBACK_LEGACY)))
        self.get_logger().info(f"wrote a starter tool library in {self._lib_dir}")

    def _path(self, name):
        return os.path.join(self._lib_dir, f"{name}.yaml")

    def _write(self, name, text):
        """Write a sheet whole or not at all: a temporary file, then a rename."""
        tmp = self._path(name) + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            fh.write(text)
        os.replace(tmp, self._path(name))

    def _stamp(self):
        try:
            return tuple(sorted((f, os.path.getmtime(os.path.join(self._lib_dir, f)))
                                for f in os.listdir(self._lib_dir) if f.endswith(".yaml")))
        except OSError:
            return ()

    def _scan(self, force=False):
        """Read the folder again if anything in it changed; True if it did."""
        stamp = self._stamp()
        if not force and stamp == self._dir_stamp:
            return False
        self._dir_stamp = stamp
        sheets = {}
        for f, mtime in stamp:
            name = f[:-len(".yaml")]
            try:
                with open(os.path.join(self._lib_dir, f), encoding="utf-8") as fh:
                    text = fh.read()
            except OSError as exc:
                sheets[name] = {"text": "", "sheet": None, "errors": [str(exc)]}
                continue
            sheet, errors = schema.load_text(text)
            if not errors:
                errors = self._validate(name, sheet)
            model = None
            if not errors:
                model, errors = self._load_model(sheet)
            sheets[name] = {"text": text, "sheet": sheet, "errors": errors, "model": model}
        with self._lock:
            self._sheets = sheets
        self._publish_library()
        return True

    def _validate(self, name, sheet, others=()):
        if self._ports is None:
            return [self._ports_error]
        return schema.validate(name, sheet, self._ports, others)

    def _read_arm_links(self):
        try:
            share = get_package_share_directory("barc_description")
            with open(os.path.join(share, "urdf", "arm_no_tool.urdf"), encoding="utf-8") as fh:
                return arm_links(fh.read())
        except (PackageNotFoundError, OSError):
            return set()

    def _load_model(self, sheet):
        """(ToolModel or None, errors): the sheet's model, read and checked.

        What tool_schema cannot see, because it reads no files: that the URDF
        is there and usable, and that each output's joint is one of its joints
        that moves on its own.
        """
        block = sheet.get("model")
        if not isinstance(block, dict):
            return None, []
        path = os.path.join(self._lib_dir, os.path.expanduser(block["urdf"]))
        try:
            model = ToolModel(path, self._arm_links)
        except ModelError as exc:
            return None, [f"model.urdf: {exc}"]
        errors = []
        movable = model.movable()
        for out, ch in (sheet.get("outputs") or {}).items():
            j = ch.get("joint") if isinstance(ch, dict) else None
            if isinstance(j, dict) and j.get("name") not in movable:
                errors.append(f"outputs.{out}.joint.name: '{j.get('name')}' is not a joint "
                              f"of the model that moves on its own; those are: "
                              + (", ".join(movable) or "none"))
        return (None if errors else model), errors

    def _placement(self):
        """Where the model's root sits on the flange: metres and radians."""
        block = (self._spec or {}).get("model") or {}
        xyz = [float(v) / 1000.0 for v in block.get("xyz_mm", [0.0, 0.0, 0.0])]
        rpy = [math.radians(float(v)) for v in block.get("rpy_deg", [0.0, 0.0, 0.0])]
        return xyz, rpy

    def _tick(self):
        if self._scan():
            # The fitted sheet edited by hand: fitted again from the new one,
            # or left as it was if it no longer reads right.
            if self._fitted:
                entry = self._sheets.get(self._fitted)
                if entry is None:
                    self._log(EventLog.LEVEL_WARN,
                              f"the fitted tool's sheet '{self._fitted}' is gone; it stays "
                              f"fitted as it was read")
                elif not entry["errors"] and (entry["sheet"] != self._spec
                                              or self._model_changed(entry)):
                    self._refit()
                elif entry["errors"]:
                    self._log(EventLog.LEVEL_WARN,
                              f"the sheet of '{self._fitted}' has errors now; the tool "
                              f"stays fitted as it was read")
        self._try_initial()
        self._publish_state()

    def _model_changed(self, entry):
        """Whether the sheet's model, as read now, is not the one fitted."""
        new, old = entry.get("model"), self._model
        if new is None or old is None:
            return new is not old
        flange = self._flange
        return new.planner_fragment(flange) != old.planner_fragment(flange)

    # ------------------------------------------------------------------
    # Fitting
    # ------------------------------------------------------------------
    def _fit(self, name):
        """Fit `name`, or remove the tool when it is empty; (ok, message)."""
        if name:
            entry = self._sheets.get(name)
            if entry is None:
                return False, f"no tool '{name}' in the library"
            if entry["errors"]:
                return False, f"'{name}' has errors in its sheet: fix it first"
        self._stop_external()
        with self._lock:
            self._fitted = name or None
            self._spec = self._sheets[name]["sheet"] if name else None
            self._model = self._sheets[name].get("model") if name else None
            self._out = {}
            self._in = {}
            self._forced = set()
            self._last_action, self._last_ok, self._last_msg = "", True, ""
            self._last_values = []
            self._default_inputs()
            self._initial_due = bool(name)
        self._send_config()
        self._start_external()
        self._publish_tcp()
        self._publish_state()
        self._try_initial()
        if name and self._is_external():
            return True, f"fitted '{name}'; starting its node"
        return True, (f"fitted '{name}'" if name else "tool removed")

    def _is_external(self):
        return ext_sheet.is_external(self._spec or {})

    def _start_external(self):
        """The fitted external tool's node, up -- once the port is known."""
        if not self._fitted or not self._is_external() or self._ext is not None:
            return
        if not self._port_heard:
            return                    # _on_link starts it: `simulated` is the port's
        self._ext = ExternalTool(self, self._fitted, self._spec, self._sim, self._log,
                                 self._publish_state)

    def _stop_external(self):
        ext, self._ext = self._ext, None
        if ext is not None:
            ext.close()

    def _refit(self):
        """The fitted tool from its sheet again, keeping what its channels hold."""
        if self._is_external() or ext_sheet.is_external(self._sheets[self._fitted]["sheet"]):
            # Its node was started from the sheet as it was: again, from the new one.
            self._stop_external()
        with self._lock:
            keep_out, keep_in, forced = dict(self._out), dict(self._in), set(self._forced)
            self._spec = self._sheets[self._fitted]["sheet"]
            self._model = self._sheets[self._fitted].get("model")
            outs = self._spec.get("outputs") or {}
            ins = self._spec.get("inputs") or {}
            self._out = {k: v for k, v in keep_out.items() if k in outs}
            self._default_inputs()
            self._in.update({k: v for k, v in keep_in.items() if k in ins})
            self._forced = {k for k in forced if k in ins}
        self._send_config()
        self._start_external()
        self._publish_tcp()
        self._publish_state()

    def _default_inputs(self):
        """What the simulated inputs read before anything is forced; on the
        firmware driver, unknown until the board says."""
        for name, ch in ((self._spec or {}).get("inputs") or {}).items():
            if self._real:
                self._in[name] = None
            elif ch.get("signal") == "digital":
                self._in[name] = 0.0
            else:
                self._in[name] = float(ch["range"][0])

    def _mount(self):
        m = (self._spec or {}).get("mount") or {}
        off = [float(v) / 1000.0 for v in m.get("tcp_mm", [0.0, 0.0, 0.0])]
        rpy = [math.radians(float(v)) for v in m.get("rpy_deg", [0.0, 0.0, 0.0])]
        com = [float(v) / 1000.0 for v in m.get("com_mm", [0.0, 0.0, 0.0])]
        return off, rpy, com, float(m.get("mass_kg", 0.0))

    def _publish_tcp(self):
        """Publish end_efector -> tcp on /tf_static, for the tool fitted now.

        Going through TF rather than editing the URDF is what makes the tool
        swappable at runtime: jogging in the tool frame and tool-relative goals
        both resolve through TF. With no tool the TCP sits on the flange, so the
        frame always exists.

        And to the file move_group is started with (barc_utils.fitted): the
        planner has a `tcp` link of its own, built when it starts, and TF is
        what motion_controller compares it with. When the two differ,
        link_manager relaunches move_group, which reads the file again, and
        the system is in TOOL_CHANGE meanwhile (ExecutionState.model)."""
        off, rpy, _com, _mass = self._mount()
        planner = sim = None
        if self._model is not None:
            xyz, mrpy = self._placement()
            planner = (self._model.planner_fragment(self._flange, xyz, mrpy),
                       self._model.planner_srdf(self._flange))
            sim = (self._model.sim_fragment(self._flange, xyz, mrpy),
                   self._model.sim_control(), self._model.sim_controllers())
        try:
            write_fitted(self._fitted or "", off, rpy, planner=planner, sim=sim)
        except OSError as exc:
            self._log(EventLog.LEVEL_ERROR,
                      f"cannot write {fitted_path()}: {exc}; move_group keeps "
                      "the TCP it was started with")
        qx, qy, qz, qw = rpy_to_quat(*rpy)
        with self._tcp_lock:
            tf = self._tcp_msg
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id = self._flange
            tf.child_frame_id = self._tcp_frame
            tf.transform.translation.x, tf.transform.translation.y, \
                tf.transform.translation.z = off
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self._tf.sendTransform(tf)
        self._publish_view()

    # ------------------------------------------------------------------
    # The model, drawn
    # ------------------------------------------------------------------
    def _publish_view(self):
        """/tool_description for the fitted tool, and its joints where they are."""
        if self._model is not None:
            xyz, rpy = self._placement()
            text = self._model.view_description(self._flange, xyz, rpy)
        else:
            text = empty_view(self._flange)
        if text != self._view_sent:
            self._view_sent = text
            self._view_pub.publish(String(data=text))
        self._publish_joints()

    def _joint_values(self):
        """The model's joints driven by outputs: q = value * per_unit + offset."""
        given = {}
        for name, ch in self._outputs().items():
            j = ch.get("joint")
            if not isinstance(j, dict):
                continue
            value = self._out_now(name)
            if value is None:
                # Never set: where the output starts, the low end of its range.
                value = float((ch.get("range") or [0.0])[0])
            given[j["name"]] = float(value) * float(j["per_unit"]) + float(j.get("offset", 0.0))
        return given

    def _gz_reading(self):
        """Where Gazebo has the tool's joints, or None when it is not saying."""
        if not self._sim or time.monotonic() - self._gz_at > GZ_FRESH:
            return None
        return dict(self._gz_joints)

    def _on_gz_joints(self, msg):
        self._gz_joints = dict(zip(msg.name, msg.position))
        self._gz_speeds = dict(zip(msg.name, msg.velocity))
        self._gz_at = time.monotonic()

    def _settle_gz(self):
        """In Gazebo, wait until the tool's joints are at rest: arrived, or
        stopped on a part. Outside Gazebo, nothing to wait for: the move took
        the time the sheet's speed says, which is all a servo can tell."""
        if self._gz_reading() is None:
            return
        deadline = time.monotonic() + GZ_SETTLE_MAX
        still_since = None
        while time.monotonic() < deadline:
            speeds = list(self._gz_speeds.values())
            now = time.monotonic()
            if all(abs(v) < GZ_STILL for v in speeds):
                still_since = still_since or now
                if now - still_since >= GZ_STILL_FOR:
                    return
            else:
                still_since = None
            time.sleep(POLL)

    def _follow_gz(self):
        """In Gazebo, draw the joints again when they have moved there."""
        reading = self._gz_reading()
        if reading is None or self._model is None:
            return
        drawn = self._gz_drawn or {}
        if any(abs(v - drawn.get(k, float("inf"))) > GZ_DRAW_STEP for k, v in reading.items()):
            self._publish_joints()

    def _drive_gz(self):
        """In Gazebo, send the tool's joints where its outputs are now."""
        model = self._model
        if not self._sim or model is None:
            return
        joints = model.sim_joints()
        if not joints:
            return
        q = model.positions(self._joint_values())
        msg = JointTrajectory()
        msg.joint_names = list(joints)
        point = JointTrajectoryPoint()
        # Off the limits by a hair (ToolModel.sim_target): a jaw sent onto its
        # stop would have the PID's integral pushing into it for good.
        point.positions = [float(model.sim_target(j, q.get(j, 0.0))) for j in joints]
        point.time_from_start = Duration(seconds=GZ_LEAD).to_msg()
        msg.points = [point]
        self._gz_cmd.publish(msg)

    def _publish_joints(self):
        """Each joint of the model on /tf_static, rewritten in place.

        Where the outputs have them; in Gazebo, where the simulator says they
        are, so a jaw stopped by a part is drawn stopped.
        """
        model = self._model
        if model is None:
            return
        xyz, rpy = self._placement()
        reading = self._gz_reading()
        given = reading if reading else self._joint_values()
        self._gz_drawn = reading
        with self._tcp_lock:
            sent = []
            for parent, child, pos, quat in model.transforms(self._flange, given, xyz, rpy):
                tf = self._joint_msgs.get(child)
                if tf is None:
                    tf = self._joint_msgs[child] = TransformStamped()
                tf.header.stamp = self.get_clock().now().to_msg()
                tf.header.frame_id = parent
                tf.child_frame_id = child
                tf.transform.translation.x, tf.transform.translation.y, \
                    tf.transform.translation.z = pos
                (tf.transform.rotation.x, tf.transform.rotation.y,
                 tf.transform.rotation.z, tf.transform.rotation.w) = quat
                sent.append(tf)
            self._tf.sendTransform(sent)

    # ------------------------------------------------------------------
    # Channels
    # ------------------------------------------------------------------
    def _outputs(self):
        return (self._spec or {}).get("outputs") or {}

    def _inputs(self):
        return (self._spec or {}).get("inputs") or {}

    @staticmethod
    def _cal(ch):
        return schema.Calibration(ch.get("calibration")
                                  or schema.identity_calibration(ch.get("signal")))

    def _clamp(self, ch, value):
        if ch.get("signal") == "digital":
            return 1.0 if value else 0.0
        lo, hi = ch["range"]
        return min(max(float(value), lo), hi)

    def _out_now(self, name):
        """Where an output is now, in its unit; None if never set or off."""
        motion = self._out.get(name)
        return None if motion is None else motion.value()

    def _out_target(self, name):
        motion = self._out.get(name)
        return None if motion is None else motion.target

    def _travel(self, name, value):
        """How long an output takes from where it is to `value`."""
        ch = self._outputs()[name]
        now = self._out_now(name)
        speed = ch.get("speed")
        if ch.get("signal") == "servo" and speed and now is not None:
            return abs(value - now) / float(speed)
        return 0.0

    def _move_time(self, targets):
        """How long setting `targets` takes: its slowest servo at its speed."""
        return max([DEFAULT_MOVE] + [self._travel(n, v) for n, v in targets.items()])

    def _set_outputs(self, targets, send=True):
        """The driver: send the outputs to these physical values, all at once.

        Each goes from where it is at its speed (_Motion): a servo is trusted
        to go where it is sent, on either driver. The firmware's also sends
        the raw values of all of them in ONE ToolOutputs, so two servos start
        together (send=False: only the bookkeeping, for what the board does
        on its own, the stop).
        """
        with self._lock:
            for name, value in targets.items():
                now = self._out_now(name)
                self._out[name] = _Motion(value if now is None else now, value,
                                          self._travel(name, value))
            if send and targets:
                self._send_outputs(targets)

    # ------------------------------------------------------------------
    # The firmware driver
    # ------------------------------------------------------------------
    def _on_pins(self):
        """Whether the fitted tool's ports are BARC's to drive: a tool on pins."""
        return bool(self._fitted) and not self._is_external()

    def _send_config(self):
        """The ports for the tool fitted now on /arm_tool_config, latched.

        On every fit and removal (no tool: every port MODE_OFF), on the port
        becoming USB or WiFi and on the arm being enabled; arm_control keeps
        the last and gives it to every new session of the firmware. Sent on
        any port, so the latched message is always the fitted tool's.
        """
        if self._indices is None:
            return
        with self._lock:
            self._cfg_seq += 1
            msg = firmware.build_config(self._spec if self._fitted else None,
                                        self._indices, self._cfg_seq)
        self._cfg_pub.publish(msg)

    def _send_outputs(self, targets):
        """One `set` as one ToolOutputs, raw, on the firmware driver only."""
        if not self._real or not self._on_pins() or self._indices is None:
            return
        self._outs_seq += 1
        self._outs_pub.publish(firmware.outputs_msg(self._outputs(), self._indices,
                                                    targets, self._outs_seq))

    def _on_tool_status(self, msg):
        """The board's ports: the inputs read, and what it did on its own."""
        if not self._real or self._indices is None:
            return
        changed = False
        with self._lock:
            self._status_at = time.monotonic()
            situation = msg.situation
            if situation != self._situation:
                self._situation = situation
                text = SITUATIONS.get(situation, f"situation {situation}")
                level = (EventLog.LEVEL_INFO if situation == ToolStatus.SITUATION_NORMAL
                         else EventLog.LEVEL_WARN)
                self._log(level, f"the tool's node: {text}")
                if situation in (ToolStatus.SITUATION_CAN_LOSS,
                                 ToolStatus.SITUATION_SAFE_MODE) and self._on_pins():
                    # Moved by the node with BARC out of the loop: where it
                    # put them is what the board drives now.
                    for name, value in firmware.read_outputs(
                            self._outputs(), self._indices, msg.value).items():
                        self._out[name] = _Motion(value, value, 0.0)
                    changed = True
            if self._on_pins():
                read = firmware.read_inputs(self._inputs(), self._indices, msg.value)
                if any(self._in.get(k) != v for k, v in read.items()):
                    self._in.update(read)
                    changed = True
        if changed:
            self._publish_state()

    def _check_status_age(self):
        """On the firmware driver, inputs not heard for STATUS_STALE are unknown."""
        if not self._real or self._status_at is None:
            return
        if time.monotonic() - self._status_at <= STATUS_STALE:
            return
        with self._lock:
            self._status_at = None
            self._situation = None
            for name in self._inputs():
                self._in[name] = None
        self._log(EventLog.LEVEL_WARN, "no status from the tool's node for "
                  f"{STATUS_STALE:g} s: its inputs are not known")
        self._publish_state()

    def _animate(self):
        """/tool_state while an output moves, and once more when it stops."""
        self._check_status_age()
        moving = any(m is not None and m.moving() for m in list(self._out.values()))
        if moving or self._was_moving:
            self._publish_state()
        self._was_moving = moving

    def _condition(self, name, cond):
        ch = self._inputs()[name]
        value = self._in.get(name)
        if value is None:
            return False
        if ch.get("signal") == "digital":
            return bool(value) == bool(cond)
        m = schema.CONDITION.match(str(cond))
        if not m:
            return False
        op, ref = m.group(1), float(m.group(2))
        return {"<": value < ref, "<=": value <= ref, ">": value > ref,
                ">=": value >= ref, "==": abs(value - ref) < 1e-9}[op]

    def _sleep(self, seconds):
        if seconds > 0:
            self.get_clock().sleep_for(Duration(nanoseconds=int(seconds * 1e9)))

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def _srv_set_tool(self, req, res):
        # With the arm IDLE or DISABLED, whoever asks (the door says it first,
        # with its words), whatever drivers are on by hand (the owner,
        # 2026-12-01: in manual work the tool is changed disarmed); not with
        # the stop still latched: release it first. Before /system_state is heard
        # there is nobody to ask: tool_manager alone, in a test or a script.
        why = None
        if self._estop:
            why = "the stop is latched: release it first, then change the tool"
        elif self._mode is not None and self._mode not in (SystemState.MODE_IDLE,
                                                          SystemState.MODE_DISABLED):
            why = "the tool is changed only with the arm IDLE or DISABLED"
        with self._lock:
            if why is None and self._busy:
                why = "a tool action is running"
            if why is not None:
                res.success, res.message = False, why
                res.state = self._state_msg()
                self._log(EventLog.LEVEL_WARN, why)
                return res
        ok, msg = self._fit(req.name)
        res.success, res.message = ok, msg
        res.state = self._state_msg()
        self._log(EventLog.LEVEL_INFO if ok else EventLog.LEVEL_WARN, msg)
        return res

    def _srv_command(self, req, res):
        """Run an action or set a channel; every refusal is logged here.

        _run logs the outcome of what it runs, and this logs what never got
        that far, so the door does not have to (SELF_LOGGING_CLIENTS there):
        one line per refusal, wherever it came from.
        """
        res = self._command(req, res)
        if not res.success and not res.action:
            self._log(EventLog.LEVEL_WARN, res.message)
        return res

    def _command(self, req, res):
        if not self._fitted:
            res.success, res.message = False, "no tool fitted"
            return res
        if req.channel:
            return self._by_hand(req, res)

        actions = {k: v for k, v in ((self._spec.get("actions") or {}).items())
                   if k not in schema.RESERVED}
        if not req.action:
            # No action named: the tool's own, chosen HERE. The caller only
            # says "the tool", and which action that is depends on the tool
            # fitted and on what it did last, both of which this node knows.
            own, why = self._own_action(actions)
            if own is None:
                res.success, res.message = False, why
                res.supported = list(actions)
                return res
            req.action = own
        if req.action not in actions:
            res.success = False
            res.message = f"'{self._fitted}' does not support '{req.action}'"
            res.supported = list(actions)
            return res

        # The argument: given, or the action's default. An action that takes
        # none refuses a value, except the 0 every routine step carried
        # before actions had arguments.
        act = actions[req.action]
        if self._is_external():
            return self._command_external(req, res, act)
        arg = schema.action_arg(act, self._outputs())
        if arg is None and req.has_value and req.value != 0.0:
            res.success = False
            res.message = f"'{req.action}' takes no value"
            return res
        targets, why = schema.resolve_steps(act, self._outputs(),
                                            req.value if req.has_value else None)
        if targets is None:
            res.success, res.message = False, f"'{req.action}' {why}"
            return res
        if arg is not None:
            res.has_value = True
            res.value = float(req.value) if req.has_value else float(arg["default"])

        with self._lock:
            if self._busy:
                res.success, res.message = False, "the tool is still busy"
                return res
            self._busy = True
        self._publish_state()
        res.action = req.action
        if req.wait_for_completion:
            ok, msg = self._run(req.action, act, targets)
            res.success, res.message = ok, msg
        else:
            threading.Thread(target=self._run, args=(req.action, act, targets),
                             daemon=True).start()
            res.success, res.message = True, f"'{req.action}' started on '{self._fitted}'"
        return res

    def _command_external(self, req, res, act):
        """An external tool's action: its value checked here, the work its node's."""
        arg = schema.action_arg(act, {})
        if arg is None and req.has_value and req.value != 0.0:
            res.success, res.message = False, f"'{req.action}' takes no value"
            return res
        value = None
        if arg is not None:
            _targets, why = schema.resolve_set(act, {}, req.value if req.has_value else None)
            if why:
                res.success, res.message = False, f"'{req.action}' {why}"
                return res
            value = float(req.value) if req.has_value else float(arg["default"])
            res.has_value, res.value = True, value
        ext = self._ext
        if ext is None or not ext.ready:
            res.success = False
            res.message = ext.why_not_ready() if ext is not None else \
                f"'{self._fitted}' is not ready (its node is not started yet)"
            return res
        with self._lock:
            if self._busy:
                res.success, res.message = False, "the tool is still busy"
                return res
            self._busy = True
        self._publish_state()
        res.action = req.action
        if req.wait_for_completion:
            ok, msg, values = self._run_external(req.action, value)
            res.success, res.message, res.values = ok, msg, values
        else:
            threading.Thread(target=self._run_external, args=(req.action, value),
                             daemon=True).start()
            res.success, res.message = True, f"'{req.action}' started on '{self._fitted}'"
        return res

    def _run_external(self, name, value):
        ext = self._ext
        try:
            ok, msg, values = ext.run(name, value) if ext is not None else \
                (False, f"'{name}': the tool was removed", [])
        except Exception as exc:          # the node's side failing in a way not foreseen
            ok, msg, values = False, f"'{name}' failed on '{self._fitted}': {exc}", []
        if ok and values:
            msg += ": " + ", ".join(_value_text(v) for v in values)
        with self._lock:
            self._busy = False
            self._last_action, self._last_ok = name, ok
            self._last_msg = "" if ok else msg
            self._last_values = values
        self._log(EventLog.LEVEL_INFO if ok else EventLog.LEVEL_WARN, msg)
        self._publish_state()
        return ok, msg, values

    def _run(self, name, act, steps=None):
        """One action, in order: set, then, squeeze, until, wait. (ok, message).

        steps: what it sets, in order, its argument already put in
        (schema.resolve_steps); None: the sheet's as written.
        """
        ok, msg = True, f"'{name}' done on '{self._fitted}'"
        stops = self._stop_count
        stopped = (f"'{name}' stopped on '{self._fitted}': the stop latched, each output "
                   "did its on_estop")
        try:
            if steps is None:
                steps, _why = schema.resolve_steps(act, self._outputs(), None)
            for targets in self._with_squeeze(act, steps or []):
                if self._stop_count != stops:
                    ok, msg = False, stopped
                    break
                targets = {k: self._clamp(self._outputs()[k], v) for k, v in targets.items()}
                if not targets:
                    continue
                took = self._move_time(targets)
                self._set_outputs(targets)
                self._publish_state()
                self._sleep(took)
                self._settle_gz()
            until = act.get("until") or {}
            if ok and self._stop_count != stops:
                ok, msg = False, stopped
            if ok and until:
                timeout = float(act.get("timeout", schema.DEFAULT_TIMEOUT))
                start = time.monotonic()
                while not all(self._condition(k, v) for k, v in until.items()):
                    if self._stop_count != stops:
                        ok, msg = False, stopped
                        break
                    if time.monotonic() - start > timeout:
                        waited = ", ".join(
                            f"{k} {str(v).lower() if isinstance(v, bool) else v}"
                            for k, v in until.items())
                        ok = False
                        msg = (f"'{name}' on '{self._fitted}' gave up after "
                               f"{timeout:g} s waiting for {waited}")
                        break
                    time.sleep(POLL)
            if ok:
                self._sleep(float(act.get("wait", 0.0)))
        except Exception as exc:     # a sheet that read right and still fails
            ok, msg = False, f"'{name}' failed on '{self._fitted}': {exc}"
        with self._lock:
            self._busy = False
            self._last_action, self._last_ok = name, ok
            self._last_msg = "" if ok else msg
        self._log(EventLog.LEVEL_INFO if ok else EventLog.LEVEL_WARN, msg)
        self._publish_state()
        return ok, msg

    def _with_squeeze(self, act, steps):
        """The steps of an action with its squeeze (`squeeze_us`) as one more:
        each servo it names pushed on from where the last step left it."""
        sq = (act or {}).get("squeeze_us") or {}
        if not sq or not steps:
            return list(steps)
        last = {}
        for targets in steps:
            last.update(targets)
        outs = self._outputs()
        push = {ch: schema.squeezed(outs[ch], self._clamp(outs[ch], last[ch]), us)
                for ch, us in sq.items() if ch in last and ch in outs}
        return list(steps) + ([push] if push else [])

    def _by_hand(self, req, res):
        """One channel set by hand: an output, or a simulated input forced."""
        name = req.channel
        res.action = ""
        if name in self._outputs():
            with self._lock:
                if self._busy:
                    res.success, res.message = False, "the tool is still busy"
                    return res
            ch = self._outputs()[name]
            value = self._clamp(ch, req.value)
            took = self._move_time({name: value})
            self._set_outputs({name: value})
            self._publish_state()
            if req.wait_for_completion:
                self._sleep(took)
            res.success = True
            res.message = f"{name} sent to {self._show(ch, value)}"
            return res
        if name in self._inputs():
            # Forcing is the simulator's: on the real arm an input is read.
            if not self._sim:
                res.success = False
                res.message = ("an input is forced only in the simulator: on the real "
                               "arm it is read")
                return res
            ch = self._inputs()[name]
            with self._lock:
                self._in[name] = self._clamp(ch, req.value)
                self._forced.add(name)
            self._publish_state()
            res.success = True
            res.message = f"{name} forced to {self._show(ch, self._in[name])}"
            return res
        res.success = False
        res.message = f"'{self._fitted}' has no channel '{name}'"
        res.supported = list(self._outputs()) + list(self._inputs())
        return res

    @staticmethod
    def _show(ch, value):
        if ch.get("signal") == "digital":
            return ch.get("when_active", "active") if value else \
                ch.get("when_inactive", "inactive")
        return f"{value:g} {ch.get('unit', '')}".strip()

    def _toggle_pair(self, actions):
        """The sheet's `toggle` pair, both of them actions it has; else []."""
        toggle = [str(a) for a in
                  ((self._spec or {}).get("actions") or {}).get("toggle") or []
                  if a in actions]
        return toggle if len(toggle) == 2 else []

    def _own_action(self, actions):
        """The action one press of "the tool" means now: (name, None) or (None, why).

        A tool that declares `toggle` alternates between its two. A tool on
        pins goes by WHERE ITS OUTPUTS ARE: the second when the first would
        change nothing (its outputs already where it sets them), the first
        otherwise. So a gripper that starts closed -- an output never set
        stands at the low end of its range, which is where Gazebo spawns the
        jaws and where the view draws them -- opens on the first press, and a
        jaw set by hand counts as well as one set by an action. An external
        tool's outputs are its node's, so it goes by the last action it did:
        the other one, the first from rest. A tool with a single action does
        that one. A tool with none has nothing to actuate, and one with
        several and no `toggle` cannot be guessed: both refuse and say why.
        """
        toggle = self._toggle_pair(actions)
        if toggle:
            if self._is_external():
                return (toggle[1] if self._last_action == toggle[0] else toggle[0]), None
            return (toggle[1] if self._already_there(actions[toggle[0]]) else toggle[0]), None
        if len(actions) == 1:
            return next(iter(actions)), None
        if not actions:
            return None, f"'{self._fitted}' has nothing to actuate"
        return None, (f"'{self._fitted}' has no action of its own: say which "
                      f"({', '.join(actions)})")

    def _already_there(self, act):
        """Whether an action on pins would change nothing: every output it sets
        is already set there (an argument at its default). An output never
        set, or left with no pulse, counts at the low end of its range."""
        outs = self._outputs()
        steps, _why = schema.resolve_steps(act, outs, None)
        targets = {}
        for step in self._with_squeeze(act, steps or []):
            targets.update(step)
        if not targets:
            return False
        for name, value in targets.items():
            ch = outs[name]
            now = self._out_target(name)
            if now is None:
                now = self._clamp(ch, (ch.get("range") or [0.0])[0]) \
                    if ch.get("signal") != "digital" else 0.0
            if abs(self._clamp(ch, value) - float(now)) > TOGGLE_TOLERANCE:
                return False
        return True

    def _srv_edit(self, req, res):
        """Check, save or delete a sheet. A refusal to CHANGE the library is
        logged; a check is not: the editor asks one at every pause in typing."""
        res = self._edit(req, res)
        if not res.success and req.op != EditTool.Request.OP_VALIDATE:
            first = f" -- {res.errors[0]}" if res.errors else ""
            self._log(EventLog.LEVEL_WARN, f"{res.message}{first}")
        return res

    def _edit(self, req, res):
        op = req.op
        if op in (EditTool.Request.OP_VALIDATE, EditTool.Request.OP_SAVE):
            return self._edit_save(req, res, save=(op == EditTool.Request.OP_SAVE))
        if op == EditTool.Request.OP_DELETE:
            return self._edit_delete(req, res)
        if op == EditTool.Request.OP_SAVE_ACTION:
            return self._edit_save_action(req, res)
        res.success, res.message = False, "unknown operation"
        return res

    def _edit_save(self, req, res, save):
        name = req.name.strip()
        # Every name but the one the sheet had: saving over itself is not a
        # clash, a new sheet or a rename onto another tool's name is.
        others = [n for n in self._sheets if n != req.previous]
        sheet, errors = schema.load_text(req.text)
        if not errors:
            errors = self._validate(name, sheet, others)
        if not errors:
            errors = self._load_model(sheet)[1]
        res.errors = errors
        if errors:
            res.success = False
            res.message = (f"the sheet of '{name}' has {len(errors)} error(s)" if save
                           else "the sheet has errors")
            return res
        if not save:
            res.success, res.message = True, "the sheet is right"
            return res
        try:
            self._write(name, req.text if req.text.endswith("\n") else req.text + "\n")
            if req.previous and req.previous != name and os.path.isfile(self._path(req.previous)):
                os.remove(self._path(req.previous))
        except OSError as exc:
            res.success, res.message = False, f"cannot write the sheet: {exc}"
            return res
        renamed_fitted = req.previous and req.previous == self._fitted and req.previous != name
        self._scan(force=True)
        if renamed_fitted:
            with self._lock:
                self._fitted = name
        if self._fitted == name:
            self._refit()
        res.success = True
        res.message = (f"'{req.previous}' saved as '{name}'"
                       if req.previous and req.previous != name else f"'{name}' saved")
        self._log(EventLog.LEVEL_INFO, res.message)
        return res

    def _edit_delete(self, req, res):
        name = req.name.strip()
        if name not in self._sheets:
            res.success, res.message = False, f"no tool '{name}' in the library"
            return res
        if name == self._fitted:
            res.success, res.message = False, f"'{name}' is fitted: remove it first"
            return res
        try:
            os.remove(self._path(name))
        except OSError as exc:
            res.success, res.message = False, f"cannot delete the sheet: {exc}"
            return res
        self._scan(force=True)
        res.success, res.message = True, f"'{name}' deleted"
        self._log(EventLog.LEVEL_INFO, res.message)
        return res

    def _edit_save_action(self, req, res):
        name = req.name.strip()
        if not self._fitted:
            res.success, res.message = False, "no tool fitted"
            return res
        if not schema.NAME.match(name) or name in schema.RESERVED:
            res.success, res.message = False, "an action's name is letters, digits, - and _"
            return res
        if name in ((self._spec.get("actions") or {})):
            res.success, res.message = False, f"'{self._fitted}' already has an action '{name}'"
            return res
        values = {}
        for ch_name, ch in self._outputs().items():
            v = self._out_target(ch_name)
            if v is None:
                continue
            values[ch_name] = bool(v) if ch.get("signal") == "digital" else round(v, 3)
        if not values:
            res.success = False
            res.message = "no output has a value yet: move them first"
            return res
        text, kept = schema.add_action(self._sheets[self._fitted]["text"], name, values)
        sheet, errors = schema.load_text(text)
        errors = errors or self._validate(self._fitted, sheet)
        if errors:
            res.success, res.errors = False, errors
            res.message = f"the action would leave the sheet of '{self._fitted}' wrong"
            return res
        try:
            self._write(self._fitted, text)
        except OSError as exc:
            res.success, res.message = False, f"cannot write the sheet: {exc}"
            return res
        self._scan(force=True)
        self._refit()
        res.success = True
        res.message = (f"action '{name}' added to '{self._fitted}'" if kept else
                       f"action '{name}' added to '{self._fitted}'; its sheet was written "
                       f"again whole and lost its comments")
        self._log(EventLog.LEVEL_INFO, res.message)
        return res

    # ------------------------------------------------------------------
    # The stop
    # ------------------------------------------------------------------
    def _on_link(self, msg):
        connected = msg.phase == LinkState.PHASE_CONNECTED
        if connected and self._reloading and not msg.reloading:
            self._initial_due = True      # the simulator gave the arm back
        self._connected, self._reloading = connected, bool(msg.reloading)
        self._on_link_port(msg)
        self._try_initial()

    def _on_link_port(self, msg):
        sim = msg.port == LinkState.SIM
        real = msg.port in (LinkState.USB, LinkState.WIFI)
        first = not self._port_heard
        self._port_heard = True
        if self._is_external() and (first or sim != self._sim):
            # Its node is told whether it runs in the simulator: started now,
            # or again when that changed.
            self._stop_external()
            self._sim = sim
            self._start_external()
        rising = real and not self._real
        if sim == self._sim and real == self._real and not first:
            return
        with self._lock:
            self._sim = sim
            # The driver: the firmware's on a real arm, the simulated one
            # otherwise. What was forced belonged to the simulator, and what
            # the board said, to the board.
            self._real = real
            self._status_at = None
            self._situation = None
            self._forced = set()
            self._in = {}
            self._default_inputs()
        if rising:
            self._send_config()
        self._publish_state()

    def _on_state(self, msg):
        self._mode = msg.mode
        latched = bool(msg.estop_latched)
        if latched and not self._estop and self._fitted:
            self._apply_estop()
        self._estop = latched
        enabled = bool(msg.drives_enabled)
        if enabled and not self._enabled:
            self._initial_due = True      # ENABLE: the power-on protocol's step
            self._send_config()           # the arm armed: the board gets the ports again
        self._enabled = enabled
        self._try_initial()

    def _initial_action(self):
        """The fitted sheet's `initial` action, or None."""
        name = ((self._spec or {}).get("actions") or {}).get("initial")
        return name if isinstance(name, str) else None

    def _try_initial(self):
        """Do the sheet's `initial` action, when it is due and can be done.

        BARC cannot read where a servo is: it only sends it pulses, and until
        it sends one it counts the output at the low end of its range, which
        need not be where the tool is. So a sheet may name an action that
        puts the tool in a known state (`initial: open` for a gripper), and
        it is done here whenever the two could have parted: the arm enabled
        (the power-on protocol: drives on, HOME, the tool's initial), the tool
        fitted, the simulator giving the arm back after a tool change -- and
        only with the arm enabled: a tool fitted to a DISABLED arm waits for
        ENABLE. It runs as any action does, logged; a part in the jaws is let
        go, which is the price of starting from a known state.
        """
        with self._lock:                  # callbacks run in parallel: decide once
            name = self._initial_action()
            if not self._initial_due or name is None or not self._fitted:
                return
            if not (self._connected and self._enabled) or self._reloading \
                    or self._estop or self._busy:
                return                    # due still: tried again when that changes
            if self._is_external() and (self._ext is None or not self._ext.ready):
                return                    # _tick tries again
            self._initial_due = False
        self._log(EventLog.LEVEL_INFO, f"'{name}' on '{self._fitted}', its sheet's initial "
                  "action: the tool and BARC start from a known state")
        req = ToolCommand.Request()
        req.action = name
        res = self._command(req, ToolCommand.Response())
        if not res.success and not res.action:
            self._log(EventLog.LEVEL_WARN, f"the initial action did not run: {res.message}")

    def _apply_estop(self):
        """Each output does what its sheet says when the stop latches, once.

        The stop STOPS the tool, it does not lock it (the owner, 2026-12-01):
        an action running ends (_run sees _stop_count change), and any later
        command is obeyed -- the operator may open the gripper from BARC. On
        the firmware driver the node does the on_estop on its own (ToolConfig)
        and obeys ToolOutputs again afterwards: here only where the outputs
        are is written down."""
        with self._lock:
            self._stop_count += 1
        if self._ext is not None:
            self._ext.cancel()        # its node stops by itself too
        targets = {}
        with self._lock:
            for name, ch in self._outputs().items():
                v = schema.estop_value(ch.get("on_estop", "hold"), ch.get("signal"))
                if v == "hold":
                    continue
                if v == "off":
                    if ch.get("signal") == "servo":
                        self._out[name] = None     # no pulse: the servo goes limp
                    elif ch.get("signal") == "pwm":
                        targets[name] = self._cal(ch).to_physical(0.0)
                    else:
                        targets[name] = 0.0
                else:
                    targets[name] = self._clamp(ch, v)
        if targets:
            self._set_outputs(targets, send=False)
        self._publish_state()

    # ------------------------------------------------------------------
    # State
    # ------------------------------------------------------------------
    def _channel(self, name, ch, direction):
        c = ToolChannel()
        c.name, c.direction = name, direction
        c.description = str(ch.get("description", ""))
        if direction == ToolChannel.STREAM:
            c.topic, c.type = str(ch.get("topic", "")), str(ch.get("type", ""))
            return c
        c.port, c.signal = str(ch.get("port", "")), str(ch.get("signal", ""))
        if direction == ToolChannel.OUTPUT:
            value = self._out_now(name)
            target = self._out_target(name)
            motion = self._out.get(name)
            c.moving = motion is not None and motion.moving()
        else:
            value = self._in.get(name)
            target = value
        c.known = value is not None
        if ch.get("signal") == "digital":
            c.when_active = str(ch.get("when_active", ""))
            c.when_inactive = str(ch.get("when_inactive", ""))
            c.range_min, c.range_max = 0.0, 1.0
            if value is not None:
                c.value = c.raw = 1.0 if value else 0.0
                c.target = 1.0 if target else 0.0
        else:
            c.unit = str(ch.get("unit", ""))
            c.range_min, c.range_max = (float(v) for v in ch["range"])
            if value is not None:
                c.value = float(value)
                c.raw = self._cal(ch).to_raw(value)
                c.target = float(target)
                # What the sheet says at these values (`if`), where it is
                # and where it was sent.
                c.value_says = schema.if_text(ch, value)
                c.target_says = schema.if_text(ch, target)
        c.forced = name in self._forced
        return c

    def _state_msg(self):
        m = ToolState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.simulated = self._sim
        with self._lock:
            m.busy = self._busy
            if not self._fitted:
                return m
            spec = self._spec or {}
            off, rpy, com, mass = self._mount()
            m.name = self._fitted
            info = spec.get("info") or {}
            m.description = str(info.get("description", ""))
            m.supply_v = float(info.get("supply_v", 0.0))
            m.tcp_offset.x, m.tcp_offset.y, m.tcp_offset.z = off
            m.tcp_rotation_rpy.x, m.tcp_rotation_rpy.y, m.tcp_rotation_rpy.z = rpy
            m.mass = mass
            m.com.x, m.com.y, m.com.z = com
            m.com_offset = math.sqrt(sum(v * v for v in com))
            if self._ports is not None and self._ports["payload_kg"]:
                m.payload_left = self._ports["payload_kg"] - mass
            for name, ch in self._outputs().items():
                m.channels.append(self._channel(name, ch, ToolChannel.OUTPUT))
            for name, ch in self._inputs().items():
                m.channels.append(self._channel(name, ch, ToolChannel.INPUT))
            for name, ch in (spec.get("streams") or {}).items():
                m.channels.append(self._channel(name, ch, ToolChannel.STREAM))
            actions = {k: v for k, v in (spec.get("actions") or {}).items()
                       if k not in schema.RESERVED}
            m.actions = list(actions)
            m.action_descriptions = [str((v or {}).get("description", ""))
                                     for v in actions.values()]
            m.action_args = [_arg_msg(v, self._outputs()) for v in actions.values()]
            m.action_saved = [(v or {}).get("saved") is True for v in actions.values()]
            own, _why = self._own_action(actions)
            m.toggle_next = own or ""
            m.toggle_pair = self._toggle_pair(actions)
            m.last_action = self._last_action
            m.last_action_ok = self._last_ok
            m.last_action_message = self._last_msg
            m.last_values = list(self._last_values)
            m.progress = -1.0
            if self._is_external():
                m.external = True
                ext = self._ext
                if ext is None:
                    m.node_status = "waiting for the port to start its node"
                else:
                    m.node_ready = ext.ready
                    m.node_status = ext.status()
                    m.values = ext.values()
                    m.progress = ext.progress
                    m.progress_status = ext.progress_status
        return m

    def _publish_state(self):
        self._state_pub.publish(self._state_msg())
        # The jaws where the outputs have them: an output moving, set by
        # hand or by an action, all come through here. In Gazebo they are
        # sent there too.
        self._drive_gz()
        self._publish_joints()

    def _publish_library(self):
        m = ToolLibrary()
        m.header.stamp = self.get_clock().now().to_msg()
        m.folder = self._lib_dir
        m.ports_file = self._ports_file
        if self._ports is not None:
            m.outputs = list(self._ports["outputs"])
            m.inputs = list(self._ports["inputs"])
            m.supply_v = list(self._ports["supply"])
            m.payload_kg = self._ports["payload_kg"]
        for name in sorted(self._sheets):
            e = self._sheets[name]
            entry = ToolEntry()
            entry.name, entry.text = name, e["text"]
            entry.valid = not e["errors"]
            entry.errors = list(e["errors"])
            sheet = e["sheet"] if isinstance(e["sheet"], dict) else {}
            info = sheet.get("info") if isinstance(sheet.get("info"), dict) else {}
            mount = sheet.get("mount") if isinstance(sheet.get("mount"), dict) else {}
            entry.description = str(info.get("description", ""))
            mass = mount.get("mass_kg", 0.0)
            entry.mass = float(mass) if isinstance(mass, (int, float)) else 0.0
            tcp = mount.get("tcp_mm")
            if schema._vec(tcp, 3):
                entry.tcp_mm = [float(v) for v in tcp]
                rpy = mount.get("rpy_deg", [0.0, 0.0, 0.0])
                if schema._vec(rpy, 3):
                    entry.rpy_deg = [float(v) for v in rpy]
            # What a routine made for this tool may call (routine_manager
            # checks its tool steps against it, fitted or not).
            acts = sheet.get("actions") if isinstance(sheet.get("actions"), dict) else {}
            entry.actions = [str(k) for k in acts if k not in schema.RESERVED]
            outs = sheet.get("outputs") if isinstance(sheet.get("outputs"), dict) else {}
            entry.action_args = ([_arg_msg(acts[k], outs) for k in entry.actions]
                                 if e["sheet"] is not None and not e["errors"] else [])
            if ext_sheet.is_external(sheet):
                entry.external = True
                if not e["errors"]:
                    entry.start = [f"{x.name}: {x.describe()}"
                                   for x in ext_sheet.start_entries(sheet)]
            m.tools.append(entry)
        self._lib_pub.publish(m)


def _value_text(v):
    shown = v.text or f"{v.value:g}"
    return f"{v.name} {shown}" + (f" {v.unit}" if v.unit else "")


def _arg_msg(act, outputs):
    """An action's argument as a ToolArg; has_arg false when it takes none."""
    m = ToolArg()
    arg = schema.action_arg(act, outputs)
    if arg is None:
        return m
    m.has_arg, m.unit, m.min, m.max = True, arg["unit"], arg["lo"], arg["hi"]
    if arg["default"] is not None:
        m.has_default, m.default_value = True, arg["default"]
    return m


def main(args=None):
    rclpy.init(args=args)
    node = ToolManager()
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
        # An external tool's node and driver go down with tool_manager.
        node._stop_external()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
