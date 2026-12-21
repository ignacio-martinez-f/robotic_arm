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

  A tools.yaml found beside the library (the single-file format) is turned
  into sheets the first time, and kept beside them as tools.yaml.migrated.
  A machine with nothing gets the examples of projects/barc/config/tools/.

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

SUBSCRIBES
  /system_state  SystemState, latched: the stop latching and the arm enabled
  /link_state    LinkState, latched: which port is open (simulated or firmware)
  /arm_tool_status  ToolStatus: the firmware's ports as the board has them, 10 Hz
  /tool_state_broadcaster/joint_states  JointState: where the tool's joints are
                     in Gazebo (what the 3D view draws)

PUBLISHES
  /tool_state    ToolState, latched, on every change and every 2 s
  /tool_library  ToolLibrary, latched, on every change of the library
  /tool_description  String, latched: the fitted tool's URDF for RViz, hung
                     from end_efector; with no model, end_efector alone
  /arm_tool_config   ToolConfig, latched: the ports for the fitted tool
  /arm_tool_outputs  ToolOutputs: each `set`, on the firmware driver
  /tool_controller/joint_trajectory  JointTrajectory: the tool's joints, in Gazebo
  /tf_static, /node_heartbeat, /ui/event_log

WHAT IT DOES NOT DO
  It never moves the arm and never decides when to act. motion_controller
  calls it between motion segments, because the arm has to be still to close a
  gripper on something.

WHERE THINGS ARE (this folder, one line per file)
  tool_manager_node.py  this file: the header, the wiring, main
  library.py        the folder of sheets, the arm's ports, the 2 s timer
  editing.py        ~/edit_tool: check, save, rename, delete a sheet
  fitting.py        ~/set_tool, fit, refit, an external tool's node
  tcp.py            end_efector -> tcp on /tf_static, the planner's file
  model_view.py     /tool_description, the model's joints, Gazebo's side
  channels.py       outputs and inputs, clamping, travel time, setting outputs
  firmware_driver.py  /arm_tool_config, /arm_tool_outputs, /arm_tool_status
  actions.py        ~/command: running an action, one channel by hand
  own_action.py     which action one press of "the tool" means
  link.py           /link_state: simulated or firmware driver
  stop.py           /system_state: the stop latching, the arm enabled
  initial.py        the sheet's `initial` action
  messages.py       /tool_state and /tool_library
  motion.py         _Motion: an output on its way (pure, no ROS)
  tool_schema.py    the one definition of the sheet format (pure, no ROS)
  firmware.py       sheet values to the firmware's raw values and back (pure)
  external.py       an external tool: its node's processes and readiness
"""

import os
import threading

from barc_tool_sdk import processes

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster

from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory

from barc_utils.eventlog import EventLogger
from barc_utils.fitted import read_fitted
from barc_utils.heartbeat import Heartbeat
from barc_utils.paths import repo_root, resolve
from barc_utils.qos import LATCHED
from barc_interfaces.msg import EventLog, LinkState, SystemState, ToolLibrary, ToolState
from barc_interfaces.srv import EditTool, SetTool, ToolCommand
from arm_interfaces.msg import ToolConfig, ToolOutputs, ToolStatus

from barc_tool_manager.actions import ActionsMixin
from barc_tool_manager.library import LibraryMixin
from barc_tool_manager.editing import EditingMixin
from barc_tool_manager.fitting import FittingMixin
from barc_tool_manager.tcp import TcpMixin
from barc_tool_manager.model_view import ModelViewMixin
from barc_tool_manager.channels import ChannelsMixin
from barc_tool_manager.firmware_driver import FirmwareDriverMixin
from barc_tool_manager.own_action import OwnActionMixin
from barc_tool_manager.link import LinkMixin
from barc_tool_manager.stop import StopMixin
from barc_tool_manager.initial import InitialMixin
from barc_tool_manager.messages import MessagesMixin

# How often /tool_state goes out while an output is on its way [s].
MOVING_PERIOD = 0.05
# In Gazebo: how often the view looks at where the tool's joints are [s].
GZ_DRAW_PERIOD = 0.1


class ToolManager(LibraryMixin, EditingMixin, FittingMixin, TcpMixin, ModelViewMixin,
                  ChannelsMixin, FirmwareDriverMixin, ActionsMixin, OwnActionMixin, LinkMixin,
                  StopMixin, InitialMixin, MessagesMixin, Node):
    """The tool manager node: the library of sheets, the fitted tool and its channels.

    The behaviour lives in the mixins named in the header ("WHERE THINGS ARE");
    this class holds the shared state and the wiring.
    """

    # ---- Wiring: every parameter, publisher, subscription, service, timer ----
    def __init__(self):
        super().__init__("tool_manager")

        # The folder of sheets. Empty falls through to BARC_TOOL_LIBRARY and
        # then the data folder's tools/; the launch file passes it.
        self.declare_parameter("library_dir", "")
        # The arm's ports. Empty: the repo's projects/barc/config/tool_ports.yaml.
        self.declare_parameter("ports_file", "")
        # The examples a starter library is made from. Empty: the repo's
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
        # not lock it.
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
        # Handler: _on_gz_joints (model_view.py) keeps what the joints reached.
        self.create_subscription(JointState, "/tool_state_broadcaster/joint_states",
                                 self._on_gz_joints, 10, callback_group=cb)
        # Timer, every GZ_DRAW_PERIOD: _follow_gz draws and drives the joints.
        self.create_timer(GZ_DRAW_PERIOD, self._follow_gz, callback_group=cb)

        # Services, each handler in the file of its responsibility: ~/command in
        # actions.py, ~/set_tool in fitting.py, ~/edit_tool in editing.py.
        self.create_service(ToolCommand, "~/command", self._srv_command, callback_group=cb)
        self.create_service(SetTool, "~/set_tool", self._srv_set_tool, callback_group=cb)
        self.create_service(EditTool, "~/edit_tool", self._srv_edit, callback_group=cb)
        # The stop: each output does what its sheet says (on_estop) when it
        # latches, once; a running action ends. The firmware does the same on
        # its own; the simulated driver does it here. Afterwards the tool is
        # worked by hand as usual (~/command), stop or no stop.
        # Handler: _on_state (stop.py).
        self.create_subscription(SystemState, "/system_state", self._on_state, LATCHED,
                                 callback_group=cb)
        # The port: forcing an input is the simulator's, never the real arm's.
        # Handler: _on_link (link.py).
        self.create_subscription(LinkState, "/link_state", self._on_link, LATCHED,
                                 callback_group=cb)
        # The firmware driver, through arm_control (the only node that talks
        # to the firmware): the ports' configuration, latched, which
        # arm_control sends again to every new session; each `set`; and the
        # board's ports as it has them, 10 Hz.
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._cfg_pub = self.create_publisher(ToolConfig, "/arm_tool_config", LATCHED)
        self._outs_pub = self.create_publisher(ToolOutputs, "/arm_tool_outputs", reliable)
        # Handler: _on_tool_status (firmware_driver.py).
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
        # Timer, every 2 s: _tick (library.py) rescans the folder and republishes.
        self.create_timer(2.0, self._tick, callback_group=cb)
        # While an output is on its way, its position goes out as it changes.
        self._was_moving = False
        # Timer, every MOVING_PERIOD: _animate (messages.py) publishes it.
        self.create_timer(MOVING_PERIOD, self._animate, callback_group=cb)

        self._log(EventLog.LEVEL_INFO,
                  f"tool_manager ready; library {self._lib_dir}: {len(self._sheets)} "
                  f"tool(s), fitted: {self._fitted or 'none'}")

    # Where each responsibility lives: see "WHERE THINGS ARE" in the header.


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
