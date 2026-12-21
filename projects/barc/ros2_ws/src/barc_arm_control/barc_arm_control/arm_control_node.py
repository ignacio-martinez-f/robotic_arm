# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The trajectory server of the real arm, over the USB and WiFi ports.

WHY IT EXISTS
  motion_controller executes through /arm_controller/follow_joint_trajectory
  everything it moves the arm with: the trajectories MoveIt plans for it, its
  jog steps and its hold order. It is the action moveit_controllers.yaml
  names too. With the simulator, gz_ros2_control's joint trajectory
  controller serves it; with the real arm, this node does. Neither MoveIt nor
  motion_controller knows which of the two is at the other end.

  Neither the cable nor WiFi can carry a control loop at motor rate, so the
  arm is not sent set-points. Its firmware keeps a ring of samples and plays
  them back with its own clock (arm_interfaces holds the contract). This node
  turns each goal into that: it resamples the trajectory to a fixed period,
  cuts it into chunks, feeds the ring as it empties, and reports the end the
  way the firmware reports it.

  It is also the only node that talks to the firmware, so everything other
  nodes say to the firmware, or read from it, passes through here.

WHAT IT OWNS
  The trajectory on the arm: at most one executing, and at most one goal
  waiting for it to stop. A new goal preempts the one executing: STOP, wait
  for the firmware to hold, then execute the new one. The trajectory ids,
  growing, never 0 and never one the firmware already holds. How much is in
  flight: a chunk goes out only when the last status leaves room for a whole
  one after what was sent and not yet loaded.

  The host's emergency stop on its way to the firmware. The stop
  system_watchdog orders goes out from here: Estop, with a seq that grows
  also across restarts, repeated every estop_repeat while it holds. While the
  arm is stopped, by that order or by its physical button, the goal executing
  is aborted and new ones are refused: the firmware drops every chunk until
  the stop is released.

  Who the firmware is (its FirmwareInfo, one per session) and whether the arm
  may be armed (/arm_readiness).

WHAT IT READS
  <firmware_node>/exec_status   arm_interfaces/ExecStatus: flow control,
                                progress and the end. Its silence ends the goal.
                                stop and drives: the arm's emergency stop and
                                its drivers; checks_failed: the arming checklist.
  /joint_states                 where the arm is: the start of a trajectory
                                whose first point is not at t = 0, and the
                                feedback's actual.
  <firmware_node>/firmware_info FirmwareInfo, latched: who the firmware is;
                                a new one is a new session, which gets the
                                tool's configuration again.
  <firmware_node>/encoders      EncoderState: the answers to the zero and the
                                control mode, relayed whole to /arm_encoders.
  <firmware_node>/tool_status, <firmware_node>/console_out
                                relayed (see WHAT IT RELAYS).
  /arm_tool_config, /arm_tool_outputs, /arm_console_in
                                from the host's nodes, relayed to the firmware.

WHAT IT PUBLISHES
  <firmware_node>/trajectory_chunk   arm_interfaces/TrajectoryChunk
  <firmware_node>/exec_command       arm_interfaces/ExecCommand: STOP only
  <firmware_node>/estop              arm_interfaces/Estop, while the host's
                                     stop holds and on its release
  <firmware_node>/drives             arm_interfaces/Drives (a mask), on every
                                     order and again with the stop's period
                                     while any driver is on, ordered here or
                                     reported on by the arm (J2, J3 and J5
                                     holding after a stop)
  <firmware_node>/zero_joint         arm_interfaces/ZeroJoint
  <firmware_node>/control_mode       arm_interfaces/ControlMode, one per
                                     ~/set_control_mode that is not refused
  /arm_readiness                     ArmReadiness, latched: the firmware, its
                                     contract version against this BARC's, the
                                     arming checklist's failing checks and the
                                     drivers on. mode_manager refuses the
                                     arming while it is not ready; the GUI
                                     shows it.
  /ui/event_log                      startup, every result that is not
                                     SUCCESSFUL, and every change of the
                                     arm's stop or of its drives
  /node_heartbeat                    busy while a trajectory executes,
                                     degraded while the arm is stopped or
                                     any driver is off, naming them

WHAT IT RELAYS
  Because only this node talks to the firmware, these pass through it on
  fixed host topics (/arm_*), whatever the firmware's node is called:
    /arm_encoders      <- <firmware_node>/encoders      EncoderState, whole:
                       the control modes (closed_loop, closed_active,
                       contract 3) reach the GUI with the angles
    /arm_tool_config   -> <firmware_node>/tool_config   ToolConfig (kept here
                       and sent again to every new session)
    /arm_tool_outputs  -> <firmware_node>/tool_outputs  ToolOutputs
    /arm_tool_status   <- <firmware_node>/tool_status   ToolStatus
    /arm_console_in    -> <firmware_node>/console_in    std_msgs/String -> ConsoleLine
    /arm_console_out   <- <firmware_node>/console_out   ConsoleLine -> std_msgs/String
                       A line with seq 0 nobody asked for is the firmware's
                       own (the node's events, the CAN link, the stops it
                       made), also written to /ui/event_log as it arrives.
  /arm_fault (ArmFault) is not relayed: the firmware publishes it itself, as
  it does /joint_states.

WHAT IT SERVES
  /arm_controller/follow_joint_trajectory   control_msgs/FollowJointTrajectory
      SUCCESSFUL  the firmware played the last sample and holds, with no error
      ABORTED     with error_string: the arm stopped (its button or the
                  host's stop), the ring ran dry, a chunk refused, the status
                  silent, preempted, a bad goal
      CANCELED    after a cancel, once the firmware holds
  ~/estop   std_srvs/SetBool: true engages the host's stop, false releases it.
            system_watchdog calls it; it answers at once.
  ~/set_drives   barc_interfaces/SetDrives: which drivers are on, a mask
            (63 armed, 0 disarmed, another after one changed by hand).
            system_watchdog calls it from SystemState.drives; it answers at
            once, and the arm's answer is ExecStatus.drives.
  ~/zero_joint   barc_interfaces/ZeroJoint: set one encoder's zero; answers
            with the firmware's result (EncoderState), or after 3 s.
  ~/set_control_mode   barc_interfaces/SetControlMode: each joint open or
            closed loop, a mask (contract version 3). Refused here while the
            arm is armed or moving, or before the firmware said who it is and
            reported its encoders; otherwise ControlMode goes out and it
            answers with the firmware's result (EncoderState), or after 3 s.

WHAT IT DOES NOT DO
  Decide. It knows nothing of modes, jog, routines or IK, and never moves the
  arm on its own: with no goal it sends no trajectory. It never engages or
  releases the stop on its own either: it starts with no stop of its own and
  forwards what it is told, so a restart of this node never releases a stop
  the firmware still holds. It builds no ramp:
  stopping is the firmware's, along the samples it already has. It keeps no
  copy of the ring and retransmits nothing of its own beyond sending again
  from loaded_index when a chunk is plainly lost; a session that drops ends
  the goal, and the remedy is the same as for any failed goal: plan again.

WHERE ITS PARTS LIVE
  arm_control_node.py   this file: the header, the wiring, the status dispatch
  trajectory.py         executing a goal on the firmware's ring: accept,
                        preempt, feed chunks, report the end (TrajectoryMixin, Run)
  estop_drives.py       the host's stop and the drives order to the firmware,
                        their repetition, and the lines when the arm's stop or
                        drives change (EstopDrivesMixin)
  firmware_session.py   who the firmware is, the readiness, and the tool and
                        console relays (FirmwareSessionMixin)
  zero_and_mode.py      the encoder's zero and the control mode, and the
                        EncoderState relay that carries their answers
                        (ZeroModeMixin, mode_words)
  contract.py           constants of the firmware contract that blocks share
  readiness.py          pure: whether the arm may be armed, and the words for
                        stops, drivers, checks and the firmware
  resample.py           pure: a goal's points as samples at a fixed period
"""

import time

import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.qos import DurabilityPolicy

from arm_interfaces.msg import (ConsoleLine, ControlMode, Drives, EncoderState, Estop,
                                ExecCommand, ExecStatus, FirmwareInfo, ToolConfig,
                                ToolOutputs, ToolStatus, TrajectoryChunk, ZeroJoint)
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_interfaces.msg import ArmReadiness, EventLog
from barc_interfaces.srv import SetControlMode, SetDrives, ZeroJoint as ZeroJointSrv

from barc_arm_control.contract import ID_MAX
from barc_arm_control.estop_drives import EstopDrivesMixin
from barc_arm_control.firmware_session import FirmwareSessionMixin
from barc_arm_control.trajectory import TrajectoryMixin
from barc_arm_control.zero_and_mode import ZeroModeMixin


class ArmControl(TrajectoryMixin, EstopDrivesMixin, FirmwareSessionMixin,
                 ZeroModeMixin, Node):
    """The arm_control node: it gathers the partial classes of its modules.

    Its own body is only the wiring (every parameter, publisher, subscription,
    service, action and timer) and the dispatch of the firmware's status. The
    logic lives in the mixins listed in WHERE ITS PARTS LIVE; they share this
    node's state.
    """

    # ---- Wiring: every parameter, publisher, subscription, service, timer ----
    def __init__(self):
        super().__init__("arm_control")

        # The action motion_controller executes through. It is the name
        # moveit_controllers.yaml gives (arm_controller with action_ns
        # follow_joint_trajectory), the same the simulator's controller serves.
        self.declare_parameter("action_name", "/arm_controller/follow_joint_trajectory")
        # The firmware's node: its topics are private to it
        # (arm_interfaces). A parameter because the name is the firmware's.
        self.declare_parameter("firmware_node", "/barc_link_mock")
        # The arm's joints in the order a chunk carries them, always all six
        # (TrajectoryChunk.JOINT_COUNT). A goal may list them in any order.
        self.declare_parameter("joint_names", [
            "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"])
        # Time between samples [ms]. 10 ms follows MoveIt's curves closely
        # between samples the firmware joins with straight lines, and a chunk
        # of 32 is then 0.32 s of motion: a few chunks a second, which WiFi
        # carries with room to spare.
        self.declare_parameter("period_ms", 10)
        # How long the firmware's status may go quiet before the goal is
        # aborted [s]. It comes at 20 Hz: a second is twenty missing, the link
        # and not a slow message. Measured over WiFi, the longest gap is
        # 81 ms.
        self.declare_parameter("status_timeout", 1.0)
        # How long loaded_index may stand still behind what was sent before
        # the chunk it waits for counts as lost and is sent again [s]. Well
        # above the time a burst of chunks takes to go down the serial line,
        # well below the seconds of motion the ring holds ahead.
        self.declare_parameter("resend_after", 0.5)
        # How long a STOP may take to leave the firmware holding [s]: the
        # braking plus the link both ways. The firmware brakes each joint at
        # 90 % of its studied acceleration limit, so the braking takes |v|/a:
        # up to about 2.3 s for J2 at its top speed (2.09 rad/s at 0.9
        # rad/s^2). Past it the goal waiting behind the stop is aborted: the
        # arm did not answer.
        self.declare_parameter("stop_timeout", 4.0)
        # How often a STOP is repeated while the firmware still plays the
        # trajectory [s]. Commands and chunks travel on different topics with
        # no order between them, and a STOP that overtakes the first chunk
        # is ignored by a firmware that does not hold that trajectory yet.
        self.declare_parameter("stop_repeat", 0.2)
        # How far the first point of a trajectory that starts at t = 0 may be
        # from where the arm is [rad, any joint]. That point is the start, and
        # the firmware would play the difference in one period, a jump. MoveIt
        # refuses to execute beyond 0.01 on its side; past this, the
        # trajectory was planned for somewhere else.
        self.declare_parameter("start_tolerance", 0.05)
        # How often the host's stop is sent again while it holds [s]. A
        # micro-ROS subscription keeps nothing across a session that is
        # rebuilt, so a firmware that reconnects or reboots learns it is
        # stopped from the next repetition. Twice a second is well inside the
        # seconds a session takes to come back, and a few bytes on the link.
        self.declare_parameter("estop_repeat", 0.5)

        g = self.get_parameter
        self._names = list(g("joint_names").value)
        self._period_ms = int(g("period_ms").value)
        self._period = self._period_ms / 1000.0
        self._status_timeout = float(g("status_timeout").value)
        self._resend_after = float(g("resend_after").value)
        self._stop_timeout = float(g("stop_timeout").value)
        self._stop_repeat = float(g("stop_repeat").value)
        self._start_tolerance = float(g("start_tolerance").value)
        self._estop_repeat = float(g("estop_repeat").value)
        firmware = g("firmware_node").value.rstrip("/")
        self._firmware = firmware

        # What the firmware says, and when it arrived (monotonic): judged by
        # arrival, never by stamp, as the watchdog does. Read by every block.
        self._status = None
        self._status_at = 0.0
        # Where the arm is, in self._names order, and when it was read
        # (written by trajectory.py from /joint_states).
        self._position = None
        self._velocity = None
        self._position_at = 0.0

        # Trajectory block (trajectory.py).
        self._run = None       # the trajectory on the arm
        self._waiting = None   # the goal waiting for it to stop
        self._next_id = 1
        # The last STOP sent for a trajectory the firmware plays and no goal
        # here owns: its id and when (see _pump).
        self._orphan_stop = (0, 0.0)
        # Stop and drives block (estop_drives.py). The host's stop: whether it
        # holds, and the seq of the last order.
        # It starts released, and only _srv_estop changes it.
        self._estop = False
        self._estop_seq = 0
        # The drives as the host last ordered them (~/set_drives): a mask,
        # one bit per driver, and the seq of that order. It starts off: what
        # the firmware boots with.
        self._drives = Drives.DRIVES_NONE
        self._drives_seq = 0
        # Whether that order is BARC's arming (SetDrives.armed: mode_manager's
        # drives_enabled, forwarded by system_watchdog). Energised is not
        # armed: all six on by hand is not armed. The control mode is refused
        # here while armed: BARC's rule, the board obeys.
        self._armed = False
        # (stop, drives) of the last status, for the line on a change.
        self._arm_stop = None
        # Firmware session block (firmware_session.py). Who the firmware is,
        # this session (FirmwareInfo, latched), and the readiness last
        # published, to publish only on a change.
        self._info = None
        self._readiness = None
        # Zero and control mode block (zero_and_mode.py). The host's seq for
        # the zero and the zero orders waiting for their answer: seq ->
        # (future, joint).
        self._zero_seq = int(time.time()) & ID_MAX
        self._zero_waiting = {}
        # The control mode's, the same way: seq -> (future, mask). Its seq starts at the wall clock too: the firmware ignores a
        # seq not above the last one it handled since its boot.
        self._mode_seq = int(time.time()) & ID_MAX
        self._mode_waiting = {}
        # The last EncoderState: whether the firmware reports its encoders.
        self._encoders = None
        # The host's seq for the console lines sent to the firmware.
        self._console_seq = 0
        # The fitted tool's port configuration, as tool_manager last sent it:
        # sent again to every new session, which knows nothing.
        self._tool_config = None

        # Publishers and subscriptions of the trajectory block and the stop
        # and drives block: chunks and commands (trajectory.py), the stop and
        # the drives (estop_drives.py), the firmware's status and the arm's
        # joints (read by every block).
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        # Room for every chunk the ring can take at once, and the resend.
        chunks = QoSProfile(depth=32, reliability=ReliabilityPolicy.RELIABLE)
        self._chunk_pub = self.create_publisher(
            TrajectoryChunk, f"{firmware}/trajectory_chunk", chunks)
        self._command_pub = self.create_publisher(
            ExecCommand, f"{firmware}/exec_command", reliable)
        self._estop_pub = self.create_publisher(
            Estop, f"{firmware}/estop", reliable)
        self._drives_pub = self.create_publisher(
            Drives, f"{firmware}/drives", reliable)
        self.create_subscription(ExecStatus, f"{firmware}/exec_status",
                                 self._on_status, reliable)
        # Best effort takes a publisher of either reliability.
        self.create_subscription(JointState, "/joint_states", self._on_joints,
                                 qos_profile_sensor_data)

        # Firmware session block (firmware_session.py): who the firmware is
        # (latched, once a session), and whether the arm may be armed, for
        # mode_manager and the GUI.
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(FirmwareInfo, f"{firmware}/firmware_info",
                                 self._on_info, latched)
        self._readiness_pub = self.create_publisher(ArmReadiness, "/arm_readiness", latched)
        # The relays: arm_control is the only node that talks to the
        # firmware, so what other nodes say to it, or read from it, passes
        # through here on fixed host topics (/arm_*), whatever the
        # firmware's node is called. The zero, the control mode and the
        # encoders belong to zero_and_mode.py; the tool and the console to
        # firmware_session.py.
        self._zero_pub = self.create_publisher(ZeroJoint, f"{firmware}/zero_joint", reliable)
        self._mode_pub = self.create_publisher(
            ControlMode, f"{firmware}/control_mode", reliable)
        self._encoders_pub = self.create_publisher(EncoderState, "/arm_encoders", reliable)
        self.create_subscription(EncoderState, f"{firmware}/encoders",
                                 self._on_encoders, reliable)
        self._tool_config_pub = self.create_publisher(
            ToolConfig, f"{firmware}/tool_config", reliable)
        self._tool_outputs_pub = self.create_publisher(
            ToolOutputs, f"{firmware}/tool_outputs", reliable)
        self.create_subscription(ToolConfig, "/arm_tool_config", self._on_tool_config, latched)
        self.create_subscription(ToolOutputs, "/arm_tool_outputs",
                                 self._tool_outputs_pub.publish, reliable)
        self._tool_status_pub = self.create_publisher(ToolStatus, "/arm_tool_status", reliable)
        self.create_subscription(ToolStatus, f"{firmware}/tool_status",
                                 self._tool_status_pub.publish, reliable)
        self._console_pub = self.create_publisher(ConsoleLine, f"{firmware}/console_in", reliable)
        self._console_out_pub = self.create_publisher(String, "/arm_console_out", reliable)
        self.create_subscription(String, "/arm_console_in", self._on_console_in, reliable)
        self.create_subscription(ConsoleLine, f"{firmware}/console_out",
                                 self._on_console_out, reliable)

        self._log = EventLogger(self).log
        self._hb = Heartbeat(self)

        self._server = ActionServer(
            self, FollowJointTrajectory, g("action_name").value,
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel)
        self.create_service(SetBool, "~/estop", self._srv_estop)
        self.create_service(SetDrives, "~/set_drives", self._srv_set_drives)
        # The zero and the control mode wait (await) for the firmware's answer
        # (zero_and_mode.py), which only _on_encoders or their timeout timer
        # can give. rclpy holds a coroutine's callback group for as long as it
        # waits: in the node's default, mutually exclusive group nothing else
        # would run again -- neither the answer nor the timeout, nor
        # trajectories, the stop or the relays. Their own reentrant group
        # lets the rest run.
        waits = ReentrantCallbackGroup()
        self.create_service(ZeroJointSrv, "~/zero_joint", self._srv_zero_joint,
                            callback_group=waits)
        self.create_service(SetControlMode, "~/set_control_mode",
                            self._srv_set_control_mode, callback_group=waits)
        # The readiness (firmware_session.py) follows the status; this covers
        # the status going quiet, which no callback announces.
        self.create_timer(0.5, self._publish_readiness)
        # The flow of chunks follows the status; this timer covers what has
        # to happen between two of them: the first chunk, a lost chunk, a
        # STOP to repeat, a silence to notice (trajectory.py).
        self.create_timer(0.02, self._pump)
        # The host's stop and drives, sent again while they hold
        # (estop_drives.py).
        self.create_timer(self._estop_repeat, self._repeat_estop)

        self._log(EventLog.LEVEL_INFO,
                  f"arm_control ready: trajectories go to {firmware} at "
                  f"{self._period_ms} ms per sample")

    # ---- The firmware's status, which every block reads ----
    def _on_status(self, msg):
        """Store the firmware's status and let each block react to it.

        Called for every ExecStatus (20 Hz): it notes a change of the arm's
        stop or drives, refreshes the readiness, and runs the trajectory loop.
        """
        self._status = msg
        self._status_at = time.monotonic()
        self._note_arm_stop(msg)
        self._publish_readiness()
        self._pump()


def main(args=None):
    """Entry point: build the node, spin it, shut down."""
    rclpy.init(args=args)
    node = ArmControl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
