# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The trajectory server of the real arm, over the USB and WiFi ports.

WHY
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

WHAT IT OWNS
  The trajectory on the arm: at most one executing, and at most one goal
  waiting for it to stop. A new goal preempts the one executing: STOP, wait
  for the firmware to hold, then execute the new one. The trajectory ids,
  growing, never 0 and never one the firmware already holds. How much is in
  flight: a chunk goes out only when the last status leaves room for a whole
  one after what was sent and not yet loaded.

  The host's emergency stop on its way to the firmware. It is the only node
  that talks to the firmware, so the stop system_watchdog orders goes out
  from here: Estop, with a seq that grows also across restarts, repeated
  every estop_repeat while it holds. While the arm is stopped, by that order
  or by its physical button, the goal executing is aborted and new ones are
  refused: the firmware drops every chunk until the stop is released.

READS
  <firmware_node>/exec_status   arm_interfaces/ExecStatus: flow control,
                                progress and the end. Its silence ends the goal.
                                stop and drives: the arm's emergency stop and
                                its drivers; checks_failed: the arming checklist.
  /joint_states                 where the arm is: the start of a trajectory
                                whose first point is not at t = 0, and the
                                feedback's actual.

SERVES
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

CONTRACT VERSIONS 2 AND 3 (arm_interfaces)
  <firmware_node>/firmware_info   FirmwareInfo, latched: who the firmware
                                is; a new one is a new session, which gets
                                the tool's configuration again.
  /arm_readiness                ArmReadiness, latched, published here: the
                                firmware, its contract version against this
                                BARC's, the arming checklist's failing checks
                                and the drivers on. mode_manager refuses the
                                arming while it is not ready; the GUI shows it.
  Relays, because only this node talks to the firmware:
    /arm_encoders      <- <firmware_node>/encoders      EncoderState, whole:
                       the control modes (closed_loop, closed_active,
                       contract 3) reach the GUI with the angles
    /arm_tool_config   -> <firmware_node>/tool_config   ToolConfig (latched here)
    /arm_tool_outputs  -> <firmware_node>/tool_outputs  ToolOutputs
    /arm_tool_status   <- <firmware_node>/tool_status   ToolStatus
    /arm_console_in    -> <firmware_node>/console_in    std_msgs/String -> ConsoleLine
    /arm_console_out   <- <firmware_node>/console_out   ConsoleLine -> std_msgs/String
                       A line with seq 0 nobody asked for: the firmware's
                       own (the node's events, the CAN link, the stops it
                       made), also to /ui/event_log as it is written.
  /arm_fault (ArmFault) the firmware publishes itself, as /joint_states.

PUBLISHES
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
  /ui/event_log                      startup, every result that is not
                                     SUCCESSFUL, and every change of the
                                     arm's stop or of its drives
  /node_heartbeat                    busy while a trajectory executes,
                                     degraded while the arm is stopped or
                                     any driver is off, naming them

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
"""

import time

import numpy as np

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.task import Future

from arm_interfaces.msg import (ConsoleLine, ControlMode, Drives, EncoderState, Estop,
                                ExecCommand, ExecStatus, FirmwareInfo, ToolConfig,
                                ToolOutputs, ToolStatus, TrajectoryChunk, ZeroJoint)
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.qos import DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_interfaces.msg import ArmReadiness, EventLog

# The firmware's own lines (ConsoleLine seq 0) that are warnings: the rest
# go to the event log as information.
FIRMWARE_WARN_WORDS = ("refused", "lost", "silent", "does not follow", "fault",
                       "critical", "high", "out of range", "pressed", "not accepted",
                       "incomplete", "not a valid", "cut")
from barc_interfaces.srv import SetControlMode, SetDrives, ZeroJoint as ZeroJointSrv

from barc_arm_control import readiness
from barc_arm_control.resample import BadTrajectory, Trajectory

SPC = TrajectoryChunk.SAMPLES_PER_CHUNK
BUSY = (ExecStatus.STATE_FILLING, ExecStatus.STATE_PLAYING, ExecStatus.STATE_STOPPING)
# Results, as _finish() takes them.
SUCCEEDED, CANCELED, ABORTED = "succeeded", "canceled", "aborted"
ID_MAX = 0xFFFFFFFF
# How long a ZeroJoint may take to come back in EncoderState [s].
ZERO_TIMEOUT = 3.0
ZERO_RESULT = {
    EncoderState.ZERO_DONE: "set and saved",
    # The board obeys and reports (master-slave, the owner, 2026-12-01): it no
    # longer refuses for being armed, which is BARC's to decide; this code
    # now means it is not at rest.
    EncoderState.ZERO_REFUSED_ARMED: "refused: the arm is moving",
    EncoderState.ZERO_REFUSED_ENCODER: "refused: that encoder is not reading",
    EncoderState.ZERO_REFUSED_CAN: "refused: the CAN bus to the encoders' node is down",
    EncoderState.ZERO_REFUSED_JOINT: "refused: no such joint",
}
# How long a ControlMode may take to come back in EncoderState [s]: the
# firmware writes its flash before it answers, and EncoderState comes at 5 Hz
# and at once on a change.
MODE_TIMEOUT = 3.0
MODE_REFUSED = {
    EncoderState.MODE_REFUSED_ARMED: "the arm is moving",
    EncoderState.MODE_REFUSED_FLASH: "the board could not write its flash",
}


def mode_words(mask):
    """A closed-loop mask in words, for the operator.

    'every joint open loop', 'every joint closed loop', or the two lists:
    'closed loop J1, J2, J3, J5; open loop J4, J6'.
    """
    mask &= Drives.DRIVES_ALL
    if mask == 0:
        return "every joint open loop"
    if mask == Drives.DRIVES_ALL:
        return "every joint closed loop"
    closed = readiness.driver_words(mask)
    opened = readiness.driver_words(~mask & Drives.DRIVES_ALL)
    return f"closed loop {closed}; open loop {opened}"


class Run:
    """One goal, from the moment it is accepted until its result."""

    def __init__(self, handle, trajectory, queued_at):
        self.handle = handle
        self.trajectory = trajectory
        self.done = Future()
        self.queued_at = queued_at
        # Set when it starts on the arm.
        self.id = 0
        self.pos = None
        self.vel = None
        self.n = 0
        # The next sample to send, and when each chunk went out (by its
        # first_index).
        self.next = 0
        self.sent_at = {}
        # The firmware has reported this id: until then it may still be
        # showing the trajectory before, and only the first chunk goes out.
        self.seen = False
        # loaded_index as last seen, and when it last moved.
        self.loaded = -1
        self.loaded_at = 0.0
        self.executed = 0
        self.resent = 0
        # Why it is being stopped ("cancel" or "preempt"), and when the last
        # STOP went out.
        self.stopping = None
        self.stop_sent = 0.0
        # When it went on the arm, and the last status its feedback was
        # published for.
        self.started_at = 0.0
        self.fed = None
        # Queued while another trajectory was executing: see _start().
        self.preempts = False


class ArmControl(Node):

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
        # arrival, never by stamp, as the watchdog does.
        self._status = None
        self._status_at = 0.0
        # Where the arm is, in self._names order, and when it was read.
        self._position = None
        self._velocity = None
        self._position_at = 0.0

        self._run = None       # the trajectory on the arm
        self._waiting = None   # the goal waiting for it to stop
        self._next_id = 1
        # The last STOP sent for a trajectory the firmware plays and no goal
        # here owns: its id and when (see _pump).
        self._orphan_stop = (0, 0.0)
        # The host's stop: whether it holds, and the seq of the last order.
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
        # armed (the owner, 2026-12-01): all six on by hand is not armed. The
        # zero and the control mode are refused here while armed: BARC's
        # rule, the board obeys.
        self._armed = False
        # (stop, drives) of the last status, for the line on a change.
        self._arm_stop = None
        # Who the firmware is, this session (FirmwareInfo, latched), and the
        # readiness last published, to publish only on a change.
        self._info = None
        self._readiness = None
        # The host's seqs for the zero and the console, and the zero orders
        # waiting for their answer: seq -> (future, joint).
        self._zero_seq = int(time.time()) & ID_MAX
        self._zero_waiting = {}
        # The control mode's, the same way (contract 3): seq -> (future,
        # mask). Its seq starts at the wall clock too: the firmware ignores a
        # seq not above the last one it handled since its boot.
        self._mode_seq = int(time.time()) & ID_MAX
        self._mode_waiting = {}
        # The last EncoderState: whether the firmware reports its encoders.
        self._encoders = None
        self._console_seq = 0
        # The fitted tool's port configuration, as tool_manager last sent it:
        # sent again to every new session, which knows nothing.
        self._tool_config = None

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

        # Contract version 2 and later. Who the firmware is (latched, once a session),
        # and whether the arm may be armed, for mode_manager and the GUI.
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(FirmwareInfo, f"{firmware}/firmware_info",
                                 self._on_info, latched)
        self._readiness_pub = self.create_publisher(ArmReadiness, "/arm_readiness", latched)
        # The relays: arm_control is the only node that talks to the
        # firmware, so what other nodes say to it, or read from it, passes
        # through here on fixed host topics (/arm_*), whatever the
        # firmware's node is called.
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
        # The zero and the control mode wait (await) for the firmware's answer,
        # which only _on_encoders or their timeout timer can give. rclpy holds
        # a coroutine's callback group for as long as it waits: in the node's
        # default, mutually exclusive group nothing else would run again --
        # neither the answer nor the timeout, nor trajectories, the stop or
        # the relays. arm_control hung so on 2026-12-14 on a zero the board
        # had set and saved. Their own reentrant group lets the rest run.
        waits = ReentrantCallbackGroup()
        self.create_service(ZeroJointSrv, "~/zero_joint", self._srv_zero_joint,
                            callback_group=waits)
        self.create_service(SetControlMode, "~/set_control_mode",
                            self._srv_set_control_mode, callback_group=waits)
        # The readiness follows the status; this covers the status going
        # quiet, which no callback announces.
        self.create_timer(0.5, self._publish_readiness)
        # The flow of chunks follows the status; this timer covers what has
        # to happen between two of them: the first chunk, a lost chunk, a
        # STOP to repeat, a silence to notice.
        self.create_timer(0.02, self._pump)
        self.create_timer(self._estop_repeat, self._repeat_estop)

        self._log(EventLog.LEVEL_INFO,
                  f"arm_control ready: trajectories go to {firmware} at "
                  f"{self._period_ms} ms per sample")

    # ------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------
    def _on_status(self, msg):
        self._status = msg
        self._status_at = time.monotonic()
        self._note_arm_stop(msg)
        self._publish_readiness()
        self._pump()

    def _on_joints(self, msg):
        try:
            idx = [list(msg.name).index(n) for n in self._names]
        except ValueError:
            return
        self._position = np.array([msg.position[i] for i in idx])
        if len(msg.velocity) == len(msg.name):
            self._velocity = np.array([msg.velocity[i] for i in idx])
        self._position_at = time.monotonic()

    # ------------------------------------------------------------------
    # The action
    # ------------------------------------------------------------------
    def _on_goal(self, request):
        """Refuse a goal that is not a motion of this arm's joints.

        Refused here, before it preempts anything: a malformed goal must not
        stop the one executing.
        """
        try:
            Trajectory(self._names, request.trajectory)
        except BadTrajectory as exc:
            self._log(EventLog.LEVEL_WARN, f"trajectory refused: {exc}")
            return GoalResponse.REJECT
        # The firmware drops every chunk while it is stopped, so a goal
        # accepted now could only wait and fail. Refused, it says why at once.
        if self._stop_why(time.monotonic()) is not None:
            self._log(EventLog.LEVEL_WARN,
                      "trajectory refused: the arm is stopped: rearm first")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, handle):
        for run in (self._run, self._waiting):
            if run is not None and run.handle is handle:
                if run is self._run:
                    self._stop(run, "cancel")
                break
        return CancelResponse.ACCEPT

    async def _execute(self, handle):
        now = time.monotonic()
        run = Run(handle, Trajectory(self._names, handle.request.trajectory), now)
        if self._waiting is not None:
            self._finish(self._waiting, ABORTED,
                         "replaced by a newer trajectory before it started")
        self._waiting = run
        if self._run is not None:
            run.preempts = True
            self._stop(self._run, "preempt")
        self._pump()
        return await run.done

    # ------------------------------------------------------------------
    # The loop: everything happens here, on the executor's one thread
    # ------------------------------------------------------------------
    def _pump(self):
        now = time.monotonic()
        silent = self._status is None or now - self._status_at > self._status_timeout
        why = self._stop_why(now)
        if why is not None:
            # Stopped: the firmware has emptied the ring, or is about to, and
            # drops every chunk until the stop is released. Both goals end
            # here, saying so; the arm is still, or braking on its own.
            for run in (self._run, self._waiting):
                if run is not None:
                    self._finish(run, ABORTED, f"the arm is stopped ({why})")
        run = self._run
        if run is not None:
            if silent:
                age = now - self._status_at if self._status is not None else 0.0
                self._send_stop(run.id, now)
                self._finish(run, ABORTED,
                             f"the arm's status went quiet for {age:.1f} s at sample "
                             f"{run.executed} of {run.n}")
            else:
                self._step(run, now)
        if not silent:
            # A trajectory playing that no goal owns is stopped: one whose
            # first chunk arrived after its goal had already ended, or one
            # left playing by an earlier run of this node. Nothing here would
            # ever end it, and the arm must not move with nobody answering
            # for it.
            st = self._status
            owned = self._run is not None and self._run.id == st.trajectory_id
            if st.state in (ExecStatus.STATE_FILLING, ExecStatus.STATE_PLAYING) \
                    and not owned:
                self._send_stop(st.trajectory_id, now)
        if self._run is None and self._waiting is not None:
            self._start(self._waiting, now, silent)
        if why is not None:
            self._hb.degraded(f"the arm is stopped ({why})")
        elif not silent and self._status.drives != Drives.DRIVES_ALL:
            off = readiness.driver_words(~self._status.drives & Drives.DRIVES_ALL)
            self._hb.degraded("the arm's drives are de-energised" if off == "all"
                              else f"the arm's drivers {off} are de-energised")
        elif self._run is not None:
            self._hb.busy(f"executing trajectory {self._run.id}")
        else:
            self._hb.ok()

    # ------------------------------------------------------------------
    # The emergency stop
    # ------------------------------------------------------------------
    def _srv_estop(self, req, res):
        """Engage (true) or release (false) the host's stop on the arm.

        Forwarded, never decided here: system_watchdog calls it from
        mode_manager's estop_sw. A new order gets a new seq; engaging a stop
        that already holds sends it again with the same one. A release is
        always sent, also with no stop held here: a stop left in the firmware
        by an earlier run of this node goes with the next rearm.
        """
        engage = bool(req.data)
        if engage != self._estop or not engage:
            # Above the last one, and never below the wall clock in seconds:
            # a restarted node starts above every seq the one before it sent,
            # unless that one sent more than one order a second.
            self._estop_seq = max(self._estop_seq + 1, int(time.time())) & ID_MAX
        self._estop = engage
        self._send_estop()
        what = "stop" if engage else "stop release"
        self.get_logger().info(f"{what} sent to {self._firmware} (seq {self._estop_seq})")
        # The goals end now, not when the firmware reports the stop.
        self._pump()
        res.success = True
        res.message = f"{what} sent to {self._firmware}"
        return res

    def _srv_set_drives(self, req, res):
        """Which drivers are on (a mask): the power-on protocol, and one by hand.

        Forwarded, never decided here, like the stop: system_watchdog calls it
        from mode_manager's SystemState.drives (63 armed, 0 disarmed, another
        mask after a driver changed by hand). A new order gets a new seq; the
        same order again is sent with the same one. It answers at once; what
        the arm did about it comes back in ExecStatus.drives (logged on a
        change) and, when it refused, ExecStatus.checks_failed says why
        (/arm_readiness).
        """
        mask = int(req.mask) & Drives.DRIVES_ALL
        self._armed = bool(req.armed)
        if mask != self._drives:
            self._drives_seq = max(self._drives_seq + 1, int(time.time())) & ID_MAX
        self._drives = mask
        self._send_drives()
        what = f"drives {readiness.driver_words(mask)} on" if mask else "drives off"
        self.get_logger().info(f"{what} sent to {self._firmware} (seq {self._drives_seq})")
        res.success = True
        res.message = f"{what} sent to {self._firmware}"
        return res

    def _send_drives(self):
        self._drives_pub.publish(Drives(mask=self._drives, seq=self._drives_seq))

    def _repeat_estop(self):
        if self._estop:
            self._send_estop()
        # The last order again, the same seq: the firmware only confirms it
        # (DRIVES_REPEATED, nothing changes) and hears the host. Also while
        # the ARM reports a driver on that the host did not order -- J2, J3 and J5
        # holding after a stop, the host's order NONE (the owner, 2026-12-07):
        # without it, 3 s after the stop's release the firmware found the host
        # silent with J2, J3 and J5 on, and stopped again (STOP_HOST_SILENT).
        arm_on = self._status is not None and self._status.drives != Drives.DRIVES_NONE
        if self._drives != Drives.DRIVES_NONE or arm_on:
            self._send_drives()

    def _send_estop(self):
        self._estop_pub.publish(Estop(engage=self._estop, seq=self._estop_seq))

    def _stop_why(self, now):
        """Who holds the arm stopped, in words, or None if nobody does.

        The host's own order counts from the moment it is given; the
        firmware's word only while its status is fresh: a silent link is
        reported as silence, not as a stop.
        """
        stop = ExecStatus.STOP_HOST if self._estop else ExecStatus.STOP_NONE
        if self._status is not None and now - self._status_at <= self._status_timeout:
            stop |= self._status.stop
        if stop == ExecStatus.STOP_NONE:
            return None
        return readiness.stop_words(stop)

    def _note_arm_stop(self, st):
        """A line when the arm's stop or its drives change, as it reports them."""
        before = self._arm_stop or (ExecStatus.STOP_NONE, Drives.DRIVES_ALL)
        self._arm_stop = (st.stop, st.drives)
        if st.stop != before[0]:
            if st.stop == ExecStatus.STOP_NONE:
                self._log(EventLog.LEVEL_INFO, "the arm's stop is released")
            else:
                self._log(EventLog.LEVEL_WARN,
                          f"the arm is stopped ({readiness.stop_words(st.stop)})")
        if st.drives != before[1]:
            on = readiness.driver_words(st.drives)
            if st.drives == Drives.DRIVES_ALL:
                self._log(EventLog.LEVEL_INFO, "the arm's drives are energised")
            elif st.drives == Drives.DRIVES_NONE:
                self._log(EventLog.LEVEL_WARN, "the arm's drives are de-energised")
            else:
                self._log(EventLog.LEVEL_WARN, f"the arm's drivers energised: {on} only")

    # ------------------------------------------------------------------
    # Contract versions 2 and 3: who the firmware is, the readiness, the
    # relays, the zero and the control mode
    # ------------------------------------------------------------------
    def _on_info(self, msg):
        """A session opened: who the firmware is. What a new session needs."""
        self._info = msg
        words = readiness.firmware_words(msg)
        if msg.contract_version != readiness.CONTRACT_VERSION:
            self._log(EventLog.LEVEL_ERROR,
                      f"the arm's firmware is {words}; this BARC speaks contract "
                      f"{readiness.CONTRACT_VERSION}: it will not be armed")
        else:
            self._log(EventLog.LEVEL_INFO, f"the arm's firmware is {words}")
        # A firmware that rebooted knows nothing of the tool.
        if self._tool_config is not None:
            self._tool_config_pub.publish(self._tool_config)
        self._publish_readiness()

    def _publish_readiness(self):
        """/arm_readiness, latched, on every change of what it says."""
        fresh = (self._status is not None
                 and time.monotonic() - self._status_at <= self._status_timeout)
        ready, reason, checks = readiness.judge(self._info, self._status, fresh)
        msg = ArmReadiness()
        msg.firmware_known = self._info is not None
        msg.contract_expected = readiness.CONTRACT_VERSION
        if self._info is not None:
            msg.firmware = readiness.firmware_words(self._info)
            msg.contract_version = self._info.contract_version
            msg.contract_ok = self._info.contract_version == readiness.CONTRACT_VERSION
        msg.checks_failed = checks
        msg.drives = self._status.drives if (fresh and self._status is not None) else 0
        msg.stop = self._status.stop if (fresh and self._status is not None) else 0
        msg.ready = ready
        msg.reason = reason
        key = (msg.firmware_known, msg.contract_ok, msg.firmware, tuple(checks),
               msg.drives, msg.stop, ready, reason)
        if key == self._readiness:
            return
        self._readiness = key
        msg.header.stamp = self.get_clock().now().to_msg()
        self._readiness_pub.publish(msg)

    def _on_encoders(self, msg):
        self._encoders = msg
        self._encoders_pub.publish(msg)
        waiting = self._zero_waiting.pop(msg.zero_seq, None)
        if waiting is not None and not waiting[0].done():
            waiting[0].set_result(msg.zero_result)
        waiting = self._mode_waiting.pop(msg.mode_seq, None)
        if waiting is not None and not waiting[0].done():
            waiting[0].set_result(msg.mode_result)

    async def _srv_zero_joint(self, req, res):
        """Set one encoder's zero (the GUI asked "are you sure?" first).

        Sent as ZeroJoint with a new seq; answered when the firmware reports
        that seq in EncoderState, or after ZERO_TIMEOUT.
        """
        joint = int(req.joint)
        if not 1 <= joint <= readiness.JOINTS:
            res.success, res.message = False, f"no joint {joint}: 1 to {readiness.JOINTS}"
            return res
        # BARC's rule (the owner, 2026-12-08): at rest, armed or not -- the
        # zeros are set with the arm holding the posture, jogged there. Only
        # refused while it moves (the board refuses then too, and takes its
        # step counts to the new reading once the joint reads again).
        if self._moving():
            res.success = False
            res.message = f"J{joint} zero refused: the arm is moving, wait until it is still"
            self._log(EventLog.LEVEL_WARN, res.message)
            return res
        self._zero_seq = (self._zero_seq + 1) & ID_MAX
        seq = self._zero_seq
        future = Future()
        self._zero_waiting[seq] = (future, joint)
        self._zero_pub.publish(ZeroJoint(joint=joint, seq=seq))

        def expire():
            timer.cancel()
            if not future.done():
                self._zero_waiting.pop(seq, None)
                future.set_result(None)
        timer = self.create_timer(ZERO_TIMEOUT, expire)
        result = await future
        timer.cancel()
        self.destroy_timer(timer)
        if result is None:
            res.success = False
            res.message = f"J{joint} zero: the arm did not answer in {ZERO_TIMEOUT:.0f} s"
        else:
            res.success = result == EncoderState.ZERO_DONE
            res.message = f"J{joint} zero " + ZERO_RESULT.get(result, f"result {result}")
        self._log(EventLog.LEVEL_INFO if res.success else EventLog.LEVEL_WARN, res.message)
        return res

    def _mode_refused(self):
        """Why a ControlMode cannot go out now, in words, or None if it can.

        BARC's rule (master-slave, the owner, 2026-12-01): not while the arm
        is armed -- BARC's arming, SetDrives.armed, not the drivers' mask: all
        six on by hand is not armed -- nor while it moves, and never to a
        firmware that has not said who it is, speaks another contract or has
        not reported its encoders. The board obeys, and refuses only what it
        physically cannot do (moving, the flash).
        """
        if self._info is None:
            return "the arm's firmware has not said who it is (no FirmwareInfo)"
        if self._info.contract_version != readiness.CONTRACT_VERSION:
            return (f"the arm's firmware speaks contract {self._info.contract_version}, "
                    f"this BARC speaks {readiness.CONTRACT_VERSION}: flash a matching "
                    "firmware")
        if self._encoders is None:
            return "the arm has not reported its encoders yet"
        fresh = (self._status is not None
                 and time.monotonic() - self._status_at <= self._status_timeout)
        if self._armed:
            return "the arm is armed, disarm it first"
        if self._moving(fresh):
            return "the arm is moving: wait until it is still"
        return None

    def _moving(self, fresh=None):
        """A trajectory of ours running or waiting, or the board busy with one."""
        if fresh is None:
            fresh = (self._status is not None
                     and time.monotonic() - self._status_at <= self._status_timeout)
        return self._run is not None or self._waiting is not None or (
            fresh and self._status.state in BUSY)

    async def _srv_set_control_mode(self, req, res):
        """Each joint open or closed loop (contract 3), saved in the board.

        Sent as ControlMode with a new seq, unless refused here first;
        answered when the firmware reports that seq in EncoderState, or
        after MODE_TIMEOUT.
        """
        mask = int(req.closed_mask) & Drives.DRIVES_ALL
        why = self._mode_refused()
        if why is not None:
            res.success, res.message = False, f"control mode refused: {why}"
            self._log(EventLog.LEVEL_WARN, res.message)
            return res
        self._mode_seq = (self._mode_seq + 1) & ID_MAX
        seq = self._mode_seq
        future = Future()
        self._mode_waiting[seq] = (future, mask)
        self._mode_pub.publish(ControlMode(closed_mask=mask, seq=seq))

        def expire():
            timer.cancel()
            if not future.done():
                self._mode_waiting.pop(seq, None)
                future.set_result(None)
        timer = self.create_timer(MODE_TIMEOUT, expire)
        result = await future
        timer.cancel()
        self.destroy_timer(timer)
        if result is None:
            res.success = False
            res.message = f"control mode: the arm did not answer in {MODE_TIMEOUT:.0f} s"
        elif result == EncoderState.MODE_DONE:
            res.success = True
            res.message = f"control mode saved: {mode_words(mask)}"
        else:
            res.success = False
            res.message = "control mode refused: " + MODE_REFUSED.get(
                result, f"result {result}")
        self._log(EventLog.LEVEL_INFO if res.success else EventLog.LEVEL_WARN, res.message)
        return res

    def _on_tool_config(self, msg):
        """tool_manager's configuration of the ports: to the firmware, and kept."""
        self._tool_config = msg
        self._tool_config_pub.publish(msg)

    def _on_console_in(self, msg):
        """A console command (/arm_console_in) as one ConsoleLine, cut to its size."""
        data = msg.data.encode("ascii", "replace")[:ConsoleLine.MAX_LENGTH]
        self._console_seq = (self._console_seq + 1) & ID_MAX
        line = ConsoleLine(seq=self._console_seq, length=len(data))
        line.text = list(data) + [0] * (ConsoleLine.MAX_LENGTH - len(data))
        self._console_pub.publish(line)

    def _on_console_out(self, msg):
        n = min(int(msg.length), ConsoleLine.MAX_LENGTH)
        text = bytes(msg.text[:n]).decode("ascii", "replace")
        self._console_out_pub.publish(String(data=text))
        if msg.seq == 0:
            # The firmware speaking on its own (the hw variant, Stage 5):
            # what the node did or saw, the CAN link, the stops it made.
            level = (EventLog.LEVEL_WARN if any(w in text for w in FIRMWARE_WARN_WORDS)
                     else EventLog.LEVEL_INFO)
            self._log(level, text)

    def _start(self, run, now, silent):
        """Put the waiting goal on the arm, once the arm is still."""
        waited = now - run.queued_at
        if run.handle.is_cancel_requested:
            self._finish(run, CANCELED, "cancelled before it started")
            return
        if silent:
            if waited > self._status_timeout:
                self._finish(run, ABORTED,
                             f"no status from the arm in {self._status_timeout:.1f} s: "
                             "is its session open?")
            return
        st = self._status
        if st.state in BUSY:
            # Still stopping the trajectory before (_pump stops one that no
            # goal owns).
            if waited > self._stop_timeout:
                self._finish(run, ABORTED,
                             f"the arm did not stop the trajectory it held in "
                             f"{self._stop_timeout:.1f} s")
            return
        # A hold that preempted a trajectory is done: the firmware has already
        # brought the arm to rest along its path, and going back to where the
        # hold was asked would undo that braking.
        if run.preempts and run.trajectory.is_hold():
            self._finish(run, SUCCEEDED, "held where the stop left the arm")
            return
        if self._position is None or now - self._position_at > self._status_timeout:
            self._finish(run, ABORTED, "no /joint_states from the arm: where it is "
                         "is unknown")
            return
        if run.trajectory.starts_at_zero:
            gap = float(np.max(np.abs(run.trajectory.positions[0] - self._position)))
            if gap > self._start_tolerance:
                self._finish(run, ABORTED,
                             f"the trajectory starts {gap:.3f} rad from where the arm "
                             f"is; the most allowed is {self._start_tolerance:.3f}",
                             FollowJointTrajectory.Result.INVALID_GOAL)
                return
        run.pos, run.vel = run.trajectory.samples(self._position, self._period)
        run.n = len(run.pos)
        # Never an id the firmware holds: one it still holds with the same
        # number would take the new chunks as repeats.
        run.id = max(self._next_id, st.trajectory_id + 1)
        if run.id > ID_MAX:
            run.id = 1
        self._next_id = run.id + 1
        self._waiting = None
        self._run = run
        run.started_at = now
        self._step(run, now)

    def _step(self, run, now):
        """Follow the firmware's status for the trajectory on the arm."""
        st = self._status
        if st.trajectory_id == run.id:
            run.seen = True
        elif run.seen:
            self._finish(run, ABORTED,
                         f"the arm dropped the trajectory at sample {run.executed} of "
                         f"{run.n}: it now reports trajectory {st.trajectory_id}")
            return
        if not run.seen:
            # The firmware still shows the trajectory before, which is still.
            # Only the first chunk goes out until it takes this one: a later
            # chunk of a new id that arrived first would be REJECTED.
            if run.stopping is not None:
                if run.stopping == "cancel":
                    self._finish(run, CANCELED, "cancelled before it started")
                else:
                    self._finish(run, ABORTED,
                                 "preempted by a new trajectory before it started")
                return
            if st.state in BUSY:
                # One nobody owns, being stopped (_pump); the first chunk is
                # sent again once the arm is still.
                if now - run.started_at > self._stop_timeout:
                    self._finish(run, ABORTED, "another trajectory is playing on "
                                 "the arm and does not stop")
                return
            first = run.sent_at.get(0)
            if first is None or now - first > self._resend_after:
                self._send_chunk(run, 0, now)
                run.next = min(SPC, run.n)
            return

        run.executed = min(st.executed_index, run.n)
        if st.state in (ExecStatus.STATE_FILLING, ExecStatus.STATE_PLAYING):
            if run.stopping is not None:
                if now - run.stop_sent > self._stop_repeat:
                    self._send_stop(run.id, now)
                    run.stop_sent = now
            else:
                self._upload(run, st, now)
            self._feedback(run)
        elif st.state == ExecStatus.STATE_STOPPING:
            self._feedback(run)
        elif st.state == ExecStatus.STATE_HOLDING:
            self._feedback(run)
            self._ended(run, st)

    def _upload(self, run, st, now):
        """Send chunks while the ring has room for a whole one."""
        loaded = st.loaded_index
        if loaded != run.loaded:
            run.loaded, run.loaded_at = loaded, now
        # A chunk lost on the way: loaded_index stands still behind what went
        # out, and the chunk it waits for left long enough ago. The firmware
        # drops everything after it, so everything after it goes again.
        sent = run.sent_at.get(loaded)
        if (loaded < run.next and sent is not None
                and now - sent > self._resend_after
                and now - run.loaded_at > self._resend_after):
            run.next = loaded
            run.resent += 1
            self.get_logger().info(
                f"trajectory {run.id}: sample {loaded} not loaded, sending again from it")
        room = st.free_slots - (run.next - loaded)
        while run.next < run.n and room >= SPC:
            count = self._send_chunk(run, run.next, now)
            run.next += count
            room -= count

    def _ended(self, run, st):
        """The firmware holds: say how the trajectory ended."""
        where = f"at sample {run.executed} of {run.n}"
        error = st.error
        if error == ExecStatus.ERROR_NONE and run.executed >= run.n - 1:
            self._finish(run, SUCCEEDED, "")
        elif error == ExecStatus.ERROR_STOPPED and run.handle.is_cancel_requested:
            self._finish(run, CANCELED, f"cancelled {where}")
        elif error == ExecStatus.ERROR_STOPPED and run.stopping == "preempt":
            self._finish(run, ABORTED, f"preempted by a new trajectory {where}")
        elif error == ExecStatus.ERROR_STOPPED:
            self._finish(run, ABORTED,
                         f"the arm stopped {where} on a stop this node did not send")
        elif error == ExecStatus.ERROR_UNDERRUN:
            self._finish(run, ABORTED,
                         f"the arm's ring ran dry {where}: the chunks did not arrive "
                         "in time")
        elif error == ExecStatus.ERROR_ESTOP:
            self._finish(run, ABORTED, f"the arm's physical stop was pressed {where}")
        elif error == ExecStatus.ERROR_REJECTED:
            self._finish(run, ABORTED, f"the arm refused a chunk {where}")
        else:
            self._finish(run, ABORTED, f"the arm holds {where} with error {error}")

    # ------------------------------------------------------------------
    # Outputs
    # ------------------------------------------------------------------
    def _send_chunk(self, run, first, now):
        count = min(SPC, run.n - first)
        msg = TrajectoryChunk()
        msg.trajectory_id = run.id
        msg.first_index = first
        msg.period_ms = self._period_ms
        msg.last = first + count >= run.n
        msg.count = count
        joints = len(self._names)
        position = np.zeros(SPC * joints, dtype=np.float32)
        velocity = np.zeros(SPC * joints, dtype=np.float32)
        position[:count * joints] = run.pos[first:first + count].reshape(-1)
        velocity[:count * joints] = run.vel[first:first + count].reshape(-1)
        msg.position = position
        msg.velocity = velocity
        self._chunk_pub.publish(msg)
        run.sent_at[first] = now
        return count

    def _send_stop(self, trajectory_id, now):
        if trajectory_id == 0:
            return
        if self._run is None or self._run.id != trajectory_id:
            # One nobody here owns: not more often than a goal's own.
            last_id, last_at = self._orphan_stop
            if last_id == trajectory_id and now - last_at < self._stop_repeat:
                return
            self._orphan_stop = (trajectory_id, now)
        self._command_pub.publish(ExecCommand(command=ExecCommand.COMMAND_STOP,
                                              trajectory_id=trajectory_id))

    def _stop(self, run, why):
        """Stop the trajectory on the arm; its result comes when it holds."""
        if run.stopping is None:
            run.stopping = why
        if run.seen:
            now = time.monotonic()
            self._send_stop(run.id, now)
            run.stop_sent = now

    def _feedback(self, run):
        # Once per status: the timer calls in between with nothing new.
        if run.fed is self._status:
            return
        run.fed = self._status
        k = min(run.executed, run.n - 1)
        fb = FollowJointTrajectory.Feedback()
        fb.header.stamp = self.get_clock().now().to_msg()
        fb.joint_names = list(self._names)
        fb.desired.positions = [float(x) for x in run.pos[k]]
        fb.desired.velocities = [float(x) for x in run.vel[k]]
        t = k * self._period
        fb.desired.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        if self._position is not None:
            fb.actual.positions = [float(x) for x in self._position]
            fb.error.positions = [float(d - a) for d, a in zip(run.pos[k], self._position)]
            if self._velocity is not None:
                fb.actual.velocities = [float(x) for x in self._velocity]
        run.handle.publish_feedback(fb)

    def _finish(self, run, outcome, text,
                code=FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED):
        """End a goal: its state, its result, and a line if it did not succeed."""
        if run.done.done():
            return
        result = FollowJointTrajectory.Result()
        result.error_string = text
        if outcome == SUCCEEDED:
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            run.handle.succeed()
        elif outcome == CANCELED and run.handle.is_cancel_requested:
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            run.handle.canceled()
            self._log(EventLog.LEVEL_INFO, f"trajectory {text}")
        else:
            result.error_code = code
            run.handle.abort()
            self._log(EventLog.LEVEL_WARN, f"trajectory aborted: {text}")
        if run.resent:
            self.get_logger().info(
                f"trajectory {run.id}: sent again from a lost chunk {run.resent} time(s)")
        if self._run is run:
            self._run = None
        if self._waiting is run:
            self._waiting = None
        run.done.set_result(result)


def main(args=None):
    rclpy.init(args=args)
    node = ArmControl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
