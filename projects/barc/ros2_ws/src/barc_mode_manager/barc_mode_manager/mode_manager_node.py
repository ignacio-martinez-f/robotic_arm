# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Execution state and authority for the arm.

This node decides WHAT THE SYSTEM WILL ACCEPT and reports WHAT IT IS DOING, on
/system_state. It is the only place where that policy lives, so no other node
has to re-derive it: they read the flags and obey.

WHY
  It AUTHORISES, it never commands motion, which keeps "who moved the arm"
  answerable with a single node: motion_controller. The state is REPORTED, not
  granted, the way a CNC controller reports Idle / Run / Jog instead of asking
  for a mode before a G1. IDLE is the base state; asking for the work selects
  the others, and they end on their own.

      IDLE ---- a jog step ------> JOG   ---- increment done ----> IDLE
      IDLE ---- a goal ---------->  MOVE ---- destination reached -> IDLE
      IDLE ---- a routine --------->  AUTO ---- routine finished -----> IDLE
      IDLE <--- set_mode --------> TEACH  (the one state you ask for)
      IDLE ---- another tool ----> TOOL_CHANGE -- planner has it --> IDLE

  TOOL_CHANGE holds while move_group plans for a tool that is no longer on
  the arm: motion_controller compares the planner's TCP with the fitted tool's
  (/execution_state `model`) and link_manager relaunches move_group with the
  new one. Nothing is authorised meanwhile, as while the arm moves, and only
  the stop gets through. One that lasts tool_change_timeout is an alarm.

  What it decides is whether the work may START AT ALL: no port, a lost link,
  an estop or a blocking alarm refuse every request, and that refusal is the
  authority.

WHAT IT OWNS
  * the reported execution state, and the base state to return to
  * which input source may drive the arm right now
  * the estop latch and the alarm
  * the reference frame jog and cartesian goals are expressed in
  * the work spaces and their zeros, and the machine origin
  * where the arm is in each system: BPos, MPos and WPos (/arm_position)

WHAT IT READS
  * /execution_state (ExecutionState) from motion_controller: what the arm is
    doing. The reported state follows from it.
  * /link_ok (std_msgs/Bool) from system_watchdog: is the arm reachable. It
    EXPIRES after link_timeout: silence is not consent.
  * /estop_button (std_msgs/Bool, latched) from system_watchdog: the PHYSICAL
    button. Mirrored, never written: ROS cannot release a mushroom.
  * /link_state (LinkState, latched) from link_manager: the port and how far
    the connection got. NO_PORT and DISCONNECTED are derived from it and
    outrank everything else. A new `session` empties the tf buffer.
  * /active_alarms (ActiveAlarms, latched) from system_watchdog, for one thing
    only: to withdraw a standing NOTICE whose cause has left the list.
  * tf, base frame to tcp_frame and to flange_frame: for a work zero and for
    /arm_position

WHAT IT SERVES
  ~/set_mode, ~/set_reference_frame, ~/set_work_space, ~/estop, ~/rearm,
  ~/raise_alarm, ~/clear_alarm, ~/set_zero, ~/clear_zero

WHAT IT PUBLISHES
  * /system_state (SystemState, latched), on every change and at publish_rate
  * /arm_position (ArmPosition) at position_rate: the TCP from base_link
    (BPos), the flange from the machine zero (MPos) and the TCP from the active
    zero (WPos). Computed here, once, so no interface does sums of its own.
  * /tf_static: the machine zero (machine_frame, the flange at HOME), WPos0
    (work_0, the TCP at HOME) and every marked work zero (work_1 .. work_N)
    as frames hanging from the base frame. Goals, the jog and routines are
    resolved through them in TF.
  * /ui/event_log (EventLog), one line per transition and per decision
  * /node_heartbeat

EACH ALARM FOLLOWS ITS SOURCE, THE STOP FOLLOWS THE OPERATOR
  Closing the port is not a verdict on the arm. On a Close the operator asked
  for (NO_PORT reached from DISCONNECTING or FAILED) the ARM's alarms
  (encoders, limits, homing, tilt, driver, at any severity) and the port
  stack's (link_manager's ALARM_OTHER) are dropped, because their source is
  gone: a real arm that still has the fault reports it again when it comes
  back. The SYSTEM's (ROUTINE_INVALID, a core node down) stay. The stop is never
  dropped on a Close: it is a decision, and only rearm lowers it. A LINK_LOST
  is not a Close, and everything stays underneath until the link returns.

  A NOTICE blocks nothing, so it is shown and withdrawn on its own as soon as
  /active_alarms stops carrying its cause. HALT, BLOCK and DEENERGISE stay
  latched until clear_alarm.

WHAT IT DOES NOT DO
  * publish a trajectory, a jog or a goal
  * open, close or retry a port: that is link_manager's
  * detect faults: detectors raise them through ~/raise_alarm
  * arbitrate between the GUI and the pendant: that is input_router's
"""

import math
import time

from dataclasses import dataclass

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time

import numpy as np

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from tf2_ros import Buffer, TransformListener, TransformException

from geometry_msgs.msg import Pose, TransformStamped
from tf2_msgs.msg import TFMessage

from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_utils.qos import LATCHED
from barc_utils.rotations import matrix_to_quat, quat_to_matrix, rpy_to_matrix
from barc_interfaces.msg import (ActiveAlarms, ArmPosition, ArmReadiness, ExecutionState,
                                SystemState,
                                EventLog, LinkState, ToolState)
from barc_interfaces.srv import (SetMode, SetReferenceFrame, RaiseAlarm,
                                SetDriver, SetWorkSpace, SetZero)


# Every driver on: armed (arm_interfaces/Drives.DRIVES_ALL, one bit per joint).
DRIVES_ALL = 63
# J2 and J3 carry the arm's weight, J5 the wrist's: the firmware's
# DRIVES_HOLD_MASK, the drivers a stop never cuts.
DRIVES_HOLD = 0b010110
JOINTS = 6
# arm_interfaces/ExecStatus' silent stop sources, as /arm_readiness carries them.
STOP_HOST_SILENT = 4
STOP_CAN_SILENT = 8
STOP_FOLLOWING = 16

# How each mode is named in the log and in status_message. Machine vocabulary,
# the same in every language: barc_translator leaves these words alone.
MODE_NAMES = {
    SystemState.MODE_IDLE:  "IDLE",
    SystemState.MODE_JOG:   "JOG",
    SystemState.MODE_MOVE:  "MOVE",
    SystemState.MODE_ARRIVED: "ARRIVED",
    SystemState.MODE_UNREACHABLE: "UNREACHABLE",
    SystemState.MODE_AUTO:  "AUTO",
    SystemState.MODE_ESTOP: "ESTOP",
    SystemState.MODE_ALARM: "ALARM",
    SystemState.MODE_TEACH: "TEACH",
    SystemState.MODE_NO_PORT: "NO_PORT",
    SystemState.MODE_DISCONNECTED: "DISCONNECTED",
    SystemState.MODE_TOOL_CHANGE: "TOOL_CHANGE",
    SystemState.MODE_DISABLED: "DISABLED",
}

# How each port is named in status_message. Only for the text: the modes
# themselves do not depend on which port it is, so nothing else here branches
# on it.
PORT_NAMES = {
    LinkState.SIM: "SIM",
    LinkState.USB: "USB",
    LinkState.WIFI: "WIFI",
}

# Severity by how much it restricts, which is NOT the order the constants are
# numbered in: HALT is zero so that an unset field stops the arm. Compare
# through here, never with < and >.
SEVERITY_RANK = {
    SystemState.SEVERITY_NOTICE: 0,
    SystemState.SEVERITY_BLOCK: 1,
    SystemState.SEVERITY_HALT: 2,
    SystemState.SEVERITY_DEENERGISE: 3,
}

# The severity as the operator reads it in the alarm's log line.
SEVERITY_NAMES = {
    SystemState.SEVERITY_NOTICE: "notice",
    SystemState.SEVERITY_BLOCK: "blocking",
    SystemState.SEVERITY_HALT: "halt",
    SystemState.SEVERITY_DEENERGISE: "power cut",
}

# The cause by name, for the log and for an alarm raised without a detail.
ALARM_NAMES = {
    SystemState.ALARM_NONE:             "none",
    SystemState.ALARM_TILT:             "base tilt",
    SystemState.ALARM_JOINT_LIMIT:      "joint outside its travel",
    SystemState.ALARM_ENCODER_MISMATCH: "encoder mismatch",
    SystemState.ALARM_HOMING_FAILED:    "homing failed",
    SystemState.ALARM_ROUTINE_INVALID:    "routine holds unreachable points",
    SystemState.ALARM_OTHER:            "fault",
    SystemState.ALARM_ENCODER_LOST:     "encoder not reading",
    SystemState.ALARM_ENCODER_BUS:      "encoder bus down",
    SystemState.ALARM_DRIVER_FAULT:     "driver de-energised for no reason",
    SystemState.ALARM_ROUTINE_FAILED:   "routine failed",
}

# What clears each alarm, when the detector does not say something more
# specific. An alarm that reaches the operator without a way out is a machine
# that has stopped for reasons of its own, which is the thing GRBL's numbered
# alarms exist to avoid.
ALARM_ACTIONS = {
    SystemState.ALARM_TILT:
        "right the base and check its footing, then clear the alarm",
    SystemState.ALARM_JOINT_LIMIT:
        "move the joint back inside its travel and clear the alarm",
    SystemState.ALARM_ENCODER_MISMATCH:
        "check the motor coupling and redo the homing",
    SystemState.ALARM_HOMING_FAILED:
        "check the reference sensor and repeat the homing",
    SystemState.ALARM_ROUTINE_INVALID:
        "fix the points outside the limits or teach the routine again",
    SystemState.ALARM_ENCODER_LOST:
        "check that joint's encoder connector",
    SystemState.ALARM_ENCODER_BUS:
        "check the encoder bus and the node that reads it",
    SystemState.ALARM_DRIVER_FAULT:
        "check that driver's power supply and enable line",
    SystemState.ALARM_OTHER:
        "check the detail and clear the alarm",
    SystemState.ALARM_ROUTINE_FAILED:
        "read why in the detail, fix the routine or what it waits for, and clear the alarm",
}

# The ARM's causes: a requested Close drops them at any severity, DEENERGISE
# included, because their source is disconnected and the arm reports
# them again on the next port if they persist. The port stack's alarm goes with
# them: link_manager's ALARM_OTHER, recognised by its text
# (_is_link_manager_alarm).
ARM_CAUSES = (
    SystemState.ALARM_ENCODER_MISMATCH,
    SystemState.ALARM_ENCODER_LOST,
    SystemState.ALARM_ENCODER_BUS,
    SystemState.ALARM_JOINT_LIMIT,
    SystemState.ALARM_HOMING_FAILED,
    SystemState.ALARM_TILT,
    SystemState.ALARM_DRIVER_FAULT,
)

# The SYSTEM's causes stay on a Close: they do not depend on the port. Besides
# these, any ALARM_OTHER that is not link_manager's -- a core node not running
# or not answering, no /system_state -- (_is_system_alarm). An unnamed arm
# fault also travels as ALARM_OTHER; it stays with the system's because the
# number cannot tell them apart, and staying is the prudent side.
SYSTEM_CAUSES = (
    SystemState.ALARM_ROUTINE_INVALID,
)

# When two TCPs are the same one (_same_tcp): the planner's, as
# motion_controller reads it back, and the fitted tool's. The tool's file
# carries six decimals, so the same tool agrees to far less than this.
TCP_POS_TOL = 5e-4        # [m]
TCP_ANGLE_TOL = 0.002     # [rad]


def _same_tcp(a, b):
    """Whether two TCPs, x y z [m] roll pitch yaw [rad], are the same."""
    if len(a) != 6 or len(b) != 6:
        return False
    if math.dist(a[:3], b[:3]) > TCP_POS_TOL:
        return False
    rel = rpy_to_matrix(*a[3:]).T @ rpy_to_matrix(*b[3:])
    cos = (float(rel.trace()) - 1.0) / 2.0
    return math.acos(max(-1.0, min(1.0, cos))) <= TCP_ANGLE_TOL


# What each activity motion_controller reports means as a state. This mapping is
# the whole of the inversion: the arm does the work, and the state follows.
ACTIVITY_MODE = {
    ExecutionState.ACTIVITY_JOG:   SystemState.MODE_JOG,
    ExecutionState.ACTIVITY_GOAL:  SystemState.MODE_MOVE,
    ExecutionState.ACTIVITY_ROUTINE: SystemState.MODE_AUTO,
}

# Which source a state hands the arm to. The finer arbitration between the GUI
# and the pendant belongs to input_router, which is the node that can see which
# one is actually being touched.
SOURCE_FOR_MODE = {
    SystemState.MODE_IDLE:  SystemState.SOURCE_NONE,
    SystemState.MODE_JOG:   SystemState.SOURCE_GUI,
    SystemState.MODE_MOVE:  SystemState.SOURCE_GUI,
    SystemState.MODE_AUTO:  SystemState.SOURCE_ROUTINE,
    SystemState.MODE_TEACH: SystemState.SOURCE_GUI,
    SystemState.MODE_ESTOP: SystemState.SOURCE_NONE,
    SystemState.MODE_ALARM: SystemState.SOURCE_NONE,
}

# The only two states an operator may ASK for.
#
# JOG, MOVE and AUTO are absent on purpose: they are consequences of work being
# done, and asking for one would grant a permission that nothing is using. The
# refusal says how to enter them (HOW_TO_ENTER), so a caller that asks for a
# state learns to ask for the work instead of failing silently. ESTOP and ALARM
# have their own entry points.
REQUESTABLE = (SystemState.MODE_IDLE, SystemState.MODE_TEACH)

HOW_TO_ENTER = {
    SystemState.MODE_JOG:   "send a jog step on /jog_step",
    SystemState.MODE_MOVE:  "send a goal to move_to_position",
    SystemState.MODE_AUTO:  "send a routine to execute_routine",
    SystemState.MODE_ESTOP: "call ~/estop",
    SystemState.MODE_ALARM: "raised by whoever detects the fault",
    SystemState.MODE_NO_PORT: "choose a port: connect through ui_action",
    SystemState.MODE_DISCONNECTED: "entered on its own: the chosen port does not answer",
    SystemState.MODE_TOOL_CHANGE: "change the tool: fit another one from the Tool tab",
    SystemState.MODE_DISABLED: "call ~/disable, or connect: every connection starts there",
}


@dataclass
class Permissions:
    """What may be STARTED right now."""
    jog: bool
    goal: bool
    routine: bool


class ModeManager(Node):

    def __init__(self):
        super().__init__("mode_manager")

        # How often /system_state is republished when nothing changes. The
        # steady tick is what lets the watchdog see this node alive, and what
        # makes a hold (ARRIVED, UNREACHABLE) that runs out reach the screen.
        self.declare_parameter("publish_rate", 5.0)
        # Refuse motion until system_watchdog says the arm is reachable. Off
        # only to exercise this node alone, with no watchdog publishing /link_ok.
        self.declare_parameter("require_link_for_motion", True)
        # How long a /link_ok report stays believable. Longer than the
        # watchdog's publishing period by enough to survive a hiccup, short
        # enough that a dead watchdog stops authorising motion promptly.
        self.declare_parameter("link_timeout", 3.0)
        # The frame jog and cartesian goals start in, and the one absolute
        # coordinates are measured from (_base_frame).
        self.declare_parameter("default_frame", "base_link")
        # The frames an operator may pick with set_reference_frame; anything
        # else is refused rather than guessed.
        self.declare_parameter("available_frames", ["base_link", "tcp"])
        # The tip a work zero is measured to: the fitted tool's working point,
        # which tool_manager hangs off the flange in TF.
        self.declare_parameter("tcp_frame", "tcp")
        # The flange (FCP), where the tool bolts on: what MPos measures.
        self.declare_parameter("flange_frame", "end_efector")
        # The TF names the spaces are published under: the machine zero, and
        # the relative ones as <prefix>1 .. <prefix>N. Routines name them in a
        # point's work_frame.
        self.declare_parameter("machine_frame", "machine_zero")
        self.declare_parameter("work_frame_prefix", "work_")
        # How often /arm_position goes out. The screen reads it; ten a second
        # is smooth to the eye and costs two TF lookups each.
        self.declare_parameter("position_rate", 10.0)
        # How long ARRIVED holds before IDLE. Under a second it cannot be read;
        # much longer and it gets in the way of an operator who already saw the
        # arm arrive and wants to carry on.
        self.declare_parameter("arrival_hold", 1.5)
        # The same as the arrival, because the job is the same: time to read
        # it. A separate parameter all the same, because the two signs exist
        # for different reasons -- the arrival covers an arm that has just
        # stopped, this one a goal that never moved it -- and one may need to
        # last differently without touching the other.
        self.declare_parameter("unreachable_hold", 1.5)
        # How long TOOL_CHANGE may wait for the planner to have the new tool
        # before it is an alarm. move_group comes back in under ten seconds;
        # a minute is a relaunch that is not going to happen by itself.
        self.declare_parameter("tool_change_timeout", 60.0)
        # THE MACHINE ORIGIN: where the FLANGE (FCP, end_efector) is with every
        # joint at zero. The flange and not the TCP: it is the same place with
        # any tool fitted, or none, so MPos reads 0 0 0 with the joints at
        # zero whatever is on the arm, and a number in the machine system
        # means the same place after a tool change. A property of the
        # machine, which is why it is a parameter and not something computed
        # on the fly.
        #
        # NOT THE HOME POSTURE. HOME (input_router's `home_position`) bends
        # the wrist 8 degrees (the tool stays level) to stay out of the wrist singularity; the
        # origins stay at the joint zeros, so at HOME MPos reads a few mm.
        #
        # It is not the origin of base_link. base_link sits on the waist axis,
        # INSIDE the machine, and the arm cannot go there; the machine origin
        # can, and so it is the one that serves as reference, as on a milling
        # machine.
        #
        # IF THE URDF CHANGES, MEASURE IT AGAIN. The value is the flange from
        # forward kinematics with the six joints at zero:
        #     ros2 run tf2_ros tf2_echo base_link end_efector
        self.declare_parameter("machine_origin", [0.3441, 0.0, 0.426156])

        g = self.get_parameter
        self._rate = g("publish_rate").value
        self._require_link = g("require_link_for_motion").value
        self._link_timeout = g("link_timeout").value
        self._default_frame = g("default_frame").value
        self._frame = self._default_frame
        self._frames = list(g("available_frames").value)
        self._tcp_frame = g("tcp_frame").value
        self._flange_frame = g("flange_frame").value
        self._machine_frame = g("machine_frame").value
        self._work_prefix = g("work_frame_prefix").value
        self._position_rate = float(g("position_rate").value)
        self._arrival_hold = g("arrival_hold").value
        self._unreachable_hold = g("unreachable_hold").value
        self._tool_change_timeout = float(g("tool_change_timeout").value)
        self._machine_origin = list(g("machine_origin").value)

        # Several work spaces, like the G54..G59 of a milling machine, plus the
        # absolute one. ALL of them are kept, not only the active one: switching
        # has to be cheap, and if switching wiped the previous zero nobody would
        # use more than one.
        #
        # Index 0 of these lists is relative space 1. The absolute space does
        # not fit here because it is never zeroed: it is the machine origin.
        self._work_zeros = [[0.0, 0.0, 0.0] for _ in range(SystemState.WORK_SPACES)]
        # The axes of each zero, quaternion x y z w in the base frame:
        # base_link's own unless it was marked with the TCP's orientation.
        self._work_quats = [[0.0, 0.0, 0.0, 1.0] for _ in range(SystemState.WORK_SPACES)]
        # What each zero was marked WITH: the flange pose (MPos) and the TCP
        # offset of the tool on the arm. The zero itself is a place on the
        # part and does not follow the tool; this is the record that lets a
        # zero be checked, or worked out again, if the tool's TCP is
        # recalibrated afterwards. Shown in the log when the zero is set.
        self._work_marked_with = [None] * SystemState.WORK_SPACES
        self._work_zero_set = [False] * SystemState.WORK_SPACES
        self._active_space = SystemState.WORK_SPACE_ABSOLUTE

        # Until when ARRIVED or UNREACHABLE holds, on the monotonic clock.
        self._hold_until = 0.0

        # TOOL_CHANGE: entered when the planner answers with another TCP
        # (MODEL_STALE), left when it has the fitted one (MODEL_OK). Between
        # the two move_group is down being relaunched and says nothing
        # (MODEL_UNKNOWN), which keeps it. Only while connected: without a
        # port there is no planner to wait for (_tool_changing).
        self._changing = False
        self._changing_since = 0.0
        self._change_alarmed = False
        self._model_detail = ""
        self._model_tcp = []          # the planner's TCP, last answer
        self._tool_tcp = []           # the fitted tool's, from /tool_state
        self._tool_name = None

        # To read where the tip is when a zero is set. Not kept from
        # /joint_states nor computed here: the transform chain is the one the
        # planner uses, so the two cannot disagree.
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        # The spaces as TF frames. Static: they change only when a zero is
        # marked or cleared, and a late listener gets them from the latch.
        # Every publication carries ALL of them, because the latch keeps only
        # the last message.
        #
        # A PUBLISHER OF ITS OWN, NOT tf2_ros's StaticTransformBroadcaster:
        # rclpy's (Jazzy) appends a child frame the first time and ignores it
        # afterwards, so a zero marked again would keep its first place in TF
        # -- measured: work_2 marked twice, goals went to the first one. The
        # QoS is the one tf2 listens to /tf_static with.
        self._frames_pub = self.create_publisher(
            TFMessage, "/tf_static",
            QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))

        # ------------------------------------------------------------------
        # Authority state
        # ------------------------------------------------------------------
        # The base state is what the system returns to when an activity ends. It
        # starts IDLE: coming up in a session state would mean an operator found
        # the system already teaching without having asked.
        self._base = SystemState.MODE_IDLE
        self._activity = ExecutionState.ACTIVITY_NONE
        self._last_end = ExecutionState.ENDED_NONE
        self._activity_detail = ""
        # The LATCH and its SOURCES are separate things, and keeping them apart
        # is what makes the two estops compose instead of clash.
        #
        # The sources say where the stop came from and therefore what has to
        # happen for each to go away (the owner, 2026-11-30): the button's
        # release releases a stop the button holds, ~/rearm a virtual one; the
        # virtual follows the button. Released, the arm stays DISABLED: nothing
        # restarts until it is armed again on purpose (ISO 13850's reset).
        self._latched = False
        self._estop_hw = False      # the physical button, mirrored from the arm
        self._estop_sw = False      # asked for from the GUI or the pendant
        # THE DRIVES, and the first HOME (SystemState.drives_enabled, homed;
        # ARCHITECTURE.md, "Enabling the arm"). Off at every connection, after
        # every stop (released, it stays so: arming it again is the rearm) and on
        # DISABLE: the drives are off, and the
        # real arm may have dropped under its own weight. ~/enable turns them
        # on (system_watchdog forwards it to the arm, as it does the stop);
        # until the first HOME since then (~/homed, said by input_router) the
        # soft limits are not applied and only that HOME is authorised.
        self._enabled = False
        self._homed = False
        # One driver changed by hand (~/set_driver, the Status tab's Advanced
        # section): the drivers ordered on, and that it happened. While
        # by hand nothing moves; the next arming or rearm turns every driver
        # on again and clears it (SystemState.drives, drivers_by_hand).
        self._drivers = DRIVES_ALL
        self._by_hand = False
        # The stop was released on an arm that was armed: the next arming is
        # the rearm (SystemState.rearm_due; only a name, the protocol is one).
        self._rearm_due = False
        # Whether the real arm may be armed (/arm_readiness, arm_control's,
        # latched): its firmware, its contract version and its arming
        # checklist. None until arm_control has said; only USB and WiFi wait
        # for it.
        self._readiness = None
        # Whether the arm was armed when the stop latched: its release then
        # sets rearm_due (the next arming is called the rearm).
        self._armed_at_stop = False
        self._alarm_cause = SystemState.ALARM_NONE
        self._alarm_severity = SystemState.SEVERITY_HALT
        self._alarm_detail = ""
        self._alarm_action = ""
        # Whether a SYSTEM alarm (a ROUTINE_INVALID, or an ALARM_OTHER that is
        # not link_manager's) has latched since the last clear_alarm, at a
        # severity that latches: not NOTICE. Needed apart from _alarm_cause
        # because a milder alarm arriving later overwrites cause and detail
        # without lowering the severity: a "not running" covered by an arm
        # notice would read as TILT, and a Close would drop it. While it is
        # set, a Close drops nothing and a notice cannot withdraw it.
        self._system_alarm_latched = False
        self._status = "ready"
        # The last mode PUBLISHED. The mode does not only change when somebody
        # calls: the ARRIVED / UNREACHABLE hold runs out on its own, and then
        # _mode() returns something else without any callback noticing.
        # Comparing against this in _publish_state is what makes THAT change
        # visible, the only one with nobody to tell it.
        #
        # It starts at NO_PORT and not IDLE: with no /link_state yet, that is
        # what _mode() says on the first tick, and starting at IDLE would log
        # an "IDLE -> NO_PORT" that never happened.
        self._last_mode = SystemState.MODE_NO_PORT

        # The last /link_state received, or None while link_manager has not
        # spoken. None counts as NO_PORT: nobody chose a port yet.
        self._link_state = None

        self._link_ok = not self._require_link

        # "Nobody has reported yet" is not the same as "the link is down", and
        # telling them apart matters: with require_link on and no watchdog
        # running, every request would be refused for a reason that sounds like
        # a hardware fault when it is really a missing node.
        self._link_reported = False
        self._link_at = 0.0

        # /system_state is latched: a GUI or a node that starts later gets the
        # current state immediately instead of sitting blind until the next tick.
        self._state_pub = self.create_publisher(SystemState, "/system_state", LATCHED)
        self._log = EventLogger(self).log

        self.create_subscription(ExecutionState, "/execution_state",
                                 self._on_execution, 10)
        # /link_ok keeps the default QoS ON PURPOSE: the watchdog republishes
        # it every cycle from a VOLATILE publisher, so asking for
        # TRANSIENT_LOCAL would make the two QoS incompatible and the link
        # would never connect.
        self.create_subscription(Bool, "/link_ok", self._on_link_ok, 10)
        # Latched, for the opposite reason: /estop_button is published ONLY
        # when the button changes, so the only news that the mushroom is down
        # is the retained sample, and a VOLATILE reader never gets it.
        # Restarting this layer with the button pressed (restart_app.sh) would
        # bring this node back believing estop_hw:false, reporting IDLE with
        # allow_jog, allow_goal and allow_routine true: motion authorised with
        # the emergency stop engaged.
        self.create_subscription(Bool, "/estop_button", self._on_estop_button, LATCHED)
        # Latched for the reason of /estop_button: link_manager publishes it
        # only on change, so whoever arrives late (or this layer after a
        # restart) learns the port only from the retained sample. A VOLATILE
        # reader would sit in NO_PORT with the simulator connected.
        self.create_subscription(LinkState, "/link_state", self._on_link_state, LATCHED)
        # Latched, as the watchdog publishes it. Only to withdraw a notice
        # whose cause is gone; nothing here raises an alarm.
        self.create_subscription(ActiveAlarms, "/active_alarms",
                                 self._on_active_alarms, LATCHED)
        # The tool fitted: a change of TCP is TOOL_CHANGE at once, without
        # waiting for motion_controller's next look at the planner.
        self.create_subscription(ToolState, "/tool_state", self._on_tool_state, LATCHED)

        self.create_service(SetMode, "~/set_mode", self._srv_set_mode)
        self.create_service(SetReferenceFrame, "~/set_reference_frame", self._srv_set_frame)
        self.create_service(SetWorkSpace, "~/set_work_space", self._srv_set_work_space)
        self.create_service(Trigger, "~/estop", self._srv_estop)
        self.create_service(Trigger, "~/rearm", self._srv_rearm)
        self.create_service(Trigger, "~/enable", self._srv_enable)
        self.create_service(Trigger, "~/disable", self._srv_disable)
        self.create_service(SetDriver, "~/set_driver", self._srv_set_driver)
        self.create_subscription(ArmReadiness, "/arm_readiness",
                                 self._on_readiness, LATCHED)
        self.create_service(Trigger, "~/homed", self._srv_homed)
        self.create_service(RaiseAlarm, "~/raise_alarm", self._srv_raise_alarm)
        self.create_service(Trigger, "~/clear_alarm", self._srv_clear_alarm)
        self.create_service(SetZero, "~/set_zero", self._srv_set_zero)
        self.create_service(Trigger, "~/clear_zero", self._srv_clear_zero)

        # Republished on a timer as well as on every change. The steady tick is
        # what lets a watchdog notice that this node died: a latched topic alone
        # would keep serving a stale state forever.
        self.create_timer(1.0 / self._rate, self._publish_state)

        self._position_pub = self.create_publisher(ArmPosition, "/arm_position", 10)
        self.create_timer(1.0 / self._position_rate, self._publish_position)
        self._publish_frames()

        # No callback group: this node runs on a single-threaded executor.
        self._hb = Heartbeat(self)

        self._publish_state()
        self._log(EventLog.LEVEL_INFO,
                  f"mode_manager ready; {MODE_NAMES[self._mode()]}")

    # ------------------------------------------------------------------
    # The reported state
    # ------------------------------------------------------------------
    def _estop_latched(self):
        return self._latched

    def _no_port(self):
        """Nobody has chosen a port: MODE_NO_PORT.

        No /link_state received yet, or port NONE. Nothing is missing and
        nothing failed; what is left to do is choose. DISCONNECTING also lands
        here, because link_manager publishes it with port NONE: the decision
        to leave the port is taken.
        """
        return (self._link_state is None
                or self._link_state.port == LinkState.PORT_NONE)

    def _disconnected(self):
        """A port is chosen and does not answer: MODE_DISCONNECTED.

        A port set with a phase other than CONNECTED. It is still coming
        (CONNECTING), it was lost (LINK_LOST) or the attempt gave up (FAILED);
        the way out is to wait, fix the cable, or close the port and try
        another. Mutually exclusive with _no_port() by construction.
        """
        return (not self._no_port()
                and self._link_state.phase != LinkState.PHASE_CONNECTED)

    def _mode(self):
        """The state to report, in order of precedence.

        NO_PORT or DISCONNECTED > ALARM > ESTOP > activity > hold > base.

        A fault outranks the activity: the arm may well still be decelerating
        from a routine when the estop lands, and reporting AUTO because the
        activity has not cleared yet would tell an operator the exact opposite
        of the truth.
        """
        # Without a link nothing is known about the arm: showing ESTOP or
        # ALARM would claim something nobody can see. The latch and the alarm
        # stay underneath and come back on reconnecting; meanwhile
        # status_message says so, and the alarm box reads alarm_cause apart
        # from the mode. A requested Close does drop the arm's and the port
        # stack's alarms, and keeps the stop and the system's
        # (_drop_session_alarm). On LINK_LOST nothing is touched.
        if self._no_port():
            return SystemState.MODE_NO_PORT
        if self._disconnected():
            return SystemState.MODE_DISCONNECTED
        # A NOTICE is shown, not entered. Reporting MODE_ALARM for something
        # that blocks nothing would make the header lie, and teach an operator
        # that the alarm state means nothing in particular.
        if self._alarm_cause != SystemState.ALARM_NONE and self._blocking():
            return SystemState.MODE_ALARM
        if self._estop_latched():
            return SystemState.MODE_ESTOP
        # Before the activity: nothing starts while it holds, and a motion
        # caught by a change of tool is still a motion planned for the old one.
        if self._tool_changing():
            return SystemState.MODE_TOOL_CHANGE
        # The drives off: after the fault, the stop and the tool change, which
        # say more about what to do, and before anything the arm could be
        # doing, which with its drives off it is not.
        if not self._enabled:
            return SystemState.MODE_DISABLED
        if self._activity != ExecutionState.ACTIVITY_NONE:
            return ACTIVITY_MODE.get(self._activity, self._base)
        # Just arrived: a short while in which the arm is still but accepts
        # nothing yet. AFTER the activity and BEFORE the base state, because
        # it is only reached with the motion already over.
        if self._holding():
            # THE SAME HOLD, TWO SIGNS: a destination out of reach must not
            # light the same sign as one reached, because the still arm looks
            # the same in both cases.
            #
            # UNREACHABLE is a NOTICE, not an alarm. The arm is fine and
            # nothing is blocked beyond the hold itself -- alarm_cause stays
            # ALARM_NONE. The colour only says the request could not be met.
            if self._last_end == ExecutionState.ENDED_UNREACHABLE:
                return SystemState.MODE_UNREACHABLE
            return SystemState.MODE_ARRIVED
        return self._base

    def _tool_changing(self):
        """The planner is being given another tool: TOOL_CHANGE."""
        return self._changing and not self._no_port() and not self._disconnected()

    def _now(self):
        """Monotonic seconds. time.monotonic and not the ROS clock: this
        measures how long a sign stays on screen, not how much simulated time
        went by, and under `use_sim_time` the two are not the same."""
        return time.monotonic()

    def _holding(self):
        """Whether the "just arrived" hold is still running."""
        return self._now() < self._hold_until

    def _blocking(self):
        """Does the standing alarm restrict anything at all."""
        return (self._alarm_cause != SystemState.ALARM_NONE
                and self._alarm_severity != SystemState.SEVERITY_NOTICE)

    def _permissions(self):
        """Which KINDS of motion are authorised, not whether one may start now.

        The distinction matters. motion_controller rereads its flag WHILE it
        runs -- between the segments of a routine, before every jog increment --
        so the flag for whatever holds the arm has to stay true. Turning it off
        because the arm is busy would make a running routine withdraw its own
        authority at the first segment boundary and abort itself.

        The other two go false, so the flags still say what is on offer. Two
        requests of the same kind arriving together are settled by the claim in
        motion_controller, which is the only place that can: mutual exclusion
        needs an instant, and a topic is always a message behind.
        """
        # Without a port nothing is authorised, and it has to be said HERE and
        # not left to /link_ok: with no watchdog running (or with
        # require_link_for_motion off) link_ok reads true, and a jog asked for
        # in NO_PORT would go through the gate as authorised.
        if self._no_port() or self._disconnected():
            return Permissions(False, False, False)

        if self._link_blocks_motion() is not None or self._estop_latched() \
                or self._blocking():
            return Permissions(False, False, False)

        # The planner has another tool: a plan now would be for the one that
        # came off. Nothing until it has the new one.
        if self._tool_changing():
            return Permissions(False, False, False)

        # The drives off, nothing. On, and the first HOME not done yet, only a
        # goal -- that HOME, unplanned, the only one motion_controller takes
        # then (input_router sends it on enabling) -- and the rest only once
        # the soft limits hold.
        if not self._enabled:
            return Permissions(False, False, False)
        # A driver changed by hand: the arm is not armed for work until the
        # rearm turns them all on again.
        if self._by_hand:
            return Permissions(False, False, False)
        if not self._homed:
            p = self._permissions_enabled()
            return Permissions(jog=False, goal=p.goal, routine=False)
        return self._permissions_enabled()

    def _permissions_enabled(self):
        """_permissions with the drives on: what the activity and the hold allow."""
        # Just arrived, NOTHING is authorised. That is what makes the ARRIVED
        # sign true: while it is read the arm accepts no new order, so nobody
        # chains one motion onto another without having seen the first end.
        #
        # UNREACHABLE does the same for a different reason: there the arm did
        # not move, so there is nothing to protect, but there are repeated
        # clicks to overlap. While the sign is read no other request gets in,
        # which is what stops three goals being chained by three clicks before
        # anyone has seen that the first was no good.
        if self._activity == ExecutionState.ACTIVITY_NONE and self._holding():
            return Permissions(False, False, False)

        if self._activity == ExecutionState.ACTIVITY_JOG:
            return Permissions(jog=True, goal=False, routine=False)
        if self._activity == ExecutionState.ACTIVITY_GOAL:
            return Permissions(jog=False, goal=True, routine=False)
        if self._activity == ExecutionState.ACTIVITY_ROUTINE:
            return Permissions(jog=False, goal=False, routine=True)

        if self._base == SystemState.MODE_TEACH:
            # Jog to position the arm, goals to return to a point already taught.
            # Routines are refused: running one while teaching would move the arm
            # out from under the operator writing the routine.
            return Permissions(jog=True, goal=True, routine=False)

        return Permissions(jog=True, goal=True, routine=True)

    # ------------------------------------------------------------------
    # Inputs from other nodes
    # ------------------------------------------------------------------
    def _on_execution(self, msg: ExecutionState):
        changed = self._on_model(msg)
        if msg.activity == self._activity and msg.detail == self._activity_detail:
            if changed:
                self._publish_state()
            return
        # Only when A GOAL ends. A jog ends all the time -- every increment is
        # an activity that starts and ends -- and holding after each one would
        # make the sign flicker and block the next step.
        if (self._activity == ExecutionState.ACTIVITY_GOAL
                and msg.activity == ExecutionState.ACTIVITY_NONE):
            self._last_end = msg.last_end
            # A sign only when the goal arrived or could not be reached. A goal
            # cancelled or failed halfway has already explained itself in the
            # log, and one more sign adds nothing.
            if msg.last_end == ExecutionState.ENDED_UNREACHABLE:
                self._hold_until = self._now() + self._unreachable_hold
            elif msg.last_end in (ExecutionState.ENDED_OK,
                                  ExecutionState.ENDED_NONE):
                self._hold_until = self._now() + self._arrival_hold
        self._activity = msg.activity
        self._activity_detail = msg.detail
        # The status text and the log line come from _publish_state. Only HALF
        # of the mode changes arrive here -- those that start or end an
        # activity -- and the other half, the hold running out, passes through
        # no callback at all.
        self._publish_state()

    def _enter_tool_change(self, why):
        self._changing = True
        self._changing_since = self._now()
        self._change_alarmed = False
        self._model_detail = why
        self._status = f"tool change: the planner is being given the fitted tool ({why})"
        self._log(EventLog.LEVEL_WARN, f"{MODE_NAMES[self._last_mode]} -> TOOL_CHANGE: {why}")
        self._transition_explained()

    def _on_tool_state(self, msg: ToolState):
        """Another tool: TOOL_CHANGE now, before anything can start.

        Another TCP, or another name with the same TCP: that one may have
        another 3D model, and the planner's is checked as its TCP is
        (motion_controller); if it turns out the same, the change ends at its
        first answer.

        motion_controller looks at the planner once a second; in that second
        a goal could still be planned for the tool that came off. So the
        change is entered here as soon as the fitted tool's TCP differs from
        the planner's last answer, and left only when the planner answers
        with this one (_on_model).
        """
        tcp = [msg.tcp_offset.x, msg.tcp_offset.y, msg.tcp_offset.z,
               msg.tcp_rotation_rpy.x, msg.tcp_rotation_rpy.y, msg.tcp_rotation_rpy.z]
        was, was_name = self._tool_tcp, self._tool_name
        self._tool_tcp, self._tool_name = tcp, msg.name
        # WPos0 is the TCP at HOME: another tool moves it.
        if not _same_tcp(was, tcp):
            self._publish_frames()
            self._publish_state()
        connected = not self._no_port() and not self._disconnected()
        other_tcp = not _same_tcp(was, tcp) and not _same_tcp(self._model_tcp, tcp)
        other_name = bool(was) and msg.name != was_name
        if (connected and not self._changing and self._model_tcp
                and (other_tcp or other_name)):
            self._enter_tool_change(f"'{msg.name or 'no tool'}' fitted")
            self._publish_state()

    def _on_model(self, msg: ExecutionState):
        """Enter or leave TOOL_CHANGE from what the planner has; True if it changed."""
        self._model_tcp = list(msg.model_tcp)
        connected = not self._no_port() and not self._disconnected()
        if msg.model == ExecutionState.MODEL_STALE and connected and not self._changing:
            self._enter_tool_change(msg.model_detail)
            return True
        if msg.model == ExecutionState.MODEL_STALE and self._changing:
            # The better reason: the two TCPs, for the alarm if it comes to it.
            self._model_detail = msg.model_detail
        # Left only when the planner has THIS tool: an OK judged against a TF
        # that had not yet heard of the new tool is the old one agreeing with
        # itself.
        # And only when link_manager has finished giving the stack the tool:
        # in the simulator the arm is spawned again, and its controllers come
        # back after the planner does.
        reloading = bool(getattr(self._link_state, "reloading", False))
        if (msg.model == ExecutionState.MODEL_OK and self._changing and not reloading
                and (not self._tool_tcp or _same_tcp(self._model_tcp, self._tool_tcp))):
            self._changing = False
            # After the change: its base, or DISABLED with the drives off.
            after = self._mode()
            self._status = MODE_NAMES[after]
            self._log(EventLog.LEVEL_INFO,
                      f"TOOL_CHANGE -> {MODE_NAMES[after]}: the planner "
                      "has the fitted tool")
            self._transition_explained()
            return True
        return False

    def _check_tool_change(self):
        """Without a port the change is dropped; one that lasts too long, an alarm."""
        if self._changing and (self._no_port() or self._disconnected()):
            # No planner to wait for. The next connection starts a planner
            # from the file tool_manager wrote, and if that one still differs
            # it is TOOL_CHANGE again.
            self._changing = False
            return
        if (not self._changing or self._change_alarmed
                or self._now() - self._changing_since < self._tool_change_timeout):
            return
        self._change_alarmed = True
        req = RaiseAlarm.Request()
        req.cause = SystemState.ALARM_OTHER
        req.severity = SystemState.SEVERITY_BLOCK
        req.detail = (f"the planner did not take the fitted tool in "
                      f"{self._tool_change_timeout:.0f} s: {self._model_detail}")
        req.action = ("look at move_group's output in /tmp/arm_launch.log; "
                      "close the port and open it again, or fit the tool again")
        self._srv_raise_alarm(req, RaiseAlarm.Response())

    def _on_estop_button(self, msg: Bool):
        """Mirror the physical button. This node observes it, it never sets it.

        By the time this arrives the arm has already stopped: the button is wired
        to the firmware and resolved there, without ROS, precisely so that the
        stop does not depend on the health of the software it is stopping. What
        happens here is bookkeeping -- the state catches up with a machine that
        is already safe.
        """
        if msg.data == self._estop_hw:
            return
        self._estop_hw = msg.data
        if msg.data:
            if not self._latched:
                self._armed_at_stop = self._enabled
            self._latched = True
            # The button takes command (the owner, 2026-11-30): a virtual stop
            # already latched now follows it, so releasing the button releases
            # the whole stop. system_watchdog sees estop_sw fall and releases
            # the host's stop in the firmware, which the button still holds.
            self._estop_sw = False
            self._drives_off()
            self._base = SystemState.MODE_IDLE
            self._status = "physical emergency stop"
            self._transition_explained()
            self._publish_state()
            self._log(EventLog.LEVEL_ERROR,
                      "physical ESTOP: the button is pressed")
        elif self._latched and not self._estop_sw:
            # Released, the button releases the stop it holds (the virtual one
            # follows it): the arm stays DISABLED, J2, J3 and J5 holding it, and
            # nothing restarts -- arming it again, the rearm, is the operator's
            # own act, with the arming's check and its first HOME.
            self._release_stop("button released")
        else:
            # A virtual stop latched after the button was released again, or
            # no stop at all: the button had nothing of its own to release.
            self._publish_state()

    def _on_link_ok(self, msg: Bool):
        self._link_reported = True
        self._link_at = time.monotonic()
        if self._link_ok and not msg.data:
            # Losing the arm mid-motion is a fault, not a state change: latch the
            # estop so recovery goes through an explicit rearm and the operator
            # has to look at the arm before it can move again.
            self._link_ok = False
            if self._activity != ExecutionState.ACTIVITY_NONE:
                self._enter_estop("link to the arm lost")
            else:
                self._publish_state()
            return
        self._link_ok = msg.data
        self._publish_state()

    def _on_link_state(self, msg: LinkState):
        """Follow link_manager. This node derives the two modes, it decides
        nothing about the connection: opening, closing and retrying are
        link_manager's. Besides reporting, it does only what losing the arm
        and a new session require.

        One connection is one session: when `session` changes, the tf buffer
        set_zero reads from is emptied. It is the only state this node keeps
        that is derived from time, and it outlives the port: a new port is a
        new clock, and a lookup with Time() would otherwise answer with the
        last transform of the previous session, putting a zero where the arm
        is not. The static transforms survive the clear(): tf2 keeps them in
        a StaticCache whose clearList() does nothing, and that matters,
        because /tf_static is latched and not republished on a timer, so a
        static frame emptied here would not come back until its publisher was
        born again (world -> base_link answers straight after clear();
        end_efector only once /tf refills it). What is a decision -- the stop
        latch, the base mode, the work zeros -- is not touched here: it lives
        in this node, which is not restarted with the port, precisely so that
        it survives. Nor are the system's alarms, whose cause is not the port.

        The one alarm this callback does drop is the arm's or the port
        stack's, and only on a Close the operator asked for: arriving at
        NO_PORT from DISCONNECTING or FAILED. See _drop_session_alarm for
        which ones and why the stop and the system's alarms stay.
        """
        was_connected = not (self._no_port() or self._disconnected())
        old_session = (self._link_state.session
                       if self._link_state is not None else 0)
        old_phase = (self._link_state.phase
                     if self._link_state is not None else None)
        self._link_state = msg
        if msg.session != old_session:
            # A new session: compared on CHANGE, not on increase, because a
            # restarted link_manager counts from 0 again.
            self._tf.clear()
            # Every connection starts DISABLED: the firmware boots with its
            # drives off, and a simulator just opened is told the same. A
            # session re-established with the firmware still running keeps
            # J2, J3 and J5 holding (_drives_off_holding).
            self._drives_off_holding()
            self._armed_at_stop = False
        if (msg.phase == LinkState.PHASE_NO_PORT
                and old_phase in (LinkState.PHASE_DISCONNECTING,
                                  LinkState.PHASE_FAILED)):
            # A requested Close: link_manager only reaches NO_PORT from a
            # phase with a port by way of disconnect. The first /link_state
            # (None -> NO_PORT) is not one: there is no session to close.
            self._drop_session_alarm()
        if was_connected and (self._no_port() or self._disconnected()):
            # A teaching session does not survive losing the arm, as it does
            # not survive a stop: on the way back the base is IDLE, and
            # entering TEACH is a decision again.
            self._base = SystemState.MODE_IDLE
            # Nor does the arming: what comes back is DISABLED. But J2, J3
            # and J5 keep holding (_drives_off_holding): a firmware that lost
            # its host makes a silent stop and cuts nothing.
            self._drives_off_holding()
            self._armed_at_stop = False
        self._publish_state()

    def _on_active_alarms(self, msg: ActiveAlarms):
        """Withdraw a standing NOTICE once the watchdog stops reporting it.

        WHAT IT DOES: if the standing alarm is a NOTICE and no alarm in the
        list has its cause, the alarm is dropped, with a line in the log. A
        NOTICE blocks nothing and the mode never went to ALARM for it, so
        there is nothing to acknowledge; latched, it would leave alarm_cause
        standing until somebody called clear_alarm -- after a move_group
        restart, cause 6 with severity notice for the rest of the session.

        WHAT IT DOES NOT DO: withdraw anything that restricts. HALT, BLOCK
        and DEENERGISE stay latched until clear_alarm: the condition going
        away is not the operator having seen it. Nor a latched system alarm
        that a NOTICE has since covered (_system_alarm_latched): when the
        notice repeats the cause -- link_manager's ALARM_OTHER on top of a
        node that stopped answering -- raise_alarm takes its severity, it
        reads NOTICE, and without the mark the notice going away would take
        the dead node's alarm with it. A tilt raised as NOTICE is withdrawn
        like any other notice. Nor does it touch base_mode, which clear_alarm
        drops to IDLE: a notice never took it anywhere. And nothing is
        decided while the watchdog is silent: no list, no withdrawal.

        No race with the raise: the watchdog publishes the list before it
        raises, and only after the same cause has headed it for
        alarm_debounce checks, so any list that arrives after a raise
        already carries it while the condition holds.
        """
        if (self._alarm_cause == SystemState.ALARM_NONE
                or self._alarm_severity != SystemState.SEVERITY_NOTICE
                or self._system_alarm_latched):
            return
        if any(a.cause == self._alarm_cause for a in msg.alarms):
            return
        withdrawn = ALARM_NAMES.get(self._alarm_cause, "fault")
        detail = self._alarm_detail
        self._clear_alarm_fields()
        self._status = MODE_NAMES[self._mode()]
        self._publish_state()
        self._log(EventLog.LEVEL_INFO,
                  f"notice withdrawn, its cause is gone ({withdrawn}): {detail}")

    def _drop_session_alarm(self):
        """On a Close the operator asked for, drop what came from the port.

        An alarm lives as long as its source; the stop lives as long as the
        operator decides.

        WHAT IT DROPS: the standing alarm when it is the ARM's -- ARM_CAUSES,
        at any severity, DEENERGISE included -- or the PORT STACK's,
        link_manager's own ALARM_OTHER. Their source is disconnected. The
        arm that answers on the next port reports again whatever
        it still has, and the mode follows from that; in Gazebo it does not
        come back, because the virtual arm restarts whole. Closing a port is
        not a verdict on the arm either way.

        WHAT IT NEVER DROPS: the stop -- estop_sw, the latch and estop_hw are
        not even read here: it is a decision, not a report -- and the
        SYSTEM's alarms: ROUTINE_INVALID and any other ALARM_OTHER (a core node
        not running or not answering), whose cause is not the port. Nor
        anything at all while _system_alarm_latched is set: then the cause
        and detail on show may be a milder alarm's, raised on top of a system
        one that is still underneath.

        base_mode is already IDLE (leaving CONNECTED dropped it), so this
        does not go through clear_alarm, which would log it as the operator's.
        """
        cause = self._alarm_cause
        if cause == SystemState.ALARM_NONE:
            return
        if self._system_alarm_latched or self._is_system_alarm(cause,
                                                               self._alarm_detail):
            self._log(EventLog.LEVEL_WARN,
                      f"the system alarm stays after closing the port "
                      f"({ALARM_NAMES.get(cause, 'fault')}): {self._alarm_detail}; "
                      "its cause does not depend on the port")
            return
        from_port = (cause in ARM_CAUSES
                     or (cause == SystemState.ALARM_OTHER
                         and self._is_link_manager_alarm(self._alarm_detail)))
        if not from_port:
            # A cause these tables do not know: staying is the prudent side.
            return
        detail = self._alarm_detail
        self._clear_alarm_fields()
        self._publish_state()
        self._log(EventLog.LEVEL_INFO,
                  f"alarm of the closed port withdrawn "
                  f"({ALARM_NAMES.get(cause, 'fault')}): {detail}; "
                  "if it persists, the arm reports it again on reconnecting")

    @classmethod
    def _is_system_alarm(cls, cause, detail):
        """ROUTINE_INVALID, or an ALARM_OTHER that is not link_manager's.

        By cause and detail only, not by severity: the severity says how much
        it restricts, not where it came from. A DEENERGISE is the arm's
        through its cause (only the arm cuts power, and it does so as TILT).
        """
        return (cause in SYSTEM_CAUSES
                or (cause == SystemState.ALARM_OTHER
                    and not cls._is_link_manager_alarm(detail)))

    @staticmethod
    def _is_link_manager_alarm(detail):
        """Whether an ALARM_OTHER is link_manager's own degraded heartbeat.

        The watchdog writes it as "<node>: <detail>", one per degraded node
        joined with "; ". It counts only if EVERY part is link_manager's: a
        second node degraded in the same alarm is a symptom a new port does
        not cure, and that one stays.
        """
        parts = detail.split("; ") if detail else []
        return bool(parts) and all(p.startswith("link_manager: ") for p in parts)

    def _clear_alarm_fields(self):
        """Empty the alarm fields, and nothing else. base_mode is not touched."""
        self._alarm_cause = SystemState.ALARM_NONE
        self._alarm_severity = SystemState.SEVERITY_HALT
        self._alarm_detail = ""
        self._alarm_action = ""
        self._system_alarm_latched = False

    def _link_blocks_motion(self):
        """Return a reason string if the link forbids motion, else None.

        The report EXPIRES. Without that, a watchdog that died while the link
        was green would leave this node authorising motion for ever on the
        strength of one old message -- and the node that would have noticed the
        watchdog was gone is the watchdog. Silence has to mean no.

        This is also what makes the watchdog safe to lose: the system stops
        authorising work instead of collapsing, and the arm has already stopped
        on its own, because the firmware halts when IT stops hearing ROS. Each
        side fails safe without depending on the other.
        """
        if not self._require_link:
            return None
        if self._link_ok and self._link_reported \
                and time.monotonic() - self._link_at > self._link_timeout:
            self._link_ok = False
            self._status = "no news from the link"
            self._log(EventLog.LEVEL_ERROR,
                      "no news from the link: motion authorisation withdrawn")
        if self._link_ok:
            return None
        if not self._link_reported:
            return ("no link report yet: system_watchdog is not publishing "
                    "/link_ok. Start it, or set require_link_for_motion:=false")
        return "link to the arm is down"

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def _srv_set_mode(self, req, res):
        requested = req.mode

        # ESTOP still answers here for callers that only know set_mode, but it
        # has its own service and that is the path a stop button should take.
        if requested == SystemState.MODE_ESTOP:
            self._enter_estop("estop requested")
            res.success, res.current_mode, res.message = True, self._mode(), "estop engaged"
            return res

        if requested not in REQUESTABLE:
            res.success, res.current_mode = False, self._mode()
            name = MODE_NAMES.get(requested, str(requested))
            how = HOW_TO_ENTER.get(requested)
            # Say how to get there rather than just refusing: a caller that
            # asks for a state is told which work enters it.
            res.message = (f"{name} is not requested, it is reported: {how}"
                           if how else f"{name} cannot be requested")
            return res

        # Without a port there is no arm to teach, and the link outranks the
        # alarm and the estop in _mode() for the same reason it is asked first
        # here: whatever else is standing, the arm cannot be seen. IDLE stays
        # accepted, it is how things are wound down.
        if requested == SystemState.MODE_TEACH \
                and (self._no_port() or self._disconnected()):
            res.success, res.current_mode = False, self._mode()
            res.message = "no port open"
            return res

        # An alarm outranks an estop: it is a detected fault, not a decision,
        # so it has to be cleared on its own terms before anything else.
        #
        # A NOTICE is not that. It restricts nothing by definition, and asking
        # `!= ALARM_NONE` here would make closing a window refuse the next
        # TEACH -- the operator told to clear an alarm about a peripheral that
        # holds no privilege over the arm. `_blocking()` is the question; ask
        # it everywhere.
        if self._blocking():
            res.success, res.current_mode = False, self._mode()
            res.message = (f"alarm active ({ALARM_NAMES.get(self._alarm_cause, 'fault')}); "
                           "clear it first")
            return res

        if self._estop_latched():
            res.success, res.current_mode = False, self._mode()
            res.message = "estop is latched; call rearm first"
            return res

        # Teaching moves the arm: its drives on and its soft limits holding.
        if requested == SystemState.MODE_TEACH and not (self._enabled and self._homed):
            res.success, res.current_mode = False, self._mode()
            res.message = ("the arm is disabled: enable it first" if not self._enabled
                           else "the first HOME is not done yet")
            return res

        if requested == SystemState.MODE_TEACH:
            blocked = self._link_blocks_motion()
            if blocked:
                res.success, res.current_mode = False, self._mode()
                res.message = blocked
                return res

        # Changing the base state while the arm is moving would move the ground
        # under a running activity: it decides what the arm returns to when the
        # activity ends, and that is not a thing to redefine mid-flight. Going to
        # IDLE is allowed anyway, since that is how an operator winds things down.
        if self._activity != ExecutionState.ACTIVITY_NONE \
                and requested != SystemState.MODE_IDLE and not req.force:
            res.success, res.current_mode = False, self._mode()
            res.message = "motion in progress; stop it first or use force"
            return res

        previous = self._base
        self._base = requested
        self._status = MODE_NAMES[requested]
        self._transition_explained()
        self._publish_state()

        if previous != requested:
            note = " (forced)" if req.force else ""
            self._log(EventLog.LEVEL_INFO,
                      f"{MODE_NAMES[previous]} -> {MODE_NAMES[requested]}{note}")

        res.success, res.current_mode = True, self._mode()
        res.message = MODE_NAMES[requested]
        return res

    def _srv_set_frame(self, req, res):
        if req.frame_id not in self._frames:
            res.success = False
            res.message = f"unknown frame '{req.frame_id}'"
            res.active_frame, res.available = self._frame, self._frames
            return res

        # Changing the frame mid-motion would move the goalposts under a jog
        # that is already resolving against the old one.
        if self._activity != ExecutionState.ACTIVITY_NONE:
            res.success = False
            res.message = "motion in progress; cannot change the reference frame"
            res.active_frame, res.available = self._frame, self._frames
            return res

        self._frame = req.frame_id
        self._publish_state()
        self._log(EventLog.LEVEL_INFO, f"reference frame -> {self._frame}")

        res.success = True
        res.message = f"reference frame {self._frame}"
        res.active_frame, res.available = self._frame, self._frames
        return res

    def _srv_estop(self, req, res):
        self._enter_estop("emergency stop requested")
        res.success, res.message = True, "estop engaged"
        return res

    def _srv_rearm(self, req, res):
        # Rearming is for estops. An alarm has its own exit, so that clearing a
        # detected fault is never something that happens by reflex on the way
        # out of a stop.
        #
        # A NOTICE does not count, and the difference is not academic: an
        # optional node going away raises one, so testing for any alarm at all
        # would leave an operator who closed a window and then pressed the
        # stop with an arm that cannot be rearmed until somebody clears a
        # notice about a window shut on purpose. A severity that restricts
        # nothing must not restrict this either. `_permissions()` reads it the
        # same way; this is the same question asked in the same words.
        # Except one (the owner, 2026-12-07): a joint that did not follow its
        # order. That alarm comes from the stop itself (the firmware's silent
        # stop, STOP_FOLLOWING), the firmware forgets the joint when the stop
        # is released, and so the release is what clears it. Refusing the
        # release until the alarm is cleared was a loop: the firmware raised
        # it again every few seconds while the stop stayed latched.
        mismatch = self._alarm_cause == SystemState.ALARM_ENCODER_MISMATCH
        if self._blocking() and not mismatch:
            res.success = False
            res.message = (f"alarm active ({ALARM_NAMES.get(self._alarm_cause, 'fault')}); "
                           "use clear_alarm")
            return res

        # Rearming asserts that the arm is fit to move, and without a link it
        # cannot be seen. The latched stop stays underneath and is rearmed on
        # reconnecting, which is what status_message says meanwhile.
        if self._no_port() or self._disconnected():
            res.success = False
            res.message = "no link to the arm: cannot rearm"
            return res

        if not self._estop_latched():
            res.success, res.message = True, "nothing to rearm"
            return res

        # THE asymmetry, and the reason the two sources cannot clash: this
        # releases the software latch and nothing else. A physical button is
        # released by hand, and a screen that claimed otherwise would report a
        # ready machine with the mushroom still down.
        if self._estop_hw:
            self._estop_sw = False        # the software source does clear
            self._publish_state()
            res.success = False
            res.message = ("the physical stop is still engaged: release the "
                           "emergency button on the arm")
            return res

        blocked = self._link_blocks_motion()
        if blocked:
            res.success, res.message = False, f"cannot rearm: {blocked}"
            return res

        if mismatch:
            self._clear_alarm_fields()
            self._log(EventLog.LEVEL_WARN, "alarm cleared with the stop's release (encoder mismatch)")
        self._release_stop("stop released")
        res.success, res.message = True, "stop released; DISABLED"
        return res

    def _release_stop(self, what):
        """Release the latched stop: the arm stays DISABLED (2026-11-30).

        Called by ~/rearm (the virtual stop's release) and by the physical
        button's release. Clears the latch and drops the base state to IDLE,
        never back into a session that was open: resuming has to be a
        deliberate act.
        """
        self._estop_sw = False
        self._latched = False
        self._base = SystemState.MODE_IDLE
        # Released, the arm stays DISABLED (the owner, 2026-11-30): the stop
        # cut every driver but J2, J3 and J5, which keep holding it, and where it
        # is now is anybody's guess. Arming it again is a step of its own,
        # the rearm, which is the first arming's protocol: the check, every
        # driver on, the first HOME (~/enable). rearm_due only tells the
        # interface to call it Rearm.
        self._rearm_due = self._armed_at_stop
        self._armed_at_stop = False
        self._status = (f"{what}, DISABLED: rearm to work" if self._rearm_due
                        else f"{what}, DISABLED")
        self._transition_explained()
        self._publish_state()
        self._log(EventLog.LEVEL_WARN, self._status)

    # ------------------------------------------------------------------
    # The drives: the power-on protocol
    # ------------------------------------------------------------------
    def _srv_enable(self, req, res):
        """Turn the drives on: DISABLED -> IDLE, the first HOME still to do.

        Only the state: system_watchdog sees drives_enabled change and orders
        the arm (as it does the stop), and input_router, which asked, sends the
        first HOME as soon as this answers. Refused with no arm, with the stop
        latched, with a blocking alarm and while the tool is being changed --
        each with what to do instead. Already on is a success: a repeated call
        is the same order.
        """
        why = None
        if self._no_port() or self._disconnected():
            why = "no arm connected: open a port first"
        elif self._estop_latched():
            why = "the stop is latched: rearm first"
        elif self._blocking():
            why = (f"alarm active ({ALARM_NAMES.get(self._alarm_cause, 'fault')}): "
                   "clear it first")
        elif self._tool_changing():
            why = "the tool is being changed: wait until the planner has it"
        elif self._real_arm() and not self._arm_ready():
            why = f"the arm cannot be armed: {self._arm_not_ready()}"
        if why:
            res.success, res.message = False, why
            return res
        if self._enabled:
            res.success, res.message = True, "already enabled"
            return res
        # Arming and rearming (after a stop, or after drivers set by hand)
        # are one protocol: the check above, every driver on, the first HOME.
        self._drivers = DRIVES_ALL
        self._by_hand = False
        self._rearm_due = False
        self._enabled = True
        self._homed = False
        self._status = "enabled: HOME first"
        self._transition_explained()
        self._publish_state()
        self._log(EventLog.LEVEL_INFO, "DISABLED -> IDLE: drives on; the first HOME goes "
                  "without the soft limits")
        res.success, res.message = True, "enabled"
        return res

    def _srv_disable(self, req, res):
        """Turn the drives off: -> DISABLED.

        input_router takes the arm to its rest posture first and calls this
        when it is there; called on its own it turns them off where the arm
        is. Refused while the arm moves: a goal or a routine has to end first.
        """
        if not self._enabled:
            res.success, res.message = True, "already disabled"
            return res
        if self._activity != ExecutionState.ACTIVITY_NONE:
            res.success, res.message = False, "the arm is moving: stop it first"
            return res
        self._drives_off()
        self._base = SystemState.MODE_IDLE
        self._status = "disabled"
        self._transition_explained()
        self._publish_state()
        self._log(EventLog.LEVEL_WARN, "IDLE -> DISABLED: drives off")
        res.success, res.message = True, "disabled"
        return res

    def _srv_homed(self, req, res):
        """The first HOME since enabling is done: the soft limits hold now."""
        if not self._enabled:
            res.success, res.message = False, "the drives are off"
            return res
        if not self._homed:
            self._homed = True
            self._publish_state()
            self._log(EventLog.LEVEL_INFO, "first HOME done: the soft limits hold")
        res.success, res.message = True, "homed"
        return res

    def _srv_raise_alarm(self, req, res):
        cause = req.cause if req.cause in ALARM_NAMES else SystemState.ALARM_OTHER
        detail = req.detail or ALARM_NAMES[cause]

        # Re-raising the same cause is normal, not an error: the detector keeps
        # reporting while the condition holds, and that is what stops an
        # operator from clearing their way past a fault that is still there.
        repeated = (self._alarm_cause == cause)

        # The WORST standing alarm wins while more than one is up. A lost
        # encoder arriving after a routine-invalid notice must not be softened
        # by it.
        severity = (req.severity if req.severity in SEVERITY_RANK
                    else SystemState.SEVERITY_HALT)
        if (repeated or self._alarm_cause == SystemState.ALARM_NONE
                or SEVERITY_RANK[severity] >= SEVERITY_RANK[self._alarm_severity]):
            self._alarm_severity = severity
        if severity == SystemState.SEVERITY_DEENERGISE:
            # A power cut (system_watchdog cuts the drives): DISABLED once the
            # alarm is cleared, and the next HOME is the first again.
            self._drives_off()
            self._armed_at_stop = False
        # Remembered even when a milder alarm covers the cause: it is what
        # stops a Close, or a notice going away, from taking a covered dead
        # node with it (see __init__). Only if it latches: a system notice (an
        # optional node going quiet) still does not latch, and is withdrawn
        # when the watchdog stops listing it, like any notice.
        if (self._is_system_alarm(cause, detail)
                and severity != SystemState.SEVERITY_NOTICE):
            self._system_alarm_latched = True

        self._alarm_cause = cause
        self._alarm_detail = detail
        self._alarm_action = req.action or ALARM_ACTIONS.get(cause, "")
        self._status = f"alarm: {detail}"
        self._transition_explained()
        self._publish_state()

        if not repeated:
            self._log(EventLog.LEVEL_ERROR,
                      f"ALARM {SEVERITY_NAMES.get(self._alarm_severity, '')} "
                      f"({ALARM_NAMES[cause]}): {detail}")

        res.success = True
        res.message = f"alarm raised: {ALARM_NAMES[cause]}"
        return res

    def _srv_clear_alarm(self, req, res):
        if self._alarm_cause == SystemState.ALARM_NONE:
            res.success, res.message = True, "no alarm to clear"
            return res

        # No check that the cause is gone: this node is not the one watching for
        # it. Whatever raised the alarm will raise it again on its next check if
        # the condition still holds, which keeps the fault authoritative without
        # mode_manager having to know how to measure every kind of fault.
        cleared = ALARM_NAMES.get(self._alarm_cause, "fault")
        self._clear_alarm_fields()
        self._base = SystemState.MODE_IDLE
        self._status = "alarm cleared, IDLE"
        self._transition_explained()
        self._publish_state()
        self._log(EventLog.LEVEL_WARN, f"alarm cleared ({cleared}); IDLE")

        res.success = True
        res.message = f"alarm cleared ({cleared}); IDLE"
        return res

    # ------------------------------------------------------------------
    # The work zero
    # ------------------------------------------------------------------
    def _srv_set_zero(self, req, res):
        """Set the zero of a work space: where the TCP is, or from numbers.

        WHERE THE TCP IS, the usual way: read from TF, the same transform
        chain the planner uses, so it lands where the tool really was. Axis by
        axis or whole, and with the TCP's orientation or base_link's axes.

        FROM NUMBERS (`from_pose`): a pose in the base frame, BPos. For
        hand-written routines and the terminal, where a part's zero comes from
        a drawing and the arm does not have to be taken there first.

        `space` 0 is the ACTIVE space, the one chosen beforehand; 1..N names
        one. The absolute space is refused: the machine origin is where it is,
        and doing nothing in silence would leave the operator believing they
        set something.
        """
        space = req.space or self._active_space
        fixed = (SystemState.WORK_SPACE_ABSOLUTE, SystemState.WORK_SPACE_MACHINE,
                 SystemState.WORK_SPACE_BASE)
        switched_from = None
        if space in fixed:
            if req.space == 0 and not req.from_pose:
                # SET ZERO PRESSED IN A FIXED SPACE goes to WPos1, as the user
                # asked: the zero is set there and WPos1 becomes the active
                # space, so what the screen shows is the zero just marked. Said
                # in the log, with whether WPos1 had a zero that is replaced.
                switched_from = space
                space = 1
                self._active_space = space
            else:
                # Named explicitly (space:N, a routine): refused, out loud.
                # input_router puts the reason in the log.
                res.success = False
                res.message = ("only WPos1 to WPos3 take a zero; the TCP origin, "
                               "MPos and BPos are fixed")
                return res
        if space > SystemState.WORK_SPACES:
            res.success = False
            res.message = (f"there is no space {space}; the relative ones are "
                           f"1 to {SystemState.WORK_SPACES}")
            return res
        i = space - 1

        if req.from_pose:
            p, q = req.pose.position, req.pose.orientation
            rot = quat_to_matrix(q)
            self._work_zeros[i] = [p.x, p.y, p.z]
            self._work_quats[i] = list(matrix_to_quat(rot))
            self._work_marked_with[i] = None
            self._work_zero_set[i] = True
            self._publish_state()
            self._publish_frames()
            text = (f"zero of space {space} given as {p.x * 1000:.1f}, "
                    f"{p.y * 1000:.1f}, {p.z * 1000:.1f} mm in {self._base_frame()}")
            self._log(EventLog.LEVEL_INFO, text)
            res.success, res.message = True, f"zero set in space {space}"
            return res

        try:
            tr = self._tf.lookup_transform(self._base_frame(), self._tcp_frame, Time())
        except TransformException as e:
            res.success = False
            res.message = f"could not read where the tip is: {e}"
            return res
        flange = None
        try:
            fl = self._tf.lookup_transform(self._base_frame(), self._flange_frame, Time())
            t = fl.transform.translation
            flange = [t.x - self._machine_origin[0], t.y - self._machine_origin[1],
                      t.z - self._machine_origin[2]]
        except TransformException:
            pass    # only the record: the zero does not need it

        # All three false means ALL THREE are asked for: a service where
        # asking for nothing did nothing would be a call that can be written
        # wrong without anybody noticing.
        axes = [req.x, req.y, req.z]
        if not any(axes):
            axes = [True, True, True]

        # THE AXES FIRST, because the axis-by-axis zeroing is measured along
        # them: the TCP's if asked for, base_link's if not.
        tp = tr.transform.translation
        current = np.array([tp.x, tp.y, tp.z])
        rot = quat_to_matrix(tr.transform.rotation) if req.orientation else np.eye(3)

        # A space never marked FOLLOWS THE TCP ORIGIN, so that is where its
        # zero starts: zeroing only Z moves the TCP origin's Z onto the TCP
        # and leaves X and Y where the TCP origin has them.
        origin = (np.array(self._work_zeros[i]) if self._work_zero_set[i]
                  else np.array(self._home_tcp()))
        # The TCP in the new axes, seen from the old origin: the components
        # asked for are moved onto the TCP, the others stay where they were.
        d = rot.T @ (current - origin)
        moved = np.array([d[k] if axes[k] else 0.0 for k in range(3)])
        origin = origin + rot @ moved

        self._work_zeros[i] = [float(v) for v in origin]
        self._work_quats[i] = [float(v) for v in matrix_to_quat(rot)]
        tcp = (list(self._tool_tcp[:3]) if self._tool_tcp else None)
        self._work_marked_with[i] = {"flange": flange, "tool": self._tool_name,
                                     "tcp": tcp}
        replaced = self._work_zero_set[i]
        self._work_zero_set[i] = True
        self._publish_state()
        self._publish_frames()

        if switched_from is not None:
            name = {SystemState.WORK_SPACE_ABSOLUTE: "the TCP origin",
                    SystemState.WORK_SPACE_MACHINE: "MPos",
                    SystemState.WORK_SPACE_BASE: "BPos"}[switched_from]
            self._log(EventLog.LEVEL_WARN,
                      f"{name} is fixed and takes no zero: switched to WPos1 and "
                      + ("replaced its zero" if replaced else "set its zero there"))
        which = "".join(n for n, on in zip("xyz", axes) if on)
        o = self._work_zeros[i]
        along = "the TCP" if req.orientation else self._base_frame()
        self._log(EventLog.LEVEL_INFO,
                  f"zero {which} of space {space} at "
                  f"{o[0] * 1000:.1f}, {o[1] * 1000:.1f}, {o[2] * 1000:.1f} mm, "
                  f"along {along}")
        # WHAT IT WAS MARKED WITH, a line of its own: the record that lets the
        # zero be checked if the tool's TCP is recalibrated afterwards.
        if flange is not None:
            mpos = (f"{flange[0] * 1000:.1f}, {flange[1] * 1000:.1f}, "
                    f"{flange[2] * 1000:.1f}")
            if self._tool_name and tcp is not None:
                self._log(EventLog.LEVEL_INFO,
                          f"marked with the flange at MPos {mpos} mm and the tool "
                          f"{self._tool_name} (TCP {tcp[0] * 1000:.1f}, "
                          f"{tcp[1] * 1000:.1f}, {tcp[2] * 1000:.1f} mm)")
            else:
                self._log(EventLog.LEVEL_INFO,
                          f"marked with the flange at MPos {mpos} mm, with no tool")
        res.success = True
        res.message = f"zero {which} set in space {space}"
        return res

    def _srv_set_work_space(self, req, res):
        """Which space to work in. Choosing is not zeroing.

        Choosing is cheap and frequent; zeroing moves the origin of everything
        read afterwards. That is why they are two services and not one with a
        flag: a single call doing both would set the zero every time somebody
        switched space just to LOOK.

        A space without a zero can be chosen. It is not an error: it is how one
        gets to zero it. What is published says that space is empty, and
        whoever reads it knows there is nothing to subtract yet.
        """
        if req.space > SystemState.WORK_SPACE_BASE:
            res.success = False
            res.message = (f"there is no space {req.space}; there are the TCP "
                           f"origin, 1 to {SystemState.WORK_SPACES}, MPos and BPos")
            res.active_space = self._active_space
            return res

        self._active_space = req.space
        self._publish_state()
        if req.space == SystemState.WORK_SPACE_ABSOLUTE:
            text = "working in the TCP origin"
        elif req.space == SystemState.WORK_SPACE_MACHINE:
            text = "working in MPos: goals place the flange"
        elif req.space == SystemState.WORK_SPACE_BASE:
            text = "working in BPos"
        elif self._work_zero_set[req.space - 1]:
            text = f"working in space {req.space}"
        else:
            text = f"space {req.space}, following the TCP origin until a zero is set"
        self._log(EventLog.LEVEL_INFO, text)
        res.success, res.message = True, text
        res.active_space = self._active_space
        return res

    def _srv_clear_zero(self, req, res):
        if not 1 <= self._active_space <= SystemState.WORK_SPACES:
            res.success = False
            res.message = "only WPos1 to WPos3 take a zero; the TCP origin, MPos and BPos are fixed"
            return res
        i = self._active_space - 1
        if not self._work_zero_set[i]:
            res.success, res.message = True, "there was no zero to clear"
            return res
        self._work_zeros[i] = [0.0, 0.0, 0.0]
        self._work_quats[i] = [0.0, 0.0, 0.0, 1.0]
        self._work_marked_with[i] = None
        self._work_zero_set[i] = False
        self._publish_state()
        # Its frame goes back to the TCP origin.
        self._publish_frames()
        self._log(EventLog.LEVEL_INFO, "work zero cleared; the space follows the TCP origin again")
        res.success, res.message = True, "work zero cleared"
        return res

    def _space_frame(self, space):
        """The TF name of a space: work_0 (TCP origin) .. work_N, then the
        machine zero (MPos) and the base frame (BPos)."""
        if space == SystemState.WORK_SPACE_MACHINE:
            return self._machine_frame
        if space == SystemState.WORK_SPACE_BASE:
            return self._base_frame()
        return f"{self._work_prefix}{space}"

    def _home_tcp(self):
        """The TCP origin: the fitted tool's TCP with every joint at zero.

        The flange there (machine_origin) plus the tool's TCP offset. With
        the joints at zero the flange's axes are base_link's, so the offset
        is added as it is. With no tool the offset is zero and this is the
        machine zero. NOT the HOME posture, which bends the wrist.
        """
        off = self._tool_tcp[:3] if self._tool_tcp else [0.0, 0.0, 0.0]
        return [m + o for m, o in zip(self._machine_origin, off)]

    def _space_zero(self, space):
        """Origin, axes (quaternion x y z w) and whether a space has a zero.

        EVERY SPACE HAS ONE. The TCP origin: the TCP at HOME with the tool
        fitted, with base_link's axes, so it reads 0 0 0 at HOME like MPos.
        WPos1..3 FOLLOW IT until a zero is marked in them (and again once it
        is cleared): by default they are the TCP origin, and their zero can
        be changed. The third value says whether a space is usable, which is
        always; work_space_set says which have a zero of their own.
        """
        if space == SystemState.WORK_SPACE_ABSOLUTE:
            return self._home_tcp(), [0.0, 0.0, 0.0, 1.0], True
        if space == SystemState.WORK_SPACE_MACHINE:
            return list(self._machine_origin), [0.0, 0.0, 0.0, 1.0], True
        if space == SystemState.WORK_SPACE_BASE:
            return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], True
        i = space - 1
        if not self._work_zero_set[i]:
            return self._home_tcp(), [0.0, 0.0, 0.0, 1.0], True
        return self._work_zeros[i], self._work_quats[i], True

    def _publish_frames(self):
        """The machine zero and every marked work zero, on /tf_static.

        All in one message: the latch keeps only the last one, and a listener
        that arrives later must find every frame in it.
        """
        now = self.get_clock().now().to_msg()
        frames = [(self._machine_frame, self._machine_origin, [0.0, 0.0, 0.0, 1.0])]
        for space in range(SystemState.WORK_SPACES + 1):
            origin, quat, is_set = self._space_zero(space)
            if is_set:
                frames.append((self._space_frame(space), origin, quat))
        out = []
        for child, origin, quat in frames:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self._base_frame()
            t.child_frame_id = child
            (t.transform.translation.x, t.transform.translation.y,
             t.transform.translation.z) = [float(v) for v in origin]
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = [float(v) for v in quat]
            out.append(t)
        self._frames_pub.publish(TFMessage(transforms=out))

    def _publish_position(self):
        """/arm_position: the TCP and the flange, in the three systems.

        BPos is the TCP as TF has it. MPos is the flange from the machine
        origin, so it does not depend on the tool. WPos is the TCP from the
        active zero and along its axes, exactly as a goal written in the
        active space is read: what the screen shows is what can be typed.
        """
        msg = ArmPosition()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._base_frame()
        msg.active_work_space = self._active_space
        msg.work_frame = self._space_frame(self._active_space)
        msg.tool = self._tool_name or ""
        try:
            tcp = self._tf.lookup_transform(self._base_frame(), self._tcp_frame, Time())
            fl = self._tf.lookup_transform(self._base_frame(), self._flange_frame, Time())
        except TransformException:
            msg.valid = False
            self._position_pub.publish(msg)
            return
        msg.valid = True

        tp, tq = tcp.transform.translation, tcp.transform.rotation
        msg.bpos = _pose([tp.x, tp.y, tp.z], [tq.x, tq.y, tq.z, tq.w])

        fp, fq = fl.transform.translation, fl.transform.rotation
        mo = self._machine_origin
        msg.mpos = _pose([fp.x - mo[0], fp.y - mo[1], fp.z - mo[2]],
                         [fq.x, fq.y, fq.z, fq.w])

        def seen_from(space):
            origin, quat, is_set = self._space_zero(space)
            if not is_set:
                return None
            r = quat_to_matrix(_Quat(*quat))
            p = r.T @ (np.array([tp.x, tp.y, tp.z]) - np.array(origin))
            q = matrix_to_quat(r.T @ quat_to_matrix(tq))
            return _pose(p, q)

        msg.wpos0 = seen_from(SystemState.WORK_SPACE_ABSOLUTE)
        # In MPos what is written and read is the FLANGE, so that is WPos.
        wpos = (msg.mpos if self._active_space == SystemState.WORK_SPACE_MACHINE
                else seen_from(self._active_space))
        msg.wpos_valid = wpos is not None
        if wpos is not None:
            msg.wpos = wpos
        self._position_pub.publish(msg)

    def _base_frame(self):
        """What absolute coordinates are measured from: `default_frame`.

        No new name is invented: it is the same frame the system starts in, so
        there are not two ideas of what absolute means.
        """
        return self._default_frame

    # ------------------------------------------------------------------
    # Internals
    # ------------------------------------------------------------------
    def _drives_off(self):
        """The drives are off now (a stop, a power cut, a new or lost port):
        DISABLED, and the next HOME is the first again. Not logged here: the
        cause is, by whoever calls."""
        self._enabled = False
        self._homed = False
        self._drivers = DRIVES_ALL
        self._by_hand = False

    def _drives_off_holding(self):
        """DISABLED after the link to a real arm was lost or a new session
        began, with J2, J3 and J5 left as they were (the owner, 2026-12-15).

        The firmware's silent stop cuts nothing and ends when it hears the
        host again; a "drives off" ordered then is obeyed, and on 2026-12-15
        it dropped the arm (J2 to -53, J5 to +103 degrees) for a link that
        came back within a second. A lost link is a loss of information, not
        a physical risk: the arming is lost, so the arm is DISABLED and the
        next HOME is the first, but the drivers that hold its weight and were
        on stay on, as after a stop. They go off by arming and then DISABLE
        (to the rest posture first), or by hand. A firmware that rebooted has them
        off; the order turns them on again where the arm stands, which does
        not move it.
        """
        held = (self._drives_mask() & DRIVES_HOLD) if self._real_arm() else 0
        self._drives_off()
        if held:
            self._drivers = held
            self._by_hand = True

    def _drives_mask(self):
        """SystemState.drives: the drivers ordered on, one bit per joint:
        all when armed, the mask set by hand, none otherwise."""
        if self._enabled:
            return DRIVES_ALL
        return self._drivers if self._by_hand else 0

    def _real_arm(self):
        """USB or WiFi: a firmware that answers for itself."""
        return (self._link_state is not None
                and self._link_state.port in (LinkState.USB, LinkState.WIFI))

    def _on_readiness(self, msg):
        before = self._readiness.stop if self._readiness is not None else 0
        self._readiness = msg
        # A silent stop (the owner, 2026-11-30): the firmware lost the host
        # or the CAN bus to its node for 3 s and stopped, cutting no driver
        # -- a loss of information, not a physical risk. It follows a stop's
        # sequence all the same: latched here, released (Liberar paro), and
        # the rearm's check is what makes sure every subsystem, the CAN bus
        # included, is back.
        new = msg.stop & ~before & (STOP_HOST_SILENT | STOP_CAN_SILENT | STOP_FOLLOWING)
        if new and self._real_arm():
            if new & STOP_FOLLOWING:
                # Which joint: ArmFault FAULT_FOLLOWING, in the watchdog's alarm.
                self._enter_estop("silent stop: a joint does not follow its order")
            else:
                what = ("the CAN bus to the encoders' node" if new & STOP_CAN_SILENT
                        else "the host")
                self._enter_estop(f"silent stop: the arm lost {what} for 3 s")

    def _arm_ready(self):
        return self._readiness is not None and self._readiness.ready

    def _arm_not_ready(self):
        if self._readiness is None:
            return "arm_control has not said whether the arm is ready"
        return self._readiness.reason or "not ready"

    def _srv_set_driver(self, req, res):
        """Energise or de-energise ONE driver by hand (Status tab -> Advanced).

        Only on the real arm, with no stop latched and nothing moving, armed
        or disarmed (the owner, 2026-11-30): the GUI has warned first. It
        leaves the arm DISABLED with the drivers as they are now plus this
        change (drivers_by_hand): nothing moves until the arm is armed again,
        which turns every driver on and goes HOME. system_watchdog sees the
        mask in SystemState.drives and orders the arm.
        """
        joint = int(req.joint)
        why = None
        if not 0 <= joint <= JOINTS:
            why = f"no joint {joint}: 1 to {JOINTS}"
        elif not self._real_arm() or self._disconnected():
            why = "only on the real arm, over USB or WiFi"
        elif self._estop_latched():
            why = "the stop is latched: release it first"
        elif self._activity != ExecutionState.ACTIVITY_NONE:
            why = "the arm is moving: stop it first"
        if why:
            res.success, res.message = False, why
            return res
        # From the drivers as they are: all when armed, the mask set by hand,
        # or what the firmware reports (J2, J3 and J5 holding after a stop).
        if self._enabled:
            mask = DRIVES_ALL
        elif self._by_hand:
            mask = self._drivers
        else:
            mask = self._readiness.drives if self._readiness is not None else 0
        # Joint 0: every driver. All six on by hand is NOT the arming (the
        # owner, 2026-12-01: energised is not armed): the arm stays DISABLED,
        # holding its pose, and accepts no motion; the arming is ~/enable's,
        # with its check and its HOME.
        bit = DRIVES_ALL if joint == 0 else 1 << (joint - 1)
        mask = (mask | bit) if req.on else (mask & ~bit)
        self._enabled = False
        self._homed = False
        self._drivers = mask
        self._by_hand = True
        what = "energised" if req.on else "de-energised"
        if joint == 0:
            self._status = f"every driver {what} by hand, DISABLED: arm to work"
            log = f"every driver {what} by hand; DISABLED until the arm is armed again"
            res.message = f"every driver {what}"
        else:
            self._status = f"J{joint} {what} by hand, DISABLED: arm to work"
            log = f"driver J{joint} {what} by hand; DISABLED until the arm is armed again"
            res.message = f"J{joint} {what}"
        self._transition_explained()
        self._publish_state()
        self._log(EventLog.LEVEL_WARN, log)
        res.success = True
        return res

    def _enter_estop(self, reason: str):
        already = self._estop_latched()
        # With the button down the stop is the button's: a virtual stop adds
        # nothing, and must not outlive the button's release (2026-11-30).
        if not self._estop_hw:
            self._estop_sw = True
        if not self._latched:
            self._armed_at_stop = self._enabled
        self._latched = True
        # The stop cuts the drives (not all of them: which is the firmware's)
        # and the arm may move meanwhile. Released, it stays DISABLED; arming
        # it again is the rearm, whose HOME is the first: from wherever it is,
        # without the soft limits (_srv_rearm, _srv_enable).
        self._drives_off()
        # Drop the base state too: whatever session was open does not survive a
        # stop, for the same reason rearming does not resume one.
        self._base = SystemState.MODE_IDLE
        self._status = reason
        self._transition_explained()
        self._publish_state()
        if not already:
            self._log(EventLog.LEVEL_ERROR, f"ESTOP: {reason}")

    def _transition_explained(self):
        """Count the transition just caused as already told.

        Whoever changes the mode on purpose knows WHY, and writes a better line
        than the one that comes from comparing before and after: "ESTOP: link
        to the arm lost" says something "IDLE -> ESTOP" does not, and its
        status text must not be overwritten with the bare mode name either.
        Marking it BEFORE publishing is what keeps the same change from
        appearing twice in /ui/event_log, the good line and the generic one
        behind it.
        """
        self._last_mode = self._mode()

    def _publish_state(self):
        self._check_tool_change()
        mode = self._mode()

        # THE MODE ALSO CHANGES WITHOUT ANYBODY CALLING, and this is the only
        # place both cases pass through. The ARRIVED / UNREACHABLE hold runs
        # out on its own: _holding() turns false and the mode drops to IDLE on
        # this very tick, with no callback involved. Handled anywhere else,
        # that change would go unseen: the published state would be IDLE with
        # the permissions open while status_message still said UNREACHABLE,
        # and barc_gui paints that text on its detail line, describing an arm
        # waiting for something that ended long ago.
        if mode != self._last_mode:
            detail = (self._activity_detail
                      if self._activity != ExecutionState.ACTIVITY_NONE else "")
            self._status = f"{MODE_NAMES[mode]}: {detail}" if detail \
                else MODE_NAMES[mode]
            self._log(EventLog.LEVEL_INFO,
                      f"{MODE_NAMES[self._last_mode]} -> {MODE_NAMES[mode]}")
            self._last_mode = mode

        perms = self._permissions()

        msg = SystemState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mode = mode
        msg.base_mode = self._base
        msg.authorised_source = SOURCE_FOR_MODE.get(mode, SystemState.SOURCE_NONE)

        msg.allow_jog = perms.jog
        msg.allow_goal = perms.goal
        msg.allow_routine = perms.routine

        msg.alarm_cause = self._alarm_cause
        msg.alarm_severity = self._alarm_severity
        msg.alarm_detail = self._alarm_detail
        msg.alarm_action = self._alarm_action
        msg.motion_active = self._activity != ExecutionState.ACTIVITY_NONE
        msg.estop_latched = self._estop_latched()
        msg.estop_hw = self._estop_hw
        msg.estop_sw = self._estop_sw
        msg.drives_enabled = self._enabled
        msg.drives = self._drives_mask()
        msg.drivers_by_hand = self._by_hand
        msg.rearm_due = self._rearm_due
        msg.homed = self._homed
        msg.link_ok = self._link_ok
        msg.active_frame = self._frame
        # The origin of the space ALREADY CHOSEN is published, so whoever does
        # the arithmetic has nothing to index. With the absolute space active
        # it is the machine origin, which is exactly what there is to subtract.
        active = self._active_space
        msg.machine_origin = [float(v) for v in self._machine_origin]
        origin, quat, is_set = self._space_zero(active)
        msg.work_origin = [float(v) for v in origin]
        msg.work_orientation = [float(v) for v in quat]
        msg.work_origin_set = is_set
        msg.work_frame = self._space_frame(active)
        msg.active_work_space = active
        msg.work_space_set = list(self._work_zero_set)
        if mode in (SystemState.MODE_NO_PORT, SystemState.MODE_DISCONNECTED):
            msg.status_message = self._link_status()
        else:
            msg.status_message = self._status

        self._state_pub.publish(msg)

    def _link_status(self):
        """The second line of the banner in NO_PORT and DISCONNECTED.

        Built from /link_state on every publication, not kept in _status: the
        phase advances without passing through here (link_manager's detail
        names each step of the connection) and a stored text would stay on an
        old step. On reconnecting the mode changes and _publish_state goes back
        to _status.
        """
        ls = self._link_state
        if ls is None or ls.phase == LinkState.PHASE_NO_PORT:
            text = "no port: choose one and press Open"
        elif ls.phase == LinkState.PHASE_DISCONNECTING:
            # `port` is already NONE: the name of the one closing travels in
            # detail, and link_manager writes it whole.
            text = ls.detail or "closing the port"
        else:
            x = PORT_NAMES.get(ls.port, str(ls.port))
            if ls.phase == LinkState.PHASE_CONNECTING:
                text = (f"connecting over {x}: {ls.detail}" if ls.detail
                        else f"connecting over {x}")
            elif ls.phase == LinkState.PHASE_LINK_LOST:
                text = f"link lost over {x}; retrying"
            elif ls.phase == LinkState.PHASE_FAILED:
                # With the reason, if link_manager gives one: the generic text
                # does not say what is missing. An empty detail, or the
                # generic text itself (what link_manager writes when the
                # reconnection ladder runs out), is the generic: repeating it
                # after a colon would say the same thing twice.
                generic = f"no answer over {x}; close the port and try another"
                text = (f"no answer over {x}: {ls.detail}"
                        if ls.detail and ls.detail != generic else generic)
            else:
                # CONNECTED with port NONE: it should not be published, and if
                # it arrives it reads as what the port says, that there is none.
                text = "no port: choose one and press Open"
        if self._estop_latched():
            text += "; stop latched, rearm on reconnecting"
        return text


class _Quat:
    """A quaternion with x y z w fields, for quat_to_matrix."""

    def __init__(self, x, y, z, w):
        self.x, self.y, self.z, self.w = x, y, z, w


def _pose(p, q):
    out = Pose()
    out.position.x, out.position.y, out.position.z = (float(v) for v in p)
    (out.orientation.x, out.orientation.y, out.orientation.z,
     out.orientation.w) = (float(v) for v in q)
    return out


def main(args=None):
    rclpy.init(args=args)
    node = ModeManager()
    try:
        rclpy.spin(node)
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
