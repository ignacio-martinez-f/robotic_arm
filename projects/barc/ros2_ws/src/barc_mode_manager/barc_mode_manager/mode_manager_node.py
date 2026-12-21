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
  * the drives: armed or not, the first HOME, drivers set by hand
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
  * /tool_state (ToolState, latched) from tool_manager: the fitted tool and its
    TCP. Another TCP is TOOL_CHANGE at once, and WPos0 follows it.
  * /arm_readiness (ArmReadiness, latched) from arm_control: whether the real
    arm may be armed (firmware, contract version, arming checklist) and its
    silent stops. Only USB and WiFi wait for it; the simulator does not.
  * tf, base frame to tcp_frame and to flange_frame: for a work zero and for
    /arm_position

WHAT IT SERVES
  ~/set_mode, ~/set_reference_frame, ~/set_work_space, ~/estop, ~/rearm,
  ~/enable, ~/disable, ~/homed, ~/set_driver, ~/raise_alarm, ~/clear_alarm,
  ~/set_zero, ~/clear_zero
  ~/enable, ~/disable and ~/homed are the drives' protocol: input_router sends
  the first HOME once ~/enable answers and says ~/homed when it is done, and
  system_watchdog forwards the drives' state to the arm. ~/set_driver is the
  Status tab's Advanced section, on the real arm only. Detectors call
  ~/raise_alarm. A refusal comes back as success false with the reason.

WHAT IT PUBLISHES
  * /system_state (SystemState, latched), on every change and at publish_rate
  * /arm_position (ArmPosition) at position_rate: the TCP from base_link
    (BPos), the flange from the machine zero (MPos) and the TCP from the active
    zero (WPos). Computed here, once, so no interface does sums of its own.
  * /tf_static: the machine zero (machine_frame, the flange with every joint
    at zero), WPos0 (work_0, the TCP there) and work_1 .. work_N (each at its
    marked zero, or following WPos0 while it has none) as frames hanging from
    the base frame. Goals, the jog and routines are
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

WHERE THINGS ARE
  names.py        how modes and alarm causes are named in logs and status texts
  mode.py         the reported mode, the hold after a goal, what may be started,
                  and the base state an operator asks for
  system_state.py building and publishing /system_state, and logging mode
                  changes nobody announced
  link.py         the port and the link: NO_PORT / DISCONNECTED, /link_ok and
                  /link_state, the banner text
  tool_change.py  TOOL_CHANGE: entering it, leaving it, its timeout alarm
  alarms.py       the standing alarm: raise, clear, withdraw a notice, drop the
                  port's alarms on a Close
  estop.py        the stop latch and its two sources: the button and ~/estop
  drives.py       the drives: arming, ~/disable, the first HOME, drivers by hand
  work_spaces.py  the reference frame, the work spaces and their zeros, and
                  their frames on /tf_static
  position.py     /arm_position: BPos, MPos, WPos
"""

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from tf2_ros import Buffer, TransformListener

from tf2_msgs.msg import TFMessage

from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_utils.qos import LATCHED
from barc_interfaces.msg import (ActiveAlarms, ArmPosition, ArmReadiness,
                                 ExecutionState, SystemState, EventLog, LinkState,
                                 ToolState)
from barc_interfaces.srv import (SetMode, SetReferenceFrame, RaiseAlarm, SetDriver,
                                 SetWorkSpace, SetZero)

from .alarms import AlarmsMixin
from .drives import DRIVES_ALL, DrivesMixin
from .estop import EstopMixin
from .link import LinkMixin
from .mode import ModeMixin
from .names import MODE_NAMES
from .position import PositionMixin
from .system_state import SystemStateMixin
from .tool_change import ToolChangeMixin
from .work_spaces import WorkSpacesMixin


class ModeManager(ModeMixin, SystemStateMixin, LinkMixin, ToolChangeMixin,
                  AlarmsMixin, EstopMixin, DrivesMixin, WorkSpacesMixin,
                  PositionMixin, Node):
    """The node: holds all the state and the wiring; the behaviour is in the mixins.

    Publishes /system_state and /arm_position, and serves the services listed
    in the header. Created once by main().
    """

    # ---- Wiring: every parameter, publisher, subscription, service, timer ----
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
        # the wrist 8 degrees (the tool stays level) to stay out of the wrist
        # singularity; the origins stay at the joint zeros, so at HOME MPos
        # reads a few mm.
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
        # the one of rclpy (Jazzy) appends a child frame the first time and
        # ignores it afterwards, so a zero marked again would keep its first
        # place in TF and goals would go to the old one. The QoS is the one
        # tf2 listens to /tf_static with.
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
        # happen for each to go away: the button's release releases a stop the
        # button holds, ~/rearm a virtual one; the virtual follows the button.
        # Released, the arm stays DISABLED: nothing restarts until it is armed
        # again on purpose (ISO 13850's reset).
        self._latched = False
        self._estop_hw = False      # the physical button, mirrored from the arm
        self._estop_sw = False      # asked for from the GUI or the pendant
        # THE DRIVES, and the first HOME (SystemState.drives_enabled, homed;
        # docs/en/barc/architecture.md, "Enabling the arm"). Off at every connection, after
        # every stop (released, it stays so: arming it again is the rearm) and on
        # DISABLE: the drives are off, and the real arm may have dropped under
        # its own weight. ~/enable turns them on (system_watchdog forwards it
        # to the arm, as it does the stop); until the first HOME since then
        # (~/homed, said by input_router) the soft limits are not applied and
        # only that HOME is authorised.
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

    # The responsibilities live in the mixin modules listed in WHERE THINGS ARE
    # above, one titled block each.


def main(args=None):
    """Entry point of the `mode_manager` executable: spin the node until shutdown."""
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
