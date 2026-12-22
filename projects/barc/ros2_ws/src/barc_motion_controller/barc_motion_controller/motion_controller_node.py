# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The only node that moves the arm.

Everything else asks. mode_manager authorises, input_router translates, the GUI
requests, routine_manager stores. This node is where a permitted request becomes
motion, which is what keeps "who moved the arm" answerable with one name.

WHY
  It reports the state, it does not ask for one. mode_manager does not grant
  MOVE and then wait for it to be used: this node publishes what it is
  executing on /execution_state and mode_manager reports the state that
  follows, the way a CNC shows Run because a line is running. Asking for the
  work selects the state, and finishing it returns the system to IDLE.

  That also puts MUTUAL EXCLUSION here rather than in mode_manager. Only this
  node knows the instant a motion starts, and a permission read from a topic is
  always at least one message out of date: two goals arriving together would
  both see allow_goal true. _claim() settles it under a lock.

TWO PATHS ON PURPOSE
  A destination goes through MoveIt: free planning, collision aware, seconds of
  work for a move across the workspace. A jog step does NOT: half a millimetre
  does not need obstacle avoidance, and tens of milliseconds of planning per
  stick tick would make jogging feel like wading. Steps resolve through IK and
  go straight to the controller.

  A routine is cut wherever a tool action sits, and each run of consecutive moves
  goes to Pilz as ONE MotionSequenceRequest, which blends the corners. The tool
  action then happens with the arm still, which it has to be to close a gripper
  on something. Pilz plans the run together, so there is no lookahead here.

MOVEIT PLANS, THIS NODE EXECUTES
  Goals and runs are planned only, and the planned trajectory goes from here
  to the controller. Two things need it. A pause partway through a run has to
  know how far along the plan the arm got, which only whoever holds the plan
  can tell (see resume.py). And when the controller gives up on a trajectory
  its reason travels in the result -- the arm's ring ran dry, its status went
  quiet -- which through move_group arrives as a bare "control failed".

WHAT IT OWNS
  * the arm: _claim()/_release() decide which one request runs
  * the stop order: a hold goal to the trajectory controller; the deceleration
    ramp belongs to the driver (the firmware on the real arm)
  * the pause: hold where the arm is, and play replans the rest along the
    same path

READS
  * /system_state        latched; no permission flag, no motion
  * /joint_states        the seed of a goal's IK, of a routine's first point
                         and of every step
  * /jog_step            increments from input_router
  * /robot_description   latched; the joint axes and limits the jog maths use
  * TF                   the live TCP pose and the joint frames

SERVES
  * move_to_position     MoveToPosition: joint values, a pose or a taught point
  * execute_routine        ExecuteRoutine: a stored routine, fetched by name
  * ~/set_playback       play, pause and stop for whatever is running

PUBLISHES
  * /execution_state     what the arm is doing and how the last thing ended
  * /playback_state      latched; the routine in progress, for any observer
  * /ui/event_log        what the operator is told
  * /node_heartbeat      for system_watchdog
  * /routine_capture     the pose and joints a routine's capture step takes
  * /routine_values      latched; the signals and variables of the running
                         routine, as they are now
  * the topics a routine declares as `pub` signals: created when it starts,
                         removed when it ends (signals.py)

CALLS
  * /move_action, /sequence_move_group   MoveIt, planning only
  * /compute_ik, /compute_fk             MoveIt
  * the controller_action parameter      FollowJointTrajectory: every planned
                                         trajectory, the jog steps and the hold
  * routine_manager/load_routine, tool_manager/command    relative names
  * mode_manager/set_zero      the work zeros a routine declares
  * mode_manager/raise_alarm   a routine that failed: halt, with the reason
  * /move_group/get_parameters the tool MODEL move_group was started with,
                               checked against the one fitted now

WHAT IT DOES NOT DO
  It does not judge its servers. A move_group that is not there is not reported
  as degraded here: with no port open that is the expected state, and an alarm
  on top of it would teach that alarms are noise. Whether the stack should be
  up is link_manager's to know, and it relaunches whatever dies.

  It does not hang on one either. rclpy's client does not see a server go, so
  a goal, a routine segment or a tool action waiting on a server that died would
  wait forever, with the arm "busy", the mode stuck in MOVE or AUTO and Close
  refused. A wait whose server has been missing for SERVER_TIMEOUT, or that
  has not answered a stop in that time, is given up: the arm is told to hold
  and the request ends as ENDED_FAILED, "move_group disappeared". That is not
  a verdict on the server, only the end of one request.

WHERE THINGS ARE
  motion_controller_node.py
                       this map: the wiring of every parameter, topic,
                       service, action and timer, and main()
  readings.py          /system_state and /joint_states; the halt edge
  activity.py          the claim on the arm, the authority, /execution_state
  goals.py             MoveToPosition: target to joints, plan, execute
  approach.py          a goal pose out of reach: why, or what gives way
  kinematics.py        the model, TF poses and frames, IK, FK, the wrist
  routines.py          ExecuteRoutine: laps, the program counter, tools, dwells
  routine_loading.py   fetching a routine, its zeros, its points as joints
  logic_steps.py       signals, logic steps, watches, guards, /routine_values
  runs.py              a run of moves as one Pilz sequence; going on after a pause
  execution.py         the trajectory on the controller, the hold, the arm at rest
  server_waits.py      giving up a wait whose server is gone or silent
  playback.py          play, pause, stop and /playback_state
  jog.py               the jog stream: one step at a time, its duration, refusals
  jog_targets.py       the joint targets of a jog step, and its refusals
  model_check.py       whether move_group plans for the fitted tool
  logic.py             the routine's logic as a pure state machine
  resume.py            the geometry of going on after a pause (pure)
  signals.py           a routine's signals: its subscriptions and publishers

  This file is longer than most because the wiring lists every parameter
  with the reason for its value; it is kept whole as the node's index.
"""

import math
import threading
from collections import deque

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.action import ActionClient, ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import MoveGroup, MoveGroupSequence
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_utils.qos import LATCHED
from barc_interfaces.action import ExecuteRoutine, MoveToPosition
from barc_interfaces.msg import ExecutionState
from barc_interfaces.msg import RoutineValues
from barc_interfaces.msg import EventLog, JogStep, PlaybackState, RoutineCapture, SystemState
from barc_interfaces.srv import LoadRoutine, RaiseAlarm, SetPlayback, SetZero, ToolCommand

from barc_motion_controller.readings import ReadingsMixin
from barc_motion_controller.activity import ActivityMixin
from barc_motion_controller.goals import GoalsMixin
from barc_motion_controller.approach import ApproachMixin
from barc_motion_controller.kinematics import KinematicsMixin
from barc_motion_controller.routines import RoutinesMixin
from barc_motion_controller.routine_loading import RoutineLoadingMixin
from barc_motion_controller.logic_steps import LogicStepsMixin
from barc_motion_controller.runs import RunsMixin
from barc_motion_controller.execution import ExecutionMixin
from barc_motion_controller.server_waits import ServerWaitsMixin
from barc_motion_controller.playback import PlaybackMixin
from barc_motion_controller.jog import JogMixin
from barc_motion_controller.jog_targets import JogTargetsMixin
from barc_motion_controller.model_check import ModelCheckMixin


class MotionController(ReadingsMixin, ActivityMixin, GoalsMixin, ApproachMixin, KinematicsMixin,
                       RoutinesMixin, RoutineLoadingMixin, LogicStepsMixin, RunsMixin,
                       ExecutionMixin, ServerWaitsMixin, PlaybackMixin, JogMixin, JogTargetsMixin,
                       ModelCheckMixin, Node):
    """The node: the partial classes listed in WHERE THINGS ARE, gathered."""

    # ---- Wiring: every parameter, publisher, subscription, client, server, timer ----
    def __init__(self):
        """Declare the parameters and create every publisher, subscription, client,
        server, service and timer. The state the mixins share starts here."""
        super().__init__("motion_controller")

        # The MoveIt planning group this node plans for; it has to match the
        # SRDF, and it is the same group the IK is asked about.
        self.declare_parameter("group_name", "arm")
        # The frame every absolute pose and every jog is expressed in.
        self.declare_parameter("base_frame", "base_link")
        # The frame whose pose a goal sets and a jog moves: the TCP. It is a
        # link of move_group's model (barc_moveit_config's arm.urdf.xacro,
        # built with the fitted tool) and a frame in TF (tool_manager).
        self.declare_parameter("tip_frame", "tcp")
        # The flange, where the tool bolts on: the planner's TCP is measured
        # from it against the tool's (_check_model).
        self.declare_parameter("flange_frame", "end_efector")
        # How mode_manager names the relative work spaces in TF: work_1 ..
        # work_N. A frame with this prefix is a work zero, and it is used only
        # while /system_state says that space is marked: a cleared zero stays
        # in every TF buffer, because static frames are never forgotten.
        self.declare_parameter("work_frame_prefix", "work_")
        # The driver's trajectory action. A parameter because the name belongs
        # to the controller configuration of the stack, not to this node.
        self.declare_parameter("controller_action",
                               "/arm_controller/follow_joint_trajectory")
        # How long, and how many times, MoveIt may try before a goal is
        # reported as having no plan.
        self.declare_parameter("planning_time", 5.0)
        self.declare_parameter("planning_attempts", 5)
        # 0.2, not the 0.3 that single moves manage fine. Blending is what sets
        # this: cutting a corner adds deceleration on top of the move itself, and
        # J5 is the joint with the least margin in this arm. Measured against
        # Gazebo, 0.3 makes Pilz refuse to blend ("joint deceleration limit of
        # joint_5 violated", 2.11 against a limit of 2.0) while 0.2 goes through.
        #
        # The 2.0 rad/s^2 limit is not arbitrary: it is the design figure from
        # the MATLAB sizing study, so this is the arm saying it cannot chain
        # motions as hard as it can perform them one at a time.
        self.declare_parameter("default_velocity_scaling", 0.2)
        self.declare_parameter("default_acceleration_scaling", 0.2)
        # THE LIMITS DECIDE HOW LONG A JOG TAKES. Nothing here prescribes a
        # duration: the time comes out of the distance and these two bounds, so
        # a small increment is quick because it is small and a large one takes
        # longer because it has further to go. A fixed duration would do the
        # opposite -- force every increment into the same time and therefore
        # command whatever speed that implied.
        #
        # Deliberately below the arm's design limits, because a jog is what
        # happens with a person standing next to the arm. A goal or a routine runs
        # against the design profile in joint_limits.yaml; this does not.
        self.declare_parameter("jog_max_joint_speed", 0.5)    # [rad/s]
        # The acceleration is PER JOINT: this, or jog_accel_fraction of that
        # joint's limit in joint_limits.yaml, whichever is lower. The limits
        # there are the ones studied for the arm, and a jog never reaches
        # them, not even equals them: J2 and J3, limited to 1.0, jog at 0.9;
        # the wrist and the base, limited to 2.0 or more, at 1.5. Without the
        # file, every joint gets jog_accel_fallback, below every limit in it.
        self.declare_parameter("jog_max_joint_accel", 1.5)    # [rad/s^2]
        self.declare_parameter("jog_accel_fraction", 0.9)
        self.declare_parameter("jog_accel_fallback", 0.5)     # [rad/s^2]
        # Where the studied limits are; empty is barc_moveit_config's own.
        self.declare_parameter("joint_limits_file", "")
        # A floor for VALIDITY, not for shaping: a trajectory point at time zero
        # is an instantaneous jump, and the controller cannot act between its
        # own update ticks anyway. One tick at 200 Hz.
        self.declare_parameter("jog_min_duration", 0.005)
        # How long the JOG state survives the last increment. The stick emits at
        # around 25 Hz, so a gap this long means the operator let go rather than
        # that two increments happened to be spaced out. Without it the reported
        # state would flicker IDLE<->JOG at the rate of the gesture; with it,
        # releasing the stick is a single transition back to IDLE. The same gap
        # tells a stick held against a refusal from a new press (_jog_refuse).
        self.declare_parameter("jog_idle_timeout", 0.3)

        # TURNING ABOUT THE AXIS OF A JOINT, without going through the IK.
        #
        # When the turn asked for lies exactly on the axis of a joint and that
        # axis passes through the TCP, the motion IS that joint: turning it
        # gives the rotation asked for and leaves the tip where it is. Asking
        # the IK in that case is not only unnecessary, it goes wrong -- see
        # `_jog_per_axis`.
        #
        # The two tolerances say when a turn counts as "on the axis". They
        # cannot be zero: the arm is never exactly where it thinks it is, and
        # in the simulator the settling error is already a couple of mm.
        self.declare_parameter("jog_axis_tol_deg", 2.0)
        self.declare_parameter("jog_axis_dist", 0.005)   # [m] from the axis to the TCP

        # THE BOUND ON HOW FAR A JOG MAY MOVE A JOINT.
        #
        # A jog is a small increment; if the answer moves a joint half a turn,
        # what it found is not the increment asked for but ANOTHER posture
        # that ends in the same place -- a wrist or elbow reconfiguration. On
        # a screen that is an arm lashing out at the press of an arrow.
        #
        # PROPORTIONAL TO THE STEP. A single bound cannot serve a 1 mm step
        # and a 100 mm one at once: either it lets a quarter-turn wrist sweep
        # through on the small one -- on the real arm, at the press of an
        # arrow, with someone next to it -- or it refuses the ordinary work of
        # the large one. So the bound of each step comes from its size:
        #
        #     bound = jog_max_joint_jump
        #             + jog_max_joint_jump_per_m   * |TCP displacement|
        #             + jog_max_joint_jump_per_rad * |TCP rotation|
        #
        # A 20 degree floor, which no button or stick increment needs and which
        # already stops a quarter turn. The proportional part lets the
        # legitimate work of a large step through, measured: a 100 mm linear
        # jog in Z costs 43 degrees of J3, and with 10 rad/m the bound of that
        # step is 20 + 57 = 77. A turn costs the joints about what is turned,
        # and the factor 2 leaves room.
        #
        # Near the wrist singularity the proportional part does not apply --
        # see `_jog_targets`: there the wrist pair gets the floor alone.
        self.declare_parameter("jog_max_joint_jump", 0.35)          # [rad] = 20 degrees
        self.declare_parameter("jog_max_joint_jump_per_m", 10.0)    # [rad/m]
        self.declare_parameter("jog_max_joint_jump_per_rad", 2.0)   # [rad/rad]

        # CARTESIAN JOG WITH THE WRIST STRAIGHT: FULL ORIENTATION IF THE WRIST
        # CAN; IF NOT, THE PLANE.
        #
        # With J5 at zero the axes of J4 and J6 are one line and the wrist has
        # no vertical axis left, so it cannot yaw. Moving the TCP sideways
        # needs J1, and J1 yaws the tool with it: keeping the full orientation
        # from there takes J4 and J6 a quarter turn each, a wrist sweep for a
        # 15 mm step.
        #
        # So at that singularity a translation keeps pitch and roll and lets
        # the yaw go: the target orientation is the current one turned about
        # the J1 axis by exactly what J1 is about to turn, which leaves J4, J5
        # and J6 where they are (J5 only takes up the small pitch that J2 and
        # J3 add). Each such step says so in /ui/event_log. A rotation that
        # asks for yaw there has no answer without the sweep and is refused.
        # Away from the singularity nothing changes: full orientation.
        #
        # False refuses the translation instead, like any other step that
        # needs the sweep.
        self.declare_parameter("jog_free_yaw_at_singularity", True)
        # THE WRIST NEARLY STRAIGHT: bent less than this, and more than
        # jog_axis_tol_deg, where it counts as straight and the yaw is let go.
        #
        # In between the orientation is kept whole, and keeping it through a
        # sideways step takes J4 and J6 a turn far larger than the step:
        # measured on this arm, at 5 degrees of J5 a 15 mm step in Y asks J6
        # for 38 degrees, over the bound of that step, while 1 mm goes through.
        # Neither the tolerance nor the bound moves for it. What changes is
        # what the refusal says: why, and the two ways out -- shorter steps,
        # or more bend with a joint jog of J5.
        self.declare_parameter("jog_wrist_near_straight_deg", 10.0)
        # The arm's joints, in the order every joint vector here uses. A
        # parameter so that it matches the controller's list, not a guess.
        self.declare_parameter("joint_names", [
            "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"])

        g = self.get_parameter
        self._group = g("group_name").value
        self._base = g("base_frame").value
        self._tip = g("tip_frame").value
        self._flange = g("flange_frame").value
        self._work_prefix = g("work_frame_prefix").value
        self._plan_time = g("planning_time").value
        self._plan_attempts = g("planning_attempts").value
        self._def_vel = g("default_velocity_scaling").value
        self._def_acc = g("default_acceleration_scaling").value
        self._jog_v = g("jog_max_joint_speed").value
        self._jog_a = g("jog_max_joint_accel").value
        self._jog_a_fraction = g("jog_accel_fraction").value
        self._jog_a_fallback = g("jog_accel_fallback").value
        self._limits_file = g("joint_limits_file").value
        self._jog_min_dt = g("jog_min_duration").value
        self._jog_linger = g("jog_idle_timeout").value
        self._jog_axis_cos = math.cos(math.radians(g("jog_axis_tol_deg").value))
        self._jog_axis_dist = g("jog_axis_dist").value
        self._jog_max_jump = g("jog_max_joint_jump").value
        self._jog_jump_per_m = g("jog_max_joint_jump_per_m").value
        self._jog_jump_per_rad = g("jog_max_joint_jump_per_rad").value
        self._jog_free_yaw = bool(g("jog_free_yaw_at_singularity").value)
        self._jog_near_straight = math.radians(g("jog_wrist_near_straight_deg").value)
        self._joint_names = list(g("joint_names").value)

        # From /robot_description: joint name -> axis, child link and limits;
        # and the shoulder and reach that tell "out of reach" from "not in
        # that posture". Empty and unknown until the model arrives.
        self._urdf = {}
        self._shoulder = None
        self._reach = 0.0
        # How the last activity ended, for /execution_state.
        self._last_end = ExecutionState.ENDED_NONE

        cb = ReentrantCallbackGroup()

        # State read from elsewhere.
        self._state = None            # last SystemState; None until one arrives
        self._joints = {}             # name -> position, from /joint_states
        self._lock = threading.Lock()

        # A jog step in flight. Steps that arrive meanwhile are DROPPED, never
        # queued: a queue would keep the arm moving after the stick is released,
        # which is exactly the failure incremental jogging exists to avoid.
        self._jog_busy = False
        # NOT WIRED IN. Nothing reads this count (_on_jog increments it). It
        # was meant to report how many stick steps were dropped while one was
        # in flight. Missing: a reader, for example a field in the heartbeat
        # detail or a log line when the jog ends.
        self._jog_dropped = 0
        self._jog_deadline = 0.0
        # The last refusal, as its sentence with the numbers taken out, and
        # when it was given; see _jog_refuse. Under a lock: refusals come from
        # the executor threads and from the step's worker.
        self._jog_refusal_key = ""
        self._jog_refusal_t = 0.0
        self._jog_refusal_lock = threading.Lock()
        self._jog_why = ""
        # True when the step is not made because of what it would move, not
        # because it could not be worked out. _jog_why is then the whole
        # sentence, "jog refused: ...", and is not wrapped in "could not work
        # out the jog": that is not what happened, and what the operator has
        # to read is why it is not made.
        self._jog_refused = False
        # A step that goes ahead but not quite as asked -- the yaw let go at
        # the wrist singularity -- leaves its notice here for _run_jog, which
        # logs it at most once every JOG_NOTICE_INTERVAL.
        self._jog_notice = ""
        self._jog_notice_t = 0.0

        # What the arm is doing, and the lock that makes only one thing do it.
        # This is the mutual exclusion the whole node hangs on: a claim decides
        # whether a request runs at all, and it is taken here rather than read
        # from /system_state because a topic is always a message out of date.
        self._activity = ExecutionState.ACTIVITY_NONE
        self._activity_detail = ""
        self._activity_lock = threading.Lock()

        # The move_group or sequence goal currently executing, so that stop can
        # cancel the trajectory in flight instead of waiting for it to end.
        self._inflight = None

        # THE ANSWER BEING WAITED FOR, so that it is not waited for forever.
        # The result of a goal or tool_manager's answer never arrives if the
        # process that had to give it died: rclpy's client does not see the
        # server go, and the node would be left with the goal "in progress",
        # motion_active true, the mode in MOVE or AUTO and Close refused until
        # it was restarted by hand. Here go the future, how to tell whether
        # its server is still there, who is being waited for and since when it
        # is missing; _watch_wait looks at it on every heartbeat and gives up
        # after SERVER_TIMEOUT.
        #
        # And the server that counts is THE ONE THAT RECEIVED THE GOAL, not any
        # server with that name (see _same_server). Measured: link_manager
        # relaunches move_group and the new one serves /move_action 3.3 s after
        # the old one is killed, only a second later than SERVER_TIMEOUT. With
        # bare server_is_ready() the new one would cover the dead one and the
        # goal would hang again; the new one knows nothing about it.
        self._wait = None
        self._wait_lock = threading.Lock()

        # Latched like its publisher, mode_manager: a state is what a reader
        # that starts later needs first.
        self.create_subscription(SystemState, "/system_state", self._on_state, LATCHED,
                                 callback_group=cb)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10,
                                 callback_group=cb)
        self.create_subscription(JogStep, "/jog_step", self._on_jog, 10,
                                 callback_group=cb)

        # The model, from the same source the planner uses. The jog needs the
        # AXES of the joints, not just their limits: axes copied by hand into
        # a parameter go stale the day somebody touches the model, and the
        # symptom would be a jog that turns about something else.
        self.create_subscription(String, "/robot_description", self._on_urdf, LATCHED,
                                 callback_group=cb)

        # TF gives the live TCP pose, and it is also what makes the tool frame
        # usable as a jog reference: fitting a different tool publishes a
        # different frame, and the maths below follows it with no code change.
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._exec_pub = self.create_publisher(ExecutionState, "/execution_state", 10)
        # Where a guarded move of a routine ended.
        self._capture_pub = self.create_publisher(RoutineCapture, "/routine_capture", 10)
        # The joints of the last seconds, for the instant a guard fired.
        self._joint_hist = deque(maxlen=400)
        self._logic_timer = None
        self._tick_lock = threading.Lock()
        self._log = EventLogger(self).log

        self._move_client = ActionClient(self, MoveGroup, "/move_action",
                                         callback_group=cb)
        self._controller_action = g("controller_action").value
        self._traj_client = ActionClient(self, FollowJointTrajectory,
                                         self._controller_action,
                                         callback_group=cb)
        self._ik_client = self.create_client(GetPositionIK, "/compute_ik",
                                             callback_group=cb)
        # The TCP of a destination given in joints: where an arc began, when
        # one paused partway has to go on along its circle.
        self._fk_client = self.create_client(GetPositionFK, "/compute_fk",
                                             callback_group=cb)

        # THE TRAJECTORY ON THE CONTROLLER, for the pause. True while one sent
        # from here executes: a pause then holds the arm where it is, while
        # during planning or a tool action it waits for the end of that. When
        # it started and when the pause was asked for, node clock, tell where
        # along the plan to look for the arm. And every hold sent is counted,
        # so a jog step ended by one is not reported as a failure.
        self._executing = False
        self._exec_t0 = None
        self._pause_t = None
        self._holds = 0
        self._last_hold = None

        self._seq_client = ActionClient(self, MoveGroupSequence,
                                        "/sequence_move_group", callback_group=cb)
        # This system's own servers, by relative name like input_router's
        # clients: resolved against this node's namespace, they stay paired with
        # routine_manager and tool_manager if the three run inside one.
        self._routine_client = self.create_client(LoadRoutine, "routine_manager/load_routine",
                                                callback_group=cb)
        self._tool_client = self.create_client(ToolCommand, "tool_manager/command",
                                               callback_group=cb)
        # For the zeros a routine declares (work_zeros:).
        self._zero_client = self.create_client(SetZero, "mode_manager/set_zero",
                                               callback_group=cb)
        # A routine that fails is a stop in the form of an alarm: raised
        # through mode_manager like every other alarm.
        self._alarm_client = self.create_client(RaiseAlarm, "mode_manager/raise_alarm",
                                                callback_group=cb)
        # The group a routine's signals subscribe in (signals.py).
        self._cb = cb

        # Latched, and published once at startup. It is a STATE, and a state
        # that only speaks when it changes leaves whoever arrives later with
        # nothing: a transport panel opened while the arm is idle would stay
        # blank until somebody happened to run a routine.
        self._playback_pub = self.create_publisher(PlaybackState, "/playback_state",
                                                   LATCHED)
        # The running routine's signals and variables, for whoever watches it.
        self._values_pub = self.create_publisher(RoutineValues, "/routine_values", LATCHED)
        self._values_timer = None

        self._server = ActionServer(
            self, MoveToPosition, "move_to_position",
            execute_callback=self._execute_goal,
            goal_callback=self._accept_goal,
            cancel_callback=self._on_cancel,
            callback_group=cb)
        self._routine_server = ActionServer(
            self, ExecuteRoutine, "execute_routine",
            execute_callback=self._execute_routine,
            goal_callback=self._accept_routine,
            cancel_callback=self._on_cancel,
            callback_group=cb)
        self.create_service(SetPlayback, "~/set_playback", self._srv_playback,
                            callback_group=cb)

        # Playback state, shared with whoever is watching. PAUSED still counts as
        # motion in progress: the routine is loaded and holding its place.
        self._pb_state = PlaybackState.STATE_IDLE
        self._pb_routine = ""
        self._pb_index = 0
        self._pb_total = 0
        self._pb_laps = 0
        self._pb_stop = False
        self._pb_paused = threading.Event()
        self._pb_paused.set()          # set = running, clear = paused
        # The routine as actions (PlaybackState.msg): (kind, first step, last
        # step) of each, and which one is in progress.
        self._pb_actions = []
        # THE ROUTINE'S LOGIC (logic.py, signals.py), while one with signals
        # or logic steps runs; None otherwise. What a wait holds still for,
        # for /playback_state. Whether an `end` step finished it, and the
        # step and reason of a logic failure, which raises the alarm.
        self._logic = None
        self._signals = None
        self._pb_waiting = ""
        self._waiting_before = ""
        self._pb_ended = False
        self._logic_failure = None
        # How many moves and waits the routine has done (_moves_and_waits;
        # not _activity, which is who has the arm); a `while` pass that did
        # none takes at least 10 ms. Then the head of the loop a jump goes
        # back to, and whether its moves are planned segment by segment
        # (computed points, move_by).
        self._moves_and_waits = 0
        self._loop_again = None
        self._dynamic = False
        self._speed = (0.0, 0.0)
        # What cuts the motion or the wait in progress (("guard", i)
        # or ("watch", k)) and the step it cut; a watch whose steps run at
        # the next step; each watch's last value (rising edges); how deep in
        # a watch's steps; the pause a watch made, for its resume_when; the
        # guarded move in flight.
        self._cut = None
        self._cut_at = None
        self._watch_pending = None
        self._watch_edges = {}
        self._in_watch = 0
        self._paused_by = None
        self._resume_was = False
        self._guard = None
        self._watch_decls = []
        self._blend_cut = set()
        self._run_radii = []
        # TCP positions already asked of the kinematics, by joint values.
        self._fk_cache = {}
        self._pb_action = 0
        self._act_t0 = None            # when the action in progress started
        # Its time on hold, left out of its elapsed time: what the panel shows
        # is how long the action has been at work, the figure that traces what
        # the arm did. The hold in progress, if any, counts from _act_hold_t0.
        self._act_held = 0.0
        self._act_hold_t0 = None
        # Its progress along a run of moves, by trajectory time. A pause
        # replans the rest as a new trajectory, so what was made before it
        # is kept in the base and the new plan fills what is left.
        self._act_base = 0.0
        self._act_dur = 0.0            # [s] of the trajectory executing now; 0 when none

        self._hb = Heartbeat(self, callback_group=cb)

        # Whether move_group plans for the tool that is fitted (_check_model).
        self._model = ExecutionState.MODEL_UNKNOWN
        self._model_detail = ""
        self._model_tcp = []
        self._model_future = None
        self._model_asked_at = 0.0
        # Which tool MODEL move_group was started with: a parameter of its own
        # (barc_utils.fitted.MODEL_PARAM), against the one fitted now.
        self._param_client = self.create_client(GetParameters, "/move_group/get_parameters",
                                                callback_group=cb)
        self.create_timer(1.0, self._check_model, callback_group=cb)

        self._publish_activity()
        self._publish_playback()
        self.create_timer(1.0, self._publish_activity, callback_group=cb)
        # The progress of the action in progress moves between events, so it
        # is republished while a routine is loaded: 5 Hz reads as continuous
        # on a bar and costs nothing when idle.
        self.create_timer(0.2, self._tick_playback, callback_group=cb)
        # Fast enough that letting go of the stick feels immediate, cheap enough
        # to leave running: it does nothing unless a jog is expiring.
        self.create_timer(0.1, self._expire_jog, callback_group=cb)
        self._log(EventLog.LEVEL_INFO, "motion_controller ready")

    # Each responsibility lives in its own file, one partial class each: see
    # WHERE THINGS ARE in the module docstring.


def main(args=None):
    """Entry point: spin the node on a multi-threaded executor until a signal."""
    rclpy.init(args=args)
    node = MotionController()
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
