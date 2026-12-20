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

CALLS
  * /move_action, /sequence_move_group   MoveIt, planning only
  * /compute_ik, /compute_fk             MoveIt
  * the controller_action parameter      FollowJointTrajectory: every planned
                                         trajectory, the jog steps and the hold
  * routine_manager/load_routine, tool_manager/command    relative names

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
"""

import copy
import math
import os
import re
import threading
import time
from collections import deque
from xml.etree import ElementTree

import numpy as np
import yaml
from ament_index_python.packages import (PackageNotFoundError,
                                         get_package_share_directory)

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration as RclDuration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration, Time
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup, MoveGroupSequence
from moveit_msgs.msg import MotionSequenceItem, MotionSequenceRequest
from moveit_msgs.msg import (Constraints, JointConstraint, MoveItErrorCodes,
                             PositionConstraint, RobotState)
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from barc_utils.eventlog import EventLogger
from barc_utils.fitted import MODEL_PARAM, read_fitted
from barc_utils.heartbeat import Heartbeat
from barc_utils.qos import LATCHED
from barc_utils.rotations import (matrix_to_quat, matrix_to_rpy, quat_to_matrix, quat_to_rpy,
                            rpy_to_matrix)
from barc_interfaces.action import ExecuteRoutine, MoveToPosition
from barc_interfaces.msg import ExecutionState
from barc_interfaces.msg import RoutineValue, RoutineValues
from barc_interfaces.msg import (EventLog, JogStep, PlaybackState, RoutineCapture,
                                RoutineStep, SystemState, WatchDecl, Waypoint)
from barc_interfaces.srv import LoadRoutine, RaiseAlarm, SetPlayback, SetZero, ToolCommand
from barc_routine_logic.expr import EvalError

from barc_motion_controller import resume
from barc_motion_controller.logic import Logic, LogicError
from barc_routine_logic.show import show
from barc_motion_controller.signals import SignalManager

# How long a server may be missing from the graph, or silent after a stop,
# before the request waiting on it is given up [s]. Wall time: it measures the
# graph, and a paused Gazebo must not freeze it. Long enough that a discovery
# blink does not drop a healthy goal.
SERVER_TIMEOUT = 2.0

# One jog notice every this many seconds at most [s]. A notice says a step
# went ahead not quite as asked, and the stick would repeat it at 25 Hz. Only
# notices: a REFUSAL is never braked by time (see _jog_refuse), because a
# refusal that does not reach the log is a press that did nothing for no
# reason anyone can see.
JOG_NOTICE_INTERVAL = 2.0
# The first HOME after enabling goes unplanned (_move_unplanned) at the jog's
# speed and accelerations, this many times slower: the arm comes from where it
# fell, and nobody chose the path.
HOMING_SLOWER = 2.0

# THE ARM AT REST AFTER A HOLD: no joint moving more than SETTLE_TOL [rad] for
# SETTLE_WINDOW [s], waited for at most SETTLE_TIMEOUT [s]. A pause is worked
# out from where the arm ends up, not from where it was when the pause was
# asked for: the real arm brakes along its path for a while after the order,
# and a plan made while it still moves starts from the wrong place. Wall
# time, like SERVER_TIMEOUT.
SETTLE_TOL = 5e-4
SETTLE_WINDOW = 0.2
SETTLE_TIMEOUT = 3.0

# How far before the pause, along the plan, the arm may be found to have
# stopped [s]. The order goes out when the pause is asked for and the arm
# stops at or after that point; the margin covers the goal starting later on
# the controller than it was accepted here.
PAUSE_LOOKBACK = 1.0

# The share of the way to its nearer neighbour a corner's blend may take:
# RoutineStep.BLEND_MAX_PERCENT, the one number routine_manager and the interface
# also hold a blend to. Half is where two neighbouring blends would touch, and
# Pilz refuses blends that touch ("Blend radius too large"): measured on this
# arm, three corners 40 mm apart blended at 20 mm fail and at 18 mm fly.
BLEND_ROOM = RoutineStep.BLEND_MAX_PERCENT / 100.0

# How much further than its blend radius the TCP may pass from a move's
# destination for the pass to count, when the destination is looked for by
# where the tool is [m]. A corner blended by Pilz is cut inside a sphere of
# that radius about the point and never leaves it by more than the planner's
# own tolerance; a pass further out is the trajectory going somewhere else.
TCP_NEAR = 0.005

# The planner's TCP against the tool's (_check_model). The fitted file carries
# six decimals, so the two agree to far less than this when they are the same
# tool; a tool that differs by less than half a millimetre plans the same.
MODEL_POS_TOL = 5e-4          # [m]
MODEL_ANGLE_TOL = 0.002       # [rad]
# How often a routine's watches and guarded move are checked besides on every
# message of its signals (conditions on tcp, time() or variables have none).
LOGIC_TICK = 0.02

# A /compute_fk unanswered this long is a move_group going down or still
# loading: UNKNOWN, and asked again.
MODEL_ANSWER_TIMEOUT = 3.0    # [s]

# A trajectory the controller aborted within this long after one of this
# node's holds went out was ended by that hold, not by a fault (see
# hold_preempted).
HOLD_LOOKBACK = 1.0           # [s]

# How often /routine_values goes out while a routine with logic runs [s]:
# enough to watch a pedal, not a scope.
VALUES_PERIOD = 0.2


def routine_values(routine, signals, variables):
    """The RoutineValues message: `signals` from SignalManager.snapshot(),
    `variables` the routine's (Logic.vars), in their declared order."""
    msg = RoutineValues(routine=routine)
    for name, is_pub, value in signals:
        text, known = show(value)
        msg.values.append(RoutineValue(
            kind=RoutineValue.KIND_OUT if is_pub else RoutineValue.KIND_IN,
            name=name, text=text, known=known))
    for name, value in variables.items():
        text, known = show(value)
        msg.values.append(RoutineValue(kind=RoutineValue.KIND_VARIABLE, name=name,
                                       text=text, known=known))
    return msg


def hold_preempted(last_hold, sent_at, lookback=HOLD_LOOKBACK):
    """Whether an aborted trajectory was preempted by this node's own hold.

    A pause sends a hold goal with send_goal_async, and the controller
    aborts the running trajectory for it ("preempted by new incoming
    action"). Two ways the abort can be read wrong if only the playback
    state is looked at when the result comes back:
      - the pause is already lifted (a dead-man let go and pressed again
        within a few tens of ms): nothing says "paused" any more;
      - the hold of a pause reaches the controller AFTER the trajectory sent
        on the resume, and preempts that one instead.
    Both are a hold of ours sent since shortly before this trajectory went
    out. Read as "preempted", the caller replans the rest from where the arm
    is, as after any pause.
    """
    return last_hold is not None and last_hold >= sent_at - lookback


class ServerLost(Exception):
    """The server being waited on disappeared with the answer pending.

    Raised by the `await` of a wait that _watch_wait gives up on. It is caught
    where the wait was, and turned into that place's usual failure with the
    reason inside; it never leaves the node.
    """


class MotionController(Node):

    def __init__(self):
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
        # Where a guarded move of a routine ended (stage 3 of routine logic).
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
        # A routine that fails is a stop in the form of an alarm (the owner,
        # 2026-12-03): raised through mode_manager like every other alarm.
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
        # Stage 2 of routine logic: how many moves and waits the routine has
        # done (_moves_and_waits; not _activity, which is who has the arm) (a `while` pass that did none takes at least 10 ms), the head
        # of the loop a jump goes back to, and whether its moves are planned
        # segment by segment (computed points, move_by).
        self._moves_and_waits = 0
        self._loop_again = None
        self._dynamic = False
        self._speed = (0.0, 0.0)
        # Stage 3: what cuts the motion or the wait in progress (("guard", i)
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

    # ------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------
    def _on_state(self, msg: SystemState):
        previous = self._state
        self._state = msg

        # An estop that waits for the current motion to finish is not an estop.
        # Authority is also rechecked between routine segments, but a segment can
        # be seconds long and a goal longer, so the edge is acted on here.
        #
        # On a PHYSICAL estop the arm has already stopped by the time this
        # arrives -- the button is resolved in firmware, without ROS. Sending the
        # order anyway is harmless and keeps one path for both cases; what
        # matters is that whatever was running is abandoned rather than resumed
        # when the arm comes back.
        #
        # Not every alarm stops what is running. A BLOCK refuses new work and
        # lets the current segment finish -- tool_manager dying mid-routine does
        # not justify clamping the arm somewhere between two taught points --
        # while a HALT means the position cannot be trusted and the arm stops
        # where it is. mode_manager has withdrawn the permission either way,
        # so the routine ends at its next boundary regardless.
        alarm_halts = (msg.mode == SystemState.MODE_ALARM
                       and msg.alarm_severity in (SystemState.SEVERITY_HALT,
                                                  SystemState.SEVERITY_DEENERGISE))
        halted = msg.estop_latched or alarm_halts
        was = previous is not None and (
            previous.estop_latched
            or (previous.mode == SystemState.MODE_ALARM
                and previous.alarm_severity in (SystemState.SEVERITY_HALT,
                                                SystemState.SEVERITY_DEENERGISE)))
        if halted and not was and self._activity != ExecutionState.ACTIVITY_NONE:
            self._pb_stop = True
            self._pb_paused.set()
            self._interrupt()
            self._log(EventLog.LEVEL_WARN,
                      "emergency stop: whatever was running is abandoned")

    def _on_joints(self, msg: JointState):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = pos
            if all(n in self._joints for n in self._joint_names):
                self._joint_hist.append(
                    (time.monotonic(), [self._joints[n] for n in self._joint_names]))

    def _joints_at(self, t):
        """The joints at the monotonic instant `t`, between the two states
        around it; the latest if it is newer than all."""
        with self._lock:
            hist = list(self._joint_hist)
        if not hist:
            return self._current_positions()
        if t >= hist[-1][0]:
            return list(hist[-1][1])
        for (t0, q0), (t1, q1) in zip(hist, hist[1:]):
            if t0 <= t <= t1:
                a = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                return [x + a * (y - x) for x, y in zip(q0, q1)]
        return list(hist[0][1])

    def _current_positions(self):
        with self._lock:
            if not all(n in self._joints for n in self._joint_names):
                return None
            return [self._joints[n] for n in self._joint_names]

    # ------------------------------------------------------------------
    # Who has the arm
    # ------------------------------------------------------------------
    def _claim(self, activity: int, detail: str = "") -> bool:
        """Take the arm for this activity. False if something else has it.

        Claiming and checking happen under one lock, which is the point: two
        goals arriving in the same instant would both read allow_goal as true
        from /system_state and both start planning. Only the node that executes
        can settle that, and only atomically.
        """
        with self._activity_lock:
            if self._activity not in (ExecutionState.ACTIVITY_NONE, activity):
                return False
            changed = (self._activity != activity or self._activity_detail != detail)
            self._activity = activity
            self._activity_detail = detail
        if changed:
            self._publish_activity()
        return True

    def _release(self):
        """Hand the arm back. mode_manager returns the system to its base state."""
        with self._activity_lock:
            if self._activity == ExecutionState.ACTIVITY_NONE:
                return
            self._activity = ExecutionState.ACTIVITY_NONE
            self._activity_detail = ""
        self._publish_activity()

    def _expire_jog(self):
        """Drop the JOG state once the stick has been quiet long enough.

        A jog is a stream of increments, not one motion, so it has no natural
        end to report. The quiet period is what distinguishes a released stick
        from the gap between two steps, and it is why letting go produces one
        transition back to IDLE instead of one per increment.
        """
        if self._activity != ExecutionState.ACTIVITY_JOG or self._jog_busy:
            return
        # Wall clock, deliberately, not the node clock. This measures how long
        # a hand has been off a stick, which has nothing to do with simulation
        # time: under use_sim_time a paused Gazebo would freeze the deadline and
        # leave the system reporting JOG for as long as the pause lasted.
        if time.monotonic() < self._jog_deadline:
            return
        self._release()

    # ------------------------------------------------------------------
    # Authority
    # ------------------------------------------------------------------
    def _permitted(self, what: str):
        """Return None if allowed, else why not. Absence of state is a refusal:
        without mode_manager there is no authority, and no authority means no
        motion rather than free motion."""
        st = self._state
        if st is None:
            return "no system state yet: is mode_manager running?"
        if getattr(st, f"allow_{what}"):
            return None
        if st.mode == SystemState.MODE_ALARM:
            return f"alarm active: {st.alarm_detail or 'fault'}"
        if st.estop_latched:
            return "estop latched"
        return f"{what} not allowed in the current mode"

    # ------------------------------------------------------------------
    # MoveToPosition
    # ------------------------------------------------------------------
    def _accept_goal(self, goal):
        why = self._permitted("goal")
        if why:
            self._log(EventLog.LEVEL_WARN, f"goal refused: {why}")
            return GoalResponse.REJECT
        if not self._claim(ExecutionState.ACTIVITY_GOAL, "goal"):
            self._log(EventLog.LEVEL_WARN, "goal refused: the arm is already busy")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def _execute_goal(self, handle):
        """Resolve the target, plan and move, and say how it ended.

        The target becomes joint values first, so an unreachable one ends here
        as ENDED_UNREACHABLE before anything is planned. A pause holds the arm
        where it is and play replans from where it stopped.
        """
        req = handle.request
        result = MoveToPosition.Result()
        self._pb_stop = False
        self._pb_paused.set()
        try:
            targets = await self._resolve_targets(req, result)
            if targets is None:
                # SAID OUT LOUD: aborting in silence would leave the log at
                # "going to ..." and the mode in ARRIVED with the arm not having
                # moved, which from the screen reads as having arrived. The
                # action result, where the reason also goes, is read by nobody.
                handle.abort()
                self._last_end = ExecutionState.ENDED_UNREACHABLE
                self._log(EventLog.LEVEL_WARN, result.message)
                return result

            fb = MoveToPosition.Feedback()
            fb.phase = MoveToPosition.Feedback.PHASE_PLANNING
            handle.publish_feedback(fb)

            # Pausing a goal holds the arm where it is; play replans from there
            # to the same target. That is why this is a loop rather than a
            # single call, and why resuming is a fresh plan and not a resumed
            # one: the arm is not where the original plan assumed.
            while True:
                ok, code, detail = await self._plan_and_move(req, targets)
                if ok or detail != "preempted":
                    break
                if self._pb_stop or handle.is_cancel_requested:
                    ok, code, detail = False, MoveToPosition.Result.ERROR_CANCELLED, "stopped"
                    break
                if self._pb_paused.is_set():
                    # Preempted by neither pause nor stop: somebody else
                    # cancelled it, and retrying would fight them.
                    ok, code, detail = False, MoveToPosition.Result.ERROR_CANCELLED, "cancelled"
                    break
                self._wait_still()
                self._log(EventLog.LEVEL_INFO, "paused; play replans from here")
                self._pb_paused.wait()
                if self._pb_stop:
                    ok, code, detail = False, MoveToPosition.Result.ERROR_CANCELLED, "stopped"
                    break

            result.success = ok
            result.error_code = self._blame(code)
            result.message = detail
            result.final_joint_positions = self._current_positions() or []
            if ok:
                handle.succeed()
                self._last_end = ExecutionState.ENDED_OK
                self._log(EventLog.LEVEL_INFO, "goal reached")
            else:
                handle.abort()
                self._last_end = (ExecutionState.ENDED_CANCELLED
                                  if code == MoveToPosition.Result.ERROR_CANCELLED
                                  else ExecutionState.ENDED_FAILED)
                self._log(EventLog.LEVEL_WARN, f"goal failed: {detail}")
            return result
        finally:
            self._pb_paused.set()
            self._release()

    def _blame(self, code):
        """Report an estop as an estop.

        A goal killed by one would otherwise fail as ERROR_CANCELLED or
        ERROR_EXECUTION_FAILED, which reads as a fault in the motion and sends
        whoever is debugging it to look at the planner.
        """
        st = self._state
        if code != MoveToPosition.Result.ERROR_NONE and st is not None \
                and st.estop_latched:
            return MoveToPosition.Result.ERROR_ESTOP
        return code

    async def _resolve_targets(self, req, result):
        """Every target type becomes joint values before planning.

        Doing the IK here rather than handing MoveIt a pose constraint keeps one
        execution path, and it makes an unreachable pose report ERROR_IK_FAILED
        instead of the generic no-plan that a pose constraint would return."""
        if req.target_type == MoveToPosition.Goal.TARGET_JOINTS:
            if len(req.joint_positions) != len(self._joint_names):
                result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                result.message = (f"expected {len(self._joint_names)} joint values, "
                                  f"got {len(req.joint_positions)}")
                return None
            return list(req.joint_positions)

        if req.target_type == MoveToPosition.Goal.TARGET_POSE:
            pose = self._pose_in_cartesian(req)
            frame = None
            if pose is not None:
                frame, why = self._frame_in_base(pose.header.frame_id)
                if frame is None:
                    result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                    result.message = why
                    return None
            if pose is not None and not self._complete_pose(req, pose, frame,
                                                            req.tip_frame):
                result.error_code = MoveToPosition.Result.ERROR_IK_FAILED
                result.message = "no TCP reading to fill in what was not asked for"
                return None
            if pose is None:
                result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                result.message = f"unknown coordinate system {req.coordinates}"
                return None
            joints = await self._solve_ik(pose)
            if joints is None:
                # Holding what was not asked for does not work. Giving it up is
                # tried next, because what was really asked for is the point.
                joints, notice, reason = await self._approach(req, pose)
                if joints is None:
                    result.error_code = MoveToPosition.Result.ERROR_IK_FAILED
                    result.message = reason
                    return None
                self._log(EventLog.LEVEL_WARN, notice)

            if req.path_type == MoveToPosition.Goal.PATH_CIRC:
                # Frozen: from the rest posture the wrist is singular and no arc leaves it.
                result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
                result.message = "the arc is frozen; use ptp or lin"
                return None
            return joints

        if req.target_type == MoveToPosition.Goal.TARGET_WAYPOINT:
            joints = await self._waypoint_joints(req.waypoint_name)
            if joints is None:
                result.error_code = MoveToPosition.Result.ERROR_UNKNOWN_WAYPOINT
                result.message = f"no reachable waypoint named '{req.waypoint_name}'"
                return None
            return joints

        result.error_code = MoveToPosition.Result.ERROR_NO_PLAN
        result.message = f"unknown target type {req.target_type}"
        return None

    async def _waypoint_joints(self, name):
        """Find a taught point, named `routine/point`.

        The routine is REQUIRED, and a bare point name resolves to nothing: two
        routines may each have a `p1`, and picking one of them would be a guess
        that looks like a feature until the day it picks wrong.

        Only taught points resolve this way. A programmed one is a pose against
        a work frame, and answering it here would mean guessing which frame the
        caller meant."""
        if "/" in name:
            routine_name, point_name = name.split("/", 1)
        else:
            routine_name, point_name = "", name
        if not routine_name or not self._routine_client.wait_for_service(timeout_sec=2.0):
            return None
        req = LoadRoutine.Request()
        req.routine_name = routine_name
        res = await self._routine_client.call_async(req)
        if res is None or not res.success:
            return None
        for s in res.steps:
            if (s.kind == RoutineStep.KIND_MOVE and s.point.name == point_name
                    and s.point.target_kind == Waypoint.TARGET_JOINTS):
                return list(s.point.joint_positions)
        return None

    def _pose_in_cartesian(self, req):
        """The goal pose in cartesian coordinates, or None if it cannot be read.

        A destination is a point; the coordinate system only decides which three
        numbers were convenient to type, and the rest of the node deals with one
        kind of pose."""
        if req.coordinates == MoveToPosition.Goal.COORD_CARTESIAN:
            return req.pose

        # Curvilinear systems are frozen: carrying three through every layer triples each change.
        return None

    async def _solve_ik(self, pose_stamped: PoseStamped, timeout=1.0, seed=None):
        """Joint values for a pose, or None.

        The search starts from `seed`, where the arm is if none is given, and
        answers with the solution it finds near it: of the postures that
        reach the same pose, the one the seed is in.
        """
        if not self._ik_client.wait_for_service(timeout_sec=2.0):
            return None
        if seed is None:
            seed = self._current_positions()
        if seed is None:
            return None

        req = GetPositionIK.Request()
        req.ik_request.group_name = self._group
        req.ik_request.avoid_collisions = True
        # The trials of _approach go with a shorter timeout: there are many of
        # them, they run after a failure and they only have to answer yes or no.
        req.ik_request.timeout = Duration(sec=int(timeout),
                                          nanosec=int((timeout % 1) * 1e9))
        req.ik_request.pose_stamped = pose_stamped
        req.ik_request.robot_state = RobotState()
        req.ik_request.robot_state.joint_state.name = list(self._joint_names)
        req.ik_request.robot_state.joint_state.position = seed

        res = await self._ik_client.call_async(req)
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None

        got = dict(zip(res.solution.joint_state.name,
                       res.solution.joint_state.position))
        if not all(n in got for n in self._joint_names):
            return None
        return [got[n] for n in self._joint_names]

    def _wrist_singular(self):
        """The joint that has to leave zero, or None if the wrist is fine.

        Two joints with parallel axes are, for what matters, one: the wrist
        loses a degree of freedom and the IK has no reliable answer right
        there. The one that undoes it is the joint between the two, which is
        what separates them when it turns.

        It is checked this way and not as "J5 at zero" because what makes the
        singularity is the parallelism, not a particular number: if the model
        ever changes, this stays true and a comparison against zero does not.
        """
        if not self._urdf:
            return None
        tip = self._tcp_pose()
        if tip is None:
            return None
        p_tcp = np.array([tip.position.x, tip.position.y, tip.position.z])

        axes, through_tcp = [], []
        for name in self._joint_names:
            data = self._urdf.get(name)
            if data is None or data["child"] is None:
                return None
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._base, data["child"], rclpy.time.Time(),
                    timeout=RclDuration(seconds=0.2))
            except TransformException:
                return None
            axis = quat_to_matrix(tf.transform.rotation) @ data["axis"]
            axes.append(axis)
            # If the axis passes through the tip, turning that joint does not
            # move the tip. That is what tells the WRIST joints from the arm's.
            d = p_tcp - np.array([tf.transform.translation.x,
                                  tf.transform.translation.y,
                                  tf.transform.translation.z])
            through_tcp.append(float(np.linalg.norm(d - np.dot(d, axis) * axis))
                               <= self._jog_axis_dist)

        # TWO PARALLEL AXES ARE NOT ENOUGH. On this arm J2, J3 and J5 all pitch
        # and are parallel all the time without that being a singularity: they
        # move the tip, so they still contribute. The one that hurts is the
        # WRIST one, two tool turns about the same line, and what tells them
        # apart is that their axis passes through the tip.
        for i in range(len(axes)):
            j = i + 2
            if (j < len(axes) and through_tcp[i] and through_tcp[j]
                    and abs(float(np.dot(axes[i], axes[j]))) > self._jog_axis_cos):
                return self._joint_names[i + 1]
        return None

    def _arc_constraint(self, midpoint, kind="interim"):
        """The interim point, or the centre, in the form Pilz expects it.

        It does not travel as a field of its own but inside `path_constraints`,
        with the name saying which of the two it is: "interim" a point passed
        through, "center" the centre of the circle. That is the only way to
        give it, and without it a CIRC is refused.
        """
        c = Constraints()
        c.name = kind
        pc = PositionConstraint()
        pc.header.frame_id = self._base
        pc.link_name = self._tip
        pose = Pose()
        pose.position.x = float(midpoint[0])
        pose.position.y = float(midpoint[1])
        pose.position.z = float(midpoint[2])
        pose.orientation.w = 1.0
        pc.constraint_region.primitive_poses = [pose]
        pc.weight = 1.0
        c.position_constraints = [pc]
        return c

    async def _move_unplanned(self, req, targets):
        """The first HOME after enabling: straight to the joints, no MoveIt.

        With its drives off the real arm falls and comes to rest where its links
        stop it, often past a soft limit, and MoveIt refuses to plan from a
        start outside the limits. So this one goal goes as the jog goes: one
        point, interpolated in joint space by the controller, in the time the
        jog's speed and accelerations give (_jog_duration) times
        HOMING_SLOWER. Only joint targets, and only while SystemState.homed is
        false: once the soft limits hold every motion is planned.
        """
        st = self._state
        if req.target_type != MoveToPosition.Goal.TARGET_JOINTS:
            return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                    "an unplanned move takes joint values only")
        if st is None or st.homed:
            return (False, MoveToPosition.Result.ERROR_NOT_AUTHORISED,
                    "an unplanned move is only the first HOME after enabling")
        cur = self._current_positions()
        if cur is None:
            return (False, MoveToPosition.Result.ERROR_EXECUTION_FAILED,
                    "no joint readings to start from")
        dt = HOMING_SLOWER * self._jog_duration([abs(t - c) for t, c in zip(targets, cur)])
        traj = JointTrajectory()
        traj.joint_names = list(self._joint_names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in targets]
        sec = int(dt)
        pt.time_from_start = Duration(sec=sec, nanosec=int((dt - sec) * 1e9))
        traj.points = [pt]
        self._log(EventLog.LEVEL_INFO, f"first HOME, unplanned, in {dt:.1f} s")
        outcome, text = await self._execute(traj)
        if outcome == "done":
            return True, MoveToPosition.Result.ERROR_NONE, ""
        if outcome == "preempted":
            return False, MoveToPosition.Result.ERROR_CANCELLED, "preempted"
        return False, MoveToPosition.Result.ERROR_EXECUTION_FAILED, text

    async def _plan_and_move(self, req, targets):
        """Plan to the joint targets with move_group, and execute the plan.

        Returns (ok, error_code, detail). detail is "preempted" when a pause or
        a stop from here ended it, so the caller can tell which; otherwise it
        is the sentence the operator reads.
        """
        if req.unplanned:
            return await self._move_unplanned(req, targets)
        if not self._move_client.wait_for_server(timeout_sec=3.0):
            return False, MoveToPosition.Result.ERROR_NO_PLAN, "move_group not available"

        goal = MoveGroup.Goal()
        goal.request.group_name = self._group
        goal.request.num_planning_attempts = self._plan_attempts
        goal.request.allowed_planning_time = self._plan_time
        goal.request.max_velocity_scaling_factor = req.velocity_scaling or self._def_vel
        goal.request.max_acceleration_scaling_factor = (
            req.acceleration_scaling or self._def_acc)

        c = Constraints()
        for name, pos in zip(self._joint_names, targets):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(pos)
            jc.tolerance_above = 0.005
            jc.tolerance_below = 0.005
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        goal.request.goal_constraints = [c]

        # THE PATH TYPE IS HONOURED. PTP is left to the default planner;
        # straight and arc go to Pilz, which is the one that knows lines and
        # circles in the tool's space.
        if req.path_type in (MoveToPosition.Goal.PATH_LIN,
                             MoveToPosition.Goal.PATH_CIRC):
            goal.request.pipeline_id = "pilz_industrial_motion_planner"
            goal.request.planner_id = (
                "LIN" if req.path_type == MoveToPosition.Goal.PATH_LIN else "CIRC")

        # Planned only: the trajectory is executed from here (see the module
        # docstring).
        goal.planning_options.plan_only = True

        ready = self._same_server("/move_action", self._move_client)
        try:
            handle = await self._await_server(
                self._move_client.send_goal_async(goal), ready, "move_group")
        except ServerLost as exc:
            return False, MoveToPosition.Result.ERROR_EXECUTION_FAILED, str(exc)
        if not handle.accepted:
            return False, MoveToPosition.Result.ERROR_NO_PLAN, "move_group rejected the goal"

        # Kept where pause and stop can reach it while planning.
        self._inflight = handle
        try:
            res = await self._await_server(handle.get_result_async(), ready, "move_group")
        except ServerLost as exc:
            return False, MoveToPosition.Result.ERROR_EXECUTION_FAILED, str(exc)
        finally:
            self._inflight = None
        val = res.result.error_code.val
        if val == MoveItErrorCodes.SUCCESS:
            if self._pb_stop or not self._pb_paused.is_set():
                # Asked for while planning: nothing has moved yet.
                return False, MoveToPosition.Result.ERROR_CANCELLED, "preempted"
            outcome, text = await self._execute(res.result.planned_trajectory.joint_trajectory)
            if outcome == "done":
                return True, MoveToPosition.Result.ERROR_NONE, "goal reached"
            if outcome == "preempted":
                return False, MoveToPosition.Result.ERROR_CANCELLED, "preempted"
            return False, MoveToPosition.Result.ERROR_EXECUTION_FAILED, text
        if val == MoveItErrorCodes.PREEMPTED:
            # Cancelled by us. The caller decides whether that was a pause to
            # replan from or a stop to give up on.
            return False, MoveToPosition.Result.ERROR_CANCELLED, "preempted"
        # NO IK IS NOT THE SAME AS NO ROOM. The IK running out of answers
        # somewhere along the path and the path asking a joint for more than it
        # has are different faults with different fixes, but MoveIt returns
        # both as "could not plan". Telling the operator to lower the sweep
        # when the posture is in the way sends them to try in vain: with a
        # 30 degree sweep the arc is almost a straight line already.
        if (val == MoveItErrorCodes.NO_IK_SOLUTION
                and req.path_type != MoveToPosition.Goal.PATH_PTP):
            culprit = self._wrist_singular()
            if culprit:
                return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                        f"no IK somewhere along the path: {culprit} is at zero "
                        "and the wrist loses an axis there. Move it off zero "
                        "and try again")
            return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                    "no IK somewhere along the path; try another plane or "
                    "another destination")

        if val in (MoveItErrorCodes.PLANNING_FAILED,
                   MoveItErrorCodes.INVALID_MOTION_PLAN,
                   MoveItErrorCodes.NO_IK_SOLUTION):
            # WITH A PATH IMPOSED, THE DESTINATION IS NOT TO BLAME. It was
            # already checked to be reachable; what does not fit is the way
            # there. Straight and arc look for no alternatives -- that rigidity
            # is what they are asked for -- so the useful thing is to say what
            # can be let go: the speed, the radius, or the path altogether.
            if req.path_type == MoveToPosition.Goal.PATH_LIN:
                return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                        "the straight path does not fit; use a free path")
            if req.path_type == MoveToPosition.Goal.PATH_CIRC:
                # Lowering the sweep opens the radius, which is what unloads the
                # joints. And if it went the long way, the short way is the
                # other way out; if it already went the short way, offering it
                # would not be a way out but going round in circles.
                if req.arc_sweep > math.pi:
                    return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                            "the arc does not fit; lower the sweep or take the short way")
                return (False, MoveToPosition.Result.ERROR_NO_PLAN,
                        "the arc does not fit; lower the sweep")
            return False, MoveToPosition.Result.ERROR_NO_PLAN, f"planning failed ({val})"
        return (False, MoveToPosition.Result.ERROR_EXECUTION_FAILED,
                f"execution failed ({val})")

    # ------------------------------------------------------------------
    # Routines
    # ------------------------------------------------------------------
    def _accept_routine(self, goal):
        why = self._permitted("routine")
        if why:
            self._log(EventLog.LEVEL_WARN, f"routine refused: {why}")
            return GoalResponse.REJECT
        if self._pb_state != PlaybackState.STATE_IDLE:
            self._log(EventLog.LEVEL_WARN, "a routine is already loaded")
            return GoalResponse.REJECT
        if not self._claim(ExecutionState.ACTIVITY_ROUTINE, goal.routine_name):
            self._log(EventLog.LEVEL_WARN, "routine refused: the arm is already busy")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    async def _execute_routine(self, handle):
        """Fetch the routine, resolve every point, then fly it lap after lap.

        Everything is resolved before the first motion, so a routine that cannot
        be flown is refused whole instead of stopping halfway through.
        """
        req = handle.request
        result = ExecuteRoutine.Result()
        self._pb_stop = False
        self._pb_paused.set()
        self._pb_ended = False
        self._logic_failure = None
        # Stage 2 of routine logic: how many moves and waits the routine has
        # done (_moves_and_waits; not _activity, which is who has the arm) (a `while` pass that did none takes at least 10 ms), the head
        # of the loop a jump goes back to, and whether its moves are planned
        # segment by segment (computed points, move_by).
        self._moves_and_waits = 0
        self._loop_again = None
        self._dynamic = False
        self._speed = (0.0, 0.0)
        # Stage 3: what cuts the motion or the wait in progress (("guard", i)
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
        t0 = self.get_clock().now()

        try:
            fetched = await self._fetch_routine(req.routine_name, result)
            if fetched is None:
                # Said here: whoever asked sent the goal and did not wait for
                # the answer, and a routine refused before its first move would
                # otherwise only be an AUTO that blinked.
                self._log(EventLog.LEVEL_WARN, result.message)
                handle.abort()
                return result
            steps, summary, zeros, loaded = fetched

            # THE ROUTINE'S OWN ZEROS FIRST, like a G10 at the top of a CNC
            # program: its points may be written against them.
            why = await self._apply_work_zeros(req.routine_name, zeros)
            if why:
                result.error_code = ExecuteRoutine.Result.ERROR_NO_PLAN
                result.message = why
                self._log(EventLog.LEVEL_ERROR, why)
                handle.abort()
                return result

            # WHERE THE FIRST LAP STARTS: an index into the steps as load_routine
            # returns them, which is also the row an interface shows. Later
            # laps start at the first step, like a routine started from there.
            start = int(req.start_index)
            if start >= len(steps):
                result.error_code = ExecuteRoutine.Result.ERROR_EMPTY_ROUTINE
                result.message = (f"routine '{req.routine_name}' has {len(steps)} step(s), "
                                  f"none at index {start}")
                self._log(EventLog.LEVEL_WARN, result.message)
                handle.abort()
                return result

            if steps[start].scope:
                # Inside a subroutine there is no call to go back to.
                result.error_code = ExecuteRoutine.Result.ERROR_EMPTY_ROUTINE
                result.message = (f"routine '{req.routine_name}': step {start + 1} is inside "
                                  f"subroutine '{steps[start].scope}'; start it at a step of "
                                  "the points")
                self._log(EventLog.LEVEL_WARN, result.message)
                handle.abort()
                return result

            # THE SPEED OF A POINT THAT NAMES NONE: the goal's, then the routine's
            # own, then this node's default. A point's own scaling beats all
            # three (_plan_run). The routine's comes from its summary, so a file
            # that says velocity_scaling: 0.05 flies at 0.05.
            speed = (
                req.velocity_scaling or summary.velocity_scaling or self._def_vel,
                req.acceleration_scaling or summary.acceleration_scaling or self._def_acc)

            self._speed = speed
            # A routine with computed points or move_by plans each segment
            # when it starts, from where the arm is (_live_segment): what it
            # goes to may depend on what came before. The points that are
            # numbers are still resolved here first, so one that cannot be
            # reached refuses the routine before it moves.
            self._dynamic = any(
                (s.kind == RoutineStep.KIND_MOVE and s.names)
                or (s.kind == RoutineStep.KIND_LOGIC and s.op == RoutineStep.OP_MOVE_BY)
                for s in steps)

            # Resolve every move to joint values BEFORE starting. A routine that
            # cannot be flown should say so up front, with all its bad points at
            # once, instead of stopping halfway through and being discovered one
            # failure per run.
            resolved, bad = await self._resolve_steps(steps)
            if bad:
                result.success = False
                result.error_code = ExecuteRoutine.Result.ERROR_NO_PLAN
                result.message = ("routine cannot be flown: " + "; ".join(bad))
                self._log(EventLog.LEVEL_ERROR, result.message)
                handle.abort()
                return result

            # ITS SIGNALS AND ITS LOGIC, last before moving: every problem
            # found so far refused the routine without a subscription made.
            why = self._start_logic(req.routine_name, steps, loaded)
            if why:
                result.success = False
                result.error_code = ExecuteRoutine.Result.ERROR_NO_PLAN
                result.message = why
                self._log(EventLog.LEVEL_ERROR, why)
                handle.abort()
                return result

            self._pb_routine = req.routine_name
            self._pb_total = sum(1 for s in steps if s.kind == RoutineStep.KIND_MOVE)
            self._pb_laps = 0
            self._pb_actions = [(kind, idx[0], idx[-1]) for kind, idx in self._segments(steps)]
            # The blends this routine has been told about being cut (_blend_radii):
            # once per point and run of the routine, not once per lap.
            self._blend_cut = set()
            self._start_action(start)
            # Where the first lap starts, already in the first message: an
            # interface following the index would otherwise light the first
            # row for an instant on a routine started partway.
            self._pb_index = sum(1 for s in steps[:start] if s.kind == RoutineStep.KIND_MOVE)
            self._set_playback(PlaybackState.STATE_PLAYING)
            if start:
                s = steps[start]
                label = (s.point.name if s.kind == RoutineStep.KIND_MOVE
                         else s.action if s.kind == RoutineStep.KIND_TOOL else s.label)
                # Counted from 1, as an operator counts the rows of a routine:
                # start_index 3 is the fourth step.
                self._log(EventLog.LEVEL_INFO,
                          f"routine '{req.routine_name}' starts at step {start + 1}, '{label}'")

            laps = 0
            while True:
                ok, msg, idx = await self._run_once(handle, steps, resolved, speed,
                                                    start if laps == 0 else 0)
                if not ok:
                    result.success = False
                    result.message = msg
                    result.failed_at_index = idx
                    if self._logic_failure is not None:
                        # THE ROUTINE'S OWN LOGIC FAILED: a stop in the form
                        # of an alarm, with the reason (the owner, 2026-12-03).
                        step, why = self._logic_failure
                        result.error_code = ExecuteRoutine.Result.ERROR_EXECUTION_FAILED
                        result.message = (f"routine '{req.routine_name}', step '{step}': "
                                          f"{why}")
                        self._raise_routine_alarm(result.message)
                        handle.abort()
                        return result
                    st = self._state
                    result.error_code = (
                        ExecuteRoutine.Result.ERROR_ESTOP
                        if st is not None and st.estop_latched
                        else ExecuteRoutine.Result.ERROR_CANCELLED if self._pb_stop
                        else ExecuteRoutine.Result.ERROR_EXECUTION_FAILED)
                    # SAID OUT LOUD, like a goal that fails: the action result
                    # is read by nobody, and a routine that ends halfway with no
                    # line reads as a routine that finished. A stop or an estop
                    # already has its own.
                    if result.error_code == ExecuteRoutine.Result.ERROR_EXECUTION_FAILED:
                        self._log(EventLog.LEVEL_WARN,
                                  f"routine '{req.routine_name}' failed: {msg}")
                    handle.abort()
                    return result
                laps += 1
                self._pb_laps = laps
                if not req.loop or self._pb_stop or self._pb_ended:
                    break

            result.success = True
            result.error_code = ExecuteRoutine.Result.ERROR_NONE
            result.message = f"routine '{req.routine_name}' finished"
            result.points_completed = self._pb_total
            result.laps_completed = laps
            result.execution_time = (self.get_clock().now() - t0).nanoseconds / 1e9
            handle.succeed()
            self._log(EventLog.LEVEL_INFO, result.message)
            return result
        finally:
            if self._logic_timer is not None:
                self.destroy_timer(self._logic_timer)
                self._logic_timer = None
            if self._values_timer is not None:
                self.destroy_timer(self._values_timer)
                self._values_timer = None
                self._values_pub.publish(RoutineValues())
            self._guard = None
            self._cut = None
            self._watch_pending = None
            # Its subscriptions and publishers go with it, whatever ended it.
            if self._signals is not None:
                self._signals.close()
            self._signals = None
            self._logic = None
            self._pb_waiting = ""
            self._waiting_before = ""
            self._set_playback(PlaybackState.STATE_IDLE)
            self._pb_routine = ""
            self._pb_paused.set()
            self._release()

    async def _apply_work_zeros(self, routine, zeros):
        """Set the zeros a routine declares; '' when done, or why not.

        Through mode_manager, as a hand-marked zero, so they show and stay like
        one. Then it waits until /system_state and TF have them: the points
        are resolved straight afterwards, against those frames.
        """
        if not zeros:
            return ""
        if not self._zero_client.wait_for_service(timeout_sec=2.0):
            return "mode_manager/set_zero is not answering"
        for z in zeros:
            req = SetZero.Request()
            req.space = z.space
            req.from_pose = True
            req.pose = z.pose
            res = await self._zero_client.call_async(req)
            if res is None or not res.success:
                return (f"routine '{routine}': zero {z.space} not set: "
                        f"{res.message if res else 'no answer'}")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 3.0:
            ready = True
            for z in zeros:
                frame, _ = self._frame_in_base(f"{self._work_prefix}{z.space}")
                p = z.pose.position
                if frame is None or np.linalg.norm(
                        frame[1] - np.array([p.x, p.y, p.z])) > 1e-6:
                    ready = False
                    break
            if ready:
                self._log(EventLog.LEVEL_INFO,
                          f"routine '{routine}' set its zero(s): "
                          + ", ".join(str(z.space) for z in zeros))
                return ""
            time.sleep(0.05)
        return f"routine '{routine}': its zeros did not reach TF in time"

    async def _fetch_routine(self, name, result):
        """The routine's steps and its summary, or None with the reason in `result`.

        The summary travels with the steps because it carries the routine's own
        speed, the one its points fall back on."""
        if not self._routine_client.wait_for_service(timeout_sec=3.0):
            result.error_code = ExecuteRoutine.Result.ERROR_UNKNOWN_ROUTINE
            result.message = "routine_manager is not running"
            return None
        req = LoadRoutine.Request()
        req.routine_name = name
        res = await self._routine_client.call_async(req)
        if res is None or not res.success:
            result.error_code = ExecuteRoutine.Result.ERROR_UNKNOWN_ROUTINE
            result.message = res.message if res else "routine_manager did not answer"
            return None
        if res.summary.tool_problem:
            # Made for another tool than the one on the arm, or from before
            # routines said theirs: its distances were not made for this one.
            result.error_code = ExecuteRoutine.Result.ERROR_NO_PLAN
            result.message = f"routine '{name}' cannot run: {res.summary.tool_problem}"
            return None
        # The header first: a signal refused there is the cause, and the steps
        # that use it only its consequence.
        if res.header_problems:
            result.error_code = ExecuteRoutine.Result.ERROR_NO_PLAN
            result.message = ("routine cannot run: " + "; ".join(res.header_problems))
            return None
        if res.invalid_indices:
            result.error_code = ExecuteRoutine.Result.ERROR_NO_PLAN
            result.message = ("routine holds unusable steps: "
                              + "; ".join(res.invalid_reasons))
            return None
        if not res.steps:
            result.error_code = ExecuteRoutine.Result.ERROR_EMPTY_ROUTINE
            result.message = f"routine '{name}' has no steps"
            return None
        return list(res.steps), res.summary, list(res.work_zeros), res

    def _start_logic(self, name, steps, loaded):
        """Subscribe and publish the routine's signals and parse its logic;
        '' when it can start, or why not. A routine with neither has nothing
        to start."""
        if not (loaded.signal_decls or loaded.variable_decls or loaded.watch_decls
                or any(s.kind == RoutineStep.KIND_LOGIC or s.names or s.stop_when
                       for s in steps)):
            return ""
        manager = SignalManager(self, loaded.signal_decls, self._joint_names, self._cb,
                                on_message=self._logic_tick)
        problems, notes = manager.check()
        logic = Logic(steps, loaded.signal_decls, loaded.variable_decls, manager, self._tcp_now,
                      watches=loaded.watch_decls)
        problems += logic.problems
        if problems:
            return "routine cannot run: " + "; ".join(problems)
        manager.start()
        for note in notes:
            self._log(EventLog.LEVEL_WARN, note)
        n_sub = sum(1 for d in loaded.signal_decls if d.direction == d.DIR_SUB)
        if loaded.signal_decls:
            self._log(EventLog.LEVEL_INFO,
                      f"routine '{name}' reads {n_sub} signal(s) and writes "
                      f"{len(loaded.signal_decls) - n_sub}")
        logic.start_clock()
        self._watch_decls = list(loaded.watch_decls)
        self._signals, self._logic = manager, logic
        self._values_name = name
        self._values_timer = self.create_timer(VALUES_PERIOD, self._publish_values,
                                               callback_group=self._cb)
        self._publish_values()
        if self._watch_decls or any(s.stop_when for s in steps):
            # Besides every message: conditions on tcp, time() or the
            # variables change without one.
            self._logic_timer = self.create_timer(LOGIC_TICK, self._logic_tick,
                                                  callback_group=self._cb)
        return ""

    def _tcp_now(self):
        """Where the arm is now, as a routine's pose: the TCP in the base
        frame (TF), roll/pitch/yaw in degrees, the joints in radians."""
        pose = self._tcp_pose()
        joints = self._current_positions()
        if pose is None or joints is None:
            return None
        roll, pitch, yaw = (math.degrees(a) for a in quat_to_rpy(pose.orientation))
        out = {"x": pose.position.x, "y": pose.position.y, "z": pose.position.z,
               "roll": roll, "pitch": pitch, "yaw": yaw,
               "stamp": self.get_clock().now().nanoseconds / 1e9, "hit": None}
        for n, q in enumerate(joints[:6]):
            out[f"j{n + 1}"] = float(q)
        return out

    def _raise_routine_alarm(self, detail):
        """The routine failed: halt, power kept, with the reason."""
        self._log(EventLog.LEVEL_ERROR, detail)
        if not self._alarm_client.service_is_ready():
            self._log(EventLog.LEVEL_ERROR,
                      "mode_manager is not answering: the routine's failure raised no alarm")
            return
        req = RaiseAlarm.Request()
        req.cause = SystemState.ALARM_ROUTINE_FAILED
        req.severity = SystemState.SEVERITY_HALT
        req.detail = detail
        self._alarm_client.call_async(req)

    async def _resolve_steps(self, steps):
        """Turn every move into joint values, carrying the inheritance forward.

        A point may leave out its position or its orientation, meaning "do not
        move" or "do not turn". The missing half comes from the PREVIOUS point
        rather than from the planner, so the same file flies the same way twice;
        letting the planner choose could reach a point with the tool rolled
        differently on another run.

        THE IK OF EACH POINT STARTS FROM THE JOINTS OF THE MOVE BEFORE IT, the
        first one's from where the arm is. The same pose is reached with the
        wrist one way round or the other, and a straight move or an arc keeps
        the posture it starts in all along its path. Solved from anywhere
        else, a point may come out in the other posture: the plan gets there
        in the one it started in all the same, but the joint values kept for
        the point are not the ones the trajectory passes, and a pause could
        not tell whether it was behind."""
        resolved = {}
        bad = []
        prev = None                      # the joints of the move before

        pose = self._tcp_pose()          # where the arm is, for the first point
        if pose is None:
            return {}, ["no TF for the arm's current pose"]
        cur_pos = np.array([pose.position.x, pose.position.y, pose.position.z])
        cur_rot = quat_to_matrix(pose.orientation)

        for i, s in enumerate(steps):
            if s.kind != RoutineStep.KIND_MOVE:
                continue
            if s.names:
                # A computed point: worked out when its segment starts.
                continue
            w = s.point
            label = w.name or f"step {i}"

            if w.target_kind == Waypoint.TARGET_JOINTS:
                if len(w.joint_positions) != len(self._joint_names):
                    bad.append(f"'{label}': wrong number of joint values")
                    continue
                resolved[i] = list(w.joint_positions)
                prev = resolved[i]
                # A taught point moves the arm somewhere this loop cannot know
                # without forward kinematics, so inheritance restarts from the
                # next pose the routine states explicitly.
                continue

            # A point written against a work frame (work_1, machine_zero...)
            # is taken to the base here, so the inheritance below stays in one
            # frame: what a point leaves out is where the previous one WAS,
            # wherever each was written.
            frame, why = self._frame_in_base(w.work_frame)
            if frame is None:
                bad.append(f"'{label}': {why}")
                continue
            rf, tf = frame
            pos = cur_pos
            if w.has_position:
                pos = self._point_position(w)
                if pos is not None:
                    pos = tf + rf @ pos
            rot = cur_rot if not w.has_orientation else rf @ rpy_to_matrix(
                w.orientation_rpy.x, w.orientation_rpy.y, w.orientation_rpy.z)
            if pos is None:
                bad.append(f"'{label}': unknown coordinate system")
                continue

            target = PoseStamped()
            target.header.frame_id = self._base
            target.pose.position.x, target.pose.position.y, target.pose.position.z = (
                float(v) for v in pos)
            qx, qy, qz, qw = matrix_to_quat(rot)
            target.pose.orientation.x = qx
            target.pose.orientation.y = qy
            target.pose.orientation.z = qz
            target.pose.orientation.w = qw

            joints = await self._solve_ik(target, seed=prev)
            if joints is None:
                bad.append(f"'{label}': no IK solution")
                continue
            resolved[i] = joints
            prev = joints
            cur_pos, cur_rot = pos, rot

        return resolved, bad

    def _point_position(self, w):
        """The point's position in cartesian, whatever system it was written in."""
        p = np.array([w.position.x, w.position.y, w.position.z])
        if w.coordinates == Waypoint.COORD_CARTESIAN:
            return p
        # Curvilinear systems are frozen: a routine holding such a point is refused at load.
        return None

    @staticmethod
    def _segments(steps, start=0):
        """Cut the routine at every tool action and at every point that waits,
        from the step `start` on.

        Consecutive moves fly as one blended sequence; an action ends a segment
        because the arm has to be still for it, and so does a point with a
        dwell: waiting ON a point means reaching it and standing there, which
        a move blended into the next one never does. The point that waits is
        the LAST of its run, so its blend is the forced zero of every last
        item, and the wait itself is done after the run (_dwell)."""
        out, run = [], []
        for i in range(start, len(steps)):
            s = steps[i]
            if s.kind != RoutineStep.KIND_MOVE:
                if run:
                    out.append(("move", run))
                    run = []
                out.append(("tool" if s.kind == RoutineStep.KIND_TOOL else "logic", [i]))
            else:
                if s.stop_when and run:
                    out.append(("move", run))
                    run = []
                run.append(i)
                if s.point.dwell_time > 0.0 or "dwell_time" in s.names or s.stop_when:
                    out.append(("move", run))
                    run = []
        if run:
            out.append(("move", run))
        return out

    async def _run_once(self, handle, steps, resolved, speed, start=0):
        """Fly the routine once, from the step `start` on.

        A LAP STARTED PARTWAY APPROACHES WITH A FREE MOVE. A straight move or
        an arc is defined by the point before it, and the arm is not there: it
        is wherever the operator left it. So the first move of such a lap is
        flown as PTP to its own destination, and every move after it as the
        routine says. Flown as written, a straight line would run from wherever
        the arm stood, and an arc would bend through its auxiliary point on a
        circle the routine never asked for.

        A PROGRAM COUNTER WALKS THE STEPS, because a routine with logic jumps
        (a wait_until out of time goes into its on_timeout block, the end of
        the block jumps over it). Each step starts an action: a run of moves
        from there (_segment_at), a tool action or a logic step (_do_logic).
        The routine's variables start afresh with every lap.
        """
        def moves_before(i):
            return sum(1 for s in steps[:i] if s.kind == RoutineStep.KIND_MOVE)

        # The moves before `start` count as behind, so the index keeps
        # numbering the routine's points and not the lap's.
        done = moves_before(start)
        approach = start > 0
        # Every lap heads for its first point again, and so does a routine
        # started after another one: the index is the point being travelled
        # to, not the last one reached.
        self._pb_index = done
        self._publish_playback()
        if self._logic is not None:
            self._logic.reset()
        self._loop_again = None
        self._watch_edges = {}
        self._in_watch = 0
        pc = start
        while pc < len(steps) or self._watch_pending is not None:
            if self._pb_stop or handle.is_cancel_requested:
                return False, "stopped", done
            if self._watch_pending is not None:
                # A watch fired: its steps now, where the routine was cut.
                pc = self._enter_watch(pc)
                done = moves_before(pc)
                continue
            kind, idx = self._segment_at(steps, pc)

            # A pause asked for during a tool action, or at the very end of a
            # run, holds here, before the next one starts. One during a run
            # holds inside it (_do_segment).
            self._pb_paused.wait()

            if self._permitted("routine"):
                return False, "authority withdrawn mid-routine", done

            self._start_action(idx[0])
            if kind == "tool":
                ok, msg = await self._do_tool(steps[idx[0]])
                self._moves_and_waits += 1
                if not ok:
                    return False, msg, done
                pc = idx[0] + 1
                continue

            if kind == "logic":
                ok, msg, nxt = await self._do_logic(handle, steps, idx[0])
                if not ok:
                    return False, msg, done
                if nxt is None:
                    # `end`: the routine, not only the lap.
                    self._pb_ended = True
                    return True, "", done
                if nxt != idx[0] + 1:
                    done = moves_before(nxt)
                    self._pb_index = done
                    self._publish_playback()
                pc = nxt
                continue

            done = moves_before(idx[0])
            run_steps, run_resolved = steps, resolved
            computed = [i for i in idx if steps[i].names]
            if self._dynamic:
                try:
                    run_steps, run_resolved = await self._live_segment(steps, resolved, idx)
                except (LogicError, EvalError) as exc:
                    first = steps[(computed or idx)[0]]
                    self._logic_failure = (first.point.name or first.label, str(exc))
                    return False, str(exc), done
            guarded = steps[idx[0]].stop_when
            if guarded:
                self._guard = {"i": idx[0], "fired": None}
            ok, msg = await self._do_segment(run_steps, run_resolved, idx, speed, done,
                                             approach)
            guard, self._guard = self._guard, None
            cut, self._cut = self._cut, None
            self._moves_and_waits += 1
            if not ok:
                if computed and msg != "stopped" and not self._pb_stop:
                    # A computed point that cannot be planned fails the
                    # routine, as its own logic would.
                    first = steps[computed[0]]
                    self._logic_failure = (first.point.name or first.label,
                                           f"cannot be planned: {msg}")
                return False, msg, done
            approach = False
            if guarded:
                try:
                    await self._capture(steps[idx[0]], idx[0], guard)
                except (LogicError, EvalError) as exc:
                    self._logic_failure = (steps[idx[0]].point.name or steps[idx[0]].label,
                                           str(exc))
                    return False, str(exc), done
            if msg == "cut":
                # The move being travelled to is dropped (the owner,
                # 2026-12-03): on with the step after it. A guard ends its
                # own move; a watch runs its steps first (_enter_watch).
                pc = self._cut_at + 1
                if not (cut and cut[0] == "watch"):
                    self._cut_at = None
                done = moves_before(pc)
                self._pb_index = done
                self._publish_playback()
                continue
            done += len(idx)
            self._pb_index = done
            self._publish_playback()
            self._publish_routine_feedback(handle, steps, idx[-1], done)

            # The run ended on a point that waits (_segments): the wait is
            # part of the same action, after the arm has arrived.
            last = run_steps[idx[-1]].point
            if last.dwell_time > 0.0:
                self._log(EventLog.LEVEL_INFO,
                          f"waiting {last.dwell_time:g} s on '{last.name}'")
                if not self._dwell(handle, last.dwell_time):
                    return False, "stopped", done
            pc = idx[-1] + 1

        return True, "", done

    @staticmethod
    def _segment_at(steps, i):
        """The action that starts at step `i`, as _segments cuts them: a tool
        or a logic step alone, or the run of moves from `i` to the next step
        that is not a move or to the first point that waits."""
        s = steps[i]
        if s.kind == RoutineStep.KIND_TOOL:
            return "tool", [i]
        if s.kind != RoutineStep.KIND_MOVE:
            return "logic", [i]
        run = []
        for j in range(i, len(steps)):
            if steps[j].kind != RoutineStep.KIND_MOVE:
                break
            if j > i and steps[j].stop_when:
                break                # a guarded move: nothing blends into it
            run.append(j)
            if (steps[j].point.dwell_time > 0.0 or "dwell_time" in steps[j].names
                    or steps[j].stop_when):
                break
        return "move", run

    async def _do_logic(self, handle, steps, i):
        """Run the logic step `i`: (ok, why, the next step, or None for
        `end`). With the arm still, between motions, like a tool step.
        A failure of the routine's own logic is kept in _logic_failure, and
        _execute_routine raises the alarm for it."""
        s = steps[i]
        R = RoutineStep
        nxt = i + 1
        try:
            if s.op == R.OP_WAIT:
                seconds = self._logic.seconds(i, "wait")
                self._set_waiting(f"{seconds:g} s")
                self._moves_and_waits += 1
                if not self._dwell(handle, seconds):
                    return False, "stopped", None
                if self._watch_pending is not None:
                    self._cut_at = i
            elif s.op == R.OP_WAIT_UNTIL:
                return self._wait_until(handle, s, i)
            elif s.op == R.OP_SET:
                self._logic.do_set(i)
            elif s.op == R.OP_PUBLISH:
                self._logic.do_publish(i)
            elif s.op == R.OP_READ_POSE:
                self._logic.do_read_pose(i)
            elif s.op == R.OP_END:
                self._log(EventLog.LEVEL_INFO,
                          f"routine '{self._pb_routine}' ends at '{s.label or i + 1}'")
                return True, "", None
            elif s.op == R.OP_FAIL:
                raise LogicError(s.text or "fail")
            elif s.op == R.OP_JUMP:
                nxt = s.jump_to
                if (0 <= nxt < i and steps[nxt].kind == R.KIND_LOGIC
                        and steps[nxt].op == R.OP_LOOP):
                    # Back to the head of its loop: the next pass, counted.
                    self._loop_again = nxt
            elif s.op == R.OP_BRANCH:
                ok, _ = self._logic.condition(i)
                if not ok:
                    nxt = s.jump_to
            elif s.op == R.OP_LOOP:
                again = self._loop_again == i
                self._loop_again = None
                what, n = self._logic.loop(i, again, self._moves_and_waits)
                if what == "in":
                    if n > 0.0:
                        time.sleep(n)
                else:
                    if what == "max":
                        # Not a failure (the owner, 2026-12-04): what keeps
                        # the condition true may be the cell, not the routine.
                        self._log(EventLog.LEVEL_INFO,
                                  f"'{s.label}': {n} pass(es), its max_passes: the loop "
                                  "ends and the routine goes on")
                    nxt = s.jump_to
            elif s.op == R.OP_CALL:
                nxt = self._logic.do_call(i)
            elif s.op == R.OP_RETURN:
                nxt = self._logic.do_return(i)
                if self._logic.left_watch:
                    self._in_watch = max(0, self._in_watch - 1)
            elif s.op == R.OP_PAUSE:
                # As the Pause button: held at the top of the next step.
                self._log(EventLog.LEVEL_INFO, "the routine pauses itself: Play resumes")
                self._srv_playback(SetPlayback.Request(command=SetPlayback.Request.CMD_PAUSE),
                                   SetPlayback.Response())
            elif s.op == R.OP_MOVE_BY:
                return await self._move_by(handle, s, i)
            else:
                raise LogicError("this step cannot run")
        except (LogicError, EvalError) as exc:
            self._logic_failure = (s.label or f"step {i + 1}", str(exc))
            return False, str(exc), None
        finally:
            self._set_waiting("")
        return True, "", nxt

    def _wait_until(self, handle, s, i):
        """Hold still until the step's condition is true; (ok, why, next).

        Checked every 20 ms. Time on hold does not count toward the timeout,
        as in a dwell: a paused routine is not waiting. Out of time, it goes
        into the on_timeout block, or fails with no block (the owner,
        2026-12-03). The signals that were unknown while it waited are said
        once each: a wait that never ends because a topic is silent should
        say so, not look like a wait for a value."""
        self._set_waiting(s.condition)
        seconds = self._logic.seconds(i, "timeout") if s.has_timeout else 0.0
        left = seconds if s.has_timeout else None
        last = time.monotonic()
        said = set()
        while True:
            if self._pb_stop or handle.is_cancel_requested:
                return False, "stopped", None
            if self._permitted("routine"):
                return False, "authority withdrawn mid-routine", None
            if self._watch_pending is not None:
                self._cut_at = i     # cut by a watch: its steps come next
                return True, "", i + 1
            if self._pb_paused.is_set():
                try:
                    ok, unknown = self._logic.condition(i)
                except EvalError as exc:
                    raise LogicError(str(exc)) from None
                if ok:
                    self._moves_and_waits += 1
                    return True, "", i + 1
                new = unknown - said
                if new:
                    self._log(EventLog.LEVEL_INFO,
                              f"waiting for '{s.condition}': {', '.join(sorted(new))} "
                              "unknown (no message yet, or stale)")
                    said |= new
            time.sleep(0.02)
            now = time.monotonic()
            if left is not None and self._pb_paused.is_set():
                left -= now - last
                if left <= 0.0:
                    if s.jump_to >= 0:
                        self._log(EventLog.LEVEL_INFO,
                                  f"'{s.condition}' did not come in {seconds:g} s: on_timeout")
                        self._moves_and_waits += 1
                        return True, "", s.jump_to
                    raise LogicError(f"waited {seconds:g} s for '{s.condition}'")
            last = now

    async def _move_by(self, handle, s, i):
        """A move_by: from where the TCP is now, by the amounts of the step,
        along the base's axes or the tool's; a segment of its own. (ok, why,
        next). One that cannot be reached or planned fails the routine."""
        d = self._logic.move_by(i)
        pose = self._tcp_pose()
        if pose is None:
            raise LogicError("where the arm is cannot be read (no TF)")
        here = np.array([pose.position.x, pose.position.y, pose.position.z])
        rot = quat_to_matrix(pose.orientation)
        step = np.array([d.get("x", 0.0), d.get("y", 0.0), d.get("z", 0.0)])
        turn = rpy_to_matrix(*(math.radians(d.get(k, 0.0)) for k in ("roll", "pitch", "yaw")))
        if s.text == "tool":
            pos, new_rot = here + rot @ step, rot @ turn
        else:
            pos, new_rot = here + step, turn @ rot
        m = RoutineStep()
        m.kind = RoutineStep.KIND_MOVE
        m.motion_type = s.motion_type
        w = m.point
        w.name = s.label or f"step {i + 1}"
        w.target_kind = Waypoint.TARGET_POSE
        w.coordinates = Waypoint.COORD_CARTESIAN
        w.has_position = w.has_orientation = True
        w.position.x, w.position.y, w.position.z = (float(v) for v in pos)
        w.orientation_rpy.x, w.orientation_rpy.y, w.orientation_rpy.z = (
            float(v) for v in matrix_to_rpy(new_rot))
        w.velocity_scaling = d.get("velocity_scaling", 0.0)
        w.acceleration_scaling = d.get("acceleration_scaling", 0.0)
        resolved, bad = await self._resolve_steps([m])
        if bad:
            raise LogicError(bad[0].split(": ", 1)[-1])
        self._moves_and_waits += 1
        if s.stop_when:
            self._guard = {"i": i, "fired": None}
        ok, msg = await self._do_segment([m], resolved, [0], self._speed, self._pb_index)
        guard, self._guard = self._guard, None
        cut, self._cut = self._cut, None
        if not ok:
            if msg == "stopped" or self._pb_stop:
                return False, msg, None
            raise LogicError(f"cannot be planned: {msg}")
        if s.stop_when:
            await self._capture(s, i, guard)
        self._cut_at = i if (msg == "cut" and cut and cut[0] == "watch") else None
        return True, "", i + 1

    def _logic_tick(self, arrived=None):
        """Check the guarded move in flight and the watches: on every message
        of a signal (`arrived`, its monotonic arrival) and every LOGIC_TICK.
        From callbacks: it only marks and interrupts; the routine's coroutine
        does the rest."""
        lg = self._logic
        if lg is None or self._pb_stop:
            return
        t = time.monotonic() if arrived is None else arrived
        with self._tick_lock:
            g = self._guard
            if g is not None and g["fired"] is None and lg.guard(g["i"]):
                g["fired"] = (t, self._joints_at(t))
                self._cut = ("guard", g["i"])
                if self._executing:
                    self._interrupt()
            for k in range(lg.watch_count):
                now = lg.watch_when(k)
                was = self._watch_edges.get(k, False)
                self._watch_edges[k] = now
                if now and not was:
                    self._fire_watch(k)
            if self._pb_paused.is_set():
                if self._paused_by is not None:
                    self._watch_unpaused()
            elif self._paused_by is not None:
                now = lg.watch_resume(self._paused_by)
                if now and not self._resume_was:
                    self._log(EventLog.LEVEL_INFO,
                              f"watch: '{self._watch_decls[self._paused_by].resume_when}', "
                              "the routine resumes")
                    self._watch_unpaused()
                    self._srv_playback(
                        SetPlayback.Request(command=SetPlayback.Request.CMD_PLAY),
                        SetPlayback.Response())
                self._resume_was = now

    def _publish_values(self):
        """/routine_values: the signals and the variables, as they are now."""
        manager, logic = self._signals, self._logic
        if manager is None or logic is None:
            return
        self._values_pub.publish(routine_values(self._values_name, manager.snapshot(),
                                                logic.vars))

    def _fire_watch(self, k):
        """A watch's condition turned true: pause, stop, or cut for its steps."""
        w = self._watch_decls[k]
        if w.action == WatchDecl.ACTION_STOP:
            self._log(EventLog.LEVEL_WARN, f"watch '{w.when}': the routine stops")
            self._pb_stop = True
            self._pb_paused.set()
            self._interrupt()
        elif w.action == WatchDecl.ACTION_PAUSE:
            if not self._pb_paused.is_set():
                return
            self._log(EventLog.LEVEL_INFO, f"watch '{w.when}': the routine pauses"
                      + (f" until '{w.resume_when}'" if w.resume_when else ""))
            self._srv_playback(SetPlayback.Request(command=SetPlayback.Request.CMD_PAUSE),
                               SetPlayback.Response())
            self._paused_by = k
            self._resume_was = self._logic.watch_resume(k) if self._logic else False
            # What it waits for, on /playback_state, as a wait_until's is.
            self._waiting_before = self._pb_waiting
            if w.resume_when:
                self._set_waiting(w.resume_when)
        else:
            # A watch's steps are not cut by another watch's: one at a time.
            if self._in_watch or self._watch_pending is not None:
                return
            self._log(EventLog.LEVEL_INFO, f"watch '{w.when}': its steps")
            self._watch_pending = k
            self._cut = ("watch", k)
            if self._executing:
                self._interrupt()

    def _watch_unpaused(self):
        """A watch's pause is over (its resume_when, or Play by hand)."""
        self._paused_by = None
        self._set_waiting(self._waiting_before)
        self._waiting_before = ""

    def _enter_watch(self, pc):
        """Run the steps of the watch that fired; where they go back to: the
        step after the one cut (its target dropped, the owner, 2026-12-03),
        or the one cut itself with `then: resume`. The step to go on at."""
        k, self._watch_pending = self._watch_pending, None
        self._cut = None
        w = self._watch_decls[k]
        back = self._cut_at if (w.resume and self._cut_at is not None) else pc
        self._cut_at = None
        self._logic.enter_watch(back)
        self._in_watch += 1
        return w.entry

    async def _capture(self, s, i, guard):
        """The end of a guarded move: said in the log, and with `capture`,
        where the arm was when it fired (or arrived) into the variable and on
        /routine_capture."""
        name = s.point.name or s.label or f"step {i + 1}"
        fired = guard is not None and guard["fired"] is not None
        self._log(EventLog.LEVEL_INFO,
                  f"'{name}': stop_when '{s.stop_when}' "
                  + ("fired" if fired else "did not fire, the point was reached"))
        if not s.capture:
            return
        if fired:
            t, joints = guard["fired"]
        else:
            t, joints = time.monotonic(), self._current_positions()
        if joints is None:
            raise LogicError("where the arm was cannot be read (no joint states)")
        pose = await self._fk_pose(joints)
        if pose is None:
            raise LogicError("no answer from /compute_fk for the capture")
        stamp = self.get_clock().now() - RclDuration(seconds=max(0.0, time.monotonic() - t))
        roll, pitch, yaw = (math.degrees(a) for a in quat_to_rpy(pose.orientation))
        value = {"x": pose.position.x, "y": pose.position.y, "z": pose.position.z,
                 "roll": roll, "pitch": pitch, "yaw": yaw,
                 "stamp": stamp.nanoseconds / 1e9, "hit": fired}
        for n, q in enumerate(joints[:6]):
            value[f"j{n + 1}"] = float(q)
        self._logic.set_pose(s.capture, value)
        msg = RoutineCapture()
        msg.routine, msg.name, msg.hit = self._pb_routine, s.capture, fired
        msg.pose.header.frame_id = self._base
        msg.pose.header.stamp = stamp.to_msg()
        msg.pose.pose = pose
        msg.joint_names = list(self._joint_names)
        msg.joints = [float(q) for q in joints]
        self._capture_pub.publish(msg)

    async def _fk_pose(self, joints):
        """The TCP pose for these joint values, base frame; None without an answer."""
        if not self._fk_client.wait_for_service(timeout_sec=2.0):
            return None
        req = GetPositionFK.Request()
        req.header.frame_id = self._base
        req.fk_link_names = [self._tip]
        req.robot_state.joint_state.name = list(self._joint_names)
        req.robot_state.joint_state.position = [float(v) for v in joints]
        res = await self._fk_client.call_async(req)
        if (res is None or res.error_code.val != MoveItErrorCodes.SUCCESS
                or not res.pose_stamped):
            return None
        return res.pose_stamped[0].pose

    async def _live_segment(self, steps, resolved, idx):
        """The run `idx` worked out now: its computed points with their
        expressions' values, and every point resolved from where the arm is.
        (steps, resolved) for _do_segment; LogicError if one cannot be."""
        live = list(steps)
        for i in idx:
            if steps[i].names:
                live[i] = self._computed_step(steps[i], i)
        res, bad = await self._resolve_steps([live[i] for i in idx])
        if bad:
            raise LogicError("; ".join(bad))
        out = dict(resolved)
        for n, i in enumerate(idx):
            out[i] = res[n]
        return live, out

    def _computed_step(self, s, i):
        """A copy of the computed point `i` with its numbers worked out."""
        vals = self._logic.point(i)
        m = copy.deepcopy(s)
        # Worked out: a point of numbers now, which _resolve_steps resolves.
        m.names, m.exprs = [], []
        w = m.point
        for name, v in vals.items():
            if name == "at":
                if any(v.get(k) is None for k in ("x", "y", "z", "roll", "pitch", "yaw")):
                    raise LogicError("its pose has no position or orientation")
                w.position.x, w.position.y, w.position.z = v["x"], v["y"], v["z"]
                w.orientation_rpy.x, w.orientation_rpy.y, w.orientation_rpy.z = (
                    math.radians(v[k]) for k in ("roll", "pitch", "yaw"))
                w.has_position = w.has_orientation = True
                w.work_frame = ""
                continue
            if not math.isfinite(v):
                raise LogicError(f"'{name}' came out {v}")
            group, _, key = name.partition(".")
            if group == "position":
                setattr(w.position, key, float(v))
            elif group == "orientation_rpy":
                setattr(w.orientation_rpy, {"roll": "x", "pitch": "y", "yaw": "z"}[key],
                        math.radians(v))
            elif group == "aux_position":
                setattr(m.aux_position, key, float(v))
            elif name in ("velocity_scaling", "acceleration_scaling"):
                if not 0.0 < v <= 1.0:
                    raise LogicError(f"'{name}' came out {v:g}: it goes above 0 up to 1")
                setattr(w, name, float(v))
            elif name in ("dwell_time", "blend_radius", "blend_percent"):
                if v < 0.0:
                    raise LogicError(f"'{name}' came out {v:g}: it goes from 0 up")
                setattr(w if name == "dwell_time" else m, name, float(v))
            else:
                raise LogicError(f"'{name}' is not a number of a point")
        return m

    def _set_waiting(self, text):
        if text != self._pb_waiting:
            self._pb_waiting = text
            self._publish_playback()

    async def _do_segment(self, steps, resolved, idx, speed, done, approach=False):
        """Fly one run of consecutive moves as a single Pilz sequence.

        Returns (ok, message). Each item takes its own planner (PTP, LIN,
        CIRC) and speed, and blends into the next one except the last. `done`
        is how many points of the lap came before the run, for the index of
        the playback. `approach` flies the first move as PTP, for a lap
        started partway (_run_once); a pause before it is reached keeps it so.

        A PAUSE HOLDS WHERE THE ARM IS, partway through the run. The plan is
        this node's, so it can say how far along it the arm got: the first
        move whose destination the trajectory had not passed is the point
        being travelled to. Play plans the rest from where the arm is: that
        move with its own type to its own destination -- a straight move on
        the same line, an arc on the same circle, asked for by its centre --
        and the ones after it blended as they were planned. Pausing again
        does the same on the new plan; how many moves are behind adds up in
        `first`.
        """
        # Where the first move starts: the beginning of its arc, if it is one.
        start = self._tcp_position()
        first, lead = 0, None
        while True:
            ok, msg, traj = await self._plan_run(steps, resolved, idx[first:], speed, lead,
                                                 approach and first == 0)
            if not ok:
                return False, msg
            if self._pb_stop:
                return False, "stopped"
            if self._cut is not None:
                # Cut while planning (a guard, a watch): nothing moved.
                self._cut_at = idx[first]
                return True, "cut"
            if not self._pb_paused.is_set():
                # Paused while planning: nothing moved, so the same plan is
                # made again on play, from the same place.
                self._pb_paused.wait()
                if self._pb_stop:
                    return False, "stopped"
                continue

            outcome, text = await self._execute(traj)
            if outcome == "done":
                return True, ""
            if self._pb_stop:
                return False, "stopped"
            if outcome == "failed":
                return False, text

            here = self._wait_still()
            passed = await self._moves_passed(
                traj, [resolved[i] for i in idx[first:]],
                list(self._run_radii), here)
            if passed is None:
                return False, "could not tell where the run paused"
            first += passed
            if self._cut is not None:
                # CUT, not paused: the move being travelled to is where it was
                # cut, and _run_once decides what comes next.
                self._cut_at = idx[min(first, len(idx) - 1)]
                return True, "cut"
            self._pb_index = done + first
            self._publish_playback()
            self._log(EventLog.LEVEL_INFO, "paused; play replans from here")
            self._pb_paused.wait()
            if self._pb_stop:
                return False, "stopped"
            if self._permitted("routine"):
                return False, "authority withdrawn mid-routine"
            if first >= len(idx):
                return True, ""
            lead, msg = await self._resume_lead(steps, resolved, idx, first, start,
                                                approach and first == 0)
            if lead is None:
                return False, msg

    async def _plan_run(self, steps, resolved, idx, speed, lead=None, approach=False):
        """Plan the moves `idx` as one blended sequence, from where the arm is.

        Returns (ok, message, trajectory). `speed` is the (velocity,
        acceleration) scaling of a point that names none. `lead`, for a run
        going on after a pause, changes its first move: the largest blend it
        may take, and for an arc how to keep to its circle (see _resume_lead).
        `approach` flies the first move as PTP (see _run_once).
        """
        if not self._seq_client.wait_for_server(timeout_sec=3.0):
            return False, "/sequence_move_group is not available", None

        radii = await self._blend_radii(steps, resolved, idx)
        # Kept for a pause, which asks where each blended corner was passed
        # (_moves_passed): the radii flown, not the ones written.
        self._run_radii = radii

        seq = MotionSequenceRequest()
        for n, i in enumerate(idx):
            s = steps[i]
            item = MotionSequenceItem()
            item.req.group_name = self._group
            item.req.allowed_planning_time = self._plan_time
            item.req.max_velocity_scaling_factor = s.point.velocity_scaling or speed[0]
            item.req.max_acceleration_scaling_factor = (
                s.point.acceleration_scaling or speed[1])
            motion = (RoutineStep.MOTION_PTP if n == 0 and approach
                      else s.motion_type)
            item.req.planner_id = {RoutineStep.MOTION_PTP: "PTP",
                                   RoutineStep.MOTION_LIN: "LIN",
                                   RoutineStep.MOTION_CIRC: "CIRC"}.get(motion, "PTP")
            item.req.pipeline_id = "pilz_industrial_motion_planner"

            c = Constraints()
            for name, pos in zip(self._joint_names, resolved[i]):
                jc = JointConstraint()
                jc.joint_name = name
                jc.position = float(pos)
                jc.tolerance_above = 0.005
                jc.tolerance_below = 0.005
                jc.weight = 1.0
                c.joint_constraints.append(jc)
            item.req.goal_constraints = [c]

            # AND THE INTERIM POINT, if the leg is an arc: Pilz refuses a CIRC
            # that does not say where it passes. Or its centre, going on after
            # a pause.
            if motion == RoutineStep.MOTION_CIRC:
                if n == 0 and lead is not None and lead.get("arc") is not None:
                    kind, point = lead["arc"]
                    item.req.path_constraints = self._arc_constraint(point, kind)
                else:
                    item.req.path_constraints = self._arc_constraint(
                        [s.aux_position.x, s.aux_position.y, s.aux_position.z])

            # The LAST item of a sequence must not blend: there is no following
            # motion to blend into, and Pilz rejects the sequence if it does.
            # Nor may a blend take more than what is left of a move cut short;
            # what is left of it under a millimetre is no blend at all.
            radius = radii[n]
            if n == 0 and lead is not None:
                radius = min(radius, lead["blend"])
                if radius < 0.001:
                    radius = 0.0
            item.blend_radius = radius
            seq.items.append(item)

        goal = MoveGroupSequence.Goal()
        goal.request = seq
        # Planned only: the trajectory is executed from here (see the module
        # docstring).
        goal.planning_options.plan_only = True
        ready = self._same_server("/sequence_move_group", self._seq_client)
        try:
            gh = await self._await_server(
                self._seq_client.send_goal_async(goal), ready, "move_group")
        except ServerLost as exc:
            return False, str(exc), None
        if not gh.accepted:
            return False, "sequence rejected by move_group", None

        self._inflight = gh
        try:
            res = await self._await_server(gh.get_result_async(), ready, "move_group")
        except ServerLost as exc:
            return False, str(exc), None
        finally:
            self._inflight = None
        val = res.result.response.error_code.val
        if val == MoveItErrorCodes.PREEMPTED:
            return False, "stopped", None
        if val != MoveItErrorCodes.SUCCESS:
            return False, f"segment failed ({val})", None
        parts = [t.joint_trajectory for t in res.result.response.planned_trajectories
                 if t.joint_trajectory.points]
        if not parts:
            return False, "move_group planned no trajectory", None
        return True, "", self._joined(parts)

    @staticmethod
    def _joined(parts):
        """One trajectory out of the pieces Pilz returns, end after end.

        A sequence in one planning group comes back as one piece; this only
        makes sure the executor never sees more than one. Each piece starts
        where the previous one ended, so that first point is left out.
        """
        out = JointTrajectory()
        out.joint_names = list(parts[0].joint_names)
        offset = 0.0
        for part in parts:
            end = offset
            for j, p in enumerate(part.points):
                if out.points and j == 0:
                    continue
                t = offset + p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
                q = JointTrajectoryPoint()
                q.positions = list(p.positions)
                q.velocities = list(p.velocities)
                q.accelerations = list(p.accelerations)
                q.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
                out.points.append(q)
                end = t
            offset = end
        return out

    async def _moves_passed(self, traj, destinations, radii, here):
        """How many of the run's moves the arm got past before it stopped.

        Returns that number, or None when the plan does not tell. Where it
        stopped along the plan is looked for from a little before the time
        the pause was asked for (PAUSE_LOOKBACK): a run may pass the same
        place twice, and the pass that counts is the one it was on. A move
        whose destination is within reach of where the arm rests counts as
        done too: going on to it would be a move of nothing, which the
        planner refuses.

        Where each destination is passed is looked for in joint space, and by
        where the tool is (TCP_NEAR beyond each blend radius, `radii`) if the
        plan does not come near one of them: the plan may reach a point in
        another posture than the one its joint values were written in.
        """
        points = [list(p.positions) for p in traj.points]
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
                 for p in traj.points]
        hint = 0.0
        if self._exec_t0 is not None and self._pause_t is not None:
            hint = (self._pause_t - self._exec_t0).nanoseconds / 1e9
        begin = next((i for i, t in enumerate(times) if t >= hint - PAUSE_LOOKBACK), 0)
        stop = resume.first_pass(points, here, begin)
        by = "joints"
        try:
            dest = resume.destination_indices(points, destinations)
        except resume.NotPassed:
            by = "TCP"
            dest = await self._tcp_destination_indices(points, destinations, radii)
            if dest is None:
                return None
        passed = resume.next_unreached(dest, stop)
        while passed < len(destinations) and max(
                abs(a - b) for a, b in zip(destinations[passed], here)) < 1e-3:
            passed += 1
        self.get_logger().info(
            f"paused at sample {stop} of {len(points)} ({times[stop]:.2f} s into the "
            f"plan, asked at {hint:.2f} s): {passed} of {len(destinations)} moves behind "
            f"(destinations by {by})")
        return passed

    async def _tcp_destination_indices(self, points, destinations, radii):
        """Where the plan passes each destination by the TCP; None if it does not tell.

        Both postures of a pose have the same TCP, so this finds a destination
        whatever posture its joint values are in. It costs a /compute_fk call
        per sample, which is why it is only the fallback.
        """
        tcp = []
        for q in list(points) + list(destinations):
            p = await self._fk_position(q)
            if p is None:
                self.get_logger().warning("no answer from /compute_fk for the paused plan")
                return None
            tcp.append(p)
        near = [r + TCP_NEAR for r in radii]
        try:
            return resume.destination_indices(tcp[:len(points)], tcp[len(points):], near)
        except resume.NotPassed as exc:
            self.get_logger().warning(f"paused plan, by the TCP: {exc}")
            return None

    async def _resume_lead(self, steps, resolved, idx, first, start, approach=False):
        """What the first move left needs to keep to its path from here.

        Returns (lead, message): the lead for _plan_run, or None and why not.
        A straight move keeps its line on its own, going from a point of it to
        the same destination; an arc gets the centre of its circle, worked
        out from the three points it was asked with (resume.resume_arc). The
        blend it may take is kept below half of what is left of it. An
        approach (`approach`, see _run_once) is a free move, and a free move
        has no path to keep.
        """
        s = steps[idx[first]]
        name = s.point.name or f"step {idx[first]}"
        here = self._tcp_position()
        goal = await self._fk_position(resolved[idx[first]])
        if here is None:
            return None, "no TF for the arm's current pose"
        if goal is None:
            return None, f"could not resume the move to '{name}': no answer from /compute_fk"
        lead = {"blend": 0.5 * float(np.linalg.norm(goal - here)), "arc": None}
        if s.motion_type != RoutineStep.MOTION_CIRC or approach:
            return lead, ""
        arc_start = (start if first == 0
                     else await self._fk_position(resolved[idx[first - 1]]))
        if arc_start is None:
            return None, f"could not resume the move to '{name}': no answer from /compute_fk"
        via = [s.aux_position.x, s.aux_position.y, s.aux_position.z]
        try:
            kind, point, left = resume.resume_arc(arc_start, via, goal, here)
        except ValueError as exc:
            return None, f"could not resume the arc to '{name}': {exc}"
        self.get_logger().info(
            f"arc to '{name}' goes on by its {kind} ({point[0]:.4f}, {point[1]:.4f}, "
            f"{point[2]:.4f}), {math.degrees(left):.1f} degrees left")
        lead["arc"] = (kind, point)
        return lead, ""

    async def _blend_radii(self, steps, resolved, idx):
        """[m] the blend each move of the run `idx` takes, in the run's order.

        A CORNER HAS ROOM FOR SO MUCH AND NO MORE. Pilz rounds a corner inside
        a sphere about the point, and two spheres of neighbouring corners may
        not overlap, nor may one reach past the point before or after: a
        little under half the way to the nearer neighbour (BLEND_ROOM) is the
        widest that always fits. That
        room is known only here, where the points are positions and not joint
        values.

          * `blend_percent` is a percentage of the way to the nearer
            neighbour, up to BLEND_MAX_PERCENT: any value of it fits, whatever
            the points are. More than the maximum is taken as the maximum,
            and said.
          * `blend_radius` is taken as written, and CUT to the room if it is
            more, with a line saying so, once per point: asked for whole, Pilz
            refuses the entire sequence, and a routine that will not start
            because one radius is 2 mm too wide is a poor answer to "round
            this corner".

        The last move of a run does not blend: there is none after it. The
        room of the first is measured from where the arm is. Without an answer
        from the kinematics the radii go as written, percentages as zero.
        """
        n_moves = len(idx)
        written = [0.0 if n == n_moves - 1 else float(steps[i].blend_radius)
                   for n, i in enumerate(idx)]
        wants = any(written) or any(steps[i].blend_percent > 0.0 for i in idx[:-1])
        if not wants:
            return written
        where = [self._tcp_position()]
        for i in idx:
            key = tuple(round(float(v), 6) for v in resolved[i])
            if key not in self._fk_cache:
                self._fk_cache[key] = await self._fk_position(resolved[i])
            where.append(self._fk_cache[key])
        if any(p is None for p in where):
            self.get_logger().warning(
                "no kinematics to measure the blends against: taken as written",
                throttle_duration_sec=10.0)
            return written
        out = []
        for n, i in enumerate(idx):
            if n == n_moves - 1:
                out.append(0.0)
                continue
            s = steps[i]
            room = BLEND_ROOM * min(float(np.linalg.norm(where[n + 1] - where[n])),
                                    float(np.linalg.norm(where[n + 2] - where[n + 1])))
            if s.blend_percent > 0.0:
                # `room` is the maximum percentage of the way: the percentage
                # asked for is of the same way.
                radius = min(1.0, s.blend_percent / RoutineStep.BLEND_MAX_PERCENT) * room
                if s.blend_percent > RoutineStep.BLEND_MAX_PERCENT and i not in self._blend_cut:
                    self._blend_cut.add(i)
                    self._log(EventLog.LEVEL_WARN,
                              f"blend at '{s.point.name}' cut from {s.blend_percent:g} to "
                              f"{RoutineStep.BLEND_MAX_PERCENT:g} %: that is the safe maximum")
            else:
                radius = float(s.blend_radius)
                # The first move's room depends on where the arm starts from,
                # which a routine does not choose: cut in silence. A corner
                # between two of the routine's own points is said.
                if radius > room + 1e-6:
                    if n > 0 and i not in self._blend_cut:
                        self._blend_cut.add(i)
                        self._log(EventLog.LEVEL_WARN,
                                  f"blend at '{s.point.name}' cut from "
                                  f"{radius * 1000.0:.0f} to {room * 1000.0:.0f} mm: its "
                                  "nearer neighbour leaves no room for more")
                    radius = room
            # Under a millimetre is no blend at all, and Pilz takes it badly.
            out.append(radius if radius >= 0.001 else 0.0)
        return out

    async def _fk_position(self, joints):
        """The TCP position for these joint values, base frame; None without an answer."""
        if not self._fk_client.wait_for_service(timeout_sec=2.0):
            return None
        req = GetPositionFK.Request()
        req.header.frame_id = self._base
        req.fk_link_names = [self._tip]
        req.robot_state.joint_state.name = list(self._joint_names)
        req.robot_state.joint_state.position = [float(v) for v in joints]
        res = await self._fk_client.call_async(req)
        if (res is None or res.error_code.val != MoveItErrorCodes.SUCCESS
                or not res.pose_stamped):
            return None
        p = res.pose_stamped[0].pose.position
        return np.array([p.x, p.y, p.z])

    def _tcp_position(self):
        pose = self._tcp_pose()
        if pose is None:
            return None
        return np.array([pose.position.x, pose.position.y, pose.position.z])

    def _wait_still(self):
        """Wait for the arm to come to rest; its joint positions then.

        See SETTLE_TOL. Polled like the jog: the executor completes the
        joint_states callbacks on its other threads meanwhile.
        """
        ref = self._current_positions()
        since = end = time.monotonic()
        end += SETTLE_TIMEOUT
        while time.monotonic() < end:
            time.sleep(0.02)
            cur = self._current_positions()
            if cur is None:
                continue
            if ref is None or max(abs(a - b) for a, b in zip(cur, ref)) > SETTLE_TOL:
                ref, since = cur, time.monotonic()
            elif time.monotonic() - since >= SETTLE_WINDOW:
                break
        return self._current_positions() or ref

    async def _execute(self, traj):
        """Hand a planned trajectory to the controller and wait for its end.

        Returns (outcome, text): "done"; "preempted" when a pause, a stop or
        an estop from here ended it; "failed" with the sentence the operator
        reads, which carries the controller's own reason when it gave one.
        """
        if not self._traj_client.wait_for_server(timeout_sec=3.0):
            return "failed", "arm_controller not available"
        # From now: a stamp from the planner's clock could be the wall clock
        # against a controller on simulated time.
        traj.header.stamp = Time()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        ready = self._same_server(self._controller_action, self._traj_client)
        sent_at = time.monotonic()
        try:
            gh = await self._await_server(
                self._traj_client.send_goal_async(goal), ready, "arm_controller")
        except ServerLost as exc:
            return "failed", str(exc)
        if not gh.accepted:
            return "failed", "arm_controller refused the trajectory"

        self._inflight = gh
        self._exec_t0 = self.get_clock().now()
        self._act_dur = self._duration(traj)
        self._executing = True
        # A pause or a stop that came while the goal was on its way found
        # nothing executing to hold: it is acted on now.
        if self._pb_stop or not self._pb_paused.is_set() or self._cut is not None:
            self._interrupt()
        try:
            res = await self._await_server(gh.get_result_async(), ready, "arm_controller")
        except ServerLost as exc:
            return "failed", str(exc)
        finally:
            # What this trajectory made of the action stays in the base: a
            # pause replans the rest, and the new plan starts from here.
            self._act_base = self._act_progress()
            self._act_dur = 0.0
            self._executing = False
            self._inflight = None
        if (res.status == GoalStatus.STATUS_SUCCEEDED
                and res.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL):
            return "done", ""
        if self._pb_stop or not self._pb_paused.is_set() or self._cut is not None:
            return "preempted", ""
        if hold_preempted(self._last_hold, sent_at):
            return "preempted", ""
        return "failed", self._controller_failure(res.result)

    @staticmethod
    def _controller_failure(result):
        """The sentence for a trajectory the controller gave up on, its reason inside."""
        if result.error_string:
            return f"arm_controller aborted the trajectory: {result.error_string}"
        return f"arm_controller aborted the trajectory ({result.error_code})"

    def _dwell(self, handle, seconds):
        """Stand on a point for its dwell_time. False if the routine was stopped.

        Time on hold does not count: a wait is for something to happen with
        the routine running -- a part settling, a machine beside the arm -- and
        a paused routine is not running. By the wall clock, like every other
        wait of a routine: a dwell is seconds for the operator, not of the
        simulation.
        """
        left = float(seconds)
        last = time.monotonic()
        while left > 0.0:
            if self._pb_stop or handle.is_cancel_requested:
                return False
            if self._watch_pending is not None:
                return True          # cut by a watch: its steps come next
            time.sleep(0.02)
            now = time.monotonic()
            if self._pb_paused.is_set():
                left -= now - last
            last = now
        return True

    async def _do_tool(self, step):
        if not self._tool_client.wait_for_service(timeout_sec=3.0):
            return False, "tool_manager is not running"
        req = ToolCommand.Request()
        req.action = step.action
        req.value = step.value
        req.has_value = step.has_value
        req.wait_for_completion = step.wait_for_completion
        # Watched like a goal: an action that waits for the tool may take a
        # while, but if tool_manager dies halfway the answer never comes and
        # the routine would sit on this step for good.
        try:
            res = await self._await_server(self._tool_client.call_async(req),
                                           self._tool_client.service_is_ready,
                                           "tool_manager")
        except ServerLost as exc:
            return False, str(exc)
        if res is None:
            return False, "tool_manager did not answer"
        if not res.success:
            return False, res.message
        self._log(EventLog.LEVEL_INFO, f"tool: {res.message}")
        return True, ""

    # ------------------------------------------------------------------
    # Playback
    # ------------------------------------------------------------------
    def _srv_playback(self, req, res):
        """Play, pause and stop, for whatever is running.

        Deliberately not routine-only. A single goal can take as long to cross the
        workspace as a short routine, and an operator watching the arm head
        somewhere they did not intend should not have to know which of the two
        they started in order to stop it.
        """
        routine = self._activity == ExecutionState.ACTIVITY_ROUTINE
        running = routine or self._activity == ExecutionState.ACTIVITY_GOAL

        if not running and req.command != SetPlayback.Request.CMD_STOP:
            res.success, res.message = False, "nothing is running"
            res.state = self._pb_state
            return res

        if req.command == SetPlayback.Request.CMD_PAUSE:
            self._pause_t = self.get_clock().now()
            self._pb_paused.clear()
            if self._act_hold_t0 is None:
                self._act_hold_t0 = self._pause_t
            if routine:
                # A routine holds where the arm is if a trajectory is executing,
                # and play replans the rest of the run along the same path
                # (_do_segment). During planning or a tool action nothing is
                # moving: it holds when that ends, before the next motion.
                # Interrupting those would only cut short work that has to be
                # done again.
                self._set_playback(PlaybackState.STATE_PAUSED)
                if self._executing:
                    self._interrupt()
            else:
                # A goal holds where it is and play replans from there.
                self._interrupt()
            res.success, res.message = True, "paused"
        elif req.command == SetPlayback.Request.CMD_PLAY:
            if self._act_hold_t0 is not None:
                self._act_held += (self.get_clock().now() - self._act_hold_t0).nanoseconds / 1e9
                self._act_hold_t0 = None
            self._pb_paused.set()
            if routine:
                self._set_playback(PlaybackState.STATE_PLAYING)
            res.success, res.message = True, "playing"
        elif req.command == SetPlayback.Request.CMD_STOP:
            # Stop is an operating decision, not an estop: what was loaded is
            # dropped and the arm winds down, with no latch to clear. It takes
            # effect NOW, mid-trajectory, because an operator pressing stop does
            # not mean "stop at the next convenient point".
            self._pb_stop = True
            self._pb_paused.set()          # release a paused loop so it can exit
            self._interrupt()
            res.success, res.message = True, "stopping"
        else:
            res.success, res.message = False, f"unknown command {req.command}"
        res.state = self._pb_state
        return res

    def _on_cancel(self, handle):
        """Accept a cancel AND act on it.

        Accepting alone only lets the action report that it was cancelled; the
        coroutine is still blocked on a motion that has no reason to end early,
        so the arm would carry on to wherever it was going.
        """
        self._pb_stop = True
        self._pb_paused.set()
        self._interrupt()
        return CancelResponse.ACCEPT

    def _interrupt(self):
        """Stop what is running, now.

        It issues the order and no more. Bringing the arm down along a
        deceleration ramp is the DRIVER's job, and on this arm that means the
        firmware: it owns a playback clock it can scale from one to zero, which
        holds the programmed path exactly instead of braking off it.

        The ramp is not built here. A ramp computed in this node extrapolates
        the current joint velocities and therefore leaves the path: a paused
        arm would come to rest off the line or the circle it was on, and the
        rest of it could not be flown from there. It would also be code that
        only ever runs in the simulator, in the node whose whole purpose is
        to behave the same in both.

        So the simulated arm stops abruptly: the controller holds position and
        Gazebo does the rest. That is honest about where the ramp lives rather
        than hiding a firmware responsibility inside the application layer.
        """
        # "Hold where you are" is the stop order in the dialect this driver
        # speaks. One point, at the position the arm is at: no deceleration
        # profile, no limits, nothing this node has to know about how the arm
        # comes to rest. The driver decides that -- the JTC here, the firmware
        # and its playback clock on the real arm.
        #
        # It has to go as an ACTION goal, and that is not a style choice.
        # ros2_control's JTC ignores its topic interface while an action goal is
        # active, so the empty trajectory that normally means "stop" is dropped
        # on the floor mid-motion; only a new goal preempts the running one.
        #
        # And it goes whoever sent the trajectory running. Cancelling the one
        # this node sent would do on its own, but cancelling a planner does
        # not always stop what it sent: measured against Gazebo, a cancelled
        # /sequence_move_group execution carried on for six seconds. The hold
        # stops the arm whatever put it in motion.
        self._send_hold()

        # NO SERVER, NOBODY TO CANCEL. If move_group is gone the cancel goes out
        # to nobody and its answer, like the result, never arrives: the wait is
        # given up right here instead of letting _watch_wait collect it seconds
        # later.
        if self._give_up_if_server_gone(immediate=True):
            return

        gh = self._inflight
        if gh is None:
            return
        try:
            gh.cancel_goal_async()
        except Exception as exc:
            self.get_logger().warning(f"could not cancel the motion: {exc}")
        # AND IF IT IS THERE BUT SILENT, it is not waited for forever either.
        # Measured: a SIGTERM to move_group with a Pilz segment running leaves
        # it hung in its own shutdown, the process alive and its action in the
        # graph, answering neither the result nor the cancel. Neither
        # link_manager nor the graph sees it die, and without this Stop -- or
        # the estop -- would not release the routine. The time of the stop is
        # noted and _watch_wait gives up after SERVER_TIMEOUT; the order to the
        # controller has already gone out above.
        with self._wait_lock:
            if self._wait is not None and self._wait[4] is None:
                self._wait[4] = time.monotonic()

    def _send_hold(self):
        """The hold goal of _interrupt, on its own: see the comments there.

        Apart so that a wait given up on can stop the arm without also
        cancelling on a server that is not there.
        """
        cur = self._current_positions()
        if cur is not None and self._traj_client.wait_for_server(timeout_sec=0.5):
            hold = JointTrajectory()
            hold.joint_names = list(self._joint_names)
            pt = JointTrajectoryPoint()
            pt.positions = [float(x) for x in cur]
            pt.velocities = [0.0] * len(cur)
            pt.time_from_start = Duration(sec=0, nanosec=int(0.05 * 1e9))
            hold.points = [pt]
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = hold
            self._holds += 1
            self._last_hold = time.monotonic()
            self._traj_client.send_goal_async(goal)

    # ------------------------------------------------------------------
    # Waiting on a server without hanging
    # ------------------------------------------------------------------
    async def _await_server(self, future, ready, who):
        """`await future`, with the wait in view of _watch_wait.

        `ready` says whether the server is still in the graph (server_is_ready
        of an action, service_is_ready of a service) and `who` is the name the
        failure gives. If the server is missing for more than SERVER_TIMEOUT,
        the future is resolved with ServerLost and this await raises it.

        One wait at a time, like _inflight: the node serves one goal or one
        routine at a time, and inside them the steps go one after another.

        The entry is [future, ready, who, since when the server is missing,
        since when a stop was asked]; both marks from time.monotonic().
        """
        with self._wait_lock:
            self._wait = [future, ready, who, None, None]
        try:
            return await future
        finally:
            with self._wait_lock:
                if self._wait is not None and self._wait[0] is future:
                    self._wait = None

    def _same_server(self, action, client):
        """A `ready` for _await_server that only accepts the server there at the start.

        An action is served by publishing its `_action/status`, and every
        publisher carries a GID that is not repeated between processes. The
        ones present before the goal is sent are noted, and the wait stays
        alive while any of them remains: a relaunched move_group serves the
        same name with another GID, so it does not cover the dead one.

        If none is in sight at the start -- the graph lags behind
        wait_for_server -- it falls back on server_is_ready(), which is all
        there is.
        """
        topic = f"{action}/_action/status"

        def gids():
            return {tuple(i.endpoint_gid)
                    for i in self.get_publishers_info_by_topic(topic)}

        at_start = gids()
        if not at_start:
            return client.server_is_ready
        return lambda: client.server_is_ready() and bool(at_start & gids())

    def _watch_wait(self):
        """Give up the wait whose server has been missing for SERVER_TIMEOUT,
        or silent after a stop.

        It runs with the heartbeat of _publish_activity, at 1 Hz: the dead goal
        ends between two and three seconds after the server leaves the graph.
        """
        self._give_up_if_server_gone(immediate=False)

    def _give_up_if_server_gone(self, immediate):
        """Resolve the wait in progress with ServerLost if its server is missing.

        With `immediate` it is enough that it is missing now (a stop: nobody
        will answer the cancel); without it, it has to have been missing for
        SERVER_TIMEOUT, or that long must have passed since a stop with no
        answer. Returns True if it gave the wait up.
        """
        with self._wait_lock:
            wait = self._wait
            if wait is None:
                return False
            future, ready, who, missing_since, stop_at = wait
            if future.done():
                return False
            now = time.monotonic()
            silent = (not immediate and stop_at is not None
                      and now - stop_at >= SERVER_TIMEOUT)
            if not silent:
                if ready():
                    wait[3] = None
                    return False
                if not immediate:
                    if missing_since is None:
                        wait[3] = now
                        return False
                    if now - missing_since < SERVER_TIMEOUT:
                        return False
            self._wait = None
            missing = 0.0 if missing_since is None else now - missing_since

        if silent:
            reason = f"{who} did not answer the stop"
            self._log(EventLog.LEVEL_ERROR,
                      f"{reason} in {now - stop_at:.1f} s: given up as failed")
        else:
            reason = f"{who} disappeared"
            self._log(EventLog.LEVEL_ERROR,
                      f"{reason} with the answer pending "
                      f"({missing:.1f} s missing from the graph): given up as failed")
        # THE ORDER TO HOLD, like any stop: whichever server went, whatever
        # the controller already had must not carry on with the system saying
        # there is no motion. Only from the heartbeat: from _interrupt the
        # order has already gone out.
        if not immediate:
            self._send_hold()
        future.set_exception(ServerLost(reason))
        return True

    def _set_playback(self, state):
        self._pb_state = state
        self._publish_playback()

    def _start_action(self, step):
        """The action that holds `step` is now the one in progress."""
        for n, (_, first, last) in enumerate(self._pb_actions):
            if first <= step <= last:
                self._pb_action = n
                break
        self._act_t0 = self.get_clock().now()
        self._act_held = 0.0
        self._act_hold_t0 = None if self._pb_paused.is_set() else self._act_t0
        self._act_base = 0.0
        self._act_dur = 0.0
        self._publish_playback()

    @staticmethod
    def _duration(traj):
        """[s] from the start of a trajectory to its last point."""
        if not traj.points:
            return 0.0
        t = traj.points[-1].time_from_start
        return t.sec + t.nanosec * 1e-9

    def _act_progress(self):
        """[0, 1] along the run of moves in progress, or -1 for a tool action.

        By trajectory time: the controller follows the plan's timing, so the
        time since execution started over the plan's length is how far along
        it the arm is, and it needs nothing from the arm to know it."""
        if not self._pb_actions:
            return 0.0
        if self._pb_actions[self._pb_action][0] != "move":
            return -1.0
        if not self._executing or self._act_dur <= 0.0:
            return self._act_base
        t = (self.get_clock().now() - self._exec_t0).nanoseconds / 1e9
        return self._act_base + (1.0 - self._act_base) * min(1.0, max(0.0, t / self._act_dur))

    def _tick_playback(self):
        if self._pb_state != PlaybackState.STATE_IDLE:
            self._publish_playback()

    def _playback_msg(self):
        m = PlaybackState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.state = self._pb_state
        m.routine_name = self._pb_routine
        m.current_index = self._pb_index
        m.total_points = self._pb_total
        m.laps_completed = self._pb_laps
        m.routine_progress = (self._pb_index / self._pb_total) if self._pb_total else 0.0
        if self._pb_state != PlaybackState.STATE_IDLE and self._pb_actions:
            kind, first, last = self._pb_actions[self._pb_action]
            m.action_index = self._pb_action
            m.action_count = len(self._pb_actions)
            m.action_kind = (PlaybackState.ACTION_TOOL if kind == "tool"
                             else PlaybackState.ACTION_LOGIC if kind == "logic"
                             else PlaybackState.ACTION_MOVE)
            m.waiting_for = self._pb_waiting
            m.action_first_step = first
            m.action_last_step = last
            m.action_progress = float(self._act_progress())
            if self._act_t0 is not None:
                now = self.get_clock().now()
                held = self._act_held
                if self._act_hold_t0 is not None:
                    held += (now - self._act_hold_t0).nanoseconds / 1e9
                m.action_elapsed = max(0.0, (now - self._act_t0).nanoseconds / 1e9 - held)
        return m

    def _publish_playback(self):
        self._playback_pub.publish(self._playback_msg())

    def _publish_routine_feedback(self, handle, steps, last_idx, done):
        fb = ExecuteRoutine.Feedback()
        fb.playback = self._playback_msg()
        fb.current_name = steps[last_idx].point.name
        fb.phase = ExecuteRoutine.Feedback.PHASE_EXECUTING
        fb.leg_progress = 1.0
        handle.publish_feedback(fb)

    # ------------------------------------------------------------------
    # Jog
    # ------------------------------------------------------------------
    def _on_jog(self, msg: JogStep):
        asked_at = time.monotonic()
        # input_router refuses a jog the flags do not allow before it gets
        # here; this one is the step that crossed a change of state on the way.
        why = self._permitted("jog")
        if why:
            self._jog_refuse(f"jog refused: {why}", asked_at)
            return

        if self._jog_busy:
            # Dropped on purpose, and not a refusal: the stick keeps emitting,
            # so the operator never notices a missing step, and the arm cannot
            # outrun the hand.
            self._jog_dropped += 1
            return

        if not self._claim(ExecutionState.ACTIVITY_JOG, "jog"):
            self._jog_refuse("jog refused: the arm is already busy", asked_at)
            return

        self._jog_deadline = time.monotonic() + self._jog_linger
        self._jog_busy = True
        threading.Thread(target=self._run_jog, args=(msg, asked_at),
                         daemon=True).start()

    def _jog_refuse(self, text: str, asked_at: float):
        """Tell the operator a jog step was not made. Every time, once per gesture.

        EVERY TIME, and not once every so many seconds: a brake by time eats
        the refusal of the press that follows another within it, and that
        press looks like one that did nothing. That is exactly what an
        operator cannot tell apart from a dead system.

        ONCE PER GESTURE, because a stick held against the same wall asks
        again at 25 Hz and the log would fill faster than it can be read. A
        refusal is the same gesture as the one before when it says the same
        thing -- the sentence with its numbers taken out, which drift with
        the settling of the arm -- and its step was asked for less than
        jog_idle_timeout after that refusal: the stick never let go. Two
        presses of a button are two gestures, and each one gets its line.
        """
        key = re.sub(r"[-+]?\d+(?:\.\d+)?", "#", text)
        with self._jog_refusal_lock:
            same = (key == self._jog_refusal_key
                    and asked_at - self._jog_refusal_t < self._jog_linger)
            self._jog_refusal_key = key
            self._jog_refusal_t = time.monotonic()
        if not same:
            self._log(EventLog.LEVEL_WARN, text)

    def _run_jog(self, msg: JogStep, asked_at: float):
        """One jog step, in a worker thread: resolve, send, wait for the end.

        A step that is not made says why, through _jog_refuse; a notice, at
        most once every JOG_NOTICE_INTERVAL. The step is released when the
        controller reports the end of the motion, or when its computed
        duration plus a margin has passed.
        """
        try:
            targets = self._jog_targets(msg)
            if targets is None:
                self._jog_refuse(self._jog_why if self._jog_refused else
                                 f"could not work out the jog ({self._jog_why})",
                                 asked_at)
                return
            if self._jog_notice:
                now = time.monotonic()
                if now - self._jog_notice_t > JOG_NOTICE_INTERVAL:
                    self._jog_notice_t = now
                    self._log(EventLog.LEVEL_WARN, self._jog_notice)
            cur = self._current_positions() or targets
            dt = self._jog_duration([abs(t - c) for t, c in zip(targets, cur)])

            traj = JointTrajectory()
            traj.joint_names = list(self._joint_names)
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in targets]
            sec = int(dt)
            pt.time_from_start = Duration(sec=sec, nanosec=int((dt - sec) * 1e9))
            traj.points = [pt]

            if not self._traj_client.wait_for_server(timeout_sec=1.0):
                self._jog_refuse("could not send the jog: the trajectory "
                                 "controller is not answering", asked_at)
                return
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = traj
            holds = self._holds
            future = self._traj_client.send_goal_async(goal)

            # Polled, never spun. rclpy.spin_until_future_complete() would add
            # this node to the GLOBAL executor while the MultiThreadedExecutor
            # in main() already owns it, and two executors competing for one
            # node's callbacks deadlock it. A single jog step spaced well apart
            # can survive that; a real stick burst wedges the node outright.
            # The executor thread completes the future either way, so waiting
            # for it is all this thread has to do.
            t0 = time.monotonic()
            while not future.done() and time.monotonic() - t0 < 2.0:
                time.sleep(0.01)

            # AND THEN THE END IS WAITED FOR, not just the acceptance.
            #
            # `send_goal_async` completes when the controller ACCEPTS the
            # trajectory, which is almost at once. Releasing there would leave
            # the system saying JOG only for the linger and going back to IDLE
            # with the arm still moving: invisible with 1 mm increments -- the
            # motion ends before the linger -- and obvious with a 100 mm one.
            #
            # The bound is the computed duration plus a margin: if the result
            # does not arrive, the step is released anyway. A jog that stays
            # stuck blocks every following one, and that is worse than a sign
            # that goes out early.
            handle = future.result() if future.done() else None
            if handle is not None and getattr(handle, "accepted", False):
                result = handle.get_result_async()
                t1 = time.monotonic()
                while not result.done() and time.monotonic() - t1 < dt + 2.0:
                    time.sleep(0.01)
                # A step the controller gave up on says why -- the arm's ring
                # ran dry, its status went quiet -- unless a hold from here
                # ended it, which is a stop and not a failure.
                res = result.result() if result.done() else None
                if (res is not None and res.status == GoalStatus.STATUS_ABORTED
                        and holds == self._holds):
                    self._log(EventLog.LEVEL_WARN,
                              f"jog step failed: {self._controller_failure(res.result)}")
        finally:
            # Counted from the END of the step, not its start: the operator has
            # not let go until the arm has finished the increment they asked for.
            self._jog_deadline = time.monotonic() + self._jog_linger
            self._jog_busy = False

    def _jog_duration(self, reaches):
        """How long the slowest joint needs, given the speed and acceleration.

        `reaches` [rad] is how far each joint goes, in the order of
        joint_names. Each joint has its own acceleration (_jog_accels); the
        step takes the longest of their times, so no joint is asked for more
        than its own.

        For one joint, the shortest time that honours BOTH bounds, starting
        and ending at rest. Short moves never reach the speed limit and are
        ruled by acceleration alone; long ones cruise:

            d <= v^2/a     triangular    t = 2*sqrt(d/a)
            otherwise      trapezoidal   t = d/v + v/a

        This is a TIME, not a profile. Shaping the motion inside it belongs to
        the driver -- the controller here, the firmware on the real arm -- for
        the same reason the braking ramp is not built in this node (see
        _interrupt). What this must not do is hand the driver a deadline it
        can only meet by exceeding the limits, which is exactly what a fixed
        duration does.
        """
        v = max(self._jog_v, 1e-6)
        worst = 0.0
        for reach, a in zip(reaches, self._jog_accels()):
            a = max(a, 1e-6)
            if reach <= v * v / a:
                t = 2.0 * math.sqrt(reach / a)
            else:
                t = reach / v + v / a
            worst = max(worst, t)
        return max(worst, self._jog_min_dt)

    def _jog_accels(self):
        """The jog acceleration of each joint [rad/s^2], in joint_names order.

        Read once, the first time a jog needs it: jog_max_joint_accel, capped
        at jog_accel_fraction of the joint's studied limit (joint_limits.yaml).
        A joint the file does not limit, or no file at all, gets
        jog_accel_fallback: a jog never runs on a limit nobody wrote down.
        """
        if getattr(self, "_jog_a_joint", None) is not None:
            return self._jog_a_joint
        limits = {}
        path = self._limits_file
        try:
            if not path:
                path = os.path.join(get_package_share_directory("barc_moveit_config"),
                                    "config", "joint_limits.yaml")
            with open(path, encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            for name, lim in (data.get("joint_limits") or {}).items():
                if lim.get("has_acceleration_limits") and lim.get("max_acceleration"):
                    limits[name] = float(lim["max_acceleration"])
        except (OSError, PackageNotFoundError, yaml.YAMLError, AttributeError) as exc:
            self._log(EventLog.LEVEL_WARN,
                      f"no joint limits for the jog ({exc}); every joint jogs at "
                      f"{self._jog_a_fallback} rad/s^2")
        accels = []
        for name in self._joint_names:
            if name in limits:
                accels.append(min(self._jog_a, self._jog_a_fraction * limits[name]))
            else:
                accels.append(min(self._jog_a, self._jog_a_fallback))
        self.get_logger().info(
            "jog acceleration per joint: " + ", ".join(
                f"{n} {a:.2f}" for n, a in zip(self._joint_names, accels)))
        self._jog_a_joint = accels
        return accels

    def _jog_targets(self, msg: JogStep):
        """Joint values for one increment, resolved in the requested frame.

        A cartesian step that the IK CAN solve is still refused when the answer
        moves a joint further than the step deserves: the per-step bound grows
        with the size of the step (jog_max_joint_jump + per metre + per radian),
        and at a wrist singularity the two parallel wrist joints get the bare
        floor only. The refusal goes to /ui/event_log as "jog refused: ...".

        With the wrist straight a translation keeps pitch and roll and lets
        the yaw follow J1 (jog_free_yaw_at_singularity, see
        `_jog_straight_wrist`); away from it the orientation is kept whole. The
        joint jog is not touched by any of this -- it is the way out of the
        singularity.
        """
        self._jog_why = ""
        self._jog_refused = False
        self._jog_notice = ""
        if msg.space == JogStep.SPACE_JOINT:
            cur = self._current_positions()
            if cur is None or len(msg.joint_delta) != len(cur):
                self._jog_why = "no joint readings, or the delta does not match the joints"
                return None
            return [c + d for c, d in zip(cur, msg.joint_delta)]

        cur_pose = self._tcp_pose()
        if cur_pose is None:
            self._jog_why = "no TF for the arm's current pose"
            return None

        R = quat_to_matrix(cur_pose.orientation)
        cur = np.array([cur_pose.position.x, cur_pose.position.y,
                        cur_pose.position.z])
        d = np.array([msg.linear.x, msg.linear.y, msg.linear.z])
        dR = rpy_to_matrix(msg.angular.x, msg.angular.y, msg.angular.z)
        frame = msg.header.frame_id or self._base

        if msg.space in (JogStep.SPACE_CYLINDRICAL, JogStep.SPACE_SPHERICAL):
            # Frozen: read as cartesian, a d_rho would move the arm along x.
            self._jog_why = "curvilinear coordinates are frozen"
            return None
        elif frame == self._base:
            # Absolute: the delta is already world-aligned.
            new_pos = cur + d
            new_rot = dR @ R
        elif frame == self._tip:
            # Relative: carry the delta through the current orientation, which
            # is what makes jogging follow whatever tool is fitted.
            new_pos = cur + R @ d
            new_rot = R @ dR
        else:
            # A work space (or any fixed frame): along ITS axes, turning about
            # them through the TCP. A zero marked with the TCP's orientation is
            # jogged along the part.
            fixed, why = self._frame_in_base(frame)
            if fixed is None:
                self._jog_why = why
                return None
            Rf = fixed[0]
            new_pos = cur + Rf @ d
            new_rot = Rf @ dR @ Rf.T @ R

        # BEFORE THE IK: if this is a pure turn about ONE axis and that axis is
        # the axis of a joint that passes through the TCP, it is solved by
        # turning that joint.
        #
        # A single angular component is required on purpose. A turn about one
        # rpy axis alone IS a turn about that base axis, exactly; composing
        # two, the resulting axis is not the sum of the two and the shortcut
        # would be turning about something other than what was asked. With two
        # components it goes through the IK, which knows how to compose them.
        comp = [msg.angular.x, msg.angular.y, msg.angular.z]
        live = [k for k, v in enumerate(comp) if abs(v) > 1e-12]
        if len(live) == 1 and float(np.linalg.norm(d)) < 1e-12:
            axis = np.zeros(3)
            axis[live[0]] = math.copysign(1.0, comp[live[0]])
            if frame == self._tip:
                axis = R @ axis
            elif frame != self._base:
                axis = Rf @ axis
            shortcut = self._jog_per_axis(axis, abs(comp[live[0]]), cur)
            if shortcut == "no_room":
                return None      # _jog_per_axis has said why
            if shortcut is not None:
                return shortcut

        # WITH THE WRIST STRAIGHT, THE PLANE: see `_jog_straight_wrist`. Off
        # the singularity the target orientation stays exactly as asked.
        culprit = self._wrist_singular()
        yaw = 0.0
        if culprit in self._joint_names:
            straight = self._jog_straight_wrist(culprit, cur, new_pos, R, new_rot)
            if straight is None:
                return None
            new_rot, yaw = straight

        target = PoseStamped()
        target.header.frame_id = self._base
        target.pose.position.x, target.pose.position.y, target.pose.position.z = new_pos
        qx, qy, qz, qw = matrix_to_quat(new_rot)
        target.pose.orientation.x = qx
        target.pose.orientation.y = qy
        target.pose.orientation.z = qz
        target.pose.orientation.w = qw

        if not self._ik_client.service_is_ready():
            self._jog_why = "/compute_ik is not available"
            return None
        future = self._ik_client.call_async(self._ik_request(target))
        # Polled rather than spun, for the same reason as the trajectory send
        # in _run_jog: this runs in a worker thread and the node already
        # belongs to the executor in main().
        t0 = time.monotonic()
        while not future.done() and time.monotonic() - t0 < 1.5:
            time.sleep(0.005)
        res = future.result()
        if res is None:
            self._jog_why = "/compute_ik did not answer in time"
            return None
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            if culprit in self._joint_names:
                # From a straight wrist the IK may find no way out at all,
                # turn or step: the code says nothing the operator can use.
                self._jog_refused = True
                self._jog_why = self._straight_wrist_no_ik(culprit)
                return None
            t = target.pose
            self._jog_why = (
                f"the IK found no solution ({res.error_code.val}) for "
                f"({t.position.x:.4f}, {t.position.y:.4f}, {t.position.z:.4f}) "
                f"q=({t.orientation.x:.3f},{t.orientation.y:.3f},"
                f"{t.orientation.z:.3f},{t.orientation.w:.3f}) "
                f"frame={target.header.frame_id}")
            return None
        got = dict(zip(res.solution.joint_state.name,
                       res.solution.joint_state.position))
        if not all(n in got for n in self._joint_names):
            self._jog_why = "the IK returned joints that are not the arm's"
            return None
        goal = [got[n] for n in self._joint_names]

        # AND THEN HOW FAR IT MOVES. A jog is a small increment: the answer has
        # to be CLOSE to where the arm is. KDL's IK does not look for the
        # nearest answer, it looks for any, and near a singularity the family of
        # answers is infinite: measured on this arm, one degree of RX at the
        # rest posture can come back as J4 = -154 and J6 = +155. The rotation
        # comes out, but that is not what was asked -- it is another posture
        # that ends up facing the same way -- and executing it is a wrist lash
        # at the press of an arrow.
        #
        # It is refused rather than clipped: half an IK answer is not an answer,
        # and the only useful thing to do with it is to say so.
        #
        # THE BOUND BELONGS TO THIS STEP, not one fixed for all: the floor plus
        # what the size of the step justifies. See the parameter's comment.
        #
        # The yaw let go at the wrist singularity counts as tool rotation.
        current = self._current_positions()
        if current is not None:
            jumps = [abs(t - c) for t, c in zip(goal, current)]
            turn = math.acos(max(-1.0, min(1.0, (float(np.trace(dR)) - 1.0) / 2.0)))
            bound = (self._jog_max_jump
                     + self._jog_jump_per_m * float(np.linalg.norm(d))
                     + self._jog_jump_per_rad * (turn + abs(yaw)))

            # AND BEFORE SENDING IT, THE SINGULARITY. With the wrist singular --
            # two wrist joints on the same line, `_wrist_singular` -- the pair
            # that turns about that line does NOT get the proportional part:
            # there a step of any size that asks to change the orientation in
            # the plane the wrist has lost is only reached by turning that pair
            # close to a quarter turn, which is exactly the sweep not wanted.
            # The legitimate work -- a +x from rest, which does not touch the
            # wrist -- stays well under the floor. The way out is to move the
            # middle joint off zero with a joint jog.
            #
            # With the yaw let go the pair has nothing to do, so this stays
            # as the safety net: an answer that sweeps the wrist anyway is
            # still refused.
            if culprit in self._joint_names:
                k = self._joint_names.index(culprit)
                pair = [i for i in (k - 1, k + 1) if 0 <= i < len(jumps)]
                wrist = max((jumps[i] for i in pair), default=0.0)
                if wrist > self._jog_max_jump:
                    self._jog_refused = True
                    self._jog_why = (
                        f"jog refused: near a singularity the wrist would turn "
                        f"{math.degrees(wrist):.0f} degrees "
                        f"({', '.join(self._joint_names[i] for i in pair)}; "
                        f"the limit is {math.degrees(self._jog_max_jump):.0f}). "
                        f"{culprit} is at zero: move it off zero with a joint "
                        f"jog and try again")
                    return None

            worst = max(range(len(jumps)), key=lambda k: jumps[k])
            if jumps[worst] > bound:
                self._jog_refused = True
                self._jog_why = self._jump_refusal(
                    worst, jumps[worst], bound, float(np.linalg.norm(d)), turn,
                    culprit in self._joint_names)
                return None
        # Shown with one decimal: a yaw that rounds to zero is no news.
        if abs(math.degrees(yaw)) >= 0.05:
            self._jog_notice = (
                f"jog with free yaw: the wrist is straight; the tool turns "
                f"{math.degrees(yaw):+.1f} degrees with the base")
        return goal

    def _jump_refusal(self, worst, jump, bound, dist, turn, singular):
        """The sentence for a step whose answer moves a joint past its bound.

        `worst` is the index of that joint, `jump` and `bound` [rad] how far it
        would go and how far this step allows, `dist` [m] and `turn` [rad] the
        size of the step, `singular` whether the wrist is straight.

        The general sentence says it is another posture or a singularity
        nearby, which is true and leaves the operator nowhere. With the wrist
        NEARLY straight -- bent, but less than jog_wrist_near_straight_deg --
        and the joint being one of the wrist's, the cause is known and so are
        the ways out, and the sentence says them: a shorter step, or more bend.
        """
        name = self._joint_names[worst]
        bend = None if singular else self._wrist_bend()
        if bend is not None:
            middle, angle = bend
            k = self._joint_names.index(middle)
            if angle < self._jog_near_straight and abs(worst - k) <= 1:
                cur = self._current_positions()
                at = math.degrees(cur[k]) if cur is not None else math.degrees(angle)
                size = (f"{dist * 1000.0:.0f} mm" if dist * 1000.0 >= 0.5
                        else f"{math.degrees(turn):.0f} degrees")
                return (f"jog refused: the wrist is nearly straight ({middle} at "
                        f"{at:.0f} degrees) and a step of {size} would turn {name} "
                        f"{math.degrees(jump):.0f} degrees, where this step allows "
                        f"{math.degrees(bound):.0f}; try a shorter step, or move "
                        f"{middle} further from zero with a joint jog first")
        return (f"jog refused: the IK moves {name} {math.degrees(jump):.0f} degrees "
                f"and this step allows {math.degrees(bound):.0f}. That is not an "
                f"increment: it is another posture of the arm, or a singularity "
                f"nearby")

    def _wrist_bend(self):
        """(middle joint, bend [rad]) of the wrist, or None if it cannot be seen.

        The wrist is the pair of joints two apart whose axes MEET, the outer
        one passing through the TCP -- J4 and J6 on this arm, J5 between them.
        The bend is the angle between those two axes, zero when the wrist is
        straight (`_wrist_singular`). Found from the model and TF, like
        `_wrist_singular` and for the same reason: it stays true if the model
        changes. Looked for from the tip, where a wrist is.
        """
        if not self._urdf:
            return None
        tip = self._tcp_pose()
        if tip is None:
            return None
        p_tcp = np.array([tip.position.x, tip.position.y, tip.position.z])
        lines = [self._axis_in_base(name) for name in self._joint_names]

        def off_line(p, line):
            v = p - line[1]
            return float(np.linalg.norm(v - float(np.dot(v, line[0])) * line[0]))

        for i in range(len(lines) - 3, -1, -1):
            inner, outer = lines[i], lines[i + 2]
            if inner is None or outer is None:
                continue
            if off_line(p_tcp, outer) > self._jog_axis_dist:
                continue
            normal = np.cross(inner[0], outer[0])
            n = float(np.linalg.norm(normal))
            # Apart by the distance between the two lines; parallel, by how
            # far a point of one is from the other.
            apart = (abs(float(np.dot(outer[1] - inner[1], normal))) / n if n > 1e-6
                     else off_line(inner[1], outer))
            if apart > self._jog_axis_dist:
                continue
            bend = math.acos(min(1.0, abs(float(np.dot(inner[0], outer[0])))))
            return self._joint_names[i + 1], bend
        return None

    def _jog_per_axis(self, axis_asked, ang, cur_pos):
        """A turn that lies on the axis of a joint is made by turning THAT joint.

        WHY THIS EXISTS. At the rest posture J4 and J6 both turn about the
        same axis -- the classic wrist singularity, with J5 at zero -- and that
        leaves infinitely many answers with J4 + J6 constant. KDL's numerical
        IK starts from random seeds and returns ANY ONE of that family:
        measured on this arm, one degree of RX can come back as J4 = -154 and
        J6 = +155. The sum comes out, but the arm lashes its wrist 150 degrees
        at the press of an arrow. And half the time it does not even converge,
        and answers -31 without saying why.

        THE CONDITION. An axis parallel to the turn asked for is not enough: it
        has to PASS THROUGH THE TCP. If it does, turning that joint gives
        exactly the rotation asked for and leaves the tip where it was, which
        is what was asked. If it does not -- J5 has its axis 125 mm from the
        tip -- turning it would also drag the TCP, and that is not "turn about
        X", so it is left to the IK, which knows how to coordinate several
        joints.

        THE ORDER. From the tip towards the base. The last joint moves the
        least arm, and at the singularity it is the one the operator expects
        to turn. When it runs out of travel the next joint that meets the
        condition takes over -- J4 here, not J5: J5 turns about another axis --
        and between the two they give the full 360 degrees about X the arm
        really has.

        Returns the joint targets, None to leave it to the IK, or "no_room"
        when every candidate is at its limit (the reason is in _jog_why).
        """
        if not self._urdf:
            return None
        cur = self._current_positions()
        if cur is None:
            return None

        candidates = []
        for i, name in reversed(list(enumerate(self._joint_names))):
            data = self._urdf.get(name)
            if data is None or data["child"] is None:
                continue
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._base, data["child"], rclpy.time.Time(),
                    timeout=RclDuration(seconds=0.2))
            except TransformException:
                continue
            R = quat_to_matrix(tf.transform.rotation)
            axis = R @ data["axis"]
            proj = float(np.dot(axis, axis_asked))
            if abs(proj) < self._jog_axis_cos:
                continue
            # Distance from the TCP to the line of the axis. It is what tells
            # "turn about the axis" from "turn around somewhere else".
            point = np.array([tf.transform.translation.x,
                              tf.transform.translation.y,
                              tf.transform.translation.z])
            d = cur_pos - point
            if float(np.linalg.norm(d - np.dot(d, axis) * axis)) > self._jog_axis_dist:
                continue
            candidates.append((i, name, math.copysign(ang, proj), data))

        if not candidates:
            return None

        at_limit = []
        for i, name, step, data in candidates:
            target = cur[i] + step
            if data["lo"] is not None and not (data["lo"] <= target <= data["hi"]):
                at_limit.append(name)
                continue
            goal = list(cur)
            goal[i] = target
            self.get_logger().info(
                f"turn resolved by turning {name} {math.degrees(step):.2f} degrees: "
                f"its axis passes through the TCP", throttle_duration_sec=5.0)
            return goal

        self._jog_why = (
            "the turn lies on the axis of " + ", ".join(at_limit)
            + ", at the end of its travel that way")
        return "no_room"

    @staticmethod
    def _straight_wrist_no_ik(culprit):
        """The refusal of a jog the IK has no answer for, with the wrist straight."""
        return (f"jog refused: the wrist is straight ({culprit} at zero) and the IK "
                f"finds no way to this step from there; bend the wrist with a jog of "
                f"{culprit}, or go HOME, and try again")

    def _jog_straight_wrist(self, culprit, cur, new_pos, R, new_rot):
        """The target orientation of a cartesian step with the wrist straight.

        Returns (orientation, yaw), yaw [rad] being the turn let go about the
        J1 axis, zero when none was; or None, with the reason in _jog_why.

        With `culprit` at zero the joints on either side of it turn about the
        same line, and the one turn the wrist has lost is about the normal to
        that line and to the axis of `culprit` -- at rest, the vertical. The
        only answer that turn has is a quarter turn of that pair, so a rotation
        that asks for any of it is refused.

        A translation that carries the TCP around the J1 axis turns the tool
        with J1, by as much as J1 turns: keeping the whole orientation would be
        that same quarter turn. With jog_free_yaw_at_singularity the target is
        the current orientation turned about the J1 axis by the angle J1 is
        going to turn, so pitch and roll are kept, J4 and J6 stay put and J5
        only takes up the small pitch that J2 and J3 add. That angle is the
        change of the azimuth of the arm plane, which the TCP lies in: the
        azimuth of the target minus asin(offset / radius), the offset being
        how far the plane passes from the J1 axis. Off, the orientation is
        left whole and the step meets the wrist bound in `_jog_targets`.
        """
        k = self._joint_names.index(culprit)
        side = self._axis_in_base(self._joint_names[k - 1]) if k > 0 else None
        middle = self._axis_in_base(culprit)
        if side is None or middle is None:
            self._jog_why = f"no TF for the wrist ({culprit})"
            return None

        lost = np.cross(side[0], middle[0])
        n = float(np.linalg.norm(lost))
        turn = new_rot @ R.T
        w = np.array([turn[2, 1] - turn[1, 2], turn[0, 2] - turn[2, 0],
                      turn[1, 0] - turn[0, 1]])
        s = float(np.linalg.norm(w))
        # More than about 6 degrees off the plane of the two axes the wrist
        # still has: whatever is left of the rotation is a turn it cannot make.
        if n > 1e-6 and s > 1e-9 and abs(float(np.dot(w / s, lost / n))) > 0.1:
            self._jog_refused = True
            self._jog_why = (
                f"jog refused: with the wrist straight, a yaw turn takes a "
                f"quarter turn of J{k} and J{k + 2}; bend the wrist with a jog "
                f"of J{k + 1} and try again")
            return None

        if not self._jog_free_yaw or float(np.linalg.norm(new_pos - cur)) < 1e-9:
            return new_rot, 0.0
        base = self._axis_in_base(self._joint_names[0])
        shoulder = self._axis_in_base(self._joint_names[1])
        if base is None or shoulder is None:
            return new_rot, 0.0
        e1, c1 = base

        def off_j1_axis(p):
            v = p - c1
            return v - float(np.dot(v, e1)) * e1

        h0, h1 = off_j1_axis(cur), off_j1_axis(new_pos)
        r0, r1 = float(np.linalg.norm(h0)), float(np.linalg.norm(h1))
        # The offset of the arm plane, measured along the normal that has the
        # TCP in front: the shoulder axis is that normal.
        u = shoulder[0] - float(np.dot(shoulder[0], e1)) * e1
        off = 0.0
        if float(np.linalg.norm(u)) > 1e-6:
            u = u / float(np.linalg.norm(u))
            if float(np.dot(h0, np.cross(u, e1))) < 0.0:
                u = -u
            off = float(np.dot(h0, u))
        if min(r0, r1) <= abs(off) + 1e-4:
            return new_rot, 0.0      # over the J1 axis: no azimuth to follow
        b1 = h0 / r0
        b2 = np.cross(e1, b1)
        yaw = (math.atan2(float(np.dot(h1, b2)), float(np.dot(h1, b1)))
               - math.asin(off / r1) + math.asin(off / r0))
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))

        K = np.array([[0.0, -e1[2], e1[1]],
                      [e1[2], 0.0, -e1[0]],
                      [-e1[1], e1[0], 0.0]])
        about_j1 = np.eye(3) + math.sin(yaw) * K + (1.0 - math.cos(yaw)) * (K @ K)
        return about_j1 @ new_rot, yaw

    def _axis_in_base(self, name):
        """(axis, a point on it) of a joint, in the base frame; or None."""
        data = self._urdf.get(name)
        if data is None or data["child"] is None:
            return None
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base, data["child"], rclpy.time.Time(),
                timeout=RclDuration(seconds=0.2))
        except TransformException:
            return None
        axis = quat_to_matrix(tf.transform.rotation) @ data["axis"]
        point = np.array([tf.transform.translation.x,
                          tf.transform.translation.y,
                          tf.transform.translation.z])
        return axis, point

    def _ik_request(self, pose_stamped, timeout=0.5):
        seed = self._current_positions() or []
        req = GetPositionIK.Request()
        req.ik_request.group_name = self._group
        req.ik_request.avoid_collisions = True
        # Short: a jog step only has to answer yes or no, with the operator
        # holding the stick in front of the arm.
        req.ik_request.timeout = Duration(sec=int(timeout),
                                          nanosec=int((timeout % 1) * 1e9))
        req.ik_request.pose_stamped = pose_stamped
        req.ik_request.robot_state = RobotState()
        req.ik_request.robot_state.joint_state.name = list(self._joint_names)
        req.ik_request.robot_state.joint_state.position = seed
        return req

    # ------------------------------------------------------------------
    # Unreachable goals
    # ------------------------------------------------------------------
    async def _approach(self, req, pose):
        """Give up what was not asked for, just enough to get there.

        Returns (joints, notice, reason): either an answer with what had to be
        given up, or a reason why there is none.

        AN EMPTY BOX IS NOT A DEMAND. It is filled with where the arm is
        because that is what is preferred, but if holding it leaves the point
        out of reach, what the operator asked for is the point: the rest give
        way. The opposite -- refusing to move over a condition nobody wrote --
        would look from outside like the system inventing RPY constraints it
        was never given.

        It gives way in order: first the orientation, which matters least
        when nothing was said about it, then the held positions. And it always
        SAYS what it gave up and by how much, because an arm that reaches a
        place with the tool turned without a word is worse than one that does
        not reach it.

        A few alternatives are tried, from least to most deviation, not all
        of them: this runs with the operator waiting, and the first that works
        is the closest OF THOSE TRIED -- which is not the same as the closest
        that exists, and that is why it is not called that.
        """
        mask = list(req.specified)
        if len(mask) != 6:
            mask = [True, True, True, False, False, False]
        pos = np.array([pose.pose.position.x, pose.pose.position.y,
                        pose.pose.position.z])

        # ONE: does it fit at all? Geometry, without asking the IK anything.
        #
        # TOLD IN THE NUMBERS THAT WERE WRITTEN. The shoulder is a place inside
        # the model: saying "769 mm from the shoulder" makes whoever is in
        # front place a part they cannot see to understand a number they
        # cannot compare with anything. What they can use is their own point,
        # in their own work space, and how far over it is.
        if self._shoulder is not None and self._reach > 0.0:
            far = float(np.linalg.norm(pos - self._shoulder))
            if far > self._reach:
                origin = np.zeros(3)
                space = "absolute"
                if self._state is not None:
                    origin = np.array(self._state.work_origin)
                    space = self._work_space_name(self._state.active_work_space)
                typed = (pos - origin) * 1000.0
                sentence = (f"out of reach: ({typed[0]:.1f}, {typed[1]:.1f}, "
                            f"{typed[2]:.1f}) in {space} is "
                            f"{(far - self._reach) * 1000:.0f} mm beyond what the "
                            "arm can stretch")
                limit = self._axis_limit(mask, pos, origin)
                return None, None, (sentence if limit is None
                                    else sentence + "; " + limit)

        free_ori = [k for k in range(3, 6) if not mask[k]]
        free_pos = [k for k in range(3) if not mask[k]]

        # TWO: THE ORIENTATION GIVES WAY. It goes first because it matters
        # least when nothing was written about it: whoever asks for a point
        # without saying how to hold the tool is asking for the point.
        if free_ori:
            base = matrix_to_rpy(quat_to_matrix(pose.pose.orientation))
            for rpy in self._orientation_trials(base, free_ori):
                trial = PoseStamped()
                trial.header.frame_id = pose.header.frame_id
                trial.pose.position = pose.pose.position
                qx, qy, qz, qw = matrix_to_quat(rpy_to_matrix(*rpy))
                (trial.pose.orientation.x, trial.pose.orientation.y,
                 trial.pose.orientation.z, trial.pose.orientation.w) = (qx, qy, qz, qw)
                joints = await self._solve_ik(trial, timeout=0.15)
                if joints is not None:
                    # Only the ones that really moved. A trial changes one at a
                    # time, and listing the other two with the same number on
                    # both sides of the arrow is noise that hides the one that
                    # matters.
                    change = ", ".join(
                        f"{'RPY'[k - 3]} {math.degrees(base[k - 3]):.1f} -> "
                        f"{math.degrees(rpy[k - 3]):.1f}" for k in free_ori
                        if abs(rpy[k - 3] - base[k - 3]) > 2e-3)
                    return joints, ("to get there the orientation had to move, "
                                    f"which was not asked for: {change} degrees"), None

        # THREE: A HELD POSITION GIVES WAY, if the orientation was not enough.
        if free_pos:
            origin = (np.array(self._state.work_origin)
                      if self._state is not None else np.zeros(3))
            for step in (0.03, 0.06, 0.12):
                for k in free_pos:
                    for sign in (1.0, -1.0):
                        trial = PoseStamped()
                        trial.header.frame_id = pose.header.frame_id
                        trial.pose.position.x = pos[0] + (step * sign if k == 0 else 0.0)
                        trial.pose.position.y = pos[1] + (step * sign if k == 1 else 0.0)
                        trial.pose.position.z = pos[2] + (step * sign if k == 2 else 0.0)
                        trial.pose.orientation = pose.pose.orientation
                        joints = await self._solve_ik(trial, timeout=0.15)
                        if joints is not None:
                            held = (pos[k] - origin[k]) * 1000.0
                            return joints, (
                                f"to get there {'XYZ'[k]} had to move, which was "
                                f"not asked for: {held:.1f} -> "
                                f"{held + step * sign * 1000:.1f} mm"), None

        return None, None, "not reachable with the constraints given"

    @staticmethod
    def _work_space_name(index):
        return "absolute" if index == 0 else f"relative {index}"

    def _axis_limit(self, mask, pos, origin):
        """How far that axis reaches, if only ONE was asked for.

        It is the number needed to correct: not how much is over, but which
        value is fine. It comes from cutting the reach sphere with the line of
        the axis, the other two coordinates where they go, and so it only
        makes sense with one axis asked for: with two, the limit stops being a
        number and becomes a curve, and a curve does not fit in a box.
        """
        asked = [k for k in range(3) if mask[k]]
        if len(asked) != 1:
            return None
        k = asked[0]
        aside = sum((pos[j] - self._shoulder[j]) ** 2 for j in range(3) if j != k)
        if aside >= self._reach ** 2:
            # The other two are out on their own: no value of this axis fixes
            # anything, and giving one would send the operator to try in vain.
            return None
        arm = math.sqrt(self._reach ** 2 - aside)
        # On the side asked for: the sphere cuts the line in two places, and
        # the useful one is towards where the operator wanted to go.
        side = 1.0 if pos[k] >= self._shoulder[k] else -1.0
        limit = self._shoulder[k] + side * arm
        return (f"with the other two where they are, {'XYZ'[k]} reaches "
                f"{(limit - origin[k]) * 1000:.0f} mm at most")

    def _orientation_trials(self, base, free):
        """A few alternative orientations, moving only what was not asked for."""
        out = []
        for step in (0.35, 0.7, 1.2, 1.9):        # ~20, 40, 70 and 110 degrees
            for sign in (1.0, -1.0):
                for k in free:
                    rpy = list(base)
                    rpy[k - 3] = base[k - 3] + step * sign
                    out.append(rpy)
        return out

    def _frame_in_base(self, frame_id):
        """(rotation, translation) of a frame in the base frame, or (None, why).

        Goals, jogs and routine points may be written in any frame TF has: the
        base, the TCP, or a work space that mode_manager publishes (its
        machine zero, work_1 .. work_N). A work space is used only while
        /system_state says it is marked: a cleared zero stays in TF.
        """
        frame_id = frame_id or self._base
        if frame_id == self._base:
            return (np.eye(3), np.zeros(3)), ""
        if frame_id.startswith(self._work_prefix):
            try:
                n = int(frame_id[len(self._work_prefix):])
            except ValueError:
                n = 0
            st = self._state
            # work_0 is the TCP origin, and work_1.. follow it until a zero
            # is marked in them: all are always there, published by
            # mode_manager. Only a number past the last space is refused.
            count = len(st.work_space_set) if st is not None else 3
            if not 0 <= n <= count:
                return None, f"there is no work space {frame_id}"
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base, frame_id, rclpy.time.Time(),
                timeout=RclDuration(seconds=0.5))
        except TransformException as exc:
            return None, f"no TF {self._base} -> {frame_id}: {exc}"
        t = tf.transform.translation
        return (quat_to_matrix(tf.transform.rotation),
                np.array([t.x, t.y, t.z])), ""

    def _complete_pose(self, req, pose, frame=None, tip=""):
        """Fill in what the request does not ask for with the posture of NOW.

        IN THE GOAL'S FRAME, and then taken to the base. "Take X to 150" in a
        work space turned with the part means along the part's X, and what is
        left where it is, is left where it is in that frame. `frame` is
        (rotation, translation) of the goal's frame in the base; None is the
        base. On return the pose is in the base frame.

        `tip` is the link the pose places, empty for the TCP. For another --
        the flange, for a goal written in MPos -- what is left out is filled
        from that link, and the result is turned into the TCP pose that puts
        that link there: the IK solves for the TCP.

        `specified` says which components the request carries. The ones it does
        not carry are not free: they stay where they are. "Take X to 150" is a
        whole instruction, and what it says about the other five is to leave
        them alone.

        It is done here and not by the caller because the arm's reading is
        here. input_router does not know how the arm stands -- and asking TF
        there would be a second source of the same truth, out of step the day
        one of the two arrives late.

        Returns False if there is nothing to copy from.
        """
        mask = list(req.specified)
        if len(mask) != 6:
            # A caller that sends no mask asks for the three positions and
            # nothing else.
            mask = [True, True, True, False, False, False]
        rf, tf = frame if frame is not None else (np.eye(3), np.zeros(3))
        other_tip = bool(tip) and tip != self._tip
        link_tcp = None
        if other_tip:
            # The TCP seen from that link, which is fixed while the tool is.
            try:
                lt = self._tf_buffer.lookup_transform(
                    tip, self._tip, rclpy.time.Time(),
                    timeout=RclDuration(seconds=0.5))
            except TransformException:
                return False
            t = lt.transform.translation
            link_tcp = (quat_to_matrix(lt.transform.rotation), np.array([t.x, t.y, t.z]))

        if not all(mask):
            cur = self._link_pose(tip) if other_tip else self._tcp_pose()
            if cur is None:
                return False
            # Where the TCP is, seen from the goal's frame.
            cur_p = rf.T @ (np.array([cur.position.x, cur.position.y,
                                      cur.position.z]) - tf)
            cur_r = rf.T @ quat_to_matrix(cur.orientation)

            if not mask[0]:
                pose.pose.position.x = float(cur_p[0])
            if not mask[1]:
                pose.pose.position.y = float(cur_p[1])
            if not mask[2]:
                pose.pose.position.z = float(cur_p[2])

            if not all(mask[3:]):
                # The angles have to come out of the quaternion to change just
                # one. If none was asked for this ends up copying the whole
                # orientation.
                asked = matrix_to_rpy(quat_to_matrix(pose.pose.orientation))
                now = matrix_to_rpy(cur_r)
                rpy = [asked[k] if mask[3 + k] else now[k] for k in range(3)]
                qx, qy, qz, qw = matrix_to_quat(rpy_to_matrix(*rpy))
                pose.pose.orientation.x = qx
                pose.pose.orientation.y = qy
                pose.pose.orientation.z = qz
                pose.pose.orientation.w = qw

        # And into the base, which is what the IK and the rest of the node
        # work in.
        p = tf + rf @ np.array([pose.pose.position.x, pose.pose.position.y,
                                pose.pose.position.z])
        r = rf @ quat_to_matrix(pose.pose.orientation)
        if link_tcp is not None:
            # From that link's pose to the TCP's.
            p = p + r @ link_tcp[1]
            r = r @ link_tcp[0]
        qx, qy, qz, qw = matrix_to_quat(r)
        pose.header.frame_id = self._base
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
            float(v) for v in p)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return True

    # ------------------------------------------------------------------
    # The model and the TCP
    # ------------------------------------------------------------------
    def _on_urdf(self, msg):
        """The axis, the child link and the limits of each revolute joint.

        The axis is expressed in the joint frame, which is the CHILD link's,
        and turning about its own axis does not move it: so the axis in base
        is the child's rotation applied to the URDF axis, nothing more.
        """
        try:
            root = ElementTree.fromstring(msg.data)
        except ElementTree.ParseError as e:
            self.get_logger().warning(f"could not parse the URDF: {e}")
            return
        joints = {}
        for j in root.findall("joint"):
            name = j.get("name")
            if name is None or j.get("type") not in ("revolute", "continuous"):
                continue
            axis, child, lim = j.find("axis"), j.find("child"), j.find("limit")
            if axis is None or child is None or axis.get("xyz") is None:
                continue
            v = np.array([float(x) for x in axis.get("xyz").split()])
            n = float(np.linalg.norm(v))
            if n < 1e-9:
                continue
            data = {"axis": v / n, "child": child.get("link"),
                    "lo": None, "hi": None}
            if lim is not None and lim.get("lower") and lim.get("upper"):
                data["lo"] = float(lim.get("lower"))
                data["hi"] = float(lim.get("upper"))
            joints[name] = data
        # THE REACH, adding up the links of the chain. It separates two
        # failures that look alike: a point that does not fit in the arm --
        # nothing to be done about that -- and one that fits but not in the
        # posture asked for. It comes from the model and not from a number
        # typed by hand, which would age badly.
        #
        # It takes the shoulder to be the SECOND joint, which is what it is on
        # an arm of this shape: the first turns about the vertical and brings
        # the tip neither closer nor further.
        origin = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [0.0, 0.0, 0.0]
            if o is not None and o.get("xyz"):
                xyz = [float(x) for x in o.get("xyz").split()]
            origin[j.find("child").get("link")] = (
                j.find("parent").get("link"), np.array(xyz))

        def place(link):
            if link not in origin:
                return np.zeros(3)
            parent, xyz = origin[link]
            return place(parent) + xyz

        chain = [place(data["child"]) for data in joints.values()]
        if len(chain) > 2:
            self._shoulder = chain[1]
            self._reach = float(sum(
                np.linalg.norm(chain[k + 1] - chain[k])
                for k in range(1, len(chain) - 1)))
            self.get_logger().info(
                f"model reach: {self._reach * 1000:.0f} mm from the shoulder")

        if joints:
            self._urdf = joints
            self.get_logger().info(
                f"URDF read: {len(joints)} joints with axis and limits")

    def _link_pose(self, link):
        """Current pose of any link in the base frame, read from TF."""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base, link, rclpy.time.Time(),
                timeout=RclDuration(seconds=0.5))
        except TransformException:
            return None
        pose = Pose()
        pose.position.x = tf.transform.translation.x
        pose.position.y = tf.transform.translation.y
        pose.position.z = tf.transform.translation.z
        pose.orientation = tf.transform.rotation
        return pose

    def _tcp_pose(self):
        """Current TCP pose in the base frame, read from TF."""
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base, self._tip, rclpy.time.Time(),
                timeout=RclDuration(seconds=0.5))
        except TransformException as exc:
            self.get_logger().warning(f"no TF {self._base} -> {self._tip}: {exc}",
                                      throttle_duration_sec=5.0)
            return None
        pose = Pose()
        pose.position.x = tf.transform.translation.x
        pose.position.y = tf.transform.translation.y
        pose.position.z = tf.transform.translation.z
        pose.orientation = tf.transform.rotation
        return pose

    # ------------------------------------------------------------------
    # Housekeeping
    # ------------------------------------------------------------------
    def _publish_activity(self):
        """Say what the arm is doing. Also on a timer, so that mode_manager
        starting late is not left reporting whatever it last heard."""
        # The heartbeat is also the clock of the server waits: if the goal in
        # progress is waiting on a dead server, it is given up here and its
        # coroutine ends as ENDED_FAILED and releases the arm.
        self._watch_wait()
        if self._state is None:
            self._hb.degraded("no /system_state: nobody is authorising")
        elif self._activity != ExecutionState.ACTIVITY_NONE:
            self._hb.busy(self._activity_detail or "moving")
        else:
            self._hb.ok()

        msg = ExecutionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.activity = self._activity
        msg.detail = self._activity_detail
        msg.last_end = self._last_end
        msg.model = self._model
        msg.model_detail = self._model_detail
        msg.model_tcp = list(self._model_tcp)
        self._exec_pub.publish(msg)

    # ------------------------------------------------------------------
    # The planner's TCP against the tool's
    # ------------------------------------------------------------------
    def _check_model(self):
        """Ask move_group where its tcp is from the flange, and compare with TF.

        At 1 Hz, never waiting: the question goes out on one tick and its
        answer is read on a later one. move_group's tcp link was built when it
        started, with the tool fitted then (barc_utils.fitted); TF has the
        tool fitted now (tool_manager).

        Both links are asked in the BASE frame, for one same posture, and the
        TCP is what separates them. Not asked in the flange's frame: MoveIt
        turns the answer into another frame with the arm's CURRENT posture,
        not the one asked about, and an arm that has jogged a millimetre
        would read a TCP a millimetre off.

        And the tool's 3D model, which two tools with the same TCP need not
        share: move_group carries the fingerprint of the one it was started
        with as a parameter, and the fitted tool's is in the file tool_manager
        writes (barc_utils.fitted). Different: STALE as well.

        What comes out is ExecutionState.model: link_manager relaunches
        move_group on STALE and mode_manager holds TOOL_CHANGE until OK.
        """
        fut = self._model_future
        if fut is not None:
            fk, par = fut
            if fk.done() and par.done():
                self._model_future = None
                self._judge_model(fk.result(), par.result())
            elif time.monotonic() - self._model_asked_at > MODEL_ANSWER_TIMEOUT:
                self._model_future = None
                self._set_model(ExecutionState.MODEL_UNKNOWN,
                                "move_group is not answering /compute_fk")
            return
        if not self._fk_client.service_is_ready():
            self._set_model(ExecutionState.MODEL_UNKNOWN, "no /compute_fk: move_group is not up")
            return
        if not self._param_client.service_is_ready():
            self._set_model(ExecutionState.MODEL_UNKNOWN,
                            "move_group's parameters cannot be read yet")
            return
        req = GetPositionFK.Request()
        req.header.frame_id = self._base
        req.fk_link_names = [self._flange, self._tip]
        req.robot_state.joint_state.name = list(self._joint_names)
        req.robot_state.joint_state.position = [0.0] * len(self._joint_names)
        preq = GetParameters.Request()
        preq.names = [MODEL_PARAM]
        self._model_asked_at = time.monotonic()
        self._model_future = (self._fk_client.call_async(req),
                              self._param_client.call_async(preq))

    @staticmethod
    def _planner_model_id(par):
        """The model move_group was started with; empty for none (or a
        move_group started before tools had models, which has no parameter)."""
        if par is None or not par.values:
            return ""
        v = par.values[0]
        return v.string_value if v.type == ParameterType.PARAMETER_STRING else ""

    def _judge_model(self, res, par=None):
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS \
                or len(res.pose_stamped) != 2:
            # Not a verdict: a move_group that has just started answers with
            # an error until its model is loaded. One that has no tcp link at
            # all never gets past this, and a TOOL_CHANGE waiting on it ends
            # in mode_manager's timeout alarm, with this detail.
            code = res.error_code.val if res is not None else "none"
            self._set_model(ExecutionState.MODEL_UNKNOWN,
                            f"move_group answers /compute_fk for {self._tip} with "
                            f"error {code}")
            return
        try:
            tf = self._tf_buffer.lookup_transform(self._flange, self._tip, rclpy.time.Time())
        except TransformException:
            # The tool's TCP is not known yet (tool_manager not up): nothing
            # to compare with, and nothing to relaunch for.
            self._set_model(ExecutionState.MODEL_UNKNOWN,
                            f"no TF {self._flange} -> {self._tip}: is tool_manager up?")
            return
        flange, tip = res.pose_stamped[0].pose, res.pose_stamped[1].pose
        r_f = quat_to_matrix(flange.orientation)
        d = np.array([tip.position.x - flange.position.x,
                      tip.position.y - flange.position.y,
                      tip.position.z - flange.position.z])
        p = r_f.T @ d                                   # the planner's TCP
        r_planner = r_f.T @ quat_to_matrix(tip.orientation)
        t = tf.transform.translation
        tool = np.array([t.x, t.y, t.z])                # the tool's
        r_tool = quat_to_matrix(tf.transform.rotation)
        cos = (float(np.trace(r_planner.T @ r_tool)) - 1.0) / 2.0
        angle = math.acos(max(-1.0, min(1.0, cos)))
        self._model_tcp = [float(v) for v in p] + [float(v) for v in matrix_to_rpy(r_planner)]
        if np.linalg.norm(p - tool) <= MODEL_POS_TOL and angle <= MODEL_ANGLE_TOL:
            planner = self._planner_model_id(par)
            fitted = (read_fitted() or {}).get("model", "")
            if planner == fitted:
                self._set_model(ExecutionState.MODEL_OK, "")
                return
            self._set_model(ExecutionState.MODEL_STALE,
                            f"the planner has the 3D model '{planner or 'none'}' and the "
                            f"tool '{fitted or 'none'}'")
            return
        mm = lambda v: ", ".join(f"{x * 1000.0:.1f}" for x in v)  # noqa: E731
        self._set_model(ExecutionState.MODEL_STALE,
                        f"the planner's TCP is ({mm(p)}) mm from the flange and "
                        f"the tool's ({mm(tool)}) mm"
                        + (f", turned {math.degrees(angle):.1f} degrees apart"
                           if angle > MODEL_ANGLE_TOL else ""))

    def _set_model(self, model, detail):
        if model == ExecutionState.MODEL_UNKNOWN:
            self._model_tcp = []
        if model == self._model and detail == self._model_detail:
            return
        was = self._model
        self._model, self._model_detail = model, detail
        if model == ExecutionState.MODEL_STALE and was != model:
            self._log(EventLog.LEVEL_WARN, f"the planner has another tool: {detail}")
        elif model == ExecutionState.MODEL_OK and was == ExecutionState.MODEL_STALE:
            self._log(EventLog.LEVEL_INFO, "the planner has the fitted tool's TCP")
        self._publish_activity()


def main(args=None):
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
