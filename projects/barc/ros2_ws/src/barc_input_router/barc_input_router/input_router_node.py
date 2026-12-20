# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The door every operator command comes through.

One place where a request becomes a system action, whoever is asking. A GUI, a
gamepad, a touch panel, a script: all of them ask here, and nothing downstream
learns which it was.

WHY ONE DOOR
  Two interfaces that could each move the arm are two hands on it, and the
  arbitration between them has to live somewhere. Here it can be decided; spread
  across the peripherals it cannot.

  It is also what keeps the input layer replaceable. This node knows how to ask
  mode_manager, motion_controller, routine_manager, tool_manager and link_manager
  for things; no peripheral does. Adding one is writing something that calls
  `~/ui_action`.

  The vocabulary is the specification. What is not an `_act_*` method is
  something a peripheral cannot do, and would have to reach around this node
  to do, which is the one thing that must not happen. When something is
  missing, the fix is a new action here, not a client somewhere else.

WHAT IT OWNS
  The action vocabulary; the arbitration of jog between peripherals (last
  active source wins); the counter that numbers the points the pendant
  teaches; the size of one discrete jog press.

WHAT IT READS
  /system_state (latched), to know what is allowed before asking.
  /link_state (latched), to know whether there is a port and an arm behind
  it before sending anything that moves.
  /joint_states and /robot_description, to check a joint target against the
  URDF limits before sending it.
  One jog topic per peripheral, listed in `jog_sources`.

WHAT IT SERVES
  ~/ui_action (TriggerAction): the door.

WHAT IT PUBLISHES
  /jog_step, the one channel motion_controller jogs from.
  /ui/event_log and /node_heartbeat.

COMMANDS THROUGH THE DOOR, DATA THROUGH TOPICS
  Only commands come through here. Reading cannot put two hands on the arm, and
  proxying every read would make this a bottleneck coupled to every data shape
  in the system, so an interface subscribes to /system_state, /routine_catalogue,
  /tool_state, /playback_state and /ui/event_log directly, and stays current
  instead of polling and being a little behind.

WHAT IT ANSWERS AND WHAT IT CANNOT
  A motion request is answered with a refusal, and its reason, when what this
  node already holds says it cannot go: the mode does not allow that kind of
  motion (the allow_* flags of /system_state, which mode_manager derives), or
  there is no port open, or no arm answering behind it. That much needs
  nobody else, so a caller is not told "requested" for an order that is
  going nowhere. What only motion_controller knows -- whether the IK has an
  answer, whether a joint would go past what a step allows -- is settled
  after the answer, and motion_controller writes each of those refusals to
  /ui/event_log itself. Waiting for its verdict here would couple the two
  nodes and put a round trip inside every press.

WHAT IT DOES NOT DO
  It never moves the arm and never decides whether a request is allowed. It
  reads /system_state like everyone else and asks; motion_controller executes,
  mode_manager authorises. The reasons it gives for a refusal explain the
  flags, they are not a second policy: the flags alone decide.

  It knows nothing about any particular device. Axis indices, button layouts,
  arming and profiles belong to the peripheral: gamepad_driver is one, and this
  node grants it no privilege a GUI lacks.
"""

import re
import threading
import time
from xml.etree import ElementTree

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_utils.qos import LATCHED
from barc_utils.rotations import rpy_to_quat
from barc_interfaces.action import ExecuteRoutine, MoveToPosition
from barc_interfaces.msg import (EventLog, JogStep, LinkState, RoutineStep, SystemState,
                                 TeachState)
from barc_interfaces.srv import (EditRoutine, EditTool, ListRoutines, SaveWaypoint,
                                SetControlMode, SetDriver, SetLibraryPath, ZeroJoint,
                                SetWorkSpace, SetZero,
                                SetMode, SetPlayback, SetPort, SetReferenceFrame,
                                SetTool, TeachCommand, ToolCommand, TriggerAction)


# One degree in radians. The operator speaks degrees and the actions speak
# radians; the conversion happens on this side of the door, once.
DEG = 0.017453292519943295

# The word `connect` and `rescan` take, and the port it names. A table and not
# a chain of ifs: the door turns a word into a number and knows nothing else
# about ports. What each one needs -- a world, a serial device, an arm on the
# network -- is link_manager's business, one module per port there.
PORT_BY_WORD = {"sim": LinkState.SIM, "usb": LinkState.USB, "wifi": LinkState.WIFI}

# The clients whose server writes its own refusals to /ui/event_log.
# link_manager logs every refusal of connect, disconnect and rescan itself,
# because it also refuses what nobody asked through this door (initial_port at
# birth); logging them here as well would make every refusal two lines. The
# answer still goes back to whoever asked, and a call that got no answer at all
# is still logged here: that one the server cannot write.
# tool_manager does the same for the tool: it logs the outcome of every
# action it runs and every request it refuses.
SELF_LOGGING_CLIENTS = frozenset({"link_set_port", "link_disconnect",
                                  "link_rescan", "link_reset_world", "tool", "set_tool",
                                  "tool_edit", "zero_joint", "control_mode"})

# Why a motion is refused while its allow_* flag is down, by mode. Only the
# words: which modes refuse is mode_manager's, read from the flags, and a mode
# missing here still refuses, with the generic sentence.
# After ~/enable answers, how long the door waits for /system_state to say the
# drives are on before it sends the first HOME, and how often it looks [s].
ENABLE_STATE_WAIT = 3.0
ENABLE_STATE_POLL = 0.1

REFUSED_IN_MODE = {
    SystemState.MODE_ESTOP: "the stop is latched: rearm first",
    SystemState.MODE_ARRIVED: "the arm has just arrived: wait until it is IDLE again",
    SystemState.MODE_UNREACHABLE: ("the last goal could not be reached: wait until "
                                   "it is IDLE again"),
    SystemState.MODE_JOG: "the arm is busy jogging",
    SystemState.MODE_MOVE: "the arm is busy with a goal",
    SystemState.MODE_AUTO: "the arm is busy with a routine",
    SystemState.MODE_NO_PORT: "no port is open: choose one and open it first",
    SystemState.MODE_DISCONNECTED: "the arm is not connected",
    SystemState.MODE_TOOL_CHANGE: ("the tool is being changed: wait until the "
                                   "planner has the new one"),
    SystemState.MODE_DISABLED: "the arm is disabled: enable it first",
}

# Why a motion is refused when the port is chosen and the arm is not there, by
# phase of /link_state. The way out differs, so the sentence does too.
REFUSED_IN_PHASE = {
    LinkState.PHASE_CONNECTING: "the arm is not connected yet: wait for CONNECTED",
    LinkState.PHASE_LINK_LOST: ("the link to the arm is lost: wait for it to come "
                                "back, or close the port"),
    LinkState.PHASE_FAILED: ("the connection gave up: close the port and open "
                             "it again"),
}


def _joint_number(text):
    """'j3' or '3' -> 3; None unless 1..6."""
    text = text[1:] if text.startswith("j") else text
    try:
        n = int(text)
    except ValueError:
        return None
    return n if 1 <= n <= 6 else None


def _closed_mask(text):
    """'closed:j1,j2,j5' -> 0b010011; 'closed:all' -> 63; 'closed:none' -> 0.

    The joints named run closed loop and the rest open loop: the whole mask,
    never a change of one joint, so the order says everything the board will
    keep. None for anything else (a joint out of 1..6, an empty list).
    """
    word, sep, joints = text.strip().lower().partition(":")
    if word != "closed" or not sep:
        return None
    joints = joints.strip()
    if joints == "all":
        return 0b111111
    if joints == "none":
        return 0
    mask = 0
    for item in joints.split(","):
        n = _joint_number(item.strip())
        if n is None:
            return None
        mask |= 1 << (n - 1)
    return mask


class InputRouter(Node):

    def __init__(self):
        super().__init__("input_router")

        # Every channel a peripheral may send jog increments on. One topic per
        # peripheral, because arbitration is "last active source wins" and that
        # is not decidable if two of them arrive on the same channel. Adding a
        # peripheral is adding a name here.
        self.declare_parameter("jog_sources", ["~/ui_jog", "/gamepad_driver/jog"])
        # How long the source that jogged last keeps the arm to itself.
        self.declare_parameter("owner_hold", 0.5)
        # The routine the PENDANT teaches into. It has no keyboard, so it
        # cannot name one; the GUI passes a name through TriggerAction.
        self.declare_parameter("teach_routine", "taught")
        # A posture the arm can always be sent to, well clear of every limit.
        # Not a taught point: a taught point belongs to a routine and can be
        # deleted, while this has to exist on a machine that has never been
        # taught anything. It is a property of the arm, so it is a parameter.
        # The joint zeros with THE FOREARM 8 DEGREES DOWN AND THE WRIST BENT
        # 8 BACK UP: joint_3 at -8, joint_5 at +8. Both turn about -y, so
        # the two cancel and THE TOOL STAYS LEVEL (orientation 0 0 0), which
        # is what programs are easiest to write against, while the wrist is
        # bent. With every joint at zero joint_4 and joint_6 are on one axis,
        # a wrist singularity: the IK of a pose solved from there can come
        # out with the wrist turned half a turn, and the jog stops. The
        # singularity depends on joint_5 alone. motion_controller counts the
        # wrist as straight under jog_axis_tol_deg (2); just past it a
        # sideways (Y) jog step makes joint_4 turn far more than the step
        # allows. Measured with the tool level, sweeping the TCP's height in
        # 5 mm steps: a 15 mm Y step is refused up to 25 mm from the TCP
        # origin's Z (joint_5 6.7) and goes through from 30 mm (7.7). The
        # bend is 8, which puts the TCP 30 mm under the TCP origin.
        #
        # ONLY THE POSTURE. The origins of the coordinate systems (the machine
        # zero, the TCP origin) stay where they are, defined with every joint
        # at zero, so at HOME MPos and the TCP origin read a few mm, not 0.
        self.declare_parameter("home_position",
                               [0.0, 0.0, -0.13962634, 0.0, 0.13962634, 0.0])
        # THE REST POSTURE [rad], where DISABLE takes the arm before its
        # drives go off (the user's, 2026-11-27): joint_1 at 0, joint_2 at its
        # upper limit so the arm leans back onto its own shoulder, joint_3 at
        # its lower limit (the elbow down), the wrist at 0 and the tool
        # hanging plumb, looking down: the drives off, the wrist falls little
        # and the links rest on each other. J2, J3 and J5 turn the same way,
        # so the tool's pitch is their sum: plumb is J5 = -90 - (J2 + J3) =
        # -67 degrees (it hangs at about -63 with the friction). 0.1 degree
        # inside the limits (+21.9 and -44.9): on them the joint goal is
        # refused. Until the final geometry (2026-12-08, when J2's positive
        # way was also flipped to match J3 and J5) they were -34.9, -28.9
        # and J5 -95. The power-on cycle is then disable -> rest here ->
        # enable -> HOME.
        self.declare_parameter("rest_position",
                               [0.0, 0.38223, -0.78365, 0.0, -1.16937, 0.0])
        # How far ONE discrete press moves, linear in mm and angular in
        # degrees. The stick is a speed control and measures nothing; a button
        # is a distance, and an operator who asks for a millimetre means a
        # millimetre. Both exist because they are different gestures, not
        # because one is better.
        self.declare_parameter("jog_step_mm", 1.0)
        self.declare_parameter("jog_step_deg", 1.0)
        # Beyond this a discrete jog is warned about rather than refused: it
        # still goes the unplanned way, straight in JOINT space, so the tool
        # does not travel the straight line the operator is picturing.
        self.declare_parameter("jog_step_warn_mm", 20.0)
        # The frame work-space origins are expressed in, so a home to a
        # work-space zero is sent in it. Not taken from the state:
        # `active_frame` says which frame is selected now, not which one is
        # the machine's base, and the two are the same string only by chance.
        self.declare_parameter("base_frame", "base_link")
        # The flange (FCP): what a goal written in MPos places.
        self.declare_parameter("flange_frame", "end_efector")

        g = self.get_parameter
        self._sources = list(g("jog_sources").value)
        self._hold_for = g("owner_hold").value
        self._teach_routine = g("teach_routine").value
        self._home = list(g("home_position").value)
        self._rest = list(g("rest_position").value)
        self._step_mm = g("jog_step_mm").value
        self._step_deg = g("jog_step_deg").value
        self._step_warn = g("jog_step_warn_mm").value
        self._base_frame = g("base_frame").value
        self._flange_frame = g("flange_frame").value

        self._joints = None
        # Empty until the URDF arrives. Without limits none is invented: the
        # request goes down and the node below decides, which is a worse
        # message but not a lie about how far the machine reaches.
        self._limits = {}
        # Points taught from the pendant are numbered. The counter is seeded
        # from the routine on entering TEACH, so a second session continues the
        # routine instead of overwriting p1 onwards.
        self._point_n = 0
        self._seed_token = 0

        self._state = None
        # None until link_manager has published: no /link_state is no port,
        # which is how mode_manager reads it too.
        self._link = None
        self._holder = ""
        self._held_at = 0.0

        cb = ReentrantCallbackGroup()
        self._hb = Heartbeat(self, callback_group=cb)

        self._jog_pub = self.create_publisher(JogStep, "/jog_step", 10)
        self._log = EventLogger(self).log

        # DATA through topics, commands through one door. Reading cannot put
        # two hands on the arm, so subscribing to what is needed to VALIDATE a
        # request before sending it keeps the rule; sending by another way is
        # what would break it.
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10,
                                 callback_group=cb)
        # The URDF, for the limits of each joint. Read from the SAME source the
        # planner uses: limits copied by hand into a parameter go stale the day
        # somebody touches the model, and the symptom would be a move accepted
        # here and refused below.
        self.create_subscription(String, "/robot_description", self._on_urdf,
                                 LATCHED, callback_group=cb)
        # Latched like its publisher, mode_manager: a state is what a reader
        # that starts later needs first.
        self.create_subscription(SystemState, "/system_state", self._on_state, LATCHED,
                                 callback_group=cb)
        # The teaching session, from routine_manager: only read here to know
        # which point the cursor is on (teach_goto).
        self._teach = None
        self.create_subscription(TeachState, "/teach_state",
                                 lambda m: setattr(self, "_teach", m), LATCHED,
                                 callback_group=cb)
        # Latched like its publisher, link_manager, for the same reason; a
        # subscription with another QoS would silently receive nothing.
        self.create_subscription(LinkState, "/link_state", self._on_link, LATCHED,
                                 callback_group=cb)
        for topic in self._sources:
            self.create_subscription(
                JogStep, topic,
                lambda msg, src=topic: self._on_peripheral_jog(msg, src), 10,
                callback_group=cb)

        self.create_service(TriggerAction, "~/ui_action", self._srv_action,
                            callback_group=cb)

        # Relative, like the action clients below and for the same reason: a name
        # without a leading slash resolves against this node's NAMESPACE, not its
        # name, so in the default one these are still /mode_manager/estop and the
        # rest -- `ros2 service list` says so -- and inside a namespace they travel
        # with the servers that answer them. Absolute, the servers would follow the
        # namespace and these would stay pointing at the root: nothing raises, and
        # the symptom is a door that quietly stops opening.
        self._cli = {
            "estop": self.create_client(Trigger, "mode_manager/estop", callback_group=cb),
            "rearm": self.create_client(Trigger, "mode_manager/rearm", callback_group=cb),
            "enable": self.create_client(Trigger, "mode_manager/enable", callback_group=cb),
            "disable": self.create_client(Trigger, "mode_manager/disable", callback_group=cb),
            "set_driver": self.create_client(SetDriver, "mode_manager/set_driver",
                                             callback_group=cb),
            "zero_joint": self.create_client(ZeroJoint, "arm_control/zero_joint",
                                             callback_group=cb),
            "control_mode": self.create_client(SetControlMode,
                                               "arm_control/set_control_mode",
                                               callback_group=cb),
            "homed": self.create_client(Trigger, "mode_manager/homed", callback_group=cb),
            "clear_alarm": self.create_client(Trigger, "mode_manager/clear_alarm",
                                              callback_group=cb),
            "set_work_space": self.create_client(
                SetWorkSpace, "mode_manager/set_work_space",
                callback_group=cb),
            "set_zero": self.create_client(SetZero, "mode_manager/set_zero",
                                           callback_group=cb),
            "clear_zero": self.create_client(Trigger, "mode_manager/clear_zero",
                                             callback_group=cb),
            "set_mode": self.create_client(SetMode, "mode_manager/set_mode",
                                           callback_group=cb),
            "set_frame": self.create_client(SetReferenceFrame,
                                            "mode_manager/set_reference_frame",
                                            callback_group=cb),
            "playback": self.create_client(SetPlayback, "motion_controller/set_playback",
                                           callback_group=cb),
            "save": self.create_client(SaveWaypoint, "routine_manager/save_waypoint",
                                       callback_group=cb),
            "list": self.create_client(ListRoutines, "routine_manager/list_routines",
                                       callback_group=cb),
            "edit": self.create_client(EditRoutine, "routine_manager/edit_routine",
                                       callback_group=cb),
            "library": self.create_client(SetLibraryPath,
                                          "routine_manager/set_library_path",
                                          callback_group=cb),
            "tool": self.create_client(ToolCommand, "tool_manager/command",
                                       callback_group=cb),
            "teach": self.create_client(TeachCommand, "routine_manager/teach",
                                        callback_group=cb),
            "set_tool": self.create_client(SetTool, "tool_manager/set_tool",
                                           callback_group=cb),
            "tool_edit": self.create_client(EditTool, "tool_manager/edit_tool",
                                            callback_group=cb),
            "sim_button": self.create_client(
                SetBool, "system_watchdog/simulate_estop_button",
                callback_group=cb),
            # The port. Open and close are two services, not a toggle, for
            # the reason estop and rearm are: a retried call must never close
            # a port it meant to open. ~/rescan has SetPort's shape with the
            # option left empty.
            "link_set_port": self.create_client(SetPort, "link_manager/set_port",
                                                callback_group=cb),
            "link_disconnect": self.create_client(Trigger, "link_manager/disconnect",
                                                  callback_group=cb),
            "link_rescan": self.create_client(SetPort, "link_manager/rescan",
                                              callback_group=cb),
            "link_reset_world": self.create_client(Trigger, "link_manager/reset_world",
                                                   callback_group=cb),
        }

        # Actions, not services: starting a routine or a goal is work with a
        # duration, and a service would have to either block for all of it or
        # answer before anything is known.
        #
        # No leading slash on purpose. motion_controller creates both servers
        # with relative names, so a relative name here resolves against the same
        # namespace and the two sides travel together the day the simulator is
        # launched inside one to hold two arms. Absolute, the servers would move
        # under the namespace and these clients would stay pointing at the root:
        # nothing raises, and the symptom is actions that never answer. In the
        # default namespace this is still /execute_routine and /move_to_position,
        # which `ros2 action list` confirms.
        self._routine_cli = ActionClient(self, ExecuteRoutine, "execute_routine",
                                       callback_group=cb)
        self._goal_cli = ActionClient(self, MoveToPosition, "move_to_position",
                                      callback_group=cb)

        self._log(EventLog.LEVEL_INFO,
                  f"input_router ready; listening for jog on {', '.join(self._sources)}")

    # ------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------
    def _on_state(self, msg: SystemState):
        self._state = msg

    def _on_link(self, msg: LinkState):
        self._link = msg

    def _on_joints(self, msg: JointState):
        self._joints = msg

    def _on_urdf(self, msg: String):
        """The limits of each joint, taken from the URDF the system publishes.

        Kept in radians, which is how they arrive and how they travel; turning
        them into degrees is the business of whoever shows them.
        """
        try:
            root = ElementTree.fromstring(msg.data)
        except ElementTree.ParseError as e:
            self.get_logger().warning(f"could not parse the URDF: {e}")
            return
        limits = {}
        for joint in root.findall("joint"):
            lim = joint.find("limit")
            name = joint.get("name")
            if lim is None or name is None:
                continue
            lo, hi = lim.get("lower"), lim.get("upper")
            if lo is None or hi is None:
                continue
            limits[name] = (float(lo), float(hi))
        if limits:
            self._limits = limits
            self.get_logger().info(f"limits of {len(limits)} joints read from the URDF")

    def _on_peripheral_jog(self, msg: JogStep, source: str):
        """A peripheral asking for an increment.

        Every one of them comes through here rather than straight to /jog_step,
        so the arbitration between them has one place to live. A peripheral
        publishing jog steps directly would be a second hand on the same arm
        with nothing deciding between them -- which is the whole reason this
        node exists.

        The source is the TOPIC it arrived on, which is why each peripheral gets
        its own: last-active-source-wins needs to be able to tell them apart,
        and a shared channel makes that undecidable.
        """
        if not self._claim(source):
            return
        # Dropped without a word: the stick emits continuously, and the
        # screen already shows why nothing moves.
        if self._motion_refused("jog") is not None:
            return
        # THE WORK SPACE'S AXES, as for a jog asked from the screen. A pad
        # writes the frame it knows, the active one (base_link or tcp), and
        # knows nothing of work spaces: a step in base_link with a work zero
        # marked on a tilted surface would move along the base and not along
        # the part. Rewritten here, in the one place every jog goes through,
        # so the screen, the terminal and any pad move the same way.
        if (msg.space == JogStep.SPACE_CARTESIAN and self._state is not None
                and msg.header.frame_id in ("", self._base_frame)):
            msg.header.frame_id = self._jog_frame(self._state)
        self._jog_pub.publish(msg)

    # ------------------------------------------------------------------
    # Who holds the arm
    # ------------------------------------------------------------------
    def _claim(self, source: str):
        """Last active source wins, and holds the arm briefly after it stops.

        Applied to JOG ONLY. Actions are never arbitrated: a stop pressed on a
        pad while somebody is jogging from a screen has to work, and deciding
        who "owns" the arm is not a question an emergency stop should be asking.
        """
        now = time.monotonic()
        if self._holder and self._holder != source and now - self._held_at < self._hold_for:
            return False
        self._holder, self._held_at = source, now
        return True

    # ------------------------------------------------------------------
    # The door
    # ------------------------------------------------------------------
    def _srv_action(self, req, res):
        """Run an action for whoever called ~/ui_action.

        `success` means the request passed every check this node can make on
        its own -- the mode allows it, there is a port and an arm behind it
        (_motion_refused) -- and was DISPATCHED, not that it worked. The
        calls behind it are not awaited -- see _call -- so this cannot promise
        an outcome without blocking, and blocking here would put the GUI on the
        same thread that has to keep up with the pad. What actually happened
        arrives on /ui/event_log and /system_state, which is where the GUI is
        watching anyway.

        A refusal given here goes back in `message` to whoever asked, and it is
        the caller that writes it in the operator's log (barc_gui in its pane,
        gamepad_driver on /ui/event_log). Writing it here as well would put
        every refusal on the screen twice.
        """
        ok, why = self._run(req.action, "gui", req.argument)
        res.success = ok
        res.message = why or "requested"
        return res

    def _run(self, action: str, source: str, argument: str = ""):
        """Run one named action. Returns (ok, message).

        Dispatch is by method name so that adding an action is adding a method:
        the vocabulary and the code cannot drift apart, and an unknown action
        fails by name instead of doing nothing at all.
        """
        fn = getattr(self, f"_act_{action}", None)
        if fn is None:
            return False, f"unknown action '{action}'"
        return fn(source, argument)

    def _motion_refused(self, kind: str):
        """Why a motion of this kind cannot start now, or None if it can.

        `kind` is "jog", "goal" or "routine", the three allow_* flags of
        /system_state. Only what this node already holds is looked at, so the
        answer costs nothing and waits for nobody:

          port    no /link_state yet, or no port chosen: nothing to move.
          link    a port chosen and the arm not answering through it.
          flag    the allow_* flag mode_manager publishes for this kind. It is
                  the whole policy; the mode only picks the words.

        The port and the link are looked at before the flag, although the flag
        already says no without them, for the sake of the reason: "the arm is
        not connected" is what to act on, not the mode that follows from it.
        And /link_state can arrive before the /system_state derived from it,
        so an order sent in that instant is refused rather than let through
        on a flag that is about to fall.
        """
        st = self._state
        if st is None:
            return "no system state yet"
        link = self._link
        if link is None or link.port == LinkState.PORT_NONE:
            return REFUSED_IN_MODE[SystemState.MODE_NO_PORT]
        if link.phase != LinkState.PHASE_CONNECTED:
            return REFUSED_IN_PHASE.get(link.phase,
                                        REFUSED_IN_MODE[SystemState.MODE_DISCONNECTED])
        if getattr(st, f"allow_{kind}"):
            return None
        if st.mode == SystemState.MODE_ALARM:
            return f"alarm active: {st.alarm_detail or 'fault'}"
        if st.mode == SystemState.MODE_TEACH and kind == "routine":
            return "routines do not run in TEACH: leave TEACH first"
        if st.drives_enabled and not st.homed and st.mode != SystemState.MODE_MOVE:
            return "HOME first: the soft limits hold only after it"
        return REFUSED_IN_MODE.get(st.mode, "moving is not allowed right now")

    def _call(self, name, request):
        """Fire a service call without blocking, and report what came back.

        Not awaited: a peripheral can ask at pad rate, and blocking the door on
        a round trip would stall the next request behind it. But not awaited is
        not the same as not read -- the refusal arrives on a callback and goes
        to the event log, so a button that did nothing says why. Without that a
        refused action is indistinguishable from a dead one.
        """
        cli = self._cli[name]
        if not cli.service_is_ready():
            return False, f"{name} is not answering"

        def done(fut):
            res = fut.result()
            if res is None:
                self._log(EventLog.LEVEL_WARN, f"{name}: no answer")
                return
            if (not getattr(res, "success", True)
                    and name not in SELF_LOGGING_CLIENTS):
                reason = getattr(res, "message", "")
                self._log(EventLog.LEVEL_WARN,
                          f"{name} refused: {reason}" if reason else f"{name}: refused")

        cli.call_async(request).add_done_callback(done)
        return True, ""

    # ------------------------------------------------------------------
    # Stop and alarms
    # ------------------------------------------------------------------
    def _act_estop(self, source, argument=""):
        """One button, two meanings, decided by the state -- never by a toggle
        in the service. A service that toggled would RELEASE the stop on a
        repeated or retried call, which is ordinary on a network."""
        st = self._state
        if st is not None and st.estop_latched:
            if st.estop_hw:
                return False, ("the physical stop is still pressed: release the "
                               "button on the arm")
            return self._rearm()
        return self._call("estop", Trigger.Request())

    def _rearm(self):
        """Release the stop: mode_manager's rearm, which leaves the arm DISABLED.

        Released, the arm stays disarmed with J2, J3 and J5 holding it (the
        owner, 2026-11-30); arming it again -- the rearm, `enable` -- is a
        step of its own, with the arming's check and its first HOME. A
        mode_manager that still answered "HOME" (an older one) gets it here.
        """
        cli = self._cli["rearm"]
        if not cli.service_is_ready():
            return False, "rearm is not answering"

        def done(fut):
            res = fut.result()
            if res is None or not res.success:
                why = res.message if res is not None else "no answer"
                self._log(EventLog.LEVEL_WARN, f"rearm refused: {why}")
                return
            if "HOME" in res.message:
                self._home_once_enabled(time.monotonic() + ENABLE_STATE_WAIT)

        cli.call_async(Trigger.Request()).add_done_callback(done)
        return True, "rearming"

    def _act_estop_button(self, source, argument=""):
        """Press or release the PHYSICAL button, simulated.

        Only exists because the simulator has no mushroom. It is what makes the
        ISO 13850 sequence demonstrable end to end -- press, watch the release
        be refused, button up (the stop released, the arm disarmed), arm it
        again (the rearm) -- and over USB and WiFi the service behind it
        refuses, saying why: there the button is the arm's own, and releasing a
        physical latch from a screen is the one thing that protocol forbids.
        """
        st = self._state
        down = (argument.lower() not in ("0", "false", "off", "no")
                if argument else not (st is not None and st.estop_hw))
        req = SetBool.Request()
        req.data = down
        return self._call("sim_button", req)

    def _act_clear_alarm(self, source, argument=""):
        return self._call("clear_alarm", Trigger.Request())

    # ------------------------------------------------------------------
    # Work spaces and frames
    # ------------------------------------------------------------------
    def _act_set_zero(self, source, argument=""):
        """Mark the zero of a work space, where the TCP is or from numbers.

            set_zero                       all three axes, base_link's axes
            set_zero z                     only z (any of x, y, z)
            set_zero rot                   all three, with the TCP's orientation
            set_zero z;rot                 only z, along the TCP's axes
            set_zero space:2               in space 2 instead of the active one
            set_zero at:350,0,100          from numbers: BPos, mm in base_link
            set_zero at:350,0,100;rpy:0,0,90;space:2   with axes, deg

        WHERE THE TCP IS, the usual way: mode_manager reads it from the same
        transform chain the planner uses. WHICH AXES: `x`, `y`, `z` or any
        combination, all three with none. That is how a real part is clamped --
        touch one face and zero only that coordinate, then another face and
        another axis -- instead of forcing the tip onto an exact corner.

        `rot` takes the TCP's orientation as the zero's axes: WPos, goals and
        the jog in the work space then follow the part. Without it the axes
        are base_link's, and the arm moves as it always did.

        `at:` is for a zero known from a drawing or written in a routine:
        BPos numbers, so they mean the same in a routine as on the screen.
        """
        req = SetZero.Request()
        chunks = [c.strip() for c in argument.strip().lower().split(";") if c.strip()]
        axes = ""
        at = rpy = None
        for chunk in chunks:
            if chunk == "rot":
                req.orientation = True
            elif chunk.startswith("space:"):
                try:
                    req.space = int(chunk[6:])
                except ValueError:
                    return False, f"'{chunk[6:]}' is not a work space; use 1..3"
                if not 1 <= req.space <= SystemState.WORK_SPACES:
                    return False, "only WPos1 to WPos3 take a zero; the TCP origin, MPos and BPos are fixed"
            elif chunk.startswith("at:") or chunk.startswith("rpy:"):
                key, _, text = chunk.partition(":")
                fields = [t.strip() for t in text.split(",")]
                if len(fields) != 3 or not all(fields):
                    return False, f"{key} takes three numbers"
                try:
                    nums = [float(t) for t in fields]
                except ValueError:
                    return False, f"'{text}' are not numbers"
                if key == "at":
                    at = nums
                else:
                    rpy = nums
            elif all(c in "xyz" for c in chunk):
                axes += chunk
            else:
                return False, (f"'{chunk}' is not understood; use x y z, rot, "
                               "space:N or at:x,y,z;rpy:r,p,y")
        if rpy is not None and at is None:
            return False, "rpy: goes with at:; without it the axes come from rot"
        if at is not None:
            if axes or req.orientation:
                return False, "at: gives the whole zero; it takes no axes and no rot"
            req.from_pose = True
            (req.pose.position.x, req.pose.position.y,
             req.pose.position.z) = [v / 1000.0 for v in at]
            qx, qy, qz, qw = rpy_to_quat(*[v * DEG for v in (rpy or [0.0, 0.0, 0.0])])
            (req.pose.orientation.x, req.pose.orientation.y,
             req.pose.orientation.z, req.pose.orientation.w) = qx, qy, qz, qw
            return self._call("set_zero", req)
        if not axes:
            axes = "xyz"
        req.x = "x" in axes
        req.y = "y" in axes
        req.z = "z" in axes
        return self._call("set_zero", req)

    def _act_set_work_space(self, source, argument=""):
        """Which work space to work in: `abs`, or `1`..`3`.

        CHOOSING IS NOT MARKING. This only says which; that space's zero is
        set with `set_zero`, where the tip is. Separate on purpose: choosing is
        cheap and done often, while marking moves the origin of everything
        read afterwards, so it cannot happen by accident while switching spaces
        to look.
        """
        raw = argument.strip().lower()
        if raw in ("abs", "absolute", "0", "wpos0", "tcp", ""):
            space = SystemState.WORK_SPACE_ABSOLUTE
        elif raw in ("mpos", "machine", "m"):
            space = SystemState.WORK_SPACE_MACHINE
        elif raw in ("bpos", "base", "b"):
            space = SystemState.WORK_SPACE_BASE
        else:
            try:
                space = int(raw.removeprefix("wpos"))
            except ValueError:
                return False, f"'{raw}' is not a work space; use tcp, 1..3, mpos or bpos"
        req = SetWorkSpace.Request()
        req.space = space
        return self._call("set_work_space", req)

    def _work_space_step(self, step):
        """The work space next to the active one, round the whole list."""
        st = self._state
        if st is None:
            return False, "no system state yet"
        # Absolute and the relative ones mode_manager has: the count comes
        # from its message, not from a number written here.
        count = SystemState.WORK_SPACE_BASE + 1
        req = SetWorkSpace.Request()
        req.space = (st.active_work_space + step) % count
        return self._call("set_work_space", req)

    def _act_work_space_next(self, source, argument=""):
        """Switch to the next work space: absolute, 1, 2, 3 and round again.

        The cycling version suits a thumb, as `frame_next` does; a dropdown
        wants to say which, and that is `set_work_space`.
        """
        return self._work_space_step(+1)

    def _act_work_space_prev(self, source, argument=""):
        """Switch to the previous work space: the other way round the same list."""
        return self._work_space_step(-1)

    def _act_clear_zero(self, source, argument=""):
        return self._call("clear_zero", Trigger.Request())

    def _act_frame_next(self, source, argument=""):
        st = self._state
        if st is None:
            return False, "no system state yet"
        # The list of frames belongs to mode_manager, which is the node that
        # validates them; asking for the next one it does not have is answered
        # there rather than guessed here.
        req = SetReferenceFrame.Request()
        req.frame_id = ("tcp" if st.active_frame == "base_link"
                        else "base_link")
        return self._call("set_frame", req)

    def _act_set_frame(self, source, argument=""):
        """Pick the reference frame by name.

        The cycling version suits a thumb; a dropdown wants to say which. Both
        exist because the pendant and the GUI are different shapes of the same
        control, not because one replaced the other.
        """
        if not argument:
            return False, "the frame name is missing"
        req = SetReferenceFrame.Request()
        req.frame_id = argument
        return self._call("set_frame", req)

    # ------------------------------------------------------------------
    # Teaching and routines
    # ------------------------------------------------------------------
    def _act_teach_toggle(self, source, argument=""):
        st = self._state
        if st is None:
            return False, "no system state yet"
        if argument:
            self._teach_routine = argument
        entering = st.base_mode != SystemState.MODE_TEACH
        req = SetMode.Request()
        req.mode = SystemState.MODE_TEACH if entering else SystemState.MODE_IDLE
        ok, why = self._call("set_mode", req)
        if ok and entering:
            # Back to zero BEFORE seeding, so every session starts counting
            # afresh from the routine itself: a counter left where the last
            # session ended would number the points of a brand-new routine p13,
            # p14, p15.
            self._point_n = 0
            self._seed_point_counter()
        return ok, why

    def _seed_point_counter(self):
        """Continue numbering where the routine left off.

        Without this a second teaching session starts at p1 again and silently
        REPLACES the points of the first: routine_manager matches points by name,
        which is what makes re-teaching a single point work at all.
        """
        cli = self._cli["list"]
        if not cli.service_is_ready():
            return
        self._seed_token += 1
        token = self._seed_token
        req = ListRoutines.Request()
        req.name_filter = self._teach_routine

        def done(fut):
            res = fut.result()
            if res is None or not res.success:
                return
            # Two conditions, each guarding against a different failure:
            #
            #   token   a later session has already asked for another seed,
            #           and this answer belongs to the earlier one: it arrives
            #           late and is wrong.
            #   != 0    somebody saved a point while the query was travelling.
            #           Seeding then winds the counter back and the next point
            #           REPLACES the one just saved: three points saved, a
            #           routine of two.
            if token != self._seed_token or self._point_n != 0:
                return
            self._point_n = next((r.point_count for r in res.routines
                                  if r.name == self._teach_routine), 0)

        cli.call_async(req).add_done_callback(done)

    def _act_save_point(self, source, argument=""):
        st = self._state
        if st is None or st.base_mode != SystemState.MODE_TEACH:
            return False, "points are only saved in TEACH"
        # `routine:point` re-teaches a point that already exists; only the routine
        # (or nothing) appends the next one. Correcting where a point is is
        # half of teaching, and it needs a way to name the point.
        routine, _, point = argument.partition(":")
        req = SaveWaypoint.Request()
        req.routine_name = routine or self._teach_routine
        if point:
            req.point_name = point
        else:
            self._point_n += 1
            req.point_name = f"p{self._point_n}"
        req.insert_index = 0xFFFFFFFF          # append
        ok, why = self._call("save", req)
        if ok:
            self._log(EventLog.LEVEL_INFO,
                      f"point {req.point_name} saved in '{req.routine_name}'")
        return ok, why

    def _act_run_routine(self, source, argument=""):
        """Start a stored routine: `routine[:loop[:from[:speed[:acceleration]]]]`.

        Speed and acceleration are scaling factors in (0, 1]; either left out
        or 0 falls back on the routine's own, then on motion_controller's.

        Distinct from `play`, which RESUMES one already loaded. Starting one has
        to be an action here like everything else, or the GUI would reach past
        this node to the action server: a second hand on the arm with nothing
        arbitrating between them, which is the one thing this node is for.
        """
        if not argument:
            return False, "the routine name is missing"
        why = self._motion_refused("routine")
        if why:
            return False, why
        if not self._routine_cli.server_is_ready():
            return False, "execute_routine is not answering"
        # Cyclic playback is a real mode of operation, not a debug switch: a
        # demonstration that stops after one pass is a different thing from a
        # cell running a task.
        parts = argument.split(":")
        goal = ExecuteRoutine.Goal()
        goal.routine_name = parts[0]
        if len(parts) > 1:
            goal.loop = parts[1].lower() in ("1", "true", "yes", "loop")
        if len(parts) > 2 and parts[2].isdigit():
            goal.start_index = int(parts[2])
        if len(parts) > 3:
            try:
                goal.velocity_scaling = float(parts[3])
            except ValueError:
                return False, f"'{parts[3]}' is not a speed"
        if len(parts) > 4:
            try:
                goal.acceleration_scaling = float(parts[4])
            except ValueError:
                return False, f"'{parts[4]}' is not an acceleration"
        self._routine_cli.send_goal_async(goal)
        if goal.loop:
            self._log(EventLog.LEVEL_INFO, f"routine '{goal.routine_name}' started, cycling")
        else:
            self._log(EventLog.LEVEL_INFO, f"routine '{goal.routine_name}' started")
        return True, f"routine '{goal.routine_name}'"

    def _act_routine_edit(self, source, argument=""):
        """Edit a stored routine: `operation:routine[:point[:extra]]`.

        One action for all the operations rather than one each, because they
        take the same three arguments in different combinations and a GUI
        builds the string from a form either way. Teaching without editing means
        a single bad point costs the whole routine.

        Examples:
            delete:pick:p3          delete a point
            move:pick:p3:0          move it to index 0
            rename:pick:p3:base     rename it
            clear:pick              keep the routine, drop its points
            delete_routine:pick       delete the routine
            rename_routine:pick:place rename the routine
            declare_tool:pick:ar4_gripper   say the tool of a routine from
                                      before routines said it (none: no tool)
        """
        ops = {
            "delete": EditRoutine.Request.OP_DELETE_POINT,
            "move": EditRoutine.Request.OP_MOVE_POINT,
            "rename": EditRoutine.Request.OP_RENAME_POINT,
            "clear": EditRoutine.Request.OP_CLEAR_ROUTINE,
            "delete_routine": EditRoutine.Request.OP_DELETE_ROUTINE,
            "rename_routine": EditRoutine.Request.OP_RENAME_ROUTINE,
            "declare_tool": EditRoutine.Request.OP_DECLARE_TOOL,
        }
        parts = argument.split(":")
        if len(parts) < 2 or parts[0] not in ops:
            return False, ("use operation:routine[:point[:extra]], with operation one of "
                           + ", ".join(sorted(ops)))
        req = EditRoutine.Request()
        req.operation = ops[parts[0]]
        req.routine_name = parts[1]
        req.point_name = parts[2] if len(parts) > 2 else ""
        extra = parts[3] if len(parts) > 3 else ""
        if req.operation == EditRoutine.Request.OP_MOVE_POINT:
            if not extra.isdigit():
                return False, "move needs the target index"
            req.new_index = int(extra)
        elif req.operation == EditRoutine.Request.OP_DECLARE_TOOL:
            # declare_tool:routine:tool -- no point in between.
            req.point_name, req.new_name = "", parts[2] if len(parts) > 2 else ""
        else:
            req.new_name = extra
        return self._call("edit", req)

    def _act_set_library(self, source, argument=""):
        """Point routine_manager at a different routine library."""
        if not argument:
            return False, "the library path is missing"
        req = SetLibraryPath.Request()
        req.path = argument
        req.create = True     # a new folder is an ordinary case, not an error
        return self._call("library", req)

    def _act_play(self, source, argument=""):
        req = SetPlayback.Request()
        req.command = SetPlayback.Request.CMD_PLAY
        return self._call("playback", req)

    def _act_pause(self, source, argument=""):
        req = SetPlayback.Request()
        req.command = SetPlayback.Request.CMD_PAUSE
        return self._call("playback", req)

    def _act_stop(self, source, argument=""):
        req = SetPlayback.Request()
        req.command = SetPlayback.Request.CMD_STOP
        return self._call("playback", req)

    # ------------------------------------------------------------------
    # Moving
    # ------------------------------------------------------------------
    def _act_joint(self, source, argument=""):
        """Take ONE joint to an angle: `j3:45`, in degrees.

        Not a jog. A jog says how far to move and this says WHERE to go, which
        is what is needed when the number is known -- a posture off a drawing,
        a manufacturer's zero -- and counting it out in increments would ask
        the operator to do the subtraction.

        It goes as a joint goal: no inverse kinematics and no ambiguity. The
        other five joints stay where they are, read from /joint_states rather
        than assumed: assuming them would move five joints to place one.

        THE LIMITS ARE CHECKED HERE, and stated. Sending it and letting it fail
        below gives a refusal with no numbers ("could not plan") when what the
        operator needs to know is how far they can ask.
        """
        raw = argument.strip().lower()
        name, _, value = raw.partition(":")
        if not name.startswith("j") or not value:
            return False, "use j1..j6 and the angle, e.g. j3:45"
        try:
            index = int(name[1:])
        except ValueError:
            return False, f"'{name}' is not a joint; use j1..j6"
        try:
            degrees = float(value)
        except ValueError:
            return False, f"'{value}' is not an angle"

        # Before the joint readings: with no arm connected there are none, and
        # "not known yet" would hide the reason that matters.
        why = self._motion_refused("goal")
        if why:
            return False, why
        msg = self._joints
        if msg is None or not msg.name:
            return False, "joint positions not known yet"
        if not 1 <= index <= len(msg.name):
            return False, f"there is no joint {index}; there are {len(msg.name)}"

        target = degrees * DEG
        joint = msg.name[index - 1]
        lim = self._limits.get(joint)
        if lim is not None and not lim[0] <= target <= lim[1]:
            return False, (f"{joint} reaches from {lim[0] / DEG:.1f} to "
                           f"{lim[1] / DEG:.1f} degrees; {degrees:.1f} is outside")

        if not self._goal_cli.server_is_ready():
            return False, "move_to_position is not answering"
        positions = list(msg.position)
        positions[index - 1] = target
        goal = MoveToPosition.Goal()
        goal.target_type = MoveToPosition.Goal.TARGET_JOINTS
        goal.joint_positions = [float(v) for v in positions]
        self._goal_cli.send_goal_async(goal)
        self._log(EventLog.LEVEL_INFO, f"{joint} to {degrees:.1f} degrees")
        return True, f"{joint} to {degrees:.1f}"

    def _act_jog(self, source, argument=""):
        """One discrete increment: `+x`, `-z`, `+rx`, `+j3`... optionally `+x:5`.

        The incremental half of jogging, and the one a screen needs: an arrow
        button is a distance, not a speed. Ask for a millimetre and the arm
        moves a millimetre -- the IK resolves it exactly the way it resolves a
        stick increment, because a stick increment IS this with the distance
        computed from how far the thumb has pushed.

        A jog is a SHORT move, and short is doing work in that sentence. It goes
        the unplanned way -- one point straight to the controller, no collision
        checking, interpolated in JOINT space -- which is indistinguishable from
        a straight line at a millimetre and visibly not one at a hundred. Past
        jog_step_warn_mm it says so and still does it: the operator is watching,
        and refusing would be deciding for them. If the tool has to travel in a
        straight line, that is a routine with a LIN segment, not a jog.

        `+x+y` asks for two linear axes in one step (a corner of the d-pad).
        """
        # name -> (field, index, is_linear, space)
        #
        # The space is IN THE TABLE and not a separate setting because the
        # axis name already says it: a screen changes system by changing which
        # buttons it shows, with no extra setting to remember and no state that
        # can drift out of step with what is on display.
        CART = JogStep.SPACE_CARTESIAN
        JNT = JogStep.SPACE_JOINT
        axes = {
            "x": ("lin", 0, True, CART), "y": ("lin", 1, True, CART),
            "z": ("lin", 2, True, CART),
            "rx": ("ang", 0, False, CART), "ry": ("ang", 1, False, CART),
            "rz": ("ang", 2, False, CART),
        }
        # Curvilinear axes are frozen: three systems in every layer triple each change.
        for n in range(1, 7):
            axes[f"j{n}"] = ("joint", n - 1, False, JNT)

        raw = argument.strip().lower()
        spec, _, size = raw.partition(":")

        # TWO AXES AT ONCE: `+x+y`. Both go in the SAME JogStep -- the message
        # carries a Vector3 -- because as two requests motion_controller would
        # discard the second while the first runs, and the arm would move along
        # one axis with nothing saying so.
        #
        # Only between cartesian linear axes. Mixing a joint with an axis, or
        # two joints, would ask for two moves that share neither space nor
        # units, and a JogStep has no way to say that.
        signed = re.findall(r"[+-][a-z0-9]+", spec)
        if len(signed) > 1:
            combo = {}
            for part in signed:
                sign_i = -1.0 if part[0] == "-" else 1.0
                name_i = part[1:]
                if name_i not in ("x", "y", "z"):
                    return False, f"'{name_i}' cannot be combined; only x, y, z"
                if name_i in combo:
                    return False, f"'{name_i}' appears twice"
                combo[name_i] = sign_i
            st = self._state
            why = self._motion_refused("jog")
            if why:
                return False, why
            step = float(size) / 1000.0 if size else self._step_mm / 1000.0
            msg = JogStep()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self._jog_frame(st)
            msg.space = JogStep.SPACE_CARTESIAN
            for name_i, sign_i in combo.items():
                setattr(msg.linear, name_i, sign_i * step)
            if not self._claim("~/ui_action"):
                return False, "another peripheral holds the arm right now"
            self._jog_pub.publish(msg)
            return True, f"{spec} {step * 1000:g} mm"

        sign = -1.0 if spec.startswith("-") else 1.0
        name = spec.lstrip("+-")
        if name not in axes:
            return False, ("use +/- followed by x y z (mm), rx ry rz (degrees) "
                           "or j1..j6 (degrees of one joint)")
        field, idx, linear, space = axes[name]

        if size:
            try:
                amount = float(size)
            except ValueError:
                return False, f"'{size}' is not a distance"
        else:
            amount = self._step_mm if linear else self._step_deg

        st = self._state
        why = self._motion_refused("jog")
        if why:
            return False, why
        if linear and amount > self._step_warn:
            self._log(EventLog.LEVEL_WARN,
                      f"{amount:.0f} mm step: a jog does not plan, so the TCP "
                      "will not travel in a straight line")

        msg = JogStep()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._jog_frame(st)
        msg.space = space
        value = sign * (amount / 1000.0 if linear else amount * DEG)

        if field == "joint":
            # One joint, by name. Nothing about a joint needs a reference frame
            # or an inverse kinematics solution, and it is the only way out of a
            # pose where the cartesian jog has none -- which is why `home` is
            # not the only answer to an arm parked against a stop.
            #
            # THE LIMIT IS CHECKED BEFORE SENDING. Against a stop the cartesian
            # jog at least fails in the IK and says so; a joint jog sent
            # anyway is a position the controller accepts, never reaches, and
            # answers with an execution failure that leaves the simulation
            # stuck, once per press.
            #
            # The limits are the URDF's, the same ones `joint` uses. Without
            # them -- the URDF has not arrived yet -- the step goes anyway: a
            # worse message, but not a lie about how far the joint reaches.
            joints = self._joints
            if joints is not None and idx < len(joints.position):
                joint = joints.name[idx]
                lim = self._limits.get(joint)
                target = joints.position[idx] + value
                if lim is not None and not lim[0] <= target <= lim[1]:
                    return False, (
                        f"{joint} is at its limit: it reaches from "
                        f"{lim[0] / DEG:.1f} to {lim[1] / DEG:.1f} degrees and "
                        f"is at {joints.position[idx] / DEG:.1f}")
            deltas = [0.0] * 6
            deltas[idx] = value
            msg.joint_delta = deltas
        else:
            setattr(msg.linear if field == "lin" else msg.angular,
                    ("x", "y", "z")[idx], value)

        if not self._claim("~/ui_action"):
            return False, "another peripheral holds the arm right now"
        self._jog_pub.publish(msg)
        unit = "mm" if linear else "degrees"
        return True, f"{spec} {amount:g} {unit}"

    def _jog_frame(self, st):
        """The frame a jog is written in.

        The tool frame if chosen. Otherwise the active work space's, so that
        a zero marked with the TCP's orientation is jogged along its axes; the
        absolute space, or a relative one with no zero, has base_link's axes
        and goes as base_link.
        """
        if st.active_frame != self._base_frame:
            return st.active_frame
        if (st.active_work_space != SystemState.WORK_SPACE_ABSOLUTE
                and st.work_origin_set and st.work_frame):
            return st.work_frame
        return self._base_frame

    def _act_set_jog_step(self, source, argument=""):
        """Set what one press is worth, in mm (or degrees with `deg:`)."""
        raw = argument.strip().lower()
        angular = raw.startswith("deg:")
        raw = raw.split(":", 1)[1] if angular else raw
        try:
            value = float(raw)
        except ValueError:
            return False, "a number is needed (mm, or deg:<degrees>)"
        if value <= 0:
            return False, "the step must be positive"
        if angular:
            self._step_deg = value
        else:
            self._step_mm = value
        return True, f"{value:g} {'degrees' if angular else 'mm'}"

    def _send_joints(self, targets, what, unplanned=False, then=None):
        """Send a joint goal and, if it is reached, call `then` (no arguments).

        Not awaited, like every call of this door: the outcome comes on
        callbacks, and a goal refused or failed is logged with `what`.
        """
        goal = MoveToPosition.Goal()
        goal.target_type = MoveToPosition.Goal.TARGET_JOINTS
        goal.joint_positions = [float(x) for x in targets]
        goal.unplanned = unplanned

        def ended(fut):
            res = fut.result()
            if res is not None and res.result.success:
                if then is not None:
                    then()
                return
            why = res.result.message if res is not None else "no answer"
            self._log(EventLog.LEVEL_WARN, f"{what} did not end: {why}")

        def accepted(fut):
            handle = fut.result()
            if handle is None or not handle.accepted:
                self._log(EventLog.LEVEL_WARN, f"{what} refused by motion_controller")
                return
            handle.get_result_async().add_done_callback(ended)

        self._goal_cli.send_goal_async(goal).add_done_callback(accepted)
        self._log(EventLog.LEVEL_INFO, f"going to {what}")

    # ------------------------------------------------------------------
    # The drives: the power-on protocol
    # ------------------------------------------------------------------
    def _act_enable(self, source, argument=""):
        """ENABLE: the drives on, and the first HOME at once.

        mode_manager turns DISABLED into IDLE (system_watchdog passes it on to
        the arm); as soon as /system_state says so, HOME goes, unplanned, and
        its end makes the soft limits hold. The tool's `initial` action is
        tool_manager's, on the same edge. Refused by mode_manager with its
        reason (no arm, the stop, an alarm, a tool change).
        """
        st = self._state
        # Armed with a driver changed by hand is not armed for work: ENABLE
        # is then the rearm (every driver on, HOME first), so it goes through.
        if st is not None and st.drives_enabled and not st.drivers_by_hand:
            return True, "already enabled"
        cli = self._cli["enable"]
        if not cli.service_is_ready():
            return False, "enable is not answering"

        def done(fut):
            res = fut.result()
            if res is None or not res.success:
                why = res.message if res is not None else "no answer"
                self._log(EventLog.LEVEL_WARN, f"enable refused: {why}")
                return
            self._home_once_enabled(time.monotonic() + ENABLE_STATE_WAIT)

        cli.call_async(Trigger.Request()).add_done_callback(done)
        return True, "enabling"

    def _home_once_enabled(self, deadline):
        """HOME as soon as /system_state says the drives are on.

        The answer of ~/enable and the state that follows it come on two
        channels with no order between them; HOME asked before the state has
        arrived would be refused as DISABLED. So it is asked again every
        ENABLE_STATE_POLL until the state says so, up to the deadline.
        """
        st = self._state
        if st is not None and st.drives_enabled and not st.drivers_by_hand:
            ok, msg = self._act_home("enable")
            if not ok:
                self._log(EventLog.LEVEL_WARN, f"enabled, but HOME did not go: {msg}")
            return
        if time.monotonic() > deadline:
            self._log(EventLog.LEVEL_WARN, "enabled, but the state did not say so: "
                      "press HOME")
            return
        t = threading.Timer(ENABLE_STATE_POLL, self._home_once_enabled, args=(deadline,))
        t.daemon = True
        t.start()

    def _act_set_driver(self, source, argument=""):
        """SET_DRIVER jN:on|off | all:on|off: one driver, or all, by hand.

        From the Status tab -> Advanced. Whoever asks has warned first (the
        GUI does). mode_manager decides: only on the real arm, armed or
        disarmed, with no stop and the arm still; then every motion is
        refused until the rearm (ENABLE). `all` is joint 0 there. All six
        on by hand is not the arming: the arm stays DISABLED.
        """
        joint, _, state = argument.strip().lower().partition(":")
        if joint == "all" and state in ("on", "off"):
            return self._call("set_driver", SetDriver.Request(joint=0, on=state == "on"))
        joint = _joint_number(joint)
        if joint is None or state not in ("on", "off"):
            return False, "set_driver takes jN:on|off or all:on|off, N from 1 to 6"
        return self._call("set_driver", SetDriver.Request(joint=joint, on=state == "on"))

    def _act_zero_joint(self, source, argument=""):
        """ZERO_JOINT jN: the position of joint N now becomes its encoder's zero.

        Whoever asks has asked "are you sure?" first (the GUI does).
        arm_control sends it to the firmware, which refuses it while the arm
        is armed, and writes the firmware's answer to the event log.
        """
        joint = _joint_number(argument.strip().lower())
        if joint is None:
            return False, "zero_joint takes jN, N from 1 to 6"
        return self._call("zero_joint", ZeroJoint.Request(joint=joint))

    def _act_control_mode(self, source, argument=""):
        """CONTROL_MODE closed:jN[,jN...] | closed:all | closed:none (Status -> Advanced).

        The joints named run closed loop (a PID on the encoder corrects the
        steps), the rest open loop. arm_control refuses it while the arm is
        armed or moving, or before the firmware reported who it is and its
        encoders; the board saves it in its flash, and arm_control writes the
        firmware's answer to the event log.
        """
        mask = _closed_mask(argument)
        if mask is None:
            return False, ("control_mode takes closed:jN[,jN...], closed:all or "
                           "closed:none, N from 1 to 6")
        return self._call("control_mode", SetControlMode.Request(closed_mask=mask))

    def _act_disable(self, source, argument=""):
        """DISABLE: to the rest posture (`rest_position`), then the drives off.

        Only from IDLE: the arm at rest, nothing running, no session. Always
        through the rest posture, with or without a HOME (the owner,
        2026-12-15: a first HOME cut by an alarm left the arm unhomed, and the
        drives went off where it stood). After the first HOME the way there is
        planned like any goal, with the soft limits; before it they do not
        hold yet and the arm may be wherever it came to rest, so it goes
        unplanned, in joints, as the first HOME does. Its end calls
        mode_manager's ~/disable; if it does not end, the drives stay on. The
        interface asks for a confirmation first: the real arm drops on its
        links when they go off.
        """
        st = self._state
        if st is None or not st.drives_enabled:
            return True, "already disabled"
        if st.mode != SystemState.MODE_IDLE:
            return False, "disable only from IDLE, with the arm at rest"
        why = self._motion_refused("goal")
        if why:
            return False, why
        if not self._goal_cli.server_is_ready():
            return False, "move_to_position is not answering"
        self._send_joints(self._rest, "the rest posture", unplanned=not st.homed,
                          then=lambda: self._call("disable", Trigger.Request()))
        return True, "to the rest posture, then the drives off"

    def _act_home(self, source, argument=""):
        """Go back to the origin THE OPERATOR IS WORKING FROM.

        Which origin that is depends on the work space selected, and the two
        cases are really different, not a variant of one another:

          fixed       the rest posture, `home_position`: the joint zeros
                      with the forearm 8 degrees down and the wrist 8 up,
                      the tool level. A POSTURE, sent in
                      joint space: no inverse kinematics and no ambiguity.
          space N     the zero marked in that space. A POINT, sent as a
                      cartesian goal; the tool keeps its orientation, because
                      a work zero stores translation and nothing else.

        It makes sense this way because "home" means "the place I am measuring
        from". With a relative space selected, the machine's rest posture is
        not where the numbers on screen hang from, and going there would be
        leaving the part.

        WHAT THIS COSTS. The joint home is a way out of a stop: against one
        the cartesian jog stops working -- the inverse kinematics has no
        neighbouring solution, every increment is refused and the arm looks
        frozen for no visible reason -- and getting out takes a joint move.
        With a relative space selected, HOME is not that move. `joint jN:0` is:
        it takes one joint to an angle in joint space, and the screen has it
        next to every joint.
        """
        why = self._motion_refused("goal")
        if why:
            return False, why
        if not self._goal_cli.server_is_ready():
            return False, "move_to_position is not answering"

        st = self._state
        if st is not None and st.drives_enabled and not st.homed:
            # THE FIRST HOME since enabling: in joints, unplanned and without
            # the soft limits, from wherever the arm came to rest with its
            # drives off (MoveToPosition.unplanned). Always the fixed home,
            # whatever the work space: it is the machine finding itself. Its
            # success is what makes the soft limits hold (mode_manager ~/homed).
            self._send_joints(self._home, "the first HOME", unplanned=True,
                              then=lambda: self._call("homed", Trigger.Request()))
            return True, "first HOME"

        # The TCP origin, MPos and BPos are fixed: HOME is the rest posture.
        relative = (st is not None
                    and 1 <= st.active_work_space <= SystemState.WORK_SPACES)

        goal = MoveToPosition.Goal()
        if not relative:
            goal.target_type = MoveToPosition.Goal.TARGET_JOINTS
            goal.joint_positions = [float(x) for x in self._home]
            self._goal_cli.send_goal_async(goal)
            self._log(EventLog.LEVEL_INFO, "going to the rest pose")
            return True, "rest pose"

        if not st.work_origin_set:
            return False, (f"work space {st.active_work_space} has no zero set; "
                           "set it with set_zero or switch to abs")
        goal.target_type = MoveToPosition.Goal.TARGET_POSE
        goal.coordinates = MoveToPosition.Goal.COORD_CARTESIAN
        goal.specified = [True, True, True, False, False, False]
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        # The space's own frame, at its origin: the TCP goes onto the zero and
        # keeps its orientation (only the position is specified).
        goal.pose.header.frame_id = st.work_frame
        goal.pose.pose.orientation.w = 1.0
        self._goal_cli.send_goal_async(goal)
        self._log(EventLog.LEVEL_INFO,
                  f"going to the zero of work space {st.active_work_space}")
        return True, f"zero of work space {st.active_work_space}"

    def _act_goto(self, source, argument=""):
        """Send the arm to a taught point, named `routine/point`.

        Only stored waypoints, deliberately: a name is something an operator can
        pick from a list and a pendant can carry, while raw coordinates are not.
        Arbitrary numbers are what `move` is for.

        The routine half is required and checked HERE rather than left to fail
        downstream, because the failure there is silent: the goal is refused,
        the arm does not move, and nothing says why.
        """
        if not argument:
            return False, "the point is missing, as routine/point"
        if "/" not in argument:
            return False, (f"'{argument}' does not say which routine; use routine/point, "
                           "because two routines can have a point with that name")
        why = self._motion_refused("goal")
        if why:
            return False, why
        if not self._goal_cli.server_is_ready():
            return False, "move_to_position is not answering"
        goal = MoveToPosition.Goal()
        goal.target_type = MoveToPosition.Goal.TARGET_WAYPOINT
        goal.waypoint_name = argument
        self._goal_cli.send_goal_async(goal)
        self._log(EventLog.LEVEL_INFO, f"going to point '{argument}'")
        return True, f"point '{argument}'"

    def _act_move(self, source, argument=""):
        """Go to a point written as numbers, in the system it was thought in.

            move cart:100,200,300            mm, in the active frame and work space
            move cart:100,200,300;rpy:0,90,0 and hold the tool like this
            move cart:100,200,300;lin        straight line instead of the
                                             default free path
            move cart:150,,                  only X; the empty fields are not asked for

        WHY THIS EXISTS ALONGSIDE `goto`. `goto` reaches a point somebody taught
        and named, which is what a pendant and a routine need. This one reaches a
        point somebody can measure off a drawing, which is what a screen with
        numbers on it needs. Neither replaces the other: a name survives the
        part moving on the bench, and coordinates survive nobody having taught
        anything yet.

        UNITS ARE THE OPERATOR'S -- mm and degrees -- like the rest of this
        node's surface. The action underneath speaks metres and radians, and the
        conversion belongs on this side of the door so that a number typed on a
        screen means the same as a number typed in a terminal.

        WITHOUT `rpy:` THE TOOL IS LEFT AS IT IS, which is what three numbers
        mean. It is not a default chosen here: the goal carries `specified` and
        motion_controller applies the same rule a taught point gets.

        There is no CIRC: the arc is frozen, because from the rest posture the
        wrist is singular and no arc leaves it.
        """
        SYSTEMS = {"cart": MoveToPosition.Goal.COORD_CARTESIAN}
        # Which components are angles, per system. Without this an angle in
        # degrees would arrive below as metres and the arm would go somewhere
        # else with nothing warning.
        ANGULAR = {"cart": ()}

        chunks = [t.strip() for t in argument.strip().lower().split(";") if t.strip()]
        if not chunks:
            return False, "the point is missing, e.g. move cart:100,200,300 (in mm)"

        system, _, raw = chunks[0].partition(":")
        if system not in SYSTEMS:
            # cyl and sph are frozen with the rest of the curvilinear systems.
            return False, f"'{system}' is not a coordinate system; only cart is supported"
        # AN EMPTY FIELD IS NOT AN ERROR: it means "not asked for". `cart:150,,`
        # says where X has to end up and says nothing about the other two. The
        # more fields are filled, the more constrained the move, and all three
        # is the ordinary point.
        fields = raw.split(",")
        if len(fields) != 3:
            return False, f"three fields are needed, not {len(fields)}"
        nums = []
        for f in fields:
            text = f.strip()
            if not text:
                nums.append(None)
                continue
            try:
                nums.append(float(text))
            except ValueError:
                return False, f"'{text}' is not a number"

        rpy = None
        path = MoveToPosition.Goal.PATH_PTP
        for extra in chunks[1:]:
            if extra in ("cw", "ccw"):
                # They only qualify an arc; the circ: that comes with them is
                # what gets refused, with its reason.
                continue
            elif extra == "lin":
                path = MoveToPosition.Goal.PATH_LIN
            elif extra in ("ptp", "rapid"):
                path = MoveToPosition.Goal.PATH_PTP
            elif extra.startswith("circ:"):
                # Frozen: from the rest posture the wrist is singular and no arc leaves it.
                return False, "the arc is frozen; use ptp or lin"
            elif extra.startswith("rpy:"):
                rpy_fields = extra[4:].split(",")
                if len(rpy_fields) != 3:
                    return False, "rpy takes three fields, in degrees"
                rpy = []
                for t in rpy_fields:
                    text = t.strip()
                    if not text:
                        rpy.append(None)
                        continue
                    try:
                        rpy.append(float(text))
                    except ValueError:
                        return False, f"'{text}' is not an angle"
            else:
                return False, f"unknown option '{extra}'; use rpy:, lin or ptp"

        st = self._state
        why = self._motion_refused("goal")
        if why:
            return False, why
        if not self._goal_cli.server_is_ready():
            return False, "move_to_position is not answering"

        if rpy is None:
            rpy = [None, None, None]
        mask = [v is not None for v in nums] + [v is not None for v in rpy]
        if not any(mask):
            return False, "no coordinate was given"

        angular = ANGULAR[system]
        # What was not asked for goes as zero and is not looked at: the mask
        # says which count, and motion_controller fills the rest with where the
        # arm is.
        values = [0.0 if n is None else (n * DEG if i in angular else n / 1000.0)
                  for i, n in enumerate(nums)]

        goal = MoveToPosition.Goal()
        goal.target_type = MoveToPosition.Goal.TARGET_POSE
        goal.coordinates = SYSTEMS[system]
        goal.path_type = path
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        # WRITTEN IN THE ACTIVE WORK SPACE, the one WPos is read in: if the
        # screen says 100 and typing 100 went somewhere else, the screen would
        # be lying. The goal carries the space's TF frame (machine_zero or
        # work_N) and motion_controller resolves it, axes included, and fills
        # what was not asked for with where the arm is IN THAT FRAME. A space
        # with no zero set is refused rather than silently taken as absolute.
        #
        # With the tool frame chosen the numbers are relative to the TCP, as
        # always, and no work space is involved.
        if st.active_frame == self._base_frame:
            if not st.work_origin_set:
                return False, ("the selected work space has no zero set; "
                               "set it with set_zero or switch to abs")
            goal.pose.header.frame_id = st.work_frame
            # MPOS PLACES THE FLANGE: the numbers are the flange's, as MPos
            # reads, whatever tool is fitted.
            if st.active_work_space == SystemState.WORK_SPACE_MACHINE:
                goal.tip_frame = self._flange_frame
        else:
            goal.pose.header.frame_id = st.active_frame

        (goal.pose.pose.position.x, goal.pose.pose.position.y,
         goal.pose.pose.position.z) = values

        goal.specified = mask
        # The quaternion is built from what there is; the angles not asked for
        # go in as zero and motion_controller replaces them with the current
        # ones before solving anything. It cannot be done better here: this
        # node does not know the arm's orientation, and asking TF would be a
        # second source of the same truth.
        qx, qy, qz, qw = rpy_to_quat(*[0.0 if a is None else a * DEG
                                       for a in rpy])
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self._goal_cli.send_goal_async(goal)
        if path == MoveToPosition.Goal.PATH_LIN:
            self._log(EventLog.LEVEL_INFO,
                      f"going to {system} {raw} in a straight line")
        else:
            self._log(EventLog.LEVEL_INFO,
                      f"going to {system} {raw} by the free path")
        return True, f"{system} {raw}"

    # ------------------------------------------------------------------
    # Teaching: the session
    # ------------------------------------------------------------------
    #  A session works on a draft that routine_manager keeps (TeachState.msg):
    #  it is opened and closed on purpose, and what is taught goes into the
    #  draft, after the cursor. The door decides WHETHER -- the mode, the
    #  stop -- and routine_manager does it to the draft.
    def _teach_call(self, operation, then=None, **fields):
        """One TeachCommand, not awaited; `then(res)` runs if it succeeded.

        A refusal goes to the log from here. A success is logged by
        routine_manager, with what it did.
        """
        cli = self._cli["teach"]
        if not cli.service_is_ready():
            return False, "routine_manager is not answering"
        req = TeachCommand.Request()
        req.operation = operation
        for key, value in fields.items():
            setattr(req, key, value)

        def done(fut):
            res = fut.result()
            if res is None:
                self._log(EventLog.LEVEL_WARN, "teach: no answer")
            elif not res.success:
                self._log(EventLog.LEVEL_WARN, f"teaching refused: {res.message}")
            elif then is not None:
                then(res)

        cli.call_async(req).add_done_callback(done)
        return True, ""

    def _set_mode(self, mode):
        req = SetMode.Request()
        req.mode = mode
        self._call("set_mode", req)

    def _teaching(self):
        """None if the arm can be taught right now, else why not."""
        st = self._state
        if st is None:
            return "no system state yet"
        if st.estop_latched:
            return "the stop is latched: rearm first"
        if st.base_mode != SystemState.MODE_TEACH:
            return "the system is not in TEACH: start or resume the teaching session"
        return None

    def _act_teach_start(self, source, argument=""):
        """Open a teaching session: `teach_start`, or `teach_start routine`.

        Empty starts a new routine; a name starts on a COPY of that routine of
        the library, and a path to a .yaml file on a copy of that file,
        wherever it is. The original stays as it is until the session is
        finished. The routine's name is asked for at the end, not here.
        """
        return self._teach_call(
            TeachCommand.Request.OP_START, name=argument.strip(),
            then=lambda res: self._set_mode(SystemState.MODE_TEACH))

    def _act_teach_resume(self, source, argument=""):
        """Go on with the session: after a stop, or over a draft left on disk."""
        return self._teach_call(
            TeachCommand.Request.OP_RESUME,
            then=lambda res: self._set_mode(SystemState.MODE_TEACH))

    def _act_teach_finish(self, source, argument=""):
        """Close the session and keep the routine:
        `teach_finish name[|folder[|overwrite[|description]]]`.

        The folder is the library's unless one is given. A routine already there
        is replaced only with `overwrite`, or if it is the one the session
        started from. The description is what the routine is for.
        """
        parts = [p.strip() for p in argument.split("|", 3)]
        if not parts[0]:
            return False, "the routine name is missing"
        return self._teach_call(
            TeachCommand.Request.OP_FINISH, name=parts[0],
            folder=parts[1] if len(parts) > 1 else "",
            overwrite=len(parts) > 2 and parts[2].lower() in ("overwrite", "1", "true", "yes"),
            description=parts[3] if len(parts) > 3 else "",
            then=lambda res: self._set_mode(SystemState.MODE_IDLE))

    def _act_teach_discard(self, source, argument=""):
        """Close the session and throw the draft away, whole."""
        return self._teach_call(
            TeachCommand.Request.OP_DISCARD,
            then=lambda res: self._set_mode(SystemState.MODE_IDLE))

    def _act_teach_save(self, source, argument=""):
        """Save where the arm is as a new point, after the cursor."""
        why = self._teaching()
        if why:
            return False, why
        return self._teach_call(TeachCommand.Request.OP_SAVE_POINT, name=argument.strip())

    def _act_teach_reteach(self, source, argument=""):
        """Put where the arm is into the point under the cursor."""
        why = self._teaching()
        if why:
            return False, why
        return self._teach_call(TeachCommand.Request.OP_RETEACH)

    def _act_teach_delete(self, source, argument=""):
        """Delete the step under the cursor."""
        return self._teach_call(TeachCommand.Request.OP_DELETE)

    def _act_teach_move(self, source, argument=""):
        """Move the step under the cursor one place: `teach_move up` or `down`."""
        way = argument.strip().lower()
        if way not in ("up", "down"):
            return False, "use up or down"
        return self._teach_call(TeachCommand.Request.OP_MOVE,
                                index=-1 if way == "up" else 1)

    def _act_teach_cursor(self, source, argument=""):
        """Put the cursor on a step: `teach_cursor 3`, counted from 1."""
        raw = argument.strip()
        if not raw.isdigit() or int(raw) < 1:
            return False, "use the number of the step, from 1"
        return self._teach_call(TeachCommand.Request.OP_CURSOR, index=int(raw) - 1)

    def _act_teach_cursor_next(self, source, argument=""):
        """Move the cursor to the next step."""
        return self._teach_call(TeachCommand.Request.OP_CURSOR, index=1, relative=True)

    def _act_teach_cursor_prev(self, source, argument=""):
        """Move the cursor to the previous step."""
        return self._teach_call(TeachCommand.Request.OP_CURSOR, index=-1, relative=True)

    def _act_teach_update(self, source, argument=""):
        """Set what the point under the cursor is:
        `teach_update motion=LIN;speed=0.5;dwell=1;blend=5;name=base;desc=over the tray`.

        Every part is optional and what is left out stays as it is. `speed` is
        0..1 (0: the routine's own), `dwell` in seconds, `blend` in mm, and
        `desc` goes last: it takes the rest of the line, semicolons and all.
        """
        t = self._teach
        if t is None or not t.active:
            return False, "no teaching session is open"
        if not (0 <= t.cursor < len(t.steps)) or t.steps[t.cursor].kind != RoutineStep.KIND_MOVE:
            return False, "the cursor is not on a point"
        # From what the point is now: what the argument does not name is kept.
        cur = t.steps[t.cursor]
        step = RoutineStep()
        step.kind = RoutineStep.KIND_MOVE
        step.motion_type = cur.motion_type
        step.blend_radius = cur.blend_radius
        step.point.name = cur.point.name
        step.point.description = cur.point.description
        step.point.velocity_scaling = cur.point.velocity_scaling
        step.point.dwell_time = cur.point.dwell_time
        rest = argument
        while rest:
            key, sep, value = rest.partition("=")
            key = key.strip().lower()
            if not sep:
                return False, f"'{rest}' is not key=value"
            if key == "desc":
                step.point.description = value.strip()
                break
            value, _, rest = value.partition(";")
            value = value.strip()
            try:
                if key == "motion":
                    kinds = {"PTP": RoutineStep.MOTION_PTP, "LIN": RoutineStep.MOTION_LIN,
                             "CIRC": RoutineStep.MOTION_CIRC}
                    if value.upper() not in kinds:
                        return False, f"'{value}' is not a motion; use PTP or LIN"
                    step.motion_type = kinds[value.upper()]
                elif key == "name":
                    step.point.name = value
                elif key == "speed":
                    step.point.velocity_scaling = float(value)
                elif key == "dwell":
                    step.point.dwell_time = float(value)
                elif key == "blend":
                    step.blend_radius = float(value) / 1000.0
                else:
                    return False, (f"'{key}' is not something a point has; use motion, "
                                   "speed, dwell, blend, name or desc")
            except ValueError:
                return False, f"'{value}' is not a number, for {key}"
        return self._teach_call(TeachCommand.Request.OP_UPDATE, step=step)

    def _act_teach_blend(self, source, argument=""):
        """Join points into one movement, or split them: `teach_blend 2:5:30`.

        The steps from the first to the last, counted from 1, and how round
        the corners in between are: the blend radius as a PERCENTAGE of the
        way to the nearer neighbouring point, up to 45, the safe maximum. The
        arm reaches the first and the last exactly and passes the ones in
        between without stopping. 0 splits the range: every point of it is
        reached exactly again.

        A percentage and not millimetres, on purpose: whether a radius in mm
        fits depends on how far apart the points are, which nobody teaching
        has in front of them, and one too wide is not flown as asked. A
        percentage always fits.
        """
        parts = argument.split(":")
        try:
            first, last = int(parts[0]), int(parts[1])
            percent = float(parts[2].strip().rstrip("%"))
        except (IndexError, ValueError):
            return False, "use first:last:percent, the steps counted from 1"
        return self._teach_call(TeachCommand.Request.OP_BLEND, index=first - 1,
                                last=last - 1, blend_percent=percent)

    def _teach_step(self, step_by):
        """Rehearse: put the cursor one step on or back, round the ends, and
        DO that step.

        Forwards is what the routine will do: go to the point, or work the tool
        as that step says. Backwards goes to the point; a tool step is only
        walked past -- what undoes "close" is for the operator to say, not for
        this to guess.
        """
        why = self._teaching()
        if why:
            return False, why
        t = self._teach
        if t is None or not t.active or not t.steps:
            return False, "the draft is empty"
        # ROUND THE ENDS: after the last step comes the first. A routine meant
        # to run in a loop is rehearsed across the join too -- the move from
        # its last point back to its first is as much a part of it.
        target = (t.cursor + step_by) % len(t.steps)
        step = t.steps[target]

        def do(res):
            if step.kind == RoutineStep.KIND_MOVE:
                ok, said = self._act_goto("teach", f"_draft/{step.point.name}")
                if not ok:
                    self._log(EventLog.LEVEL_WARN, f"goto refused: {said}")
            elif step_by > 0:
                self._act_tool("teach", step.action + (f":{step.value:g}" if step.has_value
                                                        else ""))

        return self._teach_call(TeachCommand.Request.OP_CURSOR, index=target, then=do)

    def _act_teach_step_next(self, source, argument=""):
        """Rehearse the next step: move the cursor on and do what that step does."""
        return self._teach_step(+1)

    def _act_teach_step_prev(self, source, argument=""):
        """Rehearse backwards: move the cursor back and go to that point."""
        return self._teach_step(-1)

    def _act_teach_goto(self, source, argument=""):
        """Send the arm to the point under the cursor, to check what was taught."""
        t = self._teach
        if t is None or not t.active:
            return False, "no teaching session is open"
        if not (0 <= t.cursor < len(t.steps)):
            return False, "the draft is empty"
        step = t.steps[t.cursor]
        if step.kind != RoutineStep.KIND_MOVE or not step.point.name:
            return False, "the cursor is on a tool step: there is nowhere to go"
        # The draft is served by routine_manager under this name, like a routine.
        return self._act_goto(source, f"_draft/{step.point.name}")

    def _act_teach_tool(self, source, argument=""):
        """Work the tool AND write the step: `teach_tool`, or `teach_tool close`.

        What an operator teaching does is what the routine will do: the jaws
        close here, and the routine closes them there. The step is written only
        if the tool did it, and with the action that actually ran -- with no
        name, the one tool_manager chose.
        """
        why = self._teaching()
        if why:
            return False, why
        t = self._teach
        if t is None or not t.active:
            return False, "no teaching session is open"
        cli = self._cli["tool"]
        if not cli.service_is_ready():
            return False, "tool is not answering"
        req, why = _tool_request(argument)
        if req is None:
            return False, why

        def done(fut):
            res = fut.result()
            if res is None:
                self._log(EventLog.LEVEL_WARN, "tool: no answer")
            elif res.success:
                # The step says what ran: the action, and the value it ran
                # with (the one given, or its default).
                self._teach_call(TeachCommand.Request.OP_TOOL_STEP,
                                 action=res.action or req.action,
                                 value=float(res.value), has_value=bool(res.has_value))

        cli.call_async(req).add_done_callback(done)
        return True, ""

    # ------------------------------------------------------------------
    # The tool
    # ------------------------------------------------------------------
    def _act_tool(self, source, argument=""):
        """Work the fitted tool by hand: `tool close`, `tool close_to:22`.

        The argument is the action's name, and after a colon its value when
        the action takes one (in the action's unit; without it, its default).

        Without this the gripper could only ever move as part of a routine, which
        makes teaching one impossible: an operator has to be able to open the
        jaws, place the part, and close them before saving the point.

        The vocabulary belongs to the TOOL, not to this node -- `open` and
        `close` are strings the library declares, and a tool that offers
        something else offers it by saying so. A probe that only reads declares
        no actions at all, and is refused by tool_manager with the list of what
        it does have rather than failing silently.
        """
        # WITH NO NAME, THE TOOL'S OWN ACTION: tool_manager decides what the
        # fitted tool does with one press -- a gripper closes or opens,
        # another tool whatever it declares, one with nothing to do refuses
        # and says so. That is what a key that is always "the tool" asks for.
        why = self._tool_refused()
        if why:
            return False, why
        req, why = _tool_request(argument)
        if req is None:
            return False, why
        return self._call("tool", req)

    def _tool_refused(self, changing=False):
        """Why the tool cannot be worked by hand now, or None if it can.

        Never while a routine runs: the routine works the tool itself, between
        its movements, and a hand on it then is a second hand. With the stop
        latched it CAN be worked by hand (the owner, 2026-12-01): the stop
        stops the tool -- each output did its on_estop when it latched -- but
        does not lock it, so the operator may open the gripper from BARC.
        Without BARC or the CAN bus only the node's safe mode (E1+E6) is left.
        `changing` -- fitting, removing or swapping a tool -- with the arm
        IDLE or DISABLED (the owner, 2026-12-01: in manual work it is done
        disarmed), whatever drivers are on by hand: none, some (J2, J3 and J5
        holding after a stop released) or all six. Never while it moves, and
        never with the stop still latched: release it first. And nothing during
        TOOL_CHANGE: like a movement, it takes no order but the stop until it
        ends.
        """
        st = self._state
        if st is None:
            return None
        if st.estop_latched:
            if changing:
                return "the stop is latched: release it first, then change the tool"
            return None
        if st.mode == SystemState.MODE_TOOL_CHANGE:
            return REFUSED_IN_MODE[SystemState.MODE_TOOL_CHANGE]
        if st.mode == SystemState.MODE_AUTO:
            return "a routine is running: the tool is the routine's until it ends"
        if changing and st.mode in (SystemState.MODE_JOG, SystemState.MODE_MOVE):
            return "the arm is moving: change the tool when it is still"
        if changing and st.mode not in (SystemState.MODE_IDLE, SystemState.MODE_DISABLED):
            return "the tool is changed only with the arm IDLE or DISABLED"
        return None

    def _act_tool_set(self, source, argument=""):
        """One channel of the fitted tool by hand: `tool_set jaw=25`.

        An output goes to that physical value (true/false or 1/0 for a digital
        one); with the simulated driver, an input is FORCED to that reading, to
        try an action's `until` without the sensor.
        """
        why = self._tool_refused()
        if why:
            return False, why
        name, _, value = argument.partition("=")
        name, value = name.strip(), value.strip().lower()
        if not name or not value:
            return False, "use channel=value, e.g. jaw=25"
        if value in ("true", "on", "yes"):
            number = 1.0
        elif value in ("false", "off", "no"):
            number = 0.0
        else:
            try:
                number = float(value)
            except ValueError:
                return False, f"'{value}' is not a value: a number, or true / false"
        req = ToolCommand.Request()
        req.channel = name
        req.value = number
        return self._call("tool", req)

    def _act_tool_save(self, source, argument=""):
        """Save a sheet of the tool library: `name\\n<the sheet's YAML>`.

        The first line is the name, `name|previous` when the sheet had another
        name (a rename, or the sheet being edited). tool_manager checks it
        again before writing: a sheet with errors is not saved.
        """
        head, _, text = argument.partition("\n")
        name, _, previous = head.partition("|")
        if not name.strip():
            return False, "the sheet needs a name"
        req = EditTool.Request()
        req.op = EditTool.Request.OP_SAVE
        req.name, req.previous, req.text = name.strip(), previous.strip(), text
        return self._call("tool_edit", req)

    def _act_tool_delete(self, source, argument=""):
        """Delete a sheet of the tool library. Not the fitted one."""
        if not argument.strip():
            return False, "say which tool"
        req = EditTool.Request()
        req.op = EditTool.Request.OP_DELETE
        req.name = argument.strip()
        return self._call("tool_edit", req)

    def _act_tool_save_action(self, source, argument=""):
        """Add an action to the fitted tool: its outputs as they are now.

        How positions are made: move the sliders, then name what they show.
        """
        if not argument.strip():
            return False, "the action needs a name"
        req = EditTool.Request()
        req.op = EditTool.Request.OP_SAVE_ACTION
        req.name = argument.strip()
        return self._call("tool_edit", req)

    def _act_set_tool(self, source, argument=""):
        """Fit a tool, or remove the one fitted with an empty argument.

        Not cosmetic: the tool sets the working point every routine was taught
        against, so swapping one changes where every taught point IS. It also
        changes what the wrist has to hold.
        """
        why = self._tool_refused(changing=True)
        if why:
            return False, why
        # A teaching session is for the tool it started with: its points are
        # postures of the arm with that tool on (routine_manager's tool_ref.py).
        teach = getattr(self, "_teach", None)
        if teach is not None and teach.active and teach.steps:
            return False, ("a teaching session holds points taught with this tool: "
                           "finish it or discard it before changing the tool")
        if teach is not None and teach.pending:
            return False, ("an unfinished teaching draft was left with this tool: "
                           "resume and finish it, or discard it, before changing the tool")
        req = SetTool.Request()
        req.name = argument
        return self._call("set_tool", req)

    # ------------------------------------------------------------------
    # The port
    # ------------------------------------------------------------------
    def _act_connect(self, source, argument=""):
        """Open a port: `sim`, or `sim arm_world_cubo.sdf`.

        The first word is the port and the rest, if any, the option on its
        second row (a world, a serial device, the arm's network). Empty is
        the port's default, which link_manager resolves and announces in
        LinkPort.help -- this node does not know it and should not.

        No permission is looked at, as with the stop: opening a port moves
        nothing, and link_manager is who refuses (a port already open, a port
        not available on this machine, an option that does not exist). It
        also writes the refusal to /ui/event_log itself, once, so _call does
        not repeat it (SELF_LOGGING_CLIENTS).
        """
        parts = argument.split(None, 1)
        if not parts:
            return False, f"the port is missing: {', '.join(PORT_BY_WORD)}"
        port_word = parts[0]
        option = parts[1] if len(parts) > 1 else ""
        if port_word.lower() not in PORT_BY_WORD:
            return False, f"unknown port: {port_word}"
        req = SetPort.Request()
        req.port = PORT_BY_WORD[port_word.lower()]
        req.option = option.strip()
        return self._call("link_set_port", req)

    def _act_disconnect(self, source, argument=""):
        """Close the port that is open, whichever it is.

        No argument: there is only ever one port open, and link_manager knows
        which. It refuses while the arm is moving, and says so.
        """
        return self._call("link_disconnect", Trigger.Request())

    def _act_rescan(self, source, argument="sim"):
        """Look again at what a port offers: `rescan sim` (the default).

        The worlds folder, the serial devices, the WiFi network this
        computer is on -- whatever that port's second row lists.
        link_manager republishes /link_state only if the list changed.
        """
        port_word = argument.strip() or "sim"
        if port_word.lower() not in PORT_BY_WORD:
            return False, f"unknown port: {port_word}"
        req = SetPort.Request()
        req.port = PORT_BY_WORD[port_word.lower()]
        return self._call("link_rescan", req)

    def _act_reset_world(self, source, argument=""):
        """Put the simulator's loose objects back where its world file has them.

        The cubes of an example back in their places for the next run, the
        simulator running on. link_manager refuses it with the arm moving.
        """
        return self._call("link_reset_world", Trigger.Request())



def _tool_request(argument):
    """(ToolCommand request, '') for `action[:value]`, or (None, why).

    No action: the tool's own. A value only after a colon, so an action's
    name may never be read as a number.
    """
    action, colon, value = (argument or "").strip().partition(":")
    req = ToolCommand.Request()
    req.action = action.strip()
    req.wait_for_completion = True
    if colon:
        try:
            req.value = float(value.strip())
        except ValueError:
            return None, f"'{value.strip()}' is not a value: use action:number, e.g. close_to:22"
        req.has_value = True
    return req, ""

def main(args=None):
    rclpy.init(args=args)
    node = InputRouter()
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
