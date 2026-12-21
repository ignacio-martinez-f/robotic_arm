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
  active source wins); the counter that numbers the points the pad
  teaches; the size of one discrete jog press.

WHAT IT READS
  /system_state (latched), to know what is allowed before asking.
  /link_state (latched), to know whether there is a port and an arm behind
  it before sending anything that moves.
  /joint_states and /robot_description, to check a joint target against the
  URDF limits before sending it.
  /teach_state (latched, routine_manager): the teaching session's cursor and
  draft, read by teach_goto, teach_update, the rehearsal and set_tool.
  One jog topic per peripheral, listed in `jog_sources`.

WHAT IT SERVES
  ~/ui_action (TriggerAction): the door.

WHAT IT PUBLISHES
  /jog_step, the one channel motion_controller jogs from.
  /ui/event_log and /node_heartbeat.

WHAT IT CALLS
  mode_manager: estop, rearm, enable, disable, set_driver, homed, clear_alarm,
  set_work_space, set_zero, clear_zero, set_mode, set_reference_frame.
  arm_control: zero_joint, set_control_mode.
  motion_controller: set_playback, and the actions execute_routine and
  move_to_position.
  routine_manager: save_waypoint, list_routines, edit_routine,
  set_library_path, teach.
  tool_manager: command, set_tool, edit_tool.
  system_watchdog: simulate_estop_button.
  link_manager: set_port, disconnect, rescan, reset_world.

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

WHERE THINGS ARE
  input_router_node.py  This file: the header, the wiring (every parameter,
                        publisher, subscription, service, client and timer) and
                        `main`.
  arguments.py          Reading the operator's argument strings: units, joint
                        and tool syntax. Pure, no rclpy.
  readings.py           What is stored from /system_state, /link_state,
                        /joint_states and /robot_description.
  door.py               The door: ~/ui_action, dispatch by name, the refusal
                        before a motion, the fire-and-report service call.
  jog.py                Jogging: peripheral streams, who holds the arm,
                        discrete presses, the jog's frame and step size.
  estop.py              The stop and the alarms.
  work_spaces.py        Work spaces, zeros and reference frames.
  routines.py           Teaching from the pad and running stored routines.
  goals.py              Goals: one joint, HOME, a taught point, a point written
                        as numbers.
  drives.py             The drives: power-on protocol, drivers by hand, encoder
                        zero, control mode, DISABLE.
  teach_session.py      The teaching session on routine_manager's draft.
  tool.py               The tool by hand and the tool library.
  port.py               The port: open, close, rescan, reset the world.
  commands.py           The command catalogue every console shows as its help;
                        also a script, run by barc_cmd.sh.
"""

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
from barc_interfaces.action import ExecuteRoutine, MoveToPosition
from barc_interfaces.msg import EventLog, JogStep, LinkState, SystemState, TeachState
from barc_interfaces.srv import (EditRoutine, EditTool, ListRoutines, SaveWaypoint,
                                 SetControlMode, SetDriver, SetLibraryPath, SetMode,
                                 SetPlayback, SetPort, SetReferenceFrame, SetTool,
                                 SetWorkSpace, SetZero, TeachCommand, ToolCommand,
                                 TriggerAction, ZeroJoint)

from .readings import ReadingsMixin
from .door import DoorMixin
from .jog import JogMixin
from .estop import EstopMixin
from .work_spaces import WorkSpacesMixin
from .routines import RoutinesMixin
from .goals import GoalsMixin
from .drives import DrivesMixin
from .teach_session import TeachSessionMixin
from .tool import ToolMixin
from .port import PortMixin


class InputRouter(ReadingsMixin, DoorMixin, JogMixin, EstopMixin, WorkSpacesMixin,
                  RoutinesMixin, GoalsMixin, DrivesMixin, TeachSessionMixin, ToolMixin,
                  PortMixin, Node):
    """The door node: gathers the mixins listed in WHERE THINGS ARE in the header."""

    # ---- Wiring: every parameter, publisher, subscription, service, client and timer ----
    def __init__(self):
        """Declare the parameters and create every subscription, service, client."""
        super().__init__("input_router")

        # Every channel a peripheral may send jog increments on. One topic per
        # peripheral, because arbitration is "last active source wins" and that
        # is not decidable if two of them arrive on the same channel. Adding a
        # peripheral is adding a name here.
        self.declare_parameter("jog_sources", ["~/ui_jog", "/gamepad_driver/jog"])
        # How long the source that jogged last keeps the arm to itself.
        self.declare_parameter("owner_hold", 0.5)
        # The routine the PAD teaches into. It has no keyboard, so it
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
        # drives go off: joint_1 at 0, joint_2 at its
        # upper limit so the arm leans back onto its own shoulder, joint_3 at
        # its lower limit (the elbow down), the wrist at 0 and the tool
        # hanging plumb, looking down: the drives off, the wrist falls little
        # and the links rest on each other. J2, J3 and J5 turn the same way,
        # so the tool's pitch is their sum: plumb is J5 = -90 - (J2 + J3) =
        # -67 degrees (it hangs at about -63 with the friction). 0.1 degree
        # inside the limits (+21.9 and -44.9): on them the joint goal is
        # refused. The power-on cycle is disable -> rest here -> enable ->
        # HOME.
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
        # Points taught from the pad are numbered. The counter is seeded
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
        # `~/ui_jog`, the first default of jog_sources, is NOT WIRED IN: nothing
        # publishes it. It was meant for a screen that jogs by topic; the GUI jogs
        # through the ~/ui_action service instead. Missing: a publisher on it.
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

    # The responsibilities live in the mixin modules listed in WHERE THINGS ARE in
    # the header: each mixin holds the methods of one of them.


def main(args=None):
    """Run the node until a signal or shutdown ends the spin."""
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
