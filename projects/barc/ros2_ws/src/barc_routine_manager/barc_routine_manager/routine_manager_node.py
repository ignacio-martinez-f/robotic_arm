# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The routine library. It stores, it serves, it never moves the arm.

routine_manager has no idea whether anything is running. That is deliberate:
motion_controller loads a routine into memory before playing it, so editing one
mid-playback changes the NEXT run instead of corrupting the one in progress, and
"who moved the arm" still has a single answer.

WHY ONE FILE PER ROUTINE
  A routine is a unit an operator thinks about, copies and throws away. One file
  each makes those operations ordinary file operations, keeps a corrupted write
  from taking the whole library with it, and leaves every routine readable and
  repairable in a text editor, which matters when a routine misbehaves.

WHY IT VALIDATES ON LOAD
  A routine is taught against the model of the day. When the model changes, points
  that were reachable stop being so, and nothing on disk records that. A joint
  limit tightened by a few degrees leaves a routine that looks fine and stalls
  halfway through, months later, for no visible reason. Checking on load turns
  that into a marked row instead of a mystery.

WHY THE LIBRARY IS SERVED ONE CALLBACK AT A TIME
  Every service and the 2 s sweep read and rewrite the same dictionary of
  routines, and the sweep empties and refills it whenever a file appears or
  vanishes. Run side by side, a service could iterate it while the sweep
  cleared it, or answer "no routine named" for a routine that was being
  reloaded. So they share one mutually exclusive group, and so does the
  heartbeat: it beats only while the library is being served, and a call
  that never ends silences it and turns into an alarm naming this node,
  instead of a service a fire-and-forget caller takes for one that
  succeeded. Every call is a few milliseconds of file reading, so queueing
  them costs nothing measurable. /joint_states has a group of its own, so a
  point taught right after a move reads where the arm is now.

WHY A BROKEN FILE IS LISTED
  A file that does not parse -- one colon too many in a hand-written
  description is enough -- would otherwise just be missing from the list, and
  a routine that vanishes reads as a routine lost. So it stays in the catalogue
  with `problem` saying why and at which line, load_routine refuses it with the
  same words, and teaching into it or editing it is refused, since the file on
  disk is the only copy of whatever it held. Nothing writes over it: finishing
  a teaching session under its name is refused too, `overwrite` or not.

WHY TEACHING WORKS ON A DRAFT
  A teaching session does not write into a routine: it writes into a draft, a
  file of its own outside the library, and the draft becomes a routine only
  when the session is finished -- which is when its name and folder are
  asked for. Discarded, it is deleted and nothing else changed. So a session
  can always be thrown away whole, teaching over an existing routine never
  leaves it half rewritten, and a session cut short (the window closed, the
  nodes stopped) is still on disk to be resumed. The session and its cursor
  live here and are published on /teach_state, so the pad and the screen
  act on the same one. See TeachState.msg.

WHY BLENDING IS JOINING POINTS, NOT A NUMBER ON ONE
  A point's blend radius, alone, does not say what it does: it rounds the
  corner AT that point, into the move after it, and only if there is one. So
  while teaching it is not set point by point: a run of consecutive points is
  JOINED into one movement (OP_BLEND). The arm reaches the first and the last
  of the run exactly and passes near the ones in between without stopping.
  Underneath it is still a radius per point -- the routine's format does not
  change -- written on the points in between, and zero on the two ends.

WHY EVERY ROUTINE SAYS ITS TOOL
  A routine is distances made for one tool, and with another on the arm the
  same distances put that one somewhere nobody checked. So each routine names
  its tool (`tool:`, `none` for no tool), runs only with that tool fitted, and
  its tool steps are checked against that tool's sheet, fitted or not, the way
  a program's calls are checked against the library it imports. Teaching
  takes the tool fitted when the session starts. A routine that does not say
  its tool runs only once its tool is declared, which moves its programmed
  poses from the flange to that TCP (tool_ref.py).

WHAT IT OWNS
  * the routine library on disk, one YAML file per routine
  * the teaching session: its draft and its cursor
  * ~/save_waypoint, which reads /joint_states itself and stores where the arm
    actually is
  * editing: delete, reorder, rename, retime
  * validation: points that do not fit the current model come back marked

READS
  /joint_states        only to teach, and only while it is fresh
  /tool_library        the tools a routine can be for, and their actions
  /tool_state          the tool fitted, which a routine has to be for
  the library folder   every 2 s, so a file written by hand shows up on its own

SERVES
  ~/save_waypoint  ~/load_routine  ~/list_routines  ~/edit_routine
  ~/set_library_path  ~/teach

PUBLISHES
  /routine_catalogue   RoutineCatalogue, latched, only when the library changes
  /teach_state         TeachState, latched, on every change of the session
  /node_heartbeat      through Heartbeat
  /ui/event_log        through EventLogger

WHAT IT DOES NOT DO
  Move the arm, or know whether a routine is running. It calls no service.
  Decide whether a PROGRAMMED pose is reachable: that needs the kinematics,
  which motion_controller has and checks before a routine starts.

WHERE THINGS ARE
  routine.py      a routine in memory and on disk: names, the file read, work_zeros
  library.py      the library folder: scan, catalogue, atomic write, ~/list_routines,
                  ~/set_library_path
  joints.py       /joint_states and the fresh reading a point is taught from
  validation.py   whether a step will work: limits, coordinates, tool steps
  loading.py      ~/load_routine: the routine as it runs, compiled logic included
  editing.py      ~/save_waypoint and ~/edit_routine
  teaching.py     the teaching session: draft, cursor, ~/teach, /teach_state
  conversions.py  YAML entry <-> RoutineStep, WorkZero, RoutineSummary
  routine_tool.py the tool a routine is for: /tool_library, /tool_state, refusals
  tool_ref.py     which tool a routine is for, and moving its poses to that TCP
"""

import os
import threading

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from sensor_msgs.msg import JointState

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_utils.qos import LATCHED
from barc_interfaces.msg import EventLog, RoutineCatalogue, TeachState, ToolLibrary, ToolState
from barc_interfaces.srv import TeachCommand
from barc_interfaces.srv import EditRoutine, ListRoutines, LoadRoutine, SaveWaypoint, SetLibraryPath

from barc_routine_manager.library import LibraryMixin
from barc_routine_manager.joints import JointsMixin
from barc_routine_manager.validation import ValidationMixin
from barc_routine_manager.editing import EditingMixin
from barc_routine_manager.loading import LoadingMixin
from barc_routine_manager.teaching import TeachingMixin
from barc_routine_manager.conversions import ConversionsMixin
from barc_routine_manager.routine_tool import RoutineToolMixin


class RoutineManager(LibraryMixin, JointsMixin, ValidationMixin, EditingMixin,
                     LoadingMixin, TeachingMixin, ConversionsMixin, RoutineToolMixin,
                     Node):
    # ---- Wiring ----
    def __init__(self):
        super().__init__("routine_manager")

        # Where the routine YAML files live. Empty falls through to
        # BARC_ROUTINES_DIR and then the data folder (_resolve_default_path);
        # the launch file passes it, so a job kept elsewhere is one argument.
        self.declare_parameter("library_path", "")
        # The joints a taught point stores, in this order. It is the order of
        # joint_positions on disk, so it has to be the model's order too.
        self.declare_parameter("joint_names", [
            "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"])
        # [s] How old /joint_states may be when a point is taught. An older
        # reading may predate the last move, and saving it would store a place
        # the arm has already left.
        self.declare_parameter("joint_state_timeout", 2.0)
        # [rad] The travel each joint is checked against on load, in the order
        # of joint_names. A copy of the URDF limits because this node has no
        # model of its own; a routine taught against an older model is caught
        # here instead of halfway through a run.
        self.declare_parameter("joint_limits_lower", [
            -3.054326, -1.658063, -0.785398, -3.141593, -1.745329, -3.141593])
        self.declare_parameter("joint_limits_upper", [
            3.054326, 0.383972, 0.785398, 3.141593, 1.745329, 3.141593])

        g = self.get_parameter
        self._joint_names = list(g("joint_names").value)
        self._js_timeout = g("joint_state_timeout").value
        self._lower = list(g("joint_limits_lower").value)
        self._upper = list(g("joint_limits_upper").value)
        # [rad] Where a routine's `home` step goes: BARC's fixed HOME
        # posture. THE SAME VALUES AS input_router's `home_position`, which
        # is what the HOME button sends; change both together.
        self.declare_parameter("home_position",
                               [0.0, 0.0, -0.13962634, 0.0, 0.13962634, 0.0])
        self._home = list(g("home_position").value)

        self._default_path = self._resolve_default_path(g("library_path").value)
        self._migrate_routes_folder()
        self._path = self._default_path

        # Where the teaching session's draft is kept. Empty: beside the
        # library's default folder, not inside it -- a draft is in no
        # catalogue, and it must not move when the library is pointed
        # somewhere else in the middle of a session.
        self.declare_parameter("draft_file", "")
        self._draft_file = (g("draft_file").value or os.path.join(
            os.path.dirname(os.path.abspath(self._default_path)), "teach_draft.yaml"))
        # The session. `_draft` is the Routine being taught, None with no
        # session open; the origin is the routine it was copied from.
        self._draft = None
        self._cursor = -1
        self._origin_name = ""
        self._origin_folder = ""

        self._routines = {}                   # name -> Routine
        # name -> (why, mtime): files that do not hold a routine. Listed, never
        # written over (see the module docstring).
        self._broken = {}
        self._joints = {}                   # name -> position
        self._joints_stamp = None
        self._lock = threading.Lock()

        # One callback at a time on the library, the heartbeat among them (see
        # the module docstring); the arm's joints on their own.
        cb = MutuallyExclusiveCallbackGroup()
        joints_cb = MutuallyExclusiveCallbackGroup()
        self._hb = Heartbeat(self, callback_group=cb)

        # Latched: a panel that opens later gets the list at once instead of
        # sitting blank until something changes.
        self._catalogue_pub = self.create_publisher(
            RoutineCatalogue, "/routine_catalogue",
            LATCHED)
        self._catalogue_seen = None
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10,
                                 callback_group=joints_cb)
        # The tools a routine can be for, and the one fitted. None while
        # tool_manager has not spoken: nothing is judged against a library or
        # a tool nobody has seen. On the library's group: they change what
        # the catalogue says.
        self._library = None                # name -> {"actions", "valid", "tcp_m", "rpy_rad"}
        self._fitted = None
        self.create_subscription(ToolLibrary, "/tool_library", self._on_tool_library,
                                 LATCHED, callback_group=cb)
        self.create_subscription(ToolState, "/tool_state", self._on_tool_state,
                                 LATCHED, callback_group=cb)
        self._log = EventLogger(self).log

        self.create_service(SaveWaypoint, "~/save_waypoint", self._srv_save, callback_group=cb)
        self.create_service(LoadRoutine, "~/load_routine", self._srv_load, callback_group=cb)
        self.create_service(ListRoutines, "~/list_routines", self._srv_list, callback_group=cb)
        self.create_service(EditRoutine, "~/edit_routine", self._srv_edit, callback_group=cb)
        self.create_service(SetLibraryPath, "~/set_library_path", self._srv_set_path,
                            callback_group=cb)
        self.create_service(TeachCommand, "~/teach", self._srv_teach, callback_group=cb)
        self._teach_pub = self.create_publisher(TeachState, "/teach_state", LATCHED)
        self._publish_teach()

        # Every 2 s: cheap, and it is what makes a file edited by hand show up
        # in the list without anybody calling anything.
        self.create_timer(2.0, self._watch_library, callback_group=cb)
        self._publish_catalogue(force=True)

        n = self._rescan()
        self._log(EventLog.LEVEL_INFO,
                  f"routine_manager ready; library {self._path}: {n} routine(s)")


def main(args=None):
    rclpy.init(args=args)
    node = RoutineManager()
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
