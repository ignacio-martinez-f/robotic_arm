# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The node that watches the others, and the bridge to the arm's own safety.

It is the only node that talks to the arm about SAFETY -- the emergency stop in
both directions -- and the only one that decides whether a symptom is a fault.
Everything else reports; this judges; mode_manager is told.

WHY THE JUDGING IS HERE AND NOT IN THE NODES
  A node that raised its own alarms would be setting policy from inside the
  thing being watched, and a single bad reading would stop the arm. Symptoms
  arrive on /node_heartbeat, get debounced against a count, and only then
  become an alarm. A false alarm is not a harmless conservative choice: it
  leaves an operator with a machine that will not move and no fault to find.

WHY IT WATCHES HEARTBEATS AT ALL
  There is no other way to tell an idle node from a wedged one. Both are alive
  in `ps`, both hold their topics open, and a node that has stopped servicing
  anything looks exactly like a node with nothing to do: alive, burning a
  core, answering nothing, while a caller that fires and forgets reads the
  silence as success. When a node's executor stops turning, the timer behind
  its heartbeat stops too, and the silence is the signal.

WHAT IT READS
  /node_heartbeat, /joint_states, /system_state (estop_sw, latched),
  /arm_fault (what the arm says about itself) and /link_state (latched: to
  see the phase LEAVE CONNECTED, and the port, which decides whether the
  button and the faults are simulated).

WHAT IT PUBLISHES
  /link_ok says the arm is reachable. In simulation the arm's stand-in is the
  simulator, so it means /joint_states is arriving. mode_manager gates every
  motion on it (require_link_for_motion) and link_manager waits for it.

  /estop_button carries the state of the PHYSICAL button, latched and ON
  CHANGE, never on a timer: a node repeating "not pressed" twice a second
  would be asserting something it cannot know, and would fight anything else
  driving the topic. Silence means nobody has said otherwise. This node
  publishes it only while it simulates the button (below); over USB and WiFi
  the arm's firmware publishes it.

  /active_alarms, latched: everything that is wrong right now, not only the
  alarm raised. /ui/event_log and /node_heartbeat, like every node.

  /arm_fault, only while it simulates the arm's faults (simulated_arm_faults,
  and no firmware port): what ~/simulate_arm_fault injects. Over USB and WiFi
  the arm's firmware publishes it and this node does not.

WHAT IT SERVES
  ~/expect_restart: whoever is about to restart nodes on purpose says so
  first, and a node that goes quiet inside that window is not an alarm.

  ~/expect_stop/<node>, one per on-demand node: whoever is about to stop that
  node on purpose says so first, and its silence is then forgotten instead
  of reported (see _forget_stopped).

  ~/simulate_estop_button and ~/simulate_arm_fault, the seams. What differs
  between the real arm and the simulator is only who drives the button and
  the faults: the arm's firmware over USB and WiFi, and on the simulator a
  service, so the whole ISO 13850 sequence can be shown without a mushroom
  to twist -- press, watch rearm be refused, release, rearm.

  THE PORT DECIDES WHEN THEY APPLY. simulated_estop_button and
  simulated_arm_faults say whether this install has the seams at all; the
  port in /link_state says when. While it is USB or WiFi the firmware drives
  /estop_button (latched, like this node) and /arm_fault, and no service may
  fake them: a second voice on /estop_button would be software able to
  contradict the mushroom, and faking a RELEASE would clear a physical latch
  from software, which is the one thing the protocol exists to prevent. So on
  those ports this node lets go of /estop_button -- its publisher is
  destroyed, not just silenced, so that its last latched sample is not
  handed to a reader that joins later -- and both services refuse, saying
  why. With the simulator, or with no port, nobody else can drive them, and
  the simulated button takes the topic back in the position it was left in.
  See mode_manager's README.

WHAT IT FORGETS WHEN THE ARM GOES
  What the arm said about itself belongs to the connection it was said over:
  one connection is one session. The moment the phase LEAVES CONNECTED it
  drops the last /arm_fault and the last joint positions, because nobody will
  say FAULT_NONE for a port that is gone. A real arm that still has the fault
  reports it again when it comes back, and that is the one that counts. Only
  on LEAVING CONNECTED: link_manager republishes CONNECTING as its detail
  advances, and a fault reported while the link is still being made must not
  be wiped by the next step of the ladder.

WHAT IT CALLS
  mode_manager/raise_alarm  the alarms this node judges; a cause already
                            raised is sent again only every few bad checks.
  arm_control/estop         the emergency stop and its release, to the arm
                            over USB and WiFi (std_srvs/SetBool).
  arm_control/set_drives    SystemState.drives (a mask) and whether they are
                            armed, forwarded to the arm.
  All three are relative names, resolved against this node's namespace.

WHERE THINGS ARE
  system_watchdog_node.py  this file: the header, the wiring and main.
  alarm_rules.py           pure rules turning readings into alarm tuples;
                           no ROS.
  seams.py                 who drives /estop_button and /arm_fault; the
                           simulated ones.
  readings.py              what is stored from the nodes and the arm;
                           forgetting it.
  arm_bridge.py            the orders to the arm: stop, drives, power cut,
                           retry.
  judging.py               the periodic check; /link_ok; applies alarm_rules.
  notices.py               announced absences: restart window and on-demand
                           stops.
  alarms.py                /active_alarms and raising to mode_manager.

WHAT IT DOES NOT DO
  Forget what is not a reading: the button (latched by whoever drives it)
  and the heartbeats. Clear an alarm in mode_manager: that decision is
  mode_manager's, which keeps the stop and the safety alarms across a Close
  (see its README). Decide which joints to de-energise: that is firmware
  policy.
"""

import threading
import time

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_utils.qos import LATCHED
from arm_interfaces.msg import ArmFault
from barc_interfaces.msg import (ActiveAlarms, EventLog,
                                 Heartbeat as HeartbeatMsg, LinkState,
                                 SystemState)
from barc_interfaces.srv import RaiseAlarm, SetDrives, SimulateFault

from .alarms import AlarmsMixin
from .arm_bridge import ArmBridgeMixin
from .judging import JudgingMixin
from .notices import NoticesMixin
from .readings import ReadingsMixin
from .seams import SeamsMixin


class SystemWatchdog(SeamsMixin, ReadingsMixin, ArmBridgeMixin, JudgingMixin,
                     NoticesMixin, AlarmsMixin, Node):
    """Watches the other nodes and the arm, judges them, and tells
    mode_manager."""

    # ---- Wiring: parameters, publishers, subscriptions, clients, services,
    # timers ----
    def __init__(self):
        super().__init__("system_watchdog")

        # Core nodes must be there; optional ones may simply not have been
        # launched, and alarming on a node nobody asked for teaches an
        # operator that the alarm state means nothing.
        #
        # The distinction is about being ABSENT, not about mattering less: an
        # optional node that WAS running and went quiet is still a crash, and
        # is still reported. Being optional buys silence about never
        # appearing, not about dying.
        #
        # input_router is CORE because it is the only door: without it no
        # command gets in from anybody. link_manager is CORE because without
        # it nobody opens or closes a port.
        self.declare_parameter("core_nodes", [
            "mode_manager", "link_manager", "motion_controller", "input_router"])
        self.declare_parameter("optional_nodes", [
            "routine_manager", "tool_manager"])
        # On-demand nodes are switched on and off while the system runs -- the
        # pad, from the interface's Utilities menu -- so neither never
        # appearing nor going away is a fault in itself. Whoever stops one on
        # purpose
        # says so first through ~/expect_stop/<node>, and its silence is then
        # forgotten; one that goes quiet WITHOUT that notice died on its own
        # and is reported as an optional node is, NOTICE, blocking nothing.
        # gamepad_driver is one because it is a peripheral, and the system
        # works with none connected.
        self.declare_parameter("on_demand_nodes", ["gamepad_driver"])
        # Shown to the operator when a node is gone. RESTARTING THE LAYER, not
        # launching the one node: a node that is wedged rather than dead is
        # still holding its topics, and launching another on top gives two
        # instances fighting over them. One instruction covers both cases and
        # cannot produce that.
        self.declare_parameter("restart_hint", "")
        # How often everything is judged [Hz]. Twice a second is well inside
        # the heartbeat timeout, and /link_ok, republished on every check,
        # stays fresh for link_manager and mode_manager.
        self.declare_parameter("check_rate", 2.0)
        # How long the restart window lasts [s]. It has to cover the layer
        # going down and coming back -- measured, about 16 s -- with room to
        # spare.
        self.declare_parameter("restart_grace", 35.0)
        # Silence after which a node counts as stopped [s]. Heartbeats come
        # every second: three missed is a node that stopped, not one that was
        # slow once.
        self.declare_parameter("heartbeat_timeout", 3.0)
        # Silence of /joint_states after which the link is lost [s].
        # /joint_states runs at hundreds of Hz: a second of silence is
        # already hundreds of missing messages, and waiting longer is not
        # caution.
        self.declare_parameter("joint_state_timeout", 1.0)
        # Time after start during which nothing is judged [s]. launch_barc.sh
        # brings the nodes up several seconds apart, and alarming on a node
        # that has not been launched yet would make the system unusable
        # exactly when it is being started.
        self.declare_parameter("startup_grace", 20.0)
        # Consecutive bad checks before a symptom becomes an alarm. A false
        # alarm leaves an operator with a machine that will not move and no
        # fault to find, so a single bad reading is never enough.
        self.declare_parameter("alarm_debounce", 3)
        # The joints whose travel is checked, in the order of the limits below.
        self.declare_parameter("joint_names", [
            "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"])
        # Travel of each joint [rad], from the URDF.
        self.declare_parameter("joint_limits_lower",
                               [-3.054326, -1.658063, -0.785398,
                                -3.141593, -1.745329, -3.141593])
        self.declare_parameter("joint_limits_upper",
                               [3.054326, 0.383972, 0.785398,
                                3.141593, 1.745329, 3.141593])
        # A joint sitting exactly on its limit is not a fault, hence the
        # margin [rad]: without it, parking the arm against a stop alarms.
        self.declare_parameter("joint_limit_margin", 0.02)
        # Faults the arm can be simulated into reporting, for the same reason
        # the estop button can: so the whole path is exercisable without one.
        # Whether this install has the seam at all; it only applies while the
        # port is not USB or WiFi, where the firmware reports (see the header).
        self.declare_parameter("simulated_arm_faults", True)
        # The same for the stop button, and with the same limit: over USB and
        # WiFi the button is the arm's own. See the header.
        self.declare_parameter("simulated_estop_button", True)

        g = self.get_parameter
        self._core = list(g("core_nodes").value)
        # A node is in one list only. On-demand wins over optional, because
        # its stop has to be announceable, and core over both, because a core
        # node that is simply switched off is still a system that cannot work.
        self._on_demand = [n for n in g("on_demand_nodes").value
                           if n and n not in self._core]
        self._optional = [n for n in g("optional_nodes").value
                          if n and n not in self._on_demand]
        self._expected = self._core + self._optional + self._on_demand
        # On-demand node -> until when (monotonic) its announced stop is
        # awaited. See _forget_stopped.
        self._stopping = {}
        self._restart_hint = g("restart_hint").value
        self._rate = g("check_rate").value
        self._hb_timeout = g("heartbeat_timeout").value
        self._js_timeout = g("joint_state_timeout").value
        self._grace = g("startup_grace").value
        self._debounce = g("alarm_debounce").value
        self._joint_names = list(g("joint_names").value)
        self._lower = list(g("joint_limits_lower").value)
        self._upper = list(g("joint_limits_upper").value)
        self._margin = g("joint_limit_margin").value
        self._simulated_faults = g("simulated_arm_faults").value
        # Last ArmFault, or None if nobody has spoken.
        self._arm_fault = None
        self._simulated_button = g("simulated_estop_button").value

        cb = ReentrantCallbackGroup()

        self._started = time.monotonic()
        self._beats = {}              # node -> (monotonic, status, detail)
        self._js_at = 0.0
        self._joints = {}
        self._state = None
        self._link_ok = False
        self._strikes = {}            # cause -> consecutive bad checks
        self._raised = None           # the cause currently raised, or None
        # Until when (monotonic) an absence is explained.
        self._restart_until = 0.0
        self._restart_began = False   # somebody has been seen leaving
        self._left = set()            # who, inside this window (BACK_FRESH)
        self._estop_commanded = False
        # The power cut this node orders by itself, on a DEENERGISE alarm and
        # outside estop_sw, and whether mode_manager has shown that alarm
        # since: it is released when the alarm goes (_follow_power_cut).
        self._power_cut = False
        self._power_cut_seen = False
        # A STOP the arm has not confirmed: the port to the firmware opened
        # with the stop already on, arm_control was not there, or it did not
        # answer. _check sends it again as soon as arm_control is there.
        self._arm_estop_pending = False
        # The last phase of /link_state, or None while link_manager has not
        # spoken. It serves only to see the phase LEAVE CONNECTED (header).
        self._link_phase = None
        # The port of the last /link_state, or None before the first. Over
        # USB and WiFi the firmware drives the button and the faults.
        self._port = None
        # The button's publisher is swapped from the /link_state callback
        # while a service call may be using it, on another thread.
        self._button_lock = threading.Lock()

        self._link_pub = self.create_publisher(Bool, "/link_ok", 10)
        self._log = EventLogger(self).log

        # Latched: an interface that opens later has to learn what was already
        # wrong, not wait for something to change.
        self._pub_alarms = self.create_publisher(
            ActiveAlarms, "/active_alarms", LATCHED)
        # Latched: a mode_manager that starts later must learn the button is
        # down, and a topic that only speaks on change would leave it
        # believing the arm is safe to move. None while the firmware drives
        # the topic.
        self._button_pub = self.create_publisher(
            Bool, "/estop_button", LATCHED)
        self._button_down = False

        self.create_subscription(HeartbeatMsg, "/node_heartbeat",
                                 self._on_beat, 20, callback_group=cb)
        self.create_subscription(JointState, "/joint_states",
                                 self._on_joints, 10, callback_group=cb)
        # Latched like its publisher, mode_manager: a state is what a reader
        # that starts later needs first.
        self.create_subscription(SystemState, "/system_state",
                                 self._on_state, LATCHED, callback_group=cb)
        self.create_subscription(ArmFault, "/arm_fault",
                                 self._on_arm_fault, 10, callback_group=cb)
        # Latched, with mode_manager's profile and for the same reason:
        # link_manager publishes it only on change, and a VOLATILE reader that
        # arrives late would never learn that the port is open nor when it
        # stops being so.
        self.create_subscription(
            LinkState, "/link_state", self._on_link_state,
            LATCHED, callback_group=cb)

        # Relative, like input_router's clients: resolved against this node's
        # namespace, it stays pointed at mode_manager if both run inside one.
        self._alarm_cli = self.create_client(
            RaiseAlarm, "mode_manager/raise_alarm", callback_group=cb)
        # The emergency stop's way to the arm over USB and WiFi: arm_control
        # is the only node that talks to the firmware. Relative for the same
        # reason as the one above.
        self._arm_estop_cli = self.create_client(
            SetBool, "arm_control/estop", callback_group=cb)
        # The drives' way, the same: SystemState.drives (a mask),
        # forwarded to arm_control's ~/set_drives (_command_arm_drives).
        self._arm_drives_cli = self.create_client(
            SetDrives, "arm_control/set_drives", callback_group=cb)
        # (mask, armed) last forwarded: SystemState.drives and drives_enabled.
        self._drives_commanded = (0, False)

        # Whoever is going to restart the layer says so BEFORE killing
        # anything.
        self.create_service(Trigger, "~/expect_restart",
                            self._srv_expect_restart, callback_group=cb)
        # And whoever is going to stop an on-demand node, one service each:
        # a Trigger carries no argument, and the name in the service is what
        # says which node the notice is for.
        for name in self._on_demand:
            self.create_service(
                Trigger, f"~/expect_stop/{name}",
                lambda req, res, name=name: self._srv_expect_stop(name, res),
                callback_group=cb)

        if self._simulated_button:
            self.create_service(SetBool, "~/simulate_estop_button",
                                self._srv_simulate_button, callback_group=cb)
        if self._simulated_faults:
            self._fault_pub = self.create_publisher(ArmFault, "/arm_fault", 10)
            # NOT WIRED IN. Nothing in this workspace calls this service. It is
            # meant to be called by hand to exercise the fault path. Missing: a
            # caller (a button on the screen or a test that raises each fault).
            self.create_service(SimulateFault, "~/simulate_arm_fault",
                                self._srv_simulate_fault, callback_group=cb)

        self.create_timer(1.0 / self._rate, self._check, callback_group=cb)

        # It watches itself like any other node: a watchdog that did not
        # heartbeat would be the one process nobody notices dying.
        self._hb = Heartbeat(self, callback_group=cb)
        self._log(EventLog.LEVEL_INFO,
                  f"system_watchdog ready; watching {len(self._core)} core "
                  f"node(s) and {len(self._optional)} optional, "
                  f"{self._grace:.0f} s of grace at startup"
                  + ("; stop button SIMULATED" if self._simulated_button else "")
                  + ("; arm faults SIMULABLE" if self._simulated_faults else ""))

    # Responsibilities, one file each:
    #   seams.py       the simulated button and faults; who drives them by port
    #   readings.py    heartbeats, joint states, arm faults, link state
    #   arm_bridge.py  /system_state to the arm: stop, drives, power cut, retry
    #   judging.py     _check, /link_ok, and the rules of alarm_rules.py
    #   notices.py     expect_restart and expect_stop
    #   alarms.py      /active_alarms and raising to mode_manager


def main(args=None):
    rclpy.init(args=args)
    node = SystemWatchdog()
    executor = MultiThreadedExecutor()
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
