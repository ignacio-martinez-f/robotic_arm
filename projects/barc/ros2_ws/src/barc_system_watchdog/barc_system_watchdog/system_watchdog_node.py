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
from barc_interfaces.msg import (ActiveAlarms, Alarm, EventLog,
                                 Heartbeat as HeartbeatMsg, LinkState,
                                 SystemState)
from barc_interfaces.srv import RaiseAlarm, SetDrives, SimulateFault


# A re-raise of the same cause goes out once every this many bad checks: it
# keeps the alarm true while the condition holds without burying the log.
RERAISE_EVERY = 20

# How recent every node's last heartbeat has to be for a restart to count as
# over: a beat and a half of barc_utils.heartbeat's one-second period. A node killed
# with the others shows up here within 1.5 s, long before the heartbeat
# timeout would call it silent (see _check).
BACK_FRESH = 1.5

# How long arm_control may take to answer an order of the emergency stop [s].
# It answers as soon as the order has gone out towards the firmware, in
# milliseconds; a second without an answer is a node that is not there or not
# turning, and saying so then beats waiting on it.
ARM_ESTOP_TIMEOUT = 1.0
# Every driver on (arm_interfaces/Drives.DRIVES_ALL): the arming, or all six on
# by hand with the arm DISABLED. Only for the log's words: armed is
# mode_manager's state (SystemState.drives_enabled), not this mask.
ALL_DRIVERS = 63


class SystemWatchdog(Node):

    def __init__(self):
        super().__init__("system_watchdog")

        # Core nodes must be there; optional ones may simply not have been
        # launched, and alarming on a node nobody asked for teaches an operator
        # that the alarm state means nothing.
        #
        # The distinction is about being ABSENT, not about mattering less: an
        # optional node that WAS running and went quiet is still a crash, and is
        # still reported. Being optional buys silence about never appearing, not
        # about dying.
        #
        # input_router is CORE because it is the only door: without it no
        # command gets in from anybody. link_manager is CORE because without
        # it nobody opens or closes a port.
        self.declare_parameter("core_nodes", [
            "mode_manager", "link_manager", "motion_controller", "input_router"])
        self.declare_parameter("optional_nodes", [
            "routine_manager", "tool_manager"])
        # On-demand nodes are switched on and off while the system runs -- the
        # pad, from the interface's Extras menu -- so neither never appearing
        # nor going away is a fault in itself. Whoever stops one on purpose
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
        # How often everything is judged. Twice a second is well inside the
        # heartbeat timeout, and /link_ok, republished on every check, stays
        # fresh for link_manager and mode_manager.
        self.declare_parameter("check_rate", 2.0)
        # How long the restart window lasts. It has to cover the layer going
        # down and coming back -- measured, about 16 s -- with room to spare.
        self.declare_parameter("restart_grace", 35.0)
        # Heartbeats come every second: three missed is a node that stopped,
        # not one that was slow once.
        self.declare_parameter("heartbeat_timeout", 3.0)
        # /joint_states runs at hundreds of Hz: a second of silence is already
        # hundreds of missing messages, and waiting longer is not caution.
        self.declare_parameter("joint_state_timeout", 1.0)
        # Nothing is judged during startup: launch_barc.sh brings the nodes up
        # several seconds apart, and alarming on a node that has not been
        # launched yet would make the system unusable exactly when it is being
        # started.
        self.declare_parameter("startup_grace", 20.0)
        # Consecutive bad checks before a symptom becomes an alarm. A false
        # alarm leaves an operator with a machine that will not move and no
        # fault to find, so a single bad reading is never enough.
        self.declare_parameter("alarm_debounce", 3)
        # The joints whose travel is checked, in the order of the limits below.
        self.declare_parameter("joint_names", [
            "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"])
        # From the URDF.
        self.declare_parameter("joint_limits_lower",
                               [-3.054326, -1.658063, -0.785398,
                                -3.141593, -1.745329, -3.141593])
        self.declare_parameter("joint_limits_upper",
                               [3.054326, 0.383972, 0.785398,
                                3.141593, 1.745329, 3.141593])
        # A joint sitting exactly on its limit is not a fault, hence the
        # margin: without it, parking the arm against a stop alarms.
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
        self._arm_fault = None        # last ArmFault, or None if nobody has spoken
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
        self._restart_until = 0.0     # until when (monotonic) an absence is explained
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
        # down, and a topic that only speaks on change would leave it believing
        # the arm is safe to move. None while the firmware drives the topic.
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
        # The drives' way, the same: SystemState.drives (a mask, contract 2),
        # forwarded to arm_control's ~/set_drives (_command_arm_drives).
        self._arm_drives_cli = self.create_client(
            SetDrives, "arm_control/set_drives", callback_group=cb)
        # (mask, armed) last forwarded: SystemState.drives and drives_enabled.
        self._drives_commanded = (0, False)

        # Whoever is going to restart the layer says so BEFORE killing anything.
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

    # ------------------------------------------------------------------
    # The physical button
    # ------------------------------------------------------------------
    def _srv_simulate_button(self, req, res):
        """Drive /estop_button by hand, standing in for the mushroom.

        The seam that makes the whole safety sequence demonstrable without
        hardware. Over USB and WiFi this service refuses, saying why -- the
        firmware drives the topic -- and that is deliberate: engaging a stop
        from software is harmless, but RELEASING one would clear a physical
        latch from a screen, which is precisely what ISO 13850 forbids and
        what the asymmetry in mode_manager.rearm is built to stop.
        """
        why = self._not_simulated("the stop button")
        if why:
            res.success, res.message = False, why
            return res
        self._set_button(req.data)
        res.success = True
        res.message = ("stop button (simulated) PRESSED" if req.data
                       else "stop button (simulated) released")
        return res

    def _set_button(self, down: bool):
        with self._button_lock:
            if down == self._button_down or self._button_pub is None:
                return
            self._button_down = down
            self._button_pub.publish(Bool(data=down))
        self._log(EventLog.LEVEL_ERROR if down else EventLog.LEVEL_WARN,
                  "stop button PRESSED" if down
                  else "stop button released; the arm is disarmed")

    # ------------------------------------------------------------------
    # Who drives the button and the faults
    # ------------------------------------------------------------------
    def _real_port(self, port=None):
        """The port's name if the firmware drives them over it, else ''."""
        port = self._port if port is None else port
        return {LinkState.USB: "USB", LinkState.WIFI: "WiFi"}.get(port, "")

    def _not_simulated(self, what):
        """Why `what` cannot be simulated now, or '' if it can."""
        name = self._real_port()
        if name:
            return (f"{what} is the arm's own over {name}: its firmware "
                    "reports it, and it is not simulated")
        return ""

    def _follow_port(self, port):
        """Hand /estop_button over to the firmware, or take it back.

        Over USB and WiFi the publisher is destroyed, so its latched sample
        goes with it; back on the simulator or no port it is created again and
        the simulated button republished as it was left.
        """
        before, now = self._real_port(), self._real_port(port)
        self._port = port
        if now and not before and self._arm_stop_wanted():
            # The stop was put on before there was a firmware to send it to.
            self._arm_estop_pending = True
        if bool(before) == bool(now):
            return
        if self._simulated_button:
            with self._button_lock:
                if now and self._button_pub is not None:
                    self.destroy_publisher(self._button_pub)
                    self._button_pub = None
                elif not now and self._button_pub is None:
                    self._button_pub = self.create_publisher(
                        Bool, "/estop_button", LATCHED)
                    self._button_pub.publish(Bool(data=self._button_down))
        if now:
            self._log(EventLog.LEVEL_INFO,
                      f"over {now} the stop button and the arm faults come "
                      "from the arm's firmware: not simulated")
        elif self._simulated_button or self._simulated_faults:
            self._log(EventLog.LEVEL_INFO,
                      "without the arm's firmware, the stop button and the "
                      "arm faults are simulated again")

    # ------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------
    def _on_beat(self, msg: HeartbeatMsg):
        self._beats[msg.node] = (time.monotonic(), msg.status, msg.detail)

    def _on_joints(self, msg: JointState):
        self._js_at = time.monotonic()
        for name, pos in zip(msg.name, msg.position):
            self._joints[name] = pos

    def _on_arm_fault(self, msg: ArmFault):
        """What the arm says about itself.

        Stored, not judged: the mapping from fault to alarm is a table, because
        the decision of WHICH fault this is was already made where the sensor
        is. Re-deciding it here would be a second opinion that is wrong exactly
        when it matters.
        """
        self._arm_fault = msg if msg.fault != ArmFault.FAULT_NONE else None

    def _on_link_state(self, msg: LinkState):
        """Follow the port, and forget what the arm said when its connection ends.

        The port decides who drives /estop_button and /arm_fault
        (_follow_port, and the header).

        WHAT IT DOES: on the way OUT of CONNECTED -- to LINK_LOST,
        DISCONNECTING or anything else -- it drops the last /arm_fault and the
        last joint positions: nobody will say FAULT_NONE for a port that is
        gone, and a fault kept with no expiry would stay in /active_alarms in
        NO_PORT and come back on reconnecting, in a session where nobody
        reported it.

        WHAT IT DOES NOT DO: forget on every phase other than CONNECTED. The
        CONNECTING phase is republished as its detail advances, and a fault
        the arm reports while the link is still being made would be wiped by
        the next step. Nor does it touch mode_manager's alarm: whether the
        alarm itself survives the Close is decided there, where the stop and
        the safety alarms are kept.

        The joint positions go for the same reason as the fault. They are a
        reading from the arm, and a joint left past its travel would keep
        re-raising JOINT_LIMIT from the old session's last sample, in NO_PORT,
        every RERAISE_EVERY checks.
        """
        self._follow_port(msg.port)
        leaving = (self._link_phase == LinkState.PHASE_CONNECTED
                   and msg.phase != LinkState.PHASE_CONNECTED)
        self._link_phase = msg.phase
        if not leaving:
            return
        if self._arm_fault is not None:
            joint = f", {self._arm_fault.joint}" if self._arm_fault.joint else ""
            self._log(EventLog.LEVEL_INFO,
                      "forgetting the arm fault of the session that ends "
                      f"({self._arm_fault.fault}{joint}): if it persists, the "
                      "arm will report it again when it comes back")
        self._arm_fault = None
        self._joints = {}

    def _on_state(self, msg: SystemState):
        self._state = msg
        cut_over = self._follow_power_cut(msg)
        # The other half of the estop protocol: a virtual stop is COMMANDED by
        # watching estop_sw here, not by a service call. Going through the state
        # topic is what keeps the hardware and the reported state from
        # disagreeing -- if the GUI could de-energise the arm without
        # mode_manager knowing, the two would drift apart in the one situation
        # where they must not.
        if msg.estop_sw != self._estop_commanded:
            self._estop_commanded = msg.estop_sw
            # Rearming does not undo a power cut whose alarm still stands.
            if msg.estop_sw or not self._power_cut:
                self._command_arm_estop(msg.estop_sw)
        elif cut_over and not msg.estop_sw:
            self._command_arm_estop(False)
        # The drives, the same way: commanded by watching the drivers ordered
        # on (SystemState.drives: all when armed, none when disarmed, another
        # mask after one changed by hand, all six too) and whether that is the
        # arming (drives_enabled: energised is not armed). Off by a stop needs
        # no order of its own (the stop cuts them), but it is sent all the
        # same, so the firmware keeps them off after the release.
        drives = (msg.drives, bool(msg.drives_enabled))
        if drives != self._drives_commanded:
            self._drives_commanded = drives
            self._command_arm_drives(*drives)

    def _follow_power_cut(self, msg):
        """Whether the power cut of a DEENERGISE alarm has just ended.

        It ends when mode_manager stops showing the alarm (cleared, or dropped
        with the port) after having shown it, or on a rearm. Having shown it
        first matters: a state published before mode_manager took the alarm
        would otherwise release the arm right after cutting it.
        """
        if not self._power_cut:
            return False
        if msg.alarm_severity == SystemState.SEVERITY_DEENERGISE:
            self._power_cut_seen = True
            return False
        rearmed = self._estop_commanded and not msg.estop_sw
        if not (self._power_cut_seen or rearmed):
            return False
        self._power_cut = self._power_cut_seen = False
        return True

    def _arm_stop_wanted(self):
        """Whether the arm should be held stopped: estop_sw, or a power cut."""
        return self._estop_commanded or self._power_cut

    def _retry_arm_estop(self):
        """Send again a STOP the arm has not confirmed, once it can be.

        An arm_control that is not there -- not started yet on a port just
        opened, or restarting -- starts with no stop of its own, so its
        absence is enough to send the stop again when it comes back.
        """
        if not (self._real_port() and self._arm_stop_wanted()):
            self._arm_estop_pending = False
            return
        if not self._arm_estop_cli.service_is_ready():
            self._arm_estop_pending = True
            return
        if self._arm_estop_pending:
            self._arm_estop_pending = False
            self._command_arm_estop(True, again=True)

    # ------------------------------------------------------------------
    # The bridge to the arm
    # ------------------------------------------------------------------
    def _command_arm_estop(self, engage: bool, again=False):
        """Tell the arm to de-energise and stop, or release it.

        THE SEAM. On the real arm the order has to reach the firmware, which
        does what the physical button does in hardware: brake every joint at
        its maximum deceleration (not along the path), empty its ring, cut
        the drivers but J2, J3 and J5, and stay stopped until released.
        Over USB and WiFi it goes through arm_control's ~/estop, because
        arm_control is the only node that talks to the firmware; it sends the
        order as arm_interfaces/Estop and repeats it while it holds. In
        simulation there is nothing to send it to, so it is logged and no
        more.

        It never blocks: the call goes out with call_async, and the line is
        written when arm_control answers, or ARM_ESTOP_TIMEOUT later saying it
        did not. Unanswered, the MOTION still stops: motion_controller holds
        the arm on the estop edge, and mode_manager refuses every motion until
        the rearm. The power cut waits: _check sends the STOP again as soon as
        arm_control is there, for as long as the stop stands, and `again`
        keeps those retries quiet until one is answered. A release that goes
        unanswered leaves the arm stopped, and arm_control refuses every goal
        saying so until the next stop and rearm.

        The order says STOP. It does not say which joints to de-energise -- that
        is firmware policy and must never travel as a ROS message. J2, J3 and J5
        hold the arm against gravity, and a stale config that dropped them would
        turn a safety stop into a fall.
        """
        what = "STOP" if engage else "stop release"
        name = self._real_port()
        if not name:
            self._log(EventLog.LEVEL_WARN,
                      f"[sim] would be sent to the arm: {what} (no firmware "
                      "connected)")
            return
        if not self._arm_estop_cli.service_is_ready():
            self._arm_estop_unanswered(what, name, engage, again)
            return
        future = self._arm_estop_cli.call_async(SetBool.Request(data=engage))
        # The answer and the timeout race on different threads; the first one
        # writes the line and the other one stays quiet.
        claimed = threading.Lock()

        def answered(fut):
            if fut.cancelled() or not claimed.acquire(blocking=False):
                return
            res = fut.result()
            if res is None or not res.success:
                if engage:
                    self._arm_estop_pending = True
                if again:
                    return
                why = res.message if res is not None else "no answer"
                self._log(EventLog.LEVEL_WARN,
                          f"{what} not sent to the arm over {name}: {why}")
            elif engage:
                self._log(EventLog.LEVEL_WARN, f"{what} sent to the arm over {name}")
            else:
                self._log(EventLog.LEVEL_INFO, f"{what} sent to the arm over {name}")

        def expired():
            if future.done() or not claimed.acquire(blocking=False):
                return
            self._arm_estop_cli.remove_pending_request(future)
            self._arm_estop_unanswered(what, name, engage, again)

        future.add_done_callback(answered)
        timer = threading.Timer(ARM_ESTOP_TIMEOUT, expired)
        timer.daemon = True
        timer.start()

    def _command_arm_drives(self, mask: int, armed: bool = False):
        """Turn the arm's drivers on or off, as mode_manager's state says.

        The stop's seam (_command_arm_estop), for the power-on protocol and
        for one driver by hand: over USB and WiFi to arm_control's
        ~/set_drives, which sends arm_interfaces/Drives (a mask); in the
        simulator logged and no more. Not retried: a refusal or no answer is
        logged, and with the drives off the arm does not follow the HOME that
        comes next -- motion_controller's goal fails, saying so, and the
        operator disables and enables again.
        """
        if mask == ALL_DRIVERS and armed:
            what = "drives on"
        elif mask == ALL_DRIVERS:
            what = "every driver on by hand"
        elif mask == 0:
            what = "drives off"
        else:
            on = ", ".join(f"J{j + 1}" for j in range(6) if mask & (1 << j))
            what = f"drivers {on} on, the rest off"
        name = self._real_port()
        if not name:
            self._log(EventLog.LEVEL_INFO,
                      f"[sim] would be sent to the arm: {what} (no firmware connected)")
            return
        if not self._arm_drives_cli.service_is_ready():
            self._log(EventLog.LEVEL_WARN,
                      f"{what} not sent to the arm over {name}: arm_control is not "
                      "answering")
            return

        def answered(fut):
            res = fut.result()
            if res is None or not res.success:
                why = res.message if res is not None else "no answer"
                self._log(EventLog.LEVEL_WARN,
                          f"{what} not sent to the arm over {name}: {why}")
            else:
                self._log(EventLog.LEVEL_INFO, f"{what} sent to the arm over {name}")

        self._arm_drives_cli.call_async(
            SetDrives.Request(mask=mask, armed=armed)).add_done_callback(answered)

    def _arm_estop_unanswered(self, what, name, engage, again=False):
        if engage:
            self._arm_estop_pending = True
        if again:
            return
        if engage:
            then = "the motion is held through motion_controller"
        else:
            then = "the arm stays stopped: stop and rearm again"
        self._log(EventLog.LEVEL_WARN,
                  f"{what} not sent to the arm over {name}: arm_control did not "
                  f"answer; {then}")

    # ------------------------------------------------------------------
    # Judging
    # ------------------------------------------------------------------
    def _check(self):
        """One check: publish /link_ok, report everything, raise the worst.

        Worst first: the arm being outside its travel outranks a node being
        quiet, because one is about the machine and the other about the
        software watching it. Tipping outranks everything: it is the one fault
        where waiting for another check to agree costs more than being wrong.

        All checks run and are listed: a short circuit would hide every fault
        behind the first. What gets RAISED is still the first in this order --
        whether the arm may move is decided by priority -- but what gets
        REPORTED on /active_alarms is everything.
        """
        now = time.monotonic()
        starting = (now - self._started) < self._grace

        self._update_link(now)
        self._retry_arm_estop()

        if starting:
            self._hb.busy("startup grace period")
            return

        self._forget_stopped(now)
        arm = self._check_arm_fault()
        limits = self._check_joint_limits()
        nodes = self._check_nodes(now)

        # EVERYTHING is published, during a restart too: the window silences
        # the alarm, not the fact... except the nodes being restarted. A node
        # quiet inside the window, or back from it and still settling (the
        # relaunched motion_controller says "no /system_state" until the
        # latched state reaches it), is not a fact yet: listing it would put
        # "stopped responding" on every screen for the seconds between its
        # kill and its first heartbeat -- after every Close, link_manager
        # says NO_PORT before the relaunched tool_manager beats. If it does
        # not come back, or does not settle, the window expires and it is
        # listed, and raised, as ever. `nodes` keeps them: whether somebody
        # has left is what tells when the restart began and ended (below).
        restarting = self._restarting(now)
        if restarting:
            self._left.update(
                name for name in self._expected if name in self._beats
                and now - self._beats[name][0] > BACK_FRESH)
        shown = (self._check_nodes(now, restarted=self._left) if restarting
                 else nodes)
        active = [f for f in (arm, limits, shown) if f is not None]
        self._publish_alarms(active)

        if restarting:
            if self._quiet(now, self._hb_timeout):
                # Somebody has gone: the restart is really under way. Gone,
                # not unhappy: a node that says it is degraded is still there,
                # and taking that for a departure would let the window close
                # as soon as it recovers, before anybody was killed.
                self._restart_began = True
            elif (self._restart_began and nodes is None
                  and not self._quiet(now, BACK_FRESH)):
                # And they are all back: it is over, and there is no reason to
                # stay blind for the rest of the window. The window is a limit
                # of patience, not a duration: running it out would turn every
                # restart into half a minute in which a node can really die
                # with nobody saying so.
                #
                # Somebody has to have been SEEN leaving before the restart
                # counts as finished. Whoever gives notice does so BEFORE
                # killing, so in those first seconds everybody is still alive:
                # without this condition the window would close by itself
                # before what it came to cover began, and the alarm would come
                # anyway.
                #
                # And "all back" is judged on BACK_FRESH, not on the
                # heartbeat timeout. The nodes of one restart are killed
                # together and come back one by one: with the timeout, the
                # first to beat again would close the window while the last
                # beat of the one still starting is younger than the timeout,
                # and that one would read as "stopped responding" a moment
                # later, with the window already shut.
                self._restart_until = 0.0
                self._restart_began = False
                self._left.clear()
                self._log(EventLog.LEVEL_INFO,
                          "the layer is back; watching again")

        if self._restarting(now) and nodes is not None:
            # Somebody said they were going to restart the layer, so a node
            # going quiet is explained. Without this the remedy for one alarm
            # would cause another: restarting kills the nodes, the watchdog
            # misses them and raises a HALT that blocks the arm right after
            # fixing it. Measured, not assumed.
            #
            # Only the nodes go quiet. Tipping or a joint out of its travel
            # during a restart is still tipping and a joint out of its travel:
            # somebody restarting software does not explain the arm falling.
            active = [f for f in (arm, limits) if f is not None]

        fault = active[0] if active else None

        if fault is None:
            self._strikes.clear()
            if self._raised is not None:
                # Deliberately NOT calling clear_alarm. The condition going away
                # is not the operator having seen it: they clear it, and if it
                # is still there this node raises it again on the next check.
                self._log(EventLog.LEVEL_INFO,
                          "the cause of the alarm is gone; it is still to be "
                          "cleared")
                self._raised = None
            self._hb.ok()
            return

        cause, severity, detail, action = fault
        self._hb.degraded(detail)
        self._strikes[cause] = self._strikes.get(cause, 0) + 1
        if self._strikes[cause] < self._debounce:
            return
        self._raise(cause, severity, detail, action)

    def _update_link(self, now):
        """/link_ok: is the arm talking.

        In simulation the arm's stand-in is the simulator, so this is whether
        /joint_states is arriving. Not debounced against a count: at 200 Hz, a
        second of silence is already two hundred missing messages, and waiting
        longer to admit the arm is gone is not caution.
        """
        fresh = self._js_at > 0 and (now - self._js_at) < self._js_timeout
        if fresh == self._link_ok:
            self._link_pub.publish(Bool(data=self._link_ok))
            return
        self._link_ok = fresh
        self._link_pub.publish(Bool(data=fresh))
        self._log(EventLog.LEVEL_INFO if fresh else EventLog.LEVEL_ERROR,
                  "link to the arm restored" if fresh
                  else "lost the link to the arm: no /joint_states arriving")

    def _check_arm_fault(self):
        """Turn what the arm reported into the alarm the system understands.

        A table, not a judgement. The measurement, the threshold and the
        decision all happened at the sensor; repeating any of that here would
        be guessing at a number this node does not have.

        FAULT_TILT_CRITICAL is the only entry that cuts power, and the only one
        in the whole system: past the tipping point the assembly is going over
        on gravity, holding position is a fiction, and the motors being
        back-driven is how they break. Every other fault stops the arm and
        leaves it holding, because a lost encoder endangers the machine and
        nobody else.
        """
        f = self._arm_fault
        if f is None:
            return None
        joint = f" (joint_{f.joint})" if f.joint else ""
        table = {
            ArmFault.FAULT_TILT_WARN: (
                SystemState.ALARM_TILT, SystemState.SEVERITY_HALT,
                "the base is off level",
                "level the base and clear the alarm"),
            ArmFault.FAULT_TILT_CRITICAL: (
                SystemState.ALARM_TILT, SystemState.SEVERITY_DEENERGISE,
                "THE BASE IS TIPPING",
                "stand clear, straighten the arm and rearm it"),
            ArmFault.FAULT_ENCODER_LOST: (
                SystemState.ALARM_ENCODER_LOST, SystemState.SEVERITY_HALT,
                f"no encoder reading{joint}",
                "check that joint's encoder connector"),
            ArmFault.FAULT_ENCODER_BUS: (
                SystemState.ALARM_ENCODER_BUS, SystemState.SEVERITY_HALT,
                "the encoder bus is not answering",
                "check the bus and the node that reads the encoders"),
            ArmFault.FAULT_DRIVER: (
                SystemState.ALARM_DRIVER_FAULT, SystemState.SEVERITY_HALT,
                f"driver de-energised for no reason{joint}",
                "check that driver's power supply and enable"),
            ArmFault.FAULT_FOLLOWING: (
                SystemState.ALARM_ENCODER_MISMATCH, SystemState.SEVERITY_HALT,
                f"a joint does not follow its order{joint}",
                "check that joint's motor, driver and coupling, then rearm"),
        }
        entry = table.get(f.fault)
        if entry is None:
            return (SystemState.ALARM_OTHER, SystemState.SEVERITY_HALT,
                    f"the arm reports an unknown fault ({f.fault}){joint}",
                    "check the firmware log")
        # The words are this node's: ArmFault carries no text since the
        # contract's version 2 (fixed sizes for the firmware).
        return entry

    def _srv_simulate_fault(self, req, res):
        """Make the arm report a fault, standing in for the firmware.

        The same seam as the estop button, and there for the same reason: the
        whole path -- fault, severity, what it does to a routine in flight -- has
        to be exercisable before there is an arm to break. Over USB and WiFi
        the faults are the firmware's, and this refuses.
        """
        why = self._not_simulated("an arm fault")
        if why:
            res.success, res.message = False, why
            return res
        msg = ArmFault()
        msg.fault = req.fault
        msg.joint = req.joint
        self._fault_pub.publish(msg)
        res.success = True
        res.message = ("the arm stops reporting faults" if not req.fault
                       else f"the arm reports fault {req.fault}")
        return res

    def _check_joint_limits(self):
        if not self._joints:
            return None
        # Before the first HOME since enabling the soft limits are not
        # applied: the real arm whose drives were off rests where it fell,
        # often past one, and that HOME is what brings it back
        # (SystemState.homed). From that HOME on, out of its travel is an alarm.
        st = self._state
        if st is not None and not st.homed:
            return None
        for i, name in enumerate(self._joint_names):
            if name not in self._joints:
                continue
            q = self._joints[name]
            lo = self._lower[i] - self._margin
            hi = self._upper[i] + self._margin
            if q < lo or q > hi:
                deg = q * 57.29577951308232
                # HALT: where the arm is cannot be trusted now, so it stops
                # where it is rather than carrying on to a point computed from a
                # model that has stopped matching the machine.
                return (SystemState.ALARM_JOINT_LIMIT, SystemState.SEVERITY_HALT,
                        f"{name} outside its travel: {deg:.1f} degrees",
                        "move the joint back inside its travel and clear the "
                        "alarm")
        return None

    def _check_nodes(self, now, restarted=None):
        """Missing or unhappy nodes.

        A node that never appeared is reported differently from one that stopped:
        the first is usually somebody who did not launch it, the second is a
        node that died or wedged, and sending an operator looking for the wrong
        one wastes the time an alarm is supposed to save.

        The detail of a degraded alarm is "<node>: <detail>", one per node
        joined with "; ": mode_manager tells link_manager's own apart by it.

        `restarted` is given while the expect_restart window is open (see
        _check): the nodes seen leaving inside it. Then no node that stopped
        beating is listed, and none of those is listed as degraded.
        """
        silent, missing, degraded, degraded_names = [], [], [], []
        for name in self._expected:
            beat = self._beats.get(name)
            if beat is None:
                if name in self._core:
                    missing.append(name)
            elif now - beat[0] > self._hb_timeout:
                if restarted is None:
                    silent.append(name)
            elif beat[1] == HeartbeatMsg.STATUS_DEGRADED:
                if restarted is not None and name in restarted:
                    continue
                degraded.append(f"{name}: {beat[2]}")
                degraded_names.append(name)

        # A node going quiet is BLOCK, not HALT. Nothing about the arm has
        # changed -- its position is still trustworthy -- so refusing new work
        # is enough, and clamping it between two taught points because the
        # gripper manager died would be the sort of over-reaction that teaches
        # operators to ignore alarms. The exception is the node that MOVES the
        # arm: with it gone, nothing is driving anything and stopping is moot,
        # but saying HALT keeps the reported state honest.
        #
        # AND LOSING AN OPTIONAL NODE ONLY WARNS, an on-demand one included
        # when it dies without notice. It holds no privilege over the
        # arm: a screen or a pendant that goes away takes nothing with it --
        # closing the interface's window stops nothing. Blocking on it would
        # make closing the GUI leave the arm refusing every command, which is
        # both a lie about the danger and the fastest way to teach an operator
        # that alarms are noise. It is still reported, with the same detail,
        # so the disappearance is never silent.
        restart = "restart the application layer"
        if self._restart_hint:
            restart += f": {self._restart_hint}"

        if silent:
            core_silent = [n for n in silent if n in self._core]
            if "motion_controller" in core_silent:
                severity = SystemState.SEVERITY_HALT
            elif core_silent:
                severity = SystemState.SEVERITY_BLOCK
            else:
                severity = SystemState.SEVERITY_NOTICE
            action = (restart + ", and check its log" if core_silent
                      else "it blocks nothing; launch it again whenever you "
                           "like")
            return (SystemState.ALARM_OTHER, severity,
                    "stopped responding: " + ", ".join(silent), action)
        if missing:
            return (SystemState.ALARM_OTHER, SystemState.SEVERITY_BLOCK,
                    "not running: " + ", ".join(missing),
                    restart)
        if degraded:
            # The reporting node judged its own symptom no further than saying
            # it exists, so this is BLOCK: enough to stop new work, not enough
            # to interrupt what is already running on a node's own say-so.
            #
            # UNLESS THEY ARE ALL link_manager's, which is then NOTICE.
            # link_manager only declares itself degraded in LINK_LOST, while it
            # relaunches a piece of the port that died (move_group, with the
            # simulator), and that already blocks by its own path: mode_manager
            # goes to DISCONNECTED and withdraws the permissions until
            # /link_state is CONNECTED again. Making it BLOCK as well would
            # block nothing more and would leave the alarm LATCHED, because
            # this node does not call clear_alarm when the cause goes: on
            # recovering the link the mode would go from DISCONNECTED to ALARM
            # "link_manager: ..." with /active_alarms already empty, a stop
            # with no cause to find. NOTICE still says it, in the same words,
            # and the mode goes back to IDLE on reconnecting.
            #
            # ALL, not some: another node degraded in the same list is a
            # symptom DISCONNECTED does not cover, and still sends BLOCK.
            if all(n == "link_manager" for n in degraded_names):
                severity = SystemState.SEVERITY_NOTICE
            else:
                severity = SystemState.SEVERITY_BLOCK
            return (SystemState.ALARM_OTHER, severity,
                    "; ".join(degraded),
                    "check the detail from the node reporting it")
        return None

    # ------------------------------------------------------------------
    # The restart window
    # ------------------------------------------------------------------
    def _srv_expect_restart(self, req, res):
        """Notice that the layer is about to be restarted.

        Called by whoever is about to kill nodes on purpose. It does not turn
        the watching off: the conditions are still seen and published, the
        only thing that does not happen is an absent node becoming an alarm
        while the window lasts. It is also what tells closing a window apart
        from a crash: this node cannot see the difference by itself, so it
        has to be told.

        The deadline is a LIMIT OF PATIENCE, not a duration: the window closes
        by itself as soon as everybody beats again. Running it out would turn
        every restart into half a minute in which a node can really die with
        nobody saying so.

        And if nobody leaves, or leaves and does not come back, it EXPIRES
        after restart_grace seconds: from then on an absent core node is an
        alarm again. It is the net for whoever gives notice and then kills
        nobody, or kills and does not relaunch.

        THE DEADLINE IS KEPT IN time.monotonic(), the clock _check measures
        `now` with. On the ROS clock -- wall time in seconds since 1970 here,
        or whatever Gazebo says under use_sim_time -- the comparison with
        seconds since boot would come out true for ever, and the window would
        close only on seeing somebody leave and come back. At a start from the
        desktop icon the notice arrives during the startup grace and nobody
        is seen leaving, so a core node could then die unreported for the
        rest of the session. test/test_restart_window.py pins it.
        """
        grace = self.get_parameter("restart_grace").value
        if not self._restarting(time.monotonic()):
            # A notice inside an open window extends it and keeps who left:
            # they are still part of a restart that has not ended.
            self._left = set()
        self._restart_until = time.monotonic() + grace
        self._restart_began = False
        self._log(EventLog.LEVEL_INFO,
                  f"restart announced: {grace:.0f} s without alarming on "
                  "absent nodes")
        res.success, res.message = True, "notice received"
        return res

    # ------------------------------------------------------------------
    # On-demand nodes
    # ------------------------------------------------------------------
    def _srv_expect_stop(self, name, res):
        """Notice that the on-demand node `name` is about to be stopped.

        Switching the pad off from the interface is an order, not a crash, and
        this node cannot tell the two apart by itself: both are a heartbeat
        that stops. So whoever stops it says so first, as with expect_restart,
        and the silence that follows is forgotten instead of reported.

        The notice lasts restart_grace seconds, a limit of patience like the
        restart window's: a stop that was announced and never happened leaves
        the node watched as ever once it runs out.
        """
        grace = self.get_parameter("restart_grace").value
        self._stopping[name] = time.monotonic() + grace
        res.success, res.message = True, "notice received"
        return res

    def _forget_stopped(self, now):
        """Forget the on-demand nodes that went quiet after their notice.

        Forgotten means dropped from the heartbeats, as if it had never
        beaten: a node that never appeared raises nothing unless it is core,
        and it is watched again from its first beat, when it is switched back
        on. Quiet means BACK_FRESH without a beat, well inside the heartbeat
        timeout, so an announced stop is forgotten before _check_nodes could
        call it silent.
        """
        for name, until in list(self._stopping.items()):
            beat = self._beats.get(name)
            if beat is None or now - beat[0] > BACK_FRESH:
                del self._stopping[name]
                if beat is not None:
                    del self._beats[name]
                    self._log(EventLog.LEVEL_INFO,
                              f"{name} stopped on request; watched again when "
                              "it beats")
            elif now > until:
                del self._stopping[name]
                self._log(EventLog.LEVEL_WARN,
                          f"{name} was announced as stopping and is still "
                          "beating; watched as ever")

    def _quiet(self, now, older_than):
        """Whether a watched node that has beaten before has not for `older_than` s."""
        return any(now - self._beats[name][0] > older_than
                   for name in self._expected if name in self._beats)

    def _restarting(self, now):
        """Whether the expect_restart window is still open.

        `now` is time.monotonic(), like _restart_until: mixing the ROS clock
        with the monotonic one here would leave the window open for ever.
        """
        return now < self._restart_until

    # ------------------------------------------------------------------
    # Output
    # ------------------------------------------------------------------
    def _publish_alarms(self, active):
        """What is wrong right now, all of it.

        Published always, also when there is nothing: an empty list is an
        answer -- nothing is wrong -- and silence is not. Latched, so that a
        screen that opens later learns it too.
        """
        msg = ActiveAlarms()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.alarms = []
        for cause, severity, detail, action in active:
            a = Alarm()
            a.cause = cause
            a.severity = severity
            a.detail = detail
            a.action = action
            msg.alarms.append(a)
        self._pub_alarms.publish(msg)

    def _raise(self, cause, severity, detail, action):
        if (self._raised == cause
                and self._strikes.get(cause, 0) % RERAISE_EVERY != 0):
            return
        first = self._raised != cause
        self._raised = cause
        if not self._alarm_cli.service_is_ready():
            if first:
                self._log(EventLog.LEVEL_ERROR,
                          f"{detail} (mode_manager is not answering to raise it)")
            return
        req = RaiseAlarm.Request()
        req.cause = cause
        req.severity = severity
        req.detail = detail
        req.action = action
        self._alarm_cli.call_async(req)

        # THE ONE AUTOMATIC POWER CUT. Everything else in this node stops the
        # arm and leaves it holding; this is the case where holding is a
        # fiction. It goes out here rather than through estop_sw because it is
        # a fault the system detected, not a stop anybody asked for, and it is
        # released from _on_state when the alarm goes (_follow_power_cut).
        if severity == SystemState.SEVERITY_DEENERGISE:
            if self._real_port():
                self._power_cut = True
            self._command_arm_estop(True)

        if first:
            self._log(EventLog.LEVEL_ERROR, f"ALARM: {detail}")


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
