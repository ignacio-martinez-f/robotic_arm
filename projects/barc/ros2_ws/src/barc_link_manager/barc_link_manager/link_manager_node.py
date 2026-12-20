# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Which port the arm is reached through, and in what phase that is.

This node is the only one that knows which port is chosen -- simulator, USB or
WiFi -- and the only one that raises and lowers what stands behind it: the
simulator's stack, and the real arm's -- the micro-ROS agent and its wall-clock
companions -- behind USB and WiFi.
Every other part of the system learns about ports from /link_state and from
nowhere else: mode_manager derives NO_PORT / DISCONNECTED from it, the GUI
paints the selector from it.

WHY
  A node of its own and not the GUI or the watchdog: the GUI is a peripheral
  and does not decide (an install without GUI, driven over ssh, has to be
  able to connect too); the watchdog judges and does not execute, and a
  `ros2 launch` that hangs would stall its check loop. "Who raised Gazebo"
  has to be answered with one name, the way "who moved the arm" is.

  One thread, no waiting. Every long step -- raising the stack (up to two
  minutes), lowering it, restarting the clock nodes (a few seconds; up to
  30 s more when the script has to wait for /clock itself) -- is a detached
  process that the tick polls. Services answer at once and the work goes on
  in the tick, so a disconnect can cut the ladder on any rung, and a stack
  that hangs cannot hang this node.

WHAT IT OWNS
  - the chosen port, its phase and the session, on /link_state
  - the port's stack, raised and lowered by its own script (sim_stack.sh or
    arm_stack.sh, up|down). What is specific to a port lives in its own
    module behind one interface (stack_sim.py, stack_usb.py, stack_wifi.py;
    the last two share stack_arm.py): this file never asks which port it is
    dealing with, it asks the stack
  - the clock restart: the two clock nodes (motion_controller, tool_manager)
    restarted on the port's clock after every connection and on the wall
    clock after every disconnection (restart_clock_nodes.sh sim|real), with
    the watchdog told first through expect_restart
  - the two rules: a port is opened only from NO_PORT, and closed only with
    motion_active false (always, in LINK_LOST and FAILED)
  - the reconnection ladder in LINK_LOST, by layers: wait, relaunch the part
    that died, relaunch the stack; and the same ladder when a start fails:
    lower the stack, wait, raise it again (see _start_failed)
  - which ports this machine can offer, and why not the others
  - giving the planner the tool: when motion_controller says move_group
    plans for another TCP (/execution_state MODEL_STALE), its move_group is
    stopped and started again, and reads the fitted tool's TCP as it starts
    (barc_utils.fitted). Inside CONNECTED and not a loss: mode_manager holds
    TOOL_CHANGE meanwhile (see _start_reload)

WHAT IT READS
  /link_ok (the watchdog: is the arm talking), /system_state (motion_active),
  /node_heartbeat (the clock nodes beating again after a restart),
  /tool_state (the tool the clock restart puts back), /clock (only while the
  clock restart listens for it) and the processes of its stack
  (processes.py).

WHAT IT SERVES
  ~/set_port, ~/disconnect, ~/rescan, called through input_router.

WHAT IT PUBLISHES
  /link_state (latched, on change only), /ui/event_log, /node_heartbeat.

PHASES (LinkState.PHASE_*)
  NO_PORT        nobody chose; rescans every rescan_period s while here
  CONNECTING     stack coming up -> ready -> clock restart -> both clock
                 nodes beating again -> CONNECTED (see _bringup); a stack
                 that does not come up is lowered and raised again, "attempt
                 N of M", before FAILED (see _start_failed)
  CONNECTED      stack up and /link_ok true
  LINK_LOST      port still chosen, walking the ladder back through it
                 (see _tick_lost)
  DISCONNECTING  port already NONE; the port's name goes in detail
  FAILED         port still chosen, stack left up, no more attempts; a late
                 arrival still counts (see _tick_failed)

ONE CONNECTION IS ONE SESSION
  `session` in /link_state is 0 until the first CONNECTED and goes up by one
  every time the phase reaches CONNECTED -- from CONNECTING, LINK_LOST,
  FAILED or an adopted stack -- which is always after the clock nodes were
  restarted on the port's clock, when there was a restart to do. It is
  counted in _set, the one place a phase becomes what /link_state says, so no
  path to CONNECTED can forget it. The nodes that outlive the port (the GUI,
  mode_manager) empty what depends on time when they see it change, and keep
  what is a decision: a new port is a new clock under them, and a new Gazebo
  starts at the wall time (sim_stack.sh) so that what they hear next is newer
  than what they hold. Counting a reconnection that touched nothing costs
  them one refill of their tf buffers; missing one that did would paint the
  arm in the pose of the last session.

WHAT IT DOES NOT DO
  Decide modes (mode_manager), judge faults (system_watchdog), move the arm
  or hold any action client (motion_controller), talk to the firmware, know
  which peripheral asked (input_router hides that), or kill anything outside
  its stack (stop.sh is the only full stop).
"""

import os
import time

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_utils.paths import repo_root
from barc_utils.qos import LATCHED
from barc_interfaces.msg import (EventLog, ExecutionState,
                                 Heartbeat as HeartbeatMsg, LinkState,
                                 SystemState, ToolState)
from barc_interfaces.srv import SetPort

from barc_link_manager import processes
from barc_link_manager.stack_sim import StackSim
from barc_link_manager.stack_usb import StackUsb
from barc_link_manager.stack_wifi import StackWifi


PHASE_NAMES = {
    LinkState.PHASE_NO_PORT: "NO_PORT",
    LinkState.PHASE_CONNECTING: "CONNECTING",
    LinkState.PHASE_CONNECTED: "CONNECTED",
    LinkState.PHASE_LINK_LOST: "LINK_LOST",
    LinkState.PHASE_DISCONNECTING: "DISCONNECTING",
    LinkState.PHASE_FAILED: "FAILED",
}

# /link_ok is republished by the watchdog on every check (2 Hz). An older
# sample is a watchdog that went away, and silence is not consent.
LINK_OK_MAX_AGE = 2.0

# How long move_group has to answer with another TCP before it is relaunched:
# the tool's new TF and the planner's answer cross on the way, and a single
# answer in between is not a verdict.
RELOAD_AFTER = 1.5
# How long a stopped move_group gets to go before it is killed.
RELOAD_KILL_AFTER = 10.0
# Relaunches in a row for the same tool before giving up on doing it alone:
# a move_group that comes back with the old TCP again will keep doing so, and
# mode_manager's tool_change_timeout turns that into an alarm.
RELOAD_TRIES = 2
# A simulated arm spawned again (_tick_reload) is back when its joints are
# heard again AFTER the old one's stopped: /link_ok, which the watchdog keeps
# true a moment past the last /joint_states, has to drop and come back. If it
# never drops within this long [s] the gap was shorter than the watchdog's
# timeout, and the link counts as continuous.
RELOAD_BODY_GAP = 10.0

# Only the watchdog publishes /link_ok, and the clock restart waits for it.
# The launcher starts the watchdog before this node, so it is there long
# before the stack is; while it is not, `detail` says WAIT_WATCHDOG -- not
# WAIT_JOINTS, which would send the operator after /joint_states while they
# are already flowing -- and a stack_timeout spent that way fails as
# NO_WATCHDOG, not as "the simulator did not come up". No fresh sample at all
# is the watchdog missing; a fresh false is /joint_states not flowing.
WAIT_WATCHDOG = "waiting for the watchdog (/link_ok)"
WAIT_JOINTS = "waiting for /joint_states"
WAIT_CLOCK = "waiting for /clock"
# The watchdog is the one node the launcher leaves on its own terminal, not in
# /tmp/arm_launch.log: this text sends the operator there.
NO_WATCHDOG = ("the watchdog (system_watchdog) is not publishing /link_ok; "
               "it writes to the launcher's terminal")

# The clock nodes the clock restart restarts. motion_controller is the one it
# cannot do without; tool_manager is optional (the launcher can leave it
# out), and the script restarts it only if it was up.
CLOCK_NODES = ("motion_controller", "tool_manager")
WAIT_MOTION = "waiting for motion_controller"
# The launcher sends the nodes' output to processes.NODES_LOG.
NO_MOTION = "motion_controller did not appear in {:.0f} s; its output is in {}"

# The first seconds of an adoption, until the first /link_ok sample.
ADOPT_WINDOW = 3.0
ADOPTING = "wait: adopting the stack"
# How long an adoption waits for the clock nodes to say their use_sim_time.
# A node that is up answers in milliseconds; no answer is "cannot say", and
# cannot say means a clock restart.
ASK_TIMEOUT = 5.0

# ----------------------------------------------------------------------
# The clock restart
# ----------------------------------------------------------------------
# restart_clock_nodes.sh is on the path of every connection -- the desktop
# icon goes through it exactly like Open in the selector, and the clock nodes
# are never started on simulated time to skip it -- so it is kept short. Run
# alone, the script checks /clock, calls expect_restart and reads /tool_state,
# each over a `ros2` CLI that discovers the graph from scratch (sim_stack.sh
# stops the daemon). This node has had a participant up since birth, with the
# graph already discovered, so it hands the script what it knows:
#   - it calls expect_restart itself and passes FLAG_WARNED when the call went
#     out: one "restart announced" per restart, not two;
#   - it reads /tool_state by subscription (latched) and passes FLAG_TOOL with
#     the name, empty for none;
#   - once everything else is ready, it listens to /clock for up to
#     CLOCK_LISTEN s and passes FLAG_CLOCK_HEARD on the first message. A
#     received message cannot be a stale publisher nor a discovery that did
#     not finish, which counting publishers can be. Not heard in that time,
#     the script is run without the flag and waits for /clock itself, exit
#     CLOCK_RC_NO_CLOCK and CLOCK_TRIES included.
# Anything this node does not know, the script finds out by itself: the flags
# save time, they never change the outcome.

# The script's own flags, spelled as restart_clock_nodes.sh parses them; they
# change together.
FLAG_WARNED = "--warned"
FLAG_CLOCK_HEARD = "--clock-heard"
FLAG_TOOL = "--tool="

# How long the clock restart listens for a /clock message before running the
# script without FLAG_CLOCK_HEARD. The bridge publishes /clock continuously and
# this node's participant is warm, so a message comes in a few tens of ms; the
# wait only runs out when something is wrong.
CLOCK_LISTEN = 3.0

# After restart_clock_nodes.sh exits 0, how long both clock nodes get to beat.
BEATS_TIMEOUT = 30.0

# Every failure of the clock step starts with CLOCK_FAIL and then says why:
# the operator reads the reason in `detail`, not just "look at the log".
# _fail recognises a clock failure by this prefix.
CLOCK_FAIL = "could not set the clock of the motion nodes"
CLOCK_DETAIL = "setting the clock of the motion nodes"

# restart_clock_nodes.sh exit codes that mean something to the node.
CLOCK_RC_NO_CLOCK = 3         # heard no /clock in its window; touched nothing
CLOCK_WHY_NO_CLOCK = "nobody publishes /clock"

# How many times restart_clock_nodes.sh is run while it exits
# CLOCK_RC_NO_CLOCK before the step fails. The script already waits up to
# 30 s for a /clock message; asking again covers a bridge that comes up late
# or a discovery that does not happen in that window, both possible with the
# stack healthy. That exit touches nothing, so asking again is harmless. Any
# other failure is not retried: the nodes were killed and did not come back,
# and that is for the log.
CLOCK_TRIES = 3

# Steps of a bring-up, shared by CONNECTING and by a full relaunch in
# LINK_LOST: [down ->] up -> ready -> clock -> beats.
BRINGUP = ("down", "up", "ready", "clock", "beats")
RUNNING, DONE = "running", "done"
# Steps of a start that failed, before it runs BRINGUP again from "up":
# lowering the stack, then waiting grace x attempt.
RETRY = ("retry_down", "retry_wait")


def default_scripts_dir():
    return os.path.join(repo_root(), "projects", "barc", "scripts")


class LinkManager(Node):

    def __init__(self):
        super().__init__("link_manager")

        # The port to open at birth, as launch_barc.sh passes it: empty opens
        # nothing and leaves the choice to the operator.
        self.declare_parameter("initial_port", "")
        # The option of that port (the world, for sim); empty is its default.
        self.declare_parameter("initial_option", "")
        # Attempts of the ladder before LINK_LOST, or a start that does not
        # come up, gives up into FAILED. Published in /link_state, so the
        # screen can say "attempt N of M".
        self.declare_parameter("max_attempts", 3)
        # A bound in time as well as in count: attempts wait grace x attempt,
        # and a count alone could keep the operator waiting for minutes.
        # Counted from the loss of the link, or from the first failure of a
        # start.
        self.declare_parameter("give_up_after", 120.0)
        # How long a stack gets to come up, and "ready" to see motion_controller.
        # A cold Gazebo and move_group take tens of seconds, so a hang is only
        # declared well past that.
        self.declare_parameter("stack_timeout", 120.0)
        # How long a stack that is ready (move_action served, the watchdog
        # heard) gets for /link_ok to turn true. Once the simulator's stack
        # is up its controllers are loaded and /joint_states flows within a
        # second; a controller spawner that died leaves move_action up and
        # no /joint_states for good, and waiting the whole stack_timeout for
        # that would only delay the next attempt.
        self.declare_parameter("link_up_timeout", 30.0)
        # The tick. Every long step is a detached process polled here, so this
        # is how soon a finished step is noticed; 5 Hz is quick next to steps
        # of seconds and costs nothing.
        self.declare_parameter("check_rate", 5.0)
        # How often NO_PORT looks again at what each port offers, so a world
        # dropped into the folder appears without anybody asking.
        self.declare_parameter("rescan_period", 5.0)
        # A parameter so another install can point at its own copy; by
        # default, the script next to the others in projects/barc/scripts.
        scripts = default_scripts_dir()
        self.declare_parameter(
            "restart_clock_cmd", os.path.join(scripts, "restart_clock_nodes.sh"))
        g = self.get_parameter
        self._max_attempts = int(g("max_attempts").value)
        self._give_up_after = float(g("give_up_after").value)
        self._stack_timeout = float(g("stack_timeout").value)
        self._link_up_timeout = float(g("link_up_timeout").value)
        self._restart_cmd = g("restart_clock_cmd").value

        # One module per port, all behind the same interface. The index is the
        # LinkState constant, so ports[port - 1] is stacks[port].entry().
        self._stacks = {
            LinkState.SIM: StackSim(self, scripts),
            LinkState.USB: StackUsb(self, scripts),
            LinkState.WIFI: StackWifi(self, scripts),
        }

        # What /link_state says.
        self._port = LinkState.PORT_NONE
        self._phase = None
        self._attempt = 0
        self._detail = ""
        self._option = ""
        self._session = 0             # +1 on every arrival at CONNECTED

        # What the tick works with.
        self._stack = None            # the stack of the chosen port
        self._step = ""               # sub-step inside the phase
        self._step_at = 0.0
        self._up = None               # sim_stack.sh up, while it waits
        self._down = None             # sim_stack.sh down
        self._clock_proc = None       # restart_clock_nodes.sh
        self._part = None             # the relaunch of a 'part' piece
        self._clock_pending = False   # a new /clock was born and nobody moved
        self._clock_try = 0           # clock restart runs for this /clock
        self._clock_why = ""          # why the last run did not do it
        self._clock_failed = ""       # the text of the last failed restart
        self._clock_sub = None        # /clock, only while listening for it
        self._clock_sub_at = 0.0
        self._clock_heard = False
        self._tool = None             # /tool_state name; None = never read
        self._warned = False          # expect_restart went out for this run
        self._wait_clock_nodes = False
        self._motion_wait_at = 0.0    # "ready" began waiting for it
        self._silent_at = 0.0         # stack ready and /link_ok false since
        self._stack_fault = False     # the last failure was the stack's own
        self._adopted = False         # ask use_sim_time before restarting
        self._ask = None              # {node: [client, future]} while asking
        self._ask_at = 0.0
        self._had_tool = False
        self._recovering = False      # DONE means "link recovered"
        self._listen = False          # FAILED still takes a late arrival
        self._degraded = ""
        self._lost_at = 0.0
        self._wait_until = 0.0
        self._closing = None          # the stack being closed
        self._adopt_until = 0.0
        self._last_detail_at = 0.0
        # Giving the planner the fitted tool (_start_reload).
        self._model = ExecutionState.MODEL_UNKNOWN
        self._stale_at = 0.0          # since when the planner differs
        self._reload_body = False     # the reload spawns the simulated arm again
        self._body_proc = None        # sim_respawn.launch.py while it runs
        self._body_gap = False        # its old arm's joints were seen to stop
        self._model_detail = ""
        self._reload = None           # None, "stop" or "start"
        self._reload_at = 0.0
        self._reload_tries = 0

        self._link_ok = False
        self._link_at = 0.0
        self._link_seen = False
        self._motion_active = False
        self._beat_at = {}

        self._state_pub = self.create_publisher(LinkState, "/link_state", LATCHED)
        self._log = EventLogger(self).log
        self._hb = Heartbeat(self)

        # /link_ok keeps the default QoS: the watchdog republishes it every
        # cycle from a VOLATILE publisher.
        self.create_subscription(Bool, "/link_ok", self._on_link_ok, 10)
        self.create_subscription(SystemState, "/system_state",
                                 self._on_system_state, LATCHED)
        self.create_subscription(HeartbeatMsg, "/node_heartbeat",
                                 self._on_heartbeat, 50)
        # The tool the clock restart has to put back: tool_manager publishes
        # it latched, so the last one is here as soon as it exists.
        self.create_subscription(ToolState, "/tool_state",
                                 self._on_tool_state, LATCHED)
        # Whether the planner has the fitted tool (motion_controller).
        self.create_subscription(ExecutionState, "/execution_state",
                                 self._on_execution, 10)

        self.create_service(SetPort, "~/set_port", self._srv_set_port)
        self.create_service(Trigger, "~/disconnect", self._srv_disconnect)
        self.create_service(SetPort, "~/rescan", self._srv_rescan)
        self.create_service(Trigger, "~/reset_world", self._srv_reset_world)
        # Relative, like input_router's clients: resolved against this node's
        # namespace, it stays pointed at system_watchdog if both run inside one.
        self._expect_cli = self.create_client(
            Trigger, "system_watchdog/expect_restart")

        self._rescan_timer = None
        for stack in self._stacks.values():
            stack.rescan()

        adopted = next((s for s in self._stacks.values() if s.alive()), None)
        if adopted is not None:
            self._adopt(adopted)
        elif g("initial_port").value:
            self._open_initial(g("initial_port").value,
                               g("initial_option").value)
        else:
            self._enter_no_port()

        self.create_timer(1.0 / float(g("check_rate").value), self._check)

    def _adopt(self, stack):
        """A stack found up at birth: adopted, never duplicated.

        A link_manager that dies and comes back must not take the arm with
        it, so it starts by LOOKING, not assuming. Adopting is not trusting
        the clock nodes, though. A stack found up has two stories behind it,
        and they look the same from here: this node died and came back, with
        the clock nodes on the stack's clock since the connection that raised
        it; or the stack was raised by hand (sim_stack.sh up) or survived a
        partial stop, and then the launcher starts the clock nodes on the
        wall clock, always. CONNECTED straight away would be right for the
        first and would leave the second with motion_controller on wall time
        next to a simulated move_group, where every plan fails. So an adopted
        stack is CONNECTING, with the clock pending, like any other:
          - for up to ADOPT_WINDOW s, until the first /link_ok sample, it is
            "adopting the stack" (_tick_adopting), and set_port and
            disconnect are refused with ADOPTING;
          - then "ready", which waits for motion_controller (it may not exist
            yet) and ASKS the clock nodes that are up for use_sim_time,
            asynchronously (_clock_nodes_on). All of them already on the
            port's clock: the first story, CONNECTED without touching them --
            a clock restart there would take motion_controller down in the
            middle of whatever it was doing. Any other answer, or none in
            ASK_TIMEOUT s: the second story, and the clock restart as usual.
        """
        self._stack = stack
        self._port = stack.port
        self._clock_pending = True
        self._wait_clock_nodes = True
        self._adopted = True
        self._adopt_until = time.monotonic() + ADOPT_WINDOW
        self.get_logger().info(f"{stack.name} stack up at start: adopting it")
        # Published at once: the phase is never None once the node takes
        # requests, because a message with phase None does not serialise and
        # the exception would take the node down.
        self._set(phase=LinkState.PHASE_CONNECTING, attempt=0,
                  detail=f"adopting the {stack.name} stack found up")

    # ------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------
    def _on_link_ok(self, msg):
        self._link_ok = bool(msg.data)
        self._link_at = time.monotonic()
        self._link_seen = True

    def _link(self):
        return (self._link_ok
                and time.monotonic() - self._link_at < LINK_OK_MAX_AGE)

    def _link_heard(self):
        """A fresh /link_ok, true or false: the watchdog is there."""
        return (self._link_seen
                and time.monotonic() - self._link_at < LINK_OK_MAX_AGE)

    def _on_system_state(self, msg):
        self._motion_active = bool(msg.motion_active)

    def _on_heartbeat(self, msg):
        self._beat_at[msg.node] = time.monotonic()

    def _on_tool_state(self, msg):
        self._tool = msg.name

    def _on_clock(self, msg):
        self._clock_heard = True

    def _on_execution(self, msg):
        if msg.model == ExecutionState.MODEL_STALE:
            if self._model != ExecutionState.MODEL_STALE:
                self._stale_at = time.monotonic()
        elif msg.model == ExecutionState.MODEL_OK:
            self._reload_tries = 0
        self._model = msg.model
        self._model_detail = msg.model_detail

    def _listen_clock(self, now):
        """Start listening to /clock, once per clock restart; the tick decides."""
        if self._clock_sub is None:
            self._clock_heard = False
            self._clock_sub_at = now
            # Best effort matches a publisher of either reliability, the way
            # rclpy's own time source subscribes to /clock.
            self._clock_sub = self.create_subscription(
                Clock, "/clock", self._on_clock,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def _stop_clock(self):
        """Stop listening: /clock runs at the simulator's rate, for nothing."""
        if self._clock_sub is not None:
            self.destroy_subscription(self._clock_sub)
            self._clock_sub = None

    def _clock_cmd(self, clock, heard=False):
        """restart_clock_nodes.sh with what this node already knows."""
        cmd = [self._restart_cmd, clock]
        if self._warned:
            cmd.append(FLAG_WARNED)
        if heard:
            cmd.append(FLAG_CLOCK_HEARD)
        if self._tool is not None:
            cmd.append(f"{FLAG_TOOL}{self._tool}")
        return cmd

    def _motion_up(self):
        """The one clock node the clock restart cannot do without is up."""
        return CLOCK_NODES[0] in self.get_node_names()

    def _clock_nodes_on(self, now, sim):
        """Do the clock nodes that are up run on this clock?

        Asks each one for use_sim_time over its parameter service, without
        waiting: None while the answers are on their way, then True if
        every node answered `sim`, False otherwise -- one on the other
        clock, one that did not answer in ASK_TIMEOUT s, one that could not
        be asked. Only a clear yes skips the clock restart.
        """
        if self._ask is None:
            names = self.get_node_names()
            self._ask, self._ask_at = {}, now
            for n in CLOCK_NODES:
                if n in names:
                    # Relative, like every client here: resolved against
                    # this node's namespace, the same as the clock nodes'.
                    self._ask[n] = [self.create_client(
                        GetParameters, f"{n}/get_parameters"), None]
        waiting = False
        for pair in self._ask.values():
            if pair[1] is None and pair[0].service_is_ready():
                pair[1] = pair[0].call_async(
                    GetParameters.Request(names=["use_sim_time"]))
            if pair[1] is None or not pair[1].done():
                waiting = True
        if waiting and now - self._ask_at < ASK_TIMEOUT:
            return None
        answers = {n: self._use_sim_time(fut)
                   for n, (_, fut) in self._ask.items()}
        self._drop_ask()
        said = ", ".join(f"{n}={v}" for n, v in answers.items()) or "none"
        self.get_logger().info(f"use_sim_time of the clock nodes: {said}")
        return bool(answers) and all(v == sim for v in answers.values())

    @staticmethod
    def _use_sim_time(fut):
        """True/False from a GetParameters future; None if it did not say."""
        if fut is None or not fut.done() or fut.exception() is not None:
            return None
        values = fut.result().values
        if not values or values[0].type != ParameterType.PARAMETER_BOOL:
            return None
        return values[0].bool_value

    def _drop_ask(self):
        """Forget an adoption's question, clients included."""
        if self._ask is not None:
            for cli, _ in self._ask.values():
                self.destroy_client(cli)
            self._ask = None

    # ------------------------------------------------------------------
    # Output
    # ------------------------------------------------------------------
    def _publish(self):
        msg = LinkState()
        msg.port = self._port
        msg.phase = self._phase
        msg.attempt = self._attempt
        # The M of "attempt N of M", so the screen does not carry its own.
        # uint8: a parameter beyond it would not serialise.
        msg.max_attempts = min(max(self._max_attempts, 0), 255)
        msg.detail = self._detail
        msg.ports = [self._stacks[p].entry()
                     for p in (LinkState.SIM, LinkState.USB, LinkState.WIFI)]
        msg.active_option = self._option
        msg.session = self._session
        msg.reloading = self._reload is not None
        self._state_pub.publish(msg)

    def _set(self, phase=None, detail=None, attempt=None):
        """Change what /link_state says; publish only if something changed."""
        before = (self._port, self._phase, self._attempt, self._detail,
                  self._option)
        old_phase = self._phase
        if phase is not None:
            self._phase = phase
        if detail is not None:
            self._detail = detail
        if attempt is not None:
            self._attempt = attempt
        if (self._phase == LinkState.PHASE_CONNECTED
                and old_phase != LinkState.PHASE_CONNECTED):
            # A new session: the phase change alone already publishes.
            self._session += 1
        if (self._port, self._phase, self._attempt, self._detail,
                self._option) != before:
            self._publish()
        if self._phase != old_phase:
            self.get_logger().info(f"phase {PHASE_NAMES[self._phase]}")
            self._rescan_while_no_port()
        self._beat()

    def _beat(self):
        if self._phase == LinkState.PHASE_CONNECTING:
            self._hb.busy(f"connecting over {self._stack.name}")
        elif self._phase == LinkState.PHASE_DISCONNECTING:
            self._hb.busy(self._detail)
        elif self._phase == LinkState.PHASE_LINK_LOST and self._degraded:
            self._hb.degraded(self._degraded)
        elif self._phase == LinkState.PHASE_LINK_LOST:
            self._hb.busy(self._detail)
        elif self._reload is not None:
            self._hb.busy("relaunching move_group with the fitted tool")
        else:
            self._hb.ok()

    def _expect_restart(self):
        """Tell the watchdog, without waiting for the answer.

        Remembers whether the call went out: only then is the script told
        FLAG_WARNED. If it did not, the script tries on its own.
        """
        if self._expect_cli.service_is_ready():
            self._expect_cli.call_async(Trigger.Request())
            self._warned = True
        else:
            self._warned = False
            self.get_logger().warning(
                "system_watchdog/expect_restart is not answering; carrying on")

    # ------------------------------------------------------------------
    # Rescan
    # ------------------------------------------------------------------
    def _rescan_all(self):
        changed = False
        for stack in self._stacks.values():
            changed = stack.rescan() or changed
        if changed and self._phase is not None:
            self._publish()
        return changed

    def _rescan_while_no_port(self):
        """Rescan on entering NO_PORT and every rescan_period s while there."""
        if self._phase == LinkState.PHASE_NO_PORT:
            if self._rescan_timer is None:
                self._rescan_all()
                self._rescan_timer = self.create_timer(
                    float(self.get_parameter("rescan_period").value),
                    self._rescan_all)
        elif self._rescan_timer is not None:
            self._rescan_timer.cancel()
            self.destroy_timer(self._rescan_timer)
            self._rescan_timer = None

    # ------------------------------------------------------------------
    # Services
    # ------------------------------------------------------------------
    def _refusal(self, stack, option, port_number):
        if self._adopt_until:
            return ADOPTING
        if self._phase == LinkState.PHASE_DISCONNECTING:
            return "wait: the port is closing"
        if self._phase != LinkState.PHASE_NO_PORT:
            return "close the port first"
        if stack is None:
            return f"unknown port: {port_number}"
        if not stack.entry().available:
            return stack.entry().unavailable_reason
        return stack.option_error(option)

    def _refuse(self, res, word, why):
        """A refusal, said ONCE in /ui/event_log: here.

        The one who refuses is the one who writes it. input_router passes
        the answer back to whoever asked and does not log refusals from this
        node's services, so each one is a single line. `word` is the door's
        word for the request (connect, disconnect, rescan).
        """
        self._log(EventLog.LEVEL_WARN, f"{word} refused: {why}")
        res.success, res.message = False, why
        return res

    def _srv_set_port(self, req, res):
        stack = self._stacks.get(req.port)
        option = req.option.strip()
        why = self._refusal(stack, option, req.port)
        if why:
            return self._refuse(res, "connect", why)
        self._open(stack, option, wait_clock_nodes=False)
        res.success = True
        res.message = f"opening the {stack.name} port ({stack.label(option)})"
        return res

    def _srv_reset_world(self, req, res):
        """Put the simulator's loose objects back (stack_sim.reset_world).

        Only with the simulator connected, nothing moving and no tool change
        under way: an object put back under a moving arm, or under one being
        spawned again, is a collision nobody asked for.
        """
        reset = getattr(self._stack, "reset_world", None)
        if self._phase != LinkState.PHASE_CONNECTED or reset is None:
            return self._refuse(res, "reset_world", "only with the simulator connected")
        if self._motion_active:
            return self._refuse(res, "reset_world", "stop first")
        if self._reload is not None:
            return self._refuse(res, "reset_world", "the tool is being changed: wait")
        ok, msg = reset()
        if not ok:
            return self._refuse(res, "reset_world", msg)
        self._log(EventLog.LEVEL_INFO, msg)
        res.success, res.message = True, msg
        return res

    def _srv_disconnect(self, req, res):
        if self._adopt_until:
            # _tick_adopting would overwrite the close with its own decision,
            # and the port would read NONE with the stack up. ADOPT_WINDOW s
            # at most; the refusal says to wait.
            return self._refuse(res, "disconnect", ADOPTING)
        if self._phase == LinkState.PHASE_NO_PORT:
            return self._refuse(res, "disconnect", "no port is open")
        if self._phase == LinkState.PHASE_DISCONNECTING:
            return self._refuse(res, "disconnect",
                                "the port is already closing")
        if self._phase == LinkState.PHASE_CONNECTED and self._motion_active:
            return self._refuse(res, "disconnect", "stop first")
        self._close()
        res.success, res.message = True, self._detail
        return res

    def _srv_rescan(self, req, res):
        stack = self._stacks.get(req.port)
        if stack is None:
            return self._refuse(res, "rescan", f"unknown port: {req.port}")
        if stack.rescan():
            # Same guard as _rescan_all: a message with phase None does not
            # serialise, and the exception would take the node down.
            if self._phase is not None:
                self._publish()
            res.message = f"{stack.name} list updated"
        else:
            res.message = f"{stack.name} list unchanged"
        # One line for the operator, so that a rescan always leaves a trace:
        # a button that says nothing reads as a button that did nothing. The
        # periodic rescan of NO_PORT does not write it: it would be a line
        # every rescan_period s.
        self._log(EventLog.LEVEL_INFO, f"{stack.summary()}; {res.message}")
        res.success = True
        return res

    # ------------------------------------------------------------------
    # Opening
    # ------------------------------------------------------------------
    def _open_initial(self, key, option):
        stack = next((s for s in self._stacks.values() if s.key == key), None)
        option = option.strip()
        self._phase = LinkState.PHASE_NO_PORT     # the rules, as for anybody
        why = self._refusal(stack, option, key)
        self._phase = None
        if why:
            self._log(EventLog.LEVEL_WARN, f"connect refused: {why}")
            self._enter_no_port()
            return
        self._open(stack, option, wait_clock_nodes=True)

    def _open(self, stack, option, wait_clock_nodes):
        """Opening: the port is set, the stack starts, the rest happens in the tick.

        With initial_port the clock nodes come up AFTER this node (the
        launcher starts it right after mode_manager and the watchdog, so
        Gazebo loads in parallel with everything else), and the clock
        restart must wait until they exist.
        """
        self._stack = stack
        self._port = stack.port
        # Resolved here, once: empty is "the default", and the stack is who
        # knows which one that is. /link_state then says what is open --
        # "arm_world.sdf" -- and the screen does not have to know the
        # default to show it, nor paint "-- choose --" with a port open.
        self._option = stack.label(option)
        self._wait_clock_nodes = wait_clock_nodes
        self._recovering = False
        self._degraded = ""
        self._log(EventLog.LEVEL_INFO,
                  f"opening the {stack.name} port ({self._option})")
        self._start_up()
        self._set(phase=LinkState.PHASE_CONNECTING, attempt=0,
                  detail=stack.progress(self))

    def _start_up(self):
        self._up = self._stack.up(self._option)
        self._stop_clock()            # what it heard was the old /clock
        self._clock_pending = True
        self._clock_try = 0
        self._clock_why = self._clock_failed = ""
        # A stack this node raised has a /clock nobody is on yet: nothing to
        # ask, the clock restart always (asking is only for an adoption).
        self._adopted = False
        self._drop_ask()
        self._motion_wait_at = 0.0
        self._silent_at = 0.0
        self._step, self._step_at = "up", time.monotonic()

    # ------------------------------------------------------------------
    # Closing
    # ------------------------------------------------------------------
    def _close(self):
        """Closing: DISCONNECTING with port already NONE; the name goes in detail.

        The decision to leave the port is taken when Close is pressed, so
        closing reads as "no port, closing X" and not as disconnected.
        """
        self._closing = self._stack
        processes.terminate(self._up)
        processes.terminate(self._part)
        self._up = self._part = None
        self._stop_clock()
        self._adopted = False
        self._drop_ask()
        text = f"closing the {self._closing.name} port"
        self._port = LinkState.PORT_NONE
        self._option = ""
        self._degraded = ""
        self._log(EventLog.LEVEL_INFO, text)
        self._step, self._step_at = "drain", time.monotonic()
        self._set(phase=LinkState.PHASE_DISCONNECTING, detail=text, attempt=0)

    def _tick_disconnecting(self, now):
        if self._step == "drain":
            # A clock restart already under way finishes first: two of them at
            # once would fight over the same two nodes.
            if self._clock_proc is not None and self._clock_proc.poll() is None:
                return
            self._clock_proc = None
            self._expect_restart()
            self._down = self._closing.down()
            self._step = "down"
        if self._step == "down":
            if self._down is not None and self._down.poll() is None:
                return
            self._down = None
            # ALWAYS, whatever the port: closing mirrors opening. The
            # watchdog was told in "drain" (FLAG_WARNED if that went out).
            self._clock_proc = processes.launch(self._clock_cmd("real"))
            self._step = "real"
        if self._step == "real":
            proc = self._clock_proc
            rc = proc.poll()
            if rc is None:
                return
            self._clock_proc = None
            if rc != 0:
                self._log(EventLog.LEVEL_WARN,
                          "the motion nodes did not come back on the wall "
                          f"clock: {processes.failure(proc, rc)}")
            self._log(EventLog.LEVEL_INFO, "port closed")
            self._enter_no_port()

    def _enter_no_port(self):
        self._stack = self._closing = None
        self._port = LinkState.PORT_NONE
        self._option = ""
        self._step = ""
        self._clock_pending = False
        self._degraded = ""
        self._set(phase=LinkState.PHASE_NO_PORT, detail="", attempt=0)

    # ------------------------------------------------------------------
    # The tick
    # ------------------------------------------------------------------
    def _check(self):
        now = time.monotonic()
        for proc in (self._up, self._down, self._clock_proc, self._part):
            if proc is not None:
                proc.poll()           # reap, whatever the phase

        if self._adopt_until:
            self._tick_adopting(now)
            return
        phase = self._phase
        if phase == LinkState.PHASE_CONNECTING:
            self._tick_connecting(now)
        elif phase == LinkState.PHASE_CONNECTED:
            self._tick_connected(now)
        elif phase == LinkState.PHASE_LINK_LOST:
            self._tick_lost(now)
        elif phase == LinkState.PHASE_FAILED:
            self._tick_failed(now)
        elif phase == LinkState.PHASE_DISCONNECTING:
            self._tick_disconnecting(now)

    def _tick_adopting(self, now):
        """First /link_ok sample decides: on to "ready", or LINK_LOST.

        Not CONNECTED straight away: "ready" asks the clock nodes for
        use_sim_time and runs the clock restart unless all of them already
        run on this port's clock (see _adopt). A /link_ok that says false is
        LINK_LOST, with the clock still pending for the ladder. No sample at
        all in the window is not a lost link but a watchdog that is not
        publishing yet -- at the launcher's start its first /link_ok can come
        after the window, and reading that as lost would log "link lost" and
        "link recovered" with nothing lost -- so that is "ready" too, which
        waits for it (WAIT_WATCHDOG) with stack_timeout, as any connection
        does.
        """
        if not self._link_seen and now < self._adopt_until:
            return
        self._adopt_until = 0.0
        if self._link() or not self._link_heard():
            self._clock_try = 0
            self._motion_wait_at = 0.0
            self._step, self._step_at = "ready", now
            self._set(detail=self._connecting_detail())
        else:
            self._lose(now, "ok", "", "")

    # ------------------------------------------------------------------
    # Bring-up
    # ------------------------------------------------------------------
    def _bringup(self, now):
        """One step of [down ->] up -> ready -> clock -> beats.

        Returns RUNNING, DONE, or the text of the failure.

        "ready" is the stack serving what motion needs and /link_ok true.
        Two things end it early as a failure of the stack: a piece of the
        stack found dead once up() is done (it does not come back by
        waiting), and a stack that is ready with the watchdog saying false
        for link_up_timeout s (move_action served and no /joint_states: a
        controller that never became active). Every failure that is the
        stack's own sets _stack_fault, which is what a start retries (see
        _start_failed); the watchdog, motion_controller and the clock step
        are not the stack, and relaunching it would not bring them.
        When the clock nodes come up after this node (initial_port), "ready"
        also waits for motion_controller -- for it alone: tool_manager is
        optional, and waiting for both would hang CONNECTING forever
        without it. That wait has its own stack_timeout, counted from the
        moment the stack is ready: NO_MOTION. "clock" is the clock restart,
        run up to CLOCK_TRIES times while the script hears no /clock, saying
        so in `detail`. "beats" waits for the restarted nodes to beat again.
        """
        s = self._stack
        self._stack_fault = False
        if self._step == "down":
            if self._down is not None and self._down.poll() is None:
                return RUNNING
            self._down = None
            self._start_up()
        if self._step == "up":
            up = self._up
            rc = up.poll() if up is not None else 0
            if rc is None:
                if now - self._step_at > self._stack_timeout:
                    return self._stack_failed(up, None, now)
                return RUNNING
            self._up = None
            if rc != 0:
                return self._stack_failed(up, rc, now)
            self._step, self._step_at = "ready", now
            self._silent_at = 0.0
        if self._step == "ready":
            if s.check()[0] != "ok":
                return self._stack_failed(None, None, now)
            ready = s.ready(self)
            if not (ready and self._link()):
                if ready and self._link_heard():
                    # Ready, and the watchdog there saying false.
                    if not self._silent_at:
                        self._silent_at = now
                    elif now - self._silent_at > self._link_up_timeout:
                        return self._stack_failed(None, None, now)
                else:
                    self._silent_at = 0.0
                if now - self._step_at > self._stack_timeout:
                    if ready and not self._link_heard():
                        # The stack is fine; who is missing is the watchdog.
                        # Not a clock failure: a late /link_ok is still
                        # listened for from FAILED.
                        return NO_WATCHDOG
                    return self._stack_failed(None, None, now)
                return RUNNING
            self._silent_at = 0.0
            if self._wait_clock_nodes and not self._motion_up():
                # motion_controller alone: tool_manager is optional, and the
                # launcher starts it BEFORE motion_controller, so when there
                # is one it is already up by now. The wait is bounded,
                # counted from the stack being ready.
                if not self._motion_wait_at:
                    self._motion_wait_at = now
                elif now - self._motion_wait_at > self._stack_timeout:
                    return NO_MOTION.format(now - self._motion_wait_at,
                                            processes.NODES_LOG)
                return RUNNING
            self._motion_wait_at = 0.0
            if not self._clock_pending:
                return DONE
            if self._adopted:
                # An adopted stack, and the clock nodes may or may not be on
                # its clock already. Ask; restart them only if they are not.
                on = self._clock_nodes_on(now, s.clock == "sim")
                if on is None:
                    return RUNNING
                self._adopted = False
                if on:
                    self.get_logger().info(
                        "adopted stack: the clock nodes already run on its "
                        "clock; not restarting them")
                    self._clock_pending = False
                    self._wait_clock_nodes = False
                    return DONE
                self.get_logger().info(
                    "adopted stack: the clock nodes do not run on its clock; "
                    "restarting them")
            # A /clock message before the restart, when the port's clock is
            # simulated: heard, the script does not wait for it again; not
            # heard in CLOCK_LISTEN s, the script waits for it itself.
            heard = False
            if s.clock == "sim":
                self._listen_clock(now)
                heard = self._clock_heard
                if not heard and now - self._clock_sub_at < CLOCK_LISTEN:
                    return RUNNING
                self._stop_clock()
            # The clock restart: the clock nodes restart on this port's
            # clock. Every run tells the watchdog again: a retry comes up to
            # 30 s after the last warning, near the end of its restart
            # window. The script does not tell it a second time (FLAG_WARNED).
            self._clock_try += 1
            self._had_tool = "tool_manager" in self.get_node_names()
            self._expect_restart()
            self._clock_proc = processes.launch(self._clock_cmd(s.clock, heard))
            self._step, self._step_at = "clock", now
            self._set(detail=self._attempt_detail(self._clock_detail()))
            return RUNNING
        if self._step == "clock":
            proc = self._clock_proc
            rc = proc.poll()
            if rc is None:
                return RUNNING
            self._clock_proc = None
            if rc == CLOCK_RC_NO_CLOCK:
                # Retryable: nothing was touched, and a /clock that was not
                # heard may still be heard. Back to "ready", which checks the
                # stack again and runs the clock restart once more.
                self._clock_why = CLOCK_WHY_NO_CLOCK
                if self._clock_try < CLOCK_TRIES:
                    self._log(EventLog.LEVEL_WARN,
                              f"clock: {CLOCK_WHY_NO_CLOCK}, try "
                              f"{self._clock_try} of {CLOCK_TRIES}; "
                              "asking again")
                    self._step, self._step_at = "ready", now
                    return RUNNING
                return self._clock_fail(
                    f"{CLOCK_WHY_NO_CLOCK} ({self._clock_try} tries)")
            if rc != 0:
                # What the script said last names the node that did not come
                # back and where that node wrote.
                self._clock_why = ("motion_controller or tool_manager did not "
                                   f"start: {processes.failure(proc, rc)}")
                return self._clock_fail(self._clock_why)
            self._step, self._step_at = "beats", now
        if self._step == "beats":
            need = ["motion_controller"] + (["tool_manager"]
                                            if self._had_tool else [])
            if all(self._beat_at.get(n, 0.0) > self._step_at for n in need):
                self._clock_pending = False
                self._wait_clock_nodes = False
                self._clock_try = 0
                self._clock_why = self._clock_failed = ""
                return DONE
            if now - self._step_at > BEATS_TIMEOUT:
                missing = [n for n in need
                           if self._beat_at.get(n, 0.0) <= self._step_at]
                self._clock_why = (f"no heartbeat from {' or '.join(missing)} "
                                   "after the restart")
                return self._clock_fail(self._clock_why)
            return RUNNING
        return RUNNING

    def _stack_failed(self, proc, rc, now):
        """The stack's own failure, as the stack words it; marks _stack_fault."""
        self._stack_fault = True
        return self._stack.why_failed(self, proc, rc, now - self._step_at)

    def _clock_fail(self, why):
        """The text of a failed clock step: CLOCK_FAIL and the reason.

        Kept too: if the ladder gives up later on this same /clock, FAILED
        says this, and not a shorter version of it.
        """
        self._clock_failed = f"{CLOCK_FAIL}: {why}"
        return self._clock_failed

    def _clock_detail(self):
        """`detail` while the clock restart runs: which run, and why the last failed."""
        if self._clock_try <= 1 or not self._clock_why:
            return CLOCK_DETAIL
        return (f"clock: {self._clock_why}, try {self._clock_try} of "
                f"{CLOCK_TRIES}")

    def _connecting_detail(self):
        s = self._stack
        if self._step in ("down", "up"):
            return s.progress(self)
        if self._step == "ready":
            if not s.ready(self):
                return s.progress(self)
            if not self._link():
                return WAIT_JOINTS if self._link_heard() else WAIT_WATCHDOG
            if self._wait_clock_nodes and not self._motion_up():
                return WAIT_MOTION
            if self._clock_sub is not None:
                return WAIT_CLOCK
        return self._clock_detail()

    def _tick_connecting(self, now):
        if self._step in RETRY:
            self._tick_retry(now)
            return
        r = self._bringup(now)
        if r == DONE:
            self._connected()
        elif r != RUNNING:
            self._start_failed(now, r)
        elif now - self._last_detail_at >= 1.0:
            self._last_detail_at = now
            self._set(detail=self._attempt_detail(self._connecting_detail()))

    def _attempt_detail(self, text):
        """`detail` of a start past its first try: "attempt N of M: ...".

        Only in CONNECTING: in LINK_LOST the screen puts the attempt in front
        of `detail` itself, from `attempt`.
        """
        if not self._attempt or self._phase != LinkState.PHASE_CONNECTING:
            return text
        return f"attempt {self._attempt} of {self._max_attempts}: {text}"

    # ------------------------------------------------------------------
    # A start that fails: the ladder, from CONNECTING
    # ------------------------------------------------------------------
    def _start_failed(self, now, text):
        """The stack did not come up: the reconnection ladder, not FAILED at once.

        The same ladder as LINK_LOST's, for a start: lower the stack, wait
        grace x attempt, raise it again, "attempt N of M" in `detail` and in
        /ui/event_log, up to max_attempts or give_up_after (counted from the
        first failure of this start); then FAILED with the reason of the last
        attempt, stack left up, listening as ever. A start fails the way a
        link is lost -- a spawner that died in a loaded Gazebo, an agent that
        fell while the arm opened its session -- and one more start is what
        brings it back.

        Only the stack's own failures (_stack_fault) climb it. The watchdog
        missing, motion_controller not appearing and a failed clock step go
        to FAILED at once: relaunching the stack would not bring any of them.
        """
        if not self._stack_fault:
            self._fail(text)
            return
        if not self._attempt:
            self._lost_at = now
        if self._exhausted(now):
            self._fail(text)
            return
        s = self._stack
        attempt = self._attempt + 1
        relaunch = (f"attempt {attempt} of {self._max_attempts}: relaunching "
                    f"the {s.name} stack")
        self._log(EventLog.LEVEL_WARN, text)
        self._log(EventLog.LEVEL_WARN, relaunch)
        self._stop_clock()
        processes.terminate(self._up)
        self._up = None
        self._down = s.down()
        self._step, self._step_at = RETRY[0], now
        self._set(attempt=attempt, detail=relaunch)

    def _tick_retry(self, now):
        """Lower the stack, wait grace x attempt, raise it again."""
        s = self._stack
        if self._step == RETRY[0]:
            if self._down is not None and self._down.poll() is None:
                return
            self._down = None
            self._wait_until = now + s.grace * self._attempt
            self._step = RETRY[1]
        if now < self._wait_until:
            return
        self._start_up()
        self._set(detail=self._attempt_detail(s.progress(self)))

    def _connected(self):
        text = ("link recovered" if self._recovering
                else f"connected over {self._stack.name}")
        self._recovering = False
        self._degraded = ""
        self._step = ""
        # A relaunch for the tool cut short by a loss or a Close is not
        # carried into the new connection: its move_group is new anyway.
        self._reload = None
        self._log(EventLog.LEVEL_INFO, text)
        self._set(phase=LinkState.PHASE_CONNECTED, detail="", attempt=0)

    def _fail(self, text):
        self._step = ""
        # What gives up is the attempt, not the listening... except when what
        # failed was the clock restart itself: the stack is fine and
        # "arriving late" would be true at once, and listening would turn into
        # retrying from FAILED, which the ladder never does. The retries of
        # the clock step happen BEFORE this (CLOCK_TRIES), not after it.
        self._listen = not text.startswith(CLOCK_FAIL)
        self._log(EventLog.LEVEL_ERROR, text)
        self._set(phase=LinkState.PHASE_FAILED, detail=text)

    # ------------------------------------------------------------------
    # Connected
    # ------------------------------------------------------------------
    def _tick_connected(self, now):
        if self._reload is not None:
            self._tick_reload(now)
            return
        kind, detail, action = self._stack.check()
        if kind != "ok":
            # A dead clock source is repaired, expect_restart included, in
            # this very tick: see _lose and _repair.
            self._lose(now, kind, detail, action)
        elif not self._link():
            self._lose(now, "ok", "", "")
        elif (self._model == ExecutionState.MODEL_STALE
              and now - self._stale_at >= RELOAD_AFTER
              and not self._motion_active
              and self._reload_tries < RELOAD_TRIES):
            self._start_reload(now)

    # ------------------------------------------------------------------
    # Giving the planner the fitted tool
    # ------------------------------------------------------------------
    def _start_reload(self, now):
        """Stop move_group, so that it starts again with the fitted tool's TCP.

        move_group's model is a parameter read once, when it starts, and its
        tcp link is the tool fitted then (barc_utils.fitted, written by
        tool_manager on every change). So a tool changed with the port open
        reaches the planner only through a new move_group. It is the 'part'
        relaunch of the reconnection ladder, done on purpose: the stack's own
        repair_part() starts it again, and nothing else of the stack is
        touched -- not Gazebo, not the clock, not the agent.

        It is not a loss of the link, so the phase stays CONNECTED and the
        session does not change: what tells everybody is mode_manager's
        TOOL_CHANGE, which holds from the planner's first answer with the old
        TCP to its first with the new one. Nothing is moving: the stale
        planner withdrew every permission, and a motion still running is
        waited for (motion_active).
        """
        self._reload_tries += 1
        # In the simulator the arm carries its tool in Gazebo's physics: if
        # that one is not the fitted tool, the arm is spawned again too, where
        # it was, as the real arm stays (barc_gazebo/sim_respawn.launch.py).
        # The world is kept. Nothing holds a part: a tool is changed by hand.
        differs = getattr(self._stack, "body_differs", None)
        self._reload_body = bool(differs and differs())
        self._log(EventLog.LEVEL_INFO,
                  f"the planner has another tool ({self._model_detail}); "
                  "relaunching move_group with the fitted one"
                  + (", and the simulated arm with it" if self._reload_body else ""))
        processes.kill(self._stack.planner)
        if self._reload_body:
            processes.kill(self._stack.body)
        self._reload, self._reload_at = "stop", now
        self._publish()

    def _tick_reload(self, now):
        s = self._stack
        if self._reload == "stop":
            body_gone = not self._reload_body or not processes.alive(s.body)
            if not processes.alive(s.planner) and body_gone:
                self._part = s.repair_part()
                self._body_proc = s.respawn_body() if self._reload_body else None
                self._body_gap = False
                self._reload, self._reload_at = "start", now
            elif now - self._reload_at > RELOAD_KILL_AFTER:
                processes.kill(s.planner, "KILL")
                if self._reload_body:
                    processes.kill(s.body, "KILL")
            return
        # "start": back when the stack serves motion again and, with a new
        # arm, its joints are heard again. Whether it has the right tool is
        # motion_controller's to say, on its next answer.
        if self._reload_body and not self._link():
            self._body_gap = True
        body_back = (not self._reload_body
                     or (self._link() and (self._body_gap
                                           or now - self._reload_at > RELOAD_BODY_GAP)))
        if s.ready(self) and body_back:
            self._reload, self._part = None, None
            self._log(EventLog.LEVEL_INFO, "move_group relaunched with the fitted tool"
                      + ("; the simulated arm spawned again with it" if self._reload_body
                         else ""))
            self._reload_body, self._body_proc = False, None
            self._publish()
            return
        body = getattr(self, "_body_proc", None)
        failed = ((self._part is not None and self._part.poll() not in (None, 0))
                  or (body is not None and body.poll() not in (None, 0)))
        if failed or now - self._reload_at > self._stack_timeout:
            self._reload, self._part = None, None
            self._reload_body, self._body_proc = False, None
            self._publish()
            self._lose(now, "part", "move_group did not come back with the fitted tool",
                       "relaunching move_group")

    def _lose(self, now, kind, detail, action):
        s = self._stack
        self._lost_at = now
        self._recovering = True
        self._step = "wait"
        self._log(EventLog.LEVEL_WARN, f"link lost over {s.name}")
        if kind == "ok":
            # Rung 1: a blink or a pause comes back by itself.
            self._wait_until = now + s.grace
            self._set(phase=LinkState.PHASE_LINK_LOST, attempt=0,
                      detail=f"link lost over {s.name}, waiting")
        else:
            # A dead process does not come back by waiting: straight to rung 2.
            self._wait_until = now
            self._set(phase=LinkState.PHASE_LINK_LOST, attempt=0,
                      detail=detail)
            self._repair(now, kind, detail, action)

    # ------------------------------------------------------------------
    # The reconnection ladder
    # ------------------------------------------------------------------
    def _exhausted(self, now):
        return (self._attempt >= self._max_attempts
                or now - self._lost_at >= self._give_up_after)

    def _give_up(self):
        # Word for word what mode_manager takes as the generic text of FAILED,
        # so it does not repeat it after a colon.
        self._fail(f"no answer over {self._stack.name}; close the port and "
                   "try another")

    def _repair(self, now, kind, detail, action):
        """Rung 2: relaunch the piece that died, and count the attempt."""
        if self._exhausted(now):
            self._give_up()
            return
        s = self._stack
        attempt = self._attempt + 1
        self._log(EventLog.LEVEL_WARN,
                  f"attempt {attempt} of {self._max_attempts}: {action}")
        if kind == "part":
            self._degraded = detail
            self._part = s.repair_part()
            self._step, self._step_at = "part", now
        else:
            # The source of the clock is gone: the nodes on it are about to go
            # quiet and will be restarted. Tell the watchdog before it notices.
            self._expect_restart()
            processes.terminate(self._part)
            self._part = None
            processes.terminate(self._up)
            self._up = None
            self._down = s.down()
            self._step, self._step_at = "down", now
        self._set(attempt=attempt, detail=detail)

    def _tick_lost(self, now):
        """LINK_LOST: the reconnection ladder, by layers.

          1. wait `grace`; /link_ok back -> CONNECTED, nothing touched
          2. diagnose: processes alive and silent -> keep waiting (a paused
             simulator); a dead piece -> relaunch that piece (the clock
             source: the whole stack plus the clock restart)
          3. attempt++, waiting grace x attempt between attempts; a stack
             that is back on a clock nobody moved to yet (its clock restart
             failed) is not CONNECTED: the clock restart again is the next
             attempt
          4. FAILED at max_attempts or give_up_after
        """
        s = self._stack
        if self._step == "wait":
            kind, detail, action = s.check()
            if kind != "ok":
                if now >= self._wait_until:
                    self._repair(now, kind, detail, action)
                return
            if self._link() and s.ready(self):
                if self._clock_pending:
                    # The stack is back but its /clock is new and the clock
                    # nodes never moved to it (the clock restart failed after
                    # a relaunch). That is not "link recovered": it is the
                    # clock restart again, as one more attempt of the ladder.
                    self._clock_attempt(now)
                else:
                    self._connected()
                return
            if now < self._wait_until:
                return
            # Alive and silent past the wait: not relaunched (a paused
            # simulator and a hung one look the same; closing the port is
            # what clears a hang).
            if self._exhausted(now):
                self._give_up()
                return
            attempt = self._attempt + 1
            self._log(EventLog.LEVEL_WARN,
                      f"attempt {attempt} of {self._max_attempts}: "
                      f"{s.silent_detail}, waiting")
            self._wait_until = now + s.grace * attempt
            self._set(attempt=attempt, detail=s.silent_detail)
        elif self._step == "part":
            kind, detail, action = s.check()
            if kind == "clock":
                # The clock source went too: the whole stack, not the piece.
                self._repair(now, kind, detail, action)
            elif kind == "ok" and s.ready(self) and self._link():
                self._part = None
                if self._clock_pending:
                    # Same as in "wait"; the attempt was already counted by
                    # the repair of the piece.
                    self._rerun_clock(now)
                else:
                    self._connected()
            elif ((self._part is not None and self._part.poll() is not None)
                  or now - self._step_at > self._stack_timeout):
                self._part = None
                self._step = "wait"
                self._wait_until = now + s.grace * self._attempt
        elif self._step in BRINGUP:
            r = self._bringup(now)
            if r == DONE:
                self._connected()
            elif r != RUNNING:
                self._log(EventLog.LEVEL_WARN, r)
                self._step = "wait"
                self._wait_until = now + s.grace * self._attempt
                self._set(detail=r)

    def _clock_attempt(self, now):
        """One more attempt of the ladder, to run the clock restart again."""
        if now < self._wait_until:
            return
        if self._exhausted(now):
            self._fail(self._clock_failed or self._clock_fail(
                "the stack came back and the clock did not move"))
            return
        attempt = self._attempt + 1
        self._log(EventLog.LEVEL_WARN,
                  f"attempt {attempt} of {self._max_attempts}: "
                  f"{CLOCK_DETAIL} again")
        self._rerun_clock(now, attempt)

    def _rerun_clock(self, now, attempt=None):
        """Back to "ready" with a fresh count of CLOCK_TRIES: the clock restart again."""
        self._clock_try = 0
        self._motion_wait_at = 0.0
        self._step, self._step_at = "ready", now
        self._set(attempt=attempt, detail=CLOCK_DETAIL)

    # ------------------------------------------------------------------
    # Failed
    # ------------------------------------------------------------------
    def _tick_failed(self, now):
        """No more attempts, but a late arrival still counts.

        What gives up is the attempt, not the listening: a late /link_ok
        counts, and so does a late motion_controller after NO_MOTION. Such an
        arrival goes back to CONNECTING with a fresh count of CLOCK_TRIES: it
        is a new clock restart, not the tail of the old one.
        """
        s = self._stack
        if not self._listen:
            return
        if self._up is not None and self._up.poll() is None:
            return
        if not (s.check()[0] == "ok" and s.ready(self) and self._link()):
            return
        if self._clock_pending and self._wait_clock_nodes \
                and not self._motion_up():
            # Failed for NO_MOTION: the stack is fine and "ready" would only
            # wait for motion_controller again. What counts as arriving late
            # here is motion_controller itself.
            return
        if self._clock_pending:
            # The stack arrived after all, on a clock nobody has moved to yet.
            # A new clock restart with a count of its own: the runs spent
            # before the failure were on another attempt, and carrying them
            # over would leave this one fewer than CLOCK_TRIES, or none.
            self._clock_try = 0
            self._motion_wait_at = 0.0
            self._step, self._step_at = "ready", now
            self._set(phase=LinkState.PHASE_CONNECTING, detail=CLOCK_DETAIL,
                      attempt=0)
        else:
            self._recovering = True
            self._connected()


def main(args=None):
    rclpy.init(args=args)
    node = LinkManager()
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
