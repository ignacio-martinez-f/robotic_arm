"""Which port the arm is reached through, and in what phase that is.

This node is the only one that knows which port is chosen -- simulator, USB or
WiFi -- and the only one that raises and lowers what stands behind it: the
simulator's stack today, the micro-ROS agent in phase 5. It publishes that on
/link_state, latched, and every other part of the system learns about ports
from there and nowhere else: mode_manager derives NO PORT / DISCONNECTED from
it, the GUI paints the selector from it.

Why a node of its own and not the GUI or the watchdog: the GUI is a peripheral
and does not decide (a --ninguno install driven over ssh has to be able to
connect too); the watchdog judges and does not execute, and a `ros2 launch`
that hangs would stall its check loop. "Who raised Gazebo" has to be answered
with one name, the way "who moved the arm" is.

WHAT IT DOES, AND ONLY THIS (the node's card in the protocol note)
  1. Publishes the chosen port, its phase and the session on /link_state,
     latched.
  2. Raises and lowers the port's stack (sim_stack.sh up|down).
  3. Restarts the two clock nodes (motion_controller, tool_manager) on the
     port's clock after every connection and on the wall clock after every
     disconnection (restart_clock_nodes.sh sim|real), telling the watchdog
     first with expect_restart -- once: the script is told it was done
     (--avisado), and is handed what this node already knows, the tool on
     /tool_state and a /clock message heard, so it asks for neither over
     the CLI (E-10, see "THE CLOCK RESTART, SHORT" below).
  4. Enforces the two rules: a port is opened only from NO_PORT, and closed
     only with motion_active false (always, in LINK_LOST and FAILED).
  5. Watches what it raised at check_rate (5 Hz): the processes, the start-up
     progressing, /link_ok. From that come CONNECTING, CONNECTED, LINK_LOST
     and FAILED, and in LINK_LOST the D12 ladder back through the same port.
  6. Says which ports this machine can offer, and why not the others.
  7. Starts by LOOKING, not assuming: a stack found up at birth is adopted,
     never duplicated, so a link_manager that dies and comes back does not
     take the arm with it. Adopting is not trusting the clock nodes, though:
     see ADOPTING below.

WHAT IT DOES NOT: decide modes (mode_manager), judge faults (system_watchdog),
move the arm or hold any action client (motion_controller), talk to the
firmware, know which peripheral asked (input_router hides that), or kill
anything outside its stack (stop.sh is still the only full stop).

THREE MODES IN ONE PROGRAM. What is specific to a port lives in its own
module with one interface (stack_sim.py, stack_pendiente.py for USB and WiFi
until phase 5). This file never asks which port it is dealing with: it asks
the stack. See stack_sim.py for the interface.

ONE THREAD, NO WAITING. Every long step -- raising the stack (up to two
minutes), lowering it, restarting the clock nodes (a few seconds; up to 30 s
more when the script has to wait for /clock itself) -- is a detached
process that the 5 Hz tick polls. Services answer at once and the work goes
on in the tick. Nothing here blocks the executor, so a disconnect can cut the
ladder on any rung, and a stack that hangs cannot hang this node.

PHASES (LinkState.PHASE_*)
  NO_PORT        nobody chose; rescans every rescan_period s while here
  CONNECTING     stack coming up -> ready -> clock restart -> both clock
                 nodes beating again -> CONNECTED. The clock restart is run
                 up to CLOCK_TRIES times while the script hears no /clock
                 (exit 3, nothing touched), saying so in `detail`. With
                 initial_port the clock nodes are launched after this node,
                 so "ready" waits for motion_controller first -- for it
                 alone: tool_manager is optional (--sin-herramienta does not
                 launch it), and waiting for both hung CONNECTING forever
                 (E-08). That wait has its own stack_timeout, counted from
                 the moment the stack is ready: NO_MOTION.
  CONNECTED      stack up and /link_ok true
  LINK_LOST      port still chosen, working its way back (D12):
                   1. wait `grace`; /link_ok back -> CONNECTED, nothing touched
                   2. diagnose: processes alive and silent -> keep waiting
                      (paused simulator); a dead piece -> relaunch that piece
                      (the clock source: whole stack plus clock restart)
                   3. attempt++, waiting grace x attempt between attempts;
                      a stack that is back on a clock nobody moved to yet
                      (its clock restart failed) is not CONNECTED: the
                      clock restart again is the next attempt (E-20)
                   4. FAILED at max_attempts or give_up_after
  DISCONNECTING  port already NONE (D13.1); the port's name goes in detail
  FAILED         port still chosen, stack left up, no more attempts; a late
                 /link_ok still counts (D13.6), and so does a late
                 motion_controller after NO_MOTION. Such an arrival goes
                 back to CONNECTING with a fresh count of CLOCK_TRIES: it
                 is a new clock restart, not the tail of the old one

ONE CONNECTION IS ONE SESSION (D16). `session` in /link_state is 0 until the
first CONNECTED and goes up by one every time the phase reaches CONNECTED --
from CONNECTING, from LINK_LOST, from FAILED or on adopting a stack -- which
is always after the clock nodes were restarted on the port's clock, when
there was a restart to do. It is counted in _set, the one place a phase
becomes what /link_state says, so no path to CONNECTED can forget it. The
nodes that outlive the port (the GUI, mode_manager) empty what depends on
time when they see it change, and keep what is a decision: a new port is a
new clock under them, and a new Gazebo starts at the wall time (sim_stack.sh,
D16.1) precisely so that what they hear next is newer than what they hold.
Counting a reconnection that touched nothing (rung 1 of the ladder) costs
them one refill of their tf buffers; missing one that did costs the arm
painted in the pose of the last session.

THE CLOCK RESTART, SHORT (E-10 of the selector audit). C3 is on the path of
every connection -- the desktop icon goes through it exactly like Abrir in
the selector (D6), and the clock nodes are never started on simulated time
to skip it -- and it cost about 20 s, most of them waiting: the script
checked /clock, called expect_restart again and read /tool_state, each over
a `ros2` CLI that discovers the graph from scratch (sim_stack.sh stops the
daemon), then slept a fixed 5 s around the kill. This node has had a
participant up since birth, with the graph already discovered, so it:
  - calls expect_restart itself, as before, and passes --avisado when the
    call went out: one "reinicio anunciado" per restart, not two;
  - reads /tool_state by subscription (latched) and passes
    --herramienta=NAME, empty for none;
  - once everything else is ready, listens to /clock for up to CLOCK_LISTEN
    s and passes --clock-oido on the first message. A received message
    cannot be a stale publisher nor a discovery that did not finish, which
    is what made counting publishers lie (E-01). Not heard in that time,
    the script is run without the flag and waits for /clock itself, as in
    E-01, exit 3 and CLOCK_TRIES included.
Anything this node does not know, the script finds out as before: the flags
save time, they never change the outcome.

WHO /link_ok COMES FROM (E-09). Only the watchdog publishes it, and C3 waits
for it. The launcher starts the watchdog before this node, so it is there
long before the stack is; while it is not, `detail` says "esperando al
vigilante (/link_ok)" -- not "esperando /joint_states", which is what it said
for 9-15 s while /joint_states was already flowing -- and a stack_timeout
spent that way fails as NO_WATCHDOG, not as "el simulador no levantó".

ADOPTING (E-13, E-21 and E-22 of the selector audit). A stack found up at
birth has two very different stories behind it, and they look the same from
here: this node died and came back, with the clock nodes on the stack's
clock since the connection that raised it; or the stack was raised by hand
(sim_stack.sh up) or survived a partial stop, and then the launcher starts
the clock nodes on the wall clock, always. Adopting straight into CONNECTED
was right for the first and left the second CONNECTED with motion_controller
on wall time next to a simulated move_group, where every plan fails. So an
adopted stack is CONNECTING, with the clock pending, like any other:
  - for up to 3 s, until the first /link_ok sample, it is "adoptando la
    pila": /link_state already says CONNECTING (a rescan in that window used
    to publish phase None and take the node down), and set_port and
    disconnect are refused with ADOPTING (a disconnect in that window used to
    be overwritten by the adoption, leaving port NONE with the stack up);
  - then "ready", which waits for motion_controller (it may not exist yet)
    and ASKS the clock nodes that are up for use_sim_time, asynchronously.
    All of them already on the port's clock: the first story, CONNECTED
    without touching them -- a clock restart there would take motion_
    controller down in the middle of whatever it was doing. Any other
    answer, or none in ASK_TIMEOUT s: the second story, and C3 as usual.
A /link_ok that says false is LINK_LOST, as before, with the clock still
pending: the ladder's E-20 path asks and restarts the same way. No sample at
all in the 3 s is a watchdog not publishing yet, not a lost link: "ready"
waits for it like on any connection.
"""

import os
import time

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (QoSProfile, DurabilityPolicy, ReliabilityPolicy,
                       HistoryPolicy)

from ament_index_python.packages import get_package_share_directory

from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from barc.heartbeat import Heartbeat
from barc_interfaces.msg import (EventLog, Heartbeat as HeartbeatMsg,
                                 LinkState, SystemState, ToolState)
from barc_interfaces.srv import SetPort

from link_manager import procesos
from link_manager.stack_pendiente import StackPendiente
from link_manager.stack_sim import StackSim


PHASE_NAMES = {
    LinkState.PHASE_NO_PORT: "NO_PORT",
    LinkState.PHASE_CONNECTING: "CONNECTING",
    LinkState.PHASE_CONNECTED: "CONNECTED",
    LinkState.PHASE_LINK_LOST: "LINK_LOST",
    LinkState.PHASE_DISCONNECTING: "DISCONNECTING",
    LinkState.PHASE_FAILED: "FAILED",
}

# How far the repo sits above this package's installed share directory:
# install/link_manager/share/link_manager -> share -> install/link_manager ->
# install -> ros2_ws -> projects/barc -> projects -> the repo. The same walk
# barc/rutas.py draws, one level short of the umbrella.
_SHARE_TO_REPO = 7

# /link_ok is republished by the watchdog on every check (2 Hz). An older
# sample is a watchdog that went away, and silence is not consent.
LINK_OK_MAX_AGE = 2.0

# What `detail` says while "ready" waits for /link_ok (E-09): no fresh sample
# at all is the watchdog missing; a fresh false is /joint_states not flowing.
WAIT_WATCHDOG = "esperando al vigilante (/link_ok)"
WAIT_JOINTS = "esperando /joint_states"
WAIT_CLOCK = "esperando /clock"
# The watchdog is the one node the launcher leaves on its own terminal, not in
# /tmp/arm_launch.log (E-11: this text used to send the operator there).
NO_WATCHDOG = ("el vigilante (system_watchdog) no publica /link_ok; escribe "
               "en la terminal del lanzador")

# The clock nodes C3 restarts. motion_controller is the one C3 cannot do
# without; tool_manager is optional (--sin-herramienta does not launch it),
# and the script restarts it only if it was up (E-08).
CLOCK_NODES = ("motion_controller", "tool_manager")
WAIT_MOTION = "esperando a motion_controller"
# The launcher sends the nodes' output to /tmp/arm_launch.log (E-11).
NO_MOTION = "motion_controller no apareció en %.0f s; su salida, en %s"

# The first seconds of an adoption, until the first /link_ok sample (E-21).
ADOPT_WINDOW = 3.0
ADOPTING = "espera: adoptando la pila"
# How long an adoption waits for the clock nodes to say their use_sim_time
# (E-13). A node that is up answers in milliseconds; no answer is "cannot
# say", and cannot say means C3.
ASK_TIMEOUT = 5.0

# How long C3 listens for a /clock message before running the script without
# --clock-oido, which then waits for it itself (E-01). The bridge publishes
# /clock continuously and this node's participant is warm, so a message comes
# in a few tens of ms; the wait only runs out when something is wrong.
CLOCK_LISTEN = 3.0

# After restart_clock_nodes.sh exits 0, how long both clock nodes get to beat.
BEATS_TIMEOUT = 30.0

# Every failure of the clock step starts with CLOCK_FAIL and then says why:
# the operator reads the reason in `detail`, not just "look at the log".
# _fail recognises a clock failure by this prefix.
CLOCK_FAIL = "no se pudo ajustar el reloj de los nodos de movimiento"
CLOCK_DETAIL = "ajustando el reloj de los nodos de movimiento"

# restart_clock_nodes.sh exit codes that mean something to the node.
CLOCK_RC_NO_CLOCK = 3         # heard no /clock in its window; touched nothing
CLOCK_WHY_NO_CLOCK = "nadie publica /clock"

# How many times C3 runs restart_clock_nodes.sh when it answers 3 before the
# step fails (E-01). The script already waits up to 30 s for a /clock message;
# asking again covers a bridge that comes up late or a discovery that did
# not happen in that window, both seen with the stack healthy. Exit 3 touches
# nothing, so asking again is harmless. Any other failure is not retried:
# the nodes were killed and did not come back, and that is for the log.
CLOCK_TRIES = 3

# Steps of a bring-up, shared by CONNECTING and by a full relaunch in
# LINK_LOST: [down ->] up -> ready -> clock -> beats.
BRINGUP = ("down", "up", "ready", "clock", "beats")
RUNNING, DONE = "running", "done"


def default_scripts_dir():
    share = get_package_share_directory("link_manager")
    repo = os.path.abspath(os.path.join(share, *([os.pardir] * _SHARE_TO_REPO)))
    return os.path.join(repo, "scripts", "barc")


class LinkManager(Node):

    def __init__(self):
        super().__init__("link_manager")

        self.declare_parameter("initial_port", "")
        self.declare_parameter("initial_option", "")
        self.declare_parameter("max_attempts", 3)
        self.declare_parameter("give_up_after", 120.0)
        self.declare_parameter("stack_timeout", 120.0)
        self.declare_parameter("check_rate", 5.0)
        self.declare_parameter("rescan_period", 5.0)
        scripts = default_scripts_dir()
        self.declare_parameter(
            "restart_clock_cmd", os.path.join(scripts, "restart_clock_nodes.sh"))
        g = self.get_parameter
        self._max_attempts = int(g("max_attempts").value)
        self._give_up_after = float(g("give_up_after").value)
        self._stack_timeout = float(g("stack_timeout").value)
        self._restart_cmd = g("restart_clock_cmd").value

        # One module per port, all behind the same interface. The index is the
        # LinkState constant, so ports[port - 1] is stacks[port].entry().
        self._stacks = {
            LinkState.SIM: StackSim(self, scripts),
            LinkState.USB: StackPendiente(self, LinkState.USB, "usb", "USB", 3.0,
                                          "puertos serie"),
            LinkState.WIFI: StackPendiente(self, LinkState.WIFI, "wifi", "WiFi",
                                           10.0, "brazos en la red"),
        }

        # What /link_state says.
        self._port = LinkState.PORT_NONE
        self._phase = None
        self._attempt = 0
        self._detail = ""
        self._option = ""
        self._session = 0             # D16: +1 on every arrival at CONNECTED

        # What the tick works with.
        self._stack = None            # the stack of the chosen port
        self._step = ""               # sub-step inside the phase
        self._step_at = 0.0
        self._up = None               # sim_stack.sh up, while it waits
        self._down = None             # sim_stack.sh down
        self._clock_proc = None       # restart_clock_nodes.sh
        self._part = None             # the relaunch of a 'part' piece
        self._clock_pending = False   # a new /clock was born and nobody moved
        self._clock_try = 0           # runs of C3 for this /clock (CLOCK_TRIES)
        self._clock_why = ""          # why the last run of C3 did not do it
        self._clock_failed = ""       # the text of the last failed C3
        self._clock_sub = None        # /clock, only while C3 listens for it
        self._clock_sub_at = 0.0
        self._clock_heard = False
        self._tool = None             # /tool_state name; None = never read
        self._warned = False          # expect_restart went out for this C3
        self._wait_clock_nodes = False
        self._motion_wait_at = 0.0    # "ready" began waiting for it (E-08)
        self._adopted = False         # ask use_sim_time before C3 (E-13)
        self._ask = None              # {node: [client, future]} while asking
        self._ask_at = 0.0
        self._had_tool = False
        self._recovering = False      # DONE means "enlace recuperado"
        self._listen = False          # FAILED still takes a late arrival
        self._degraded = ""
        self._lost_at = 0.0
        self._wait_until = 0.0
        self._closing = None          # the stack being closed
        self._adopt_until = 0.0
        self._last_detail_at = 0.0

        self._link_ok = False
        self._link_at = 0.0
        self._link_seen = False
        self._motion_active = False
        self._beat_at = {}

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._state_pub = self.create_publisher(LinkState, "/link_state", latched)
        self._log_pub = self.create_publisher(EventLog, "/ui/event_log", 20)
        self._hb = Heartbeat(self)

        # /link_ok keeps the default QoS: the watchdog republishes it every
        # cycle from a VOLATILE publisher (same note as in mode_manager).
        self.create_subscription(Bool, "/link_ok", self._on_link_ok, 10)
        self.create_subscription(SystemState, "/system_state",
                                 self._on_system_state, latched)
        self.create_subscription(HeartbeatMsg, "/node_heartbeat",
                                 self._on_heartbeat, 50)
        # The tool the clock restart has to put back (E-10): tool_manager
        # publishes it latched, so the last one is here as soon as it exists.
        self.create_subscription(ToolState, "/tool_state",
                                 self._on_tool_state, latched)

        self.create_service(SetPort, "~/set_port", self._srv_set_port)
        self.create_service(Trigger, "~/disconnect", self._srv_disconnect)
        self.create_service(SetPort, "~/rescan", self._srv_rescan)
        self._expect_cli = self.create_client(
            Trigger, "/system_watchdog/expect_restart")

        self._rescan_timer = None
        for stack in self._stacks.values():
            stack.rescan()

        # Responsibility 7: look before assuming. A stack already up is
        # adopted, never duplicated -- but its clock nodes may be on the wall
        # clock (E-13): CONNECTING with the clock pending, and "ready" asks
        # them before deciding whether C3 is needed (ADOPTING, above).
        adopted = next((s for s in self._stacks.values() if s.alive()), None)
        if adopted is not None:
            self._stack = adopted
            self._port = adopted.port
            self._clock_pending = True
            self._wait_clock_nodes = True
            self._adopted = True
            self._adopt_until = time.monotonic() + ADOPT_WINDOW
            self.get_logger().info(
                "pila de %s en pie al arrancar: la adopto" % adopted.name)
            # Published at once (E-21, E-22): the phase is never None
            # once the node takes requests.
            self._set(phase=LinkState.PHASE_CONNECTING, attempt=0,
                      detail="adoptando la pila de %s en pie" % adopted.name)
        elif g("initial_port").value:
            self._open_initial(g("initial_port").value,
                               g("initial_option").value)
        else:
            self._enter_no_port()

        self.create_timer(1.0 / float(g("check_rate").value), self._check)

    # ================================================================ inputs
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

    def _listen_clock(self, now):
        """Start listening to /clock, once per C3; the tick decides."""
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
        """restart_clock_nodes.sh with what this node already knows (E-10)."""
        cmd = [self._restart_cmd, clock]
        if self._warned:
            cmd.append("--avisado")
        if heard:
            cmd.append("--clock-oido")
        if self._tool is not None:
            cmd.append("--herramienta=%s" % self._tool)
        return cmd

    def _motion_up(self):
        """The one clock node C3 cannot do without is in the graph (E-08)."""
        return CLOCK_NODES[0] in self.get_node_names()

    def _clock_nodes_on(self, now, sim):
        """Do the clock nodes that are up run on this clock? (E-13)

        Asks each one for use_sim_time over its parameter service, without
        waiting: None while the answers are on their way, then True if
        every node answered `sim`, False otherwise -- one on the other
        clock, one that did not answer in ASK_TIMEOUT s, one that could not
        be asked. Only a clear yes skips C3.
        """
        if self._ask is None:
            names = self.get_node_names()
            self._ask, self._ask_at = {}, now
            for n in CLOCK_NODES:
                if n in names:
                    self._ask[n] = [self.create_client(
                        GetParameters, "/%s/get_parameters" % n), None]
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
        self.get_logger().info("use_sim_time de los nodos del reloj: %s" % (
            ", ".join("%s=%s" % a for a in answers.items()) or "ninguno"))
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

    # ================================================================ output
    def _publish(self):
        msg = LinkState()
        msg.port = self._port
        msg.phase = self._phase
        msg.attempt = self._attempt
        # The M of "attempt N of M", so the screen does not carry its own
        # (E-28). uint8: a parameter beyond it would not serialise.
        msg.max_attempts = min(max(self._max_attempts, 0), 255)
        msg.detail = self._detail
        msg.ports = [self._stacks[p].entry()
                     for p in (LinkState.SIM, LinkState.USB, LinkState.WIFI)]
        msg.active_option = self._option
        msg.session = self._session
        self._state_pub.publish(msg)

    def _event(self, level, text):
        msg = EventLog()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.level = level
        msg.source = "link_manager"
        msg.text = text
        self._log_pub.publish(msg)
        if level == EventLog.LEVEL_ERROR:
            self.get_logger().error(text)
        elif level == EventLog.LEVEL_WARN:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)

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
            # A new session (D16): the phase change alone already publishes.
            self._session += 1
        if (self._port, self._phase, self._attempt, self._detail,
                self._option) != before:
            self._publish()
        if self._phase != old_phase:
            self.get_logger().info("fase %s" % PHASE_NAMES[self._phase])
            self._rescan_while_no_port()
        self._beat()

    def _beat(self):
        if self._phase == LinkState.PHASE_CONNECTING:
            self._hb.busy("conectando por %s" % self._stack.name)
        elif self._phase == LinkState.PHASE_DISCONNECTING:
            self._hb.busy(self._detail)
        elif self._phase == LinkState.PHASE_LINK_LOST and self._degraded:
            self._hb.degraded(self._degraded)
        elif self._phase == LinkState.PHASE_LINK_LOST:
            self._hb.busy(self._detail)
        else:
            self._hb.ok()

    def _expect_restart(self):
        """Tell the watchdog, without waiting for the answer.

        Remembers whether the call went out: only then is the script told
        --avisado. If it did not, the script tries on its own, as it always
        did.
        """
        if self._expect_cli.service_is_ready():
            self._expect_cli.call_async(Trigger.Request())
            self._warned = True
        else:
            self._warned = False
            self.get_logger().warning(
                "/system_watchdog/expect_restart no responde; sigo igual")

    # ================================================================ rescan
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

    # ================================================================ services
    def _refusal(self, stack, option, port_number):
        if self._adopt_until:
            return ADOPTING
        if self._phase == LinkState.PHASE_DISCONNECTING:
            return "espera: se está cerrando el puerto"
        if self._phase != LinkState.PHASE_NO_PORT:
            return "cierra el puerto primero"
        if stack is None:
            return "puerto desconocido: %s" % port_number
        if not stack.entry().available:
            return stack.entry().unavailable_reason
        return stack.option_error(option)

    def _refuse(self, res, word, why):
        """A refusal, said ONCE in /ui/event_log: here (E-28).

        The one who refuses is the one who writes it. input_router passes
        the answer back to whoever asked but no longer logs refusals from
        this node's services, which made every one of them two lines:
        "link_set_port: ..." and "connect rechazado: ...". `word` is the
        door's word for the request (connect, disconnect, rescan).
        """
        self._event(EventLog.LEVEL_WARN, "%s rechazado: %s" % (word, why))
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
        res.message = "abriendo el puerto %s (%s)" % (stack.name,
                                                      stack.label(option))
        return res

    def _srv_disconnect(self, req, res):
        if self._adopt_until:
            # E-21: _tick_adopting would overwrite the close with its own
            # decision, and the port would read NONE with the stack up.
            # Three seconds at most; the refusal says to wait.
            return self._refuse(res, "disconnect", ADOPTING)
        if self._phase == LinkState.PHASE_NO_PORT:
            return self._refuse(res, "disconnect", "no hay puerto abierto")
        if self._phase == LinkState.PHASE_DISCONNECTING:
            return self._refuse(res, "disconnect",
                                "ya se está cerrando el puerto")
        if self._phase == LinkState.PHASE_CONNECTED and self._motion_active:
            return self._refuse(res, "disconnect", "para primero")
        self._close()
        res.success, res.message = True, self._detail
        return res

    def _srv_rescan(self, req, res):
        stack = self._stacks.get(req.port)
        if stack is None:
            return self._refuse(res, "rescan",
                                "puerto desconocido: %s" % req.port)
        if stack.rescan():
            # Same guard as _rescan_all (E-22): a message with phase None
            # does not serialise, and the exception takes the node down.
            if self._phase is not None:
                self._publish()
            res.message = "lista de %s actualizada" % stack.name
        else:
            res.message = "lista de %s sin cambios" % stack.name
        # One line for the operator (E-28): ↻ used to leave nothing in the
        # log when the list did not change, and a button that says nothing
        # reads as a button that did nothing. The periodic rescan of NO_PORT
        # does not write it: it would be a line every rescan_period s.
        self._event(EventLog.LEVEL_INFO, "%s; %s" % (stack.summary(),
                                                     res.message))
        res.success = True
        return res

    # ================================================================ opening
    def _open_initial(self, key, option):
        stack = next((s for s in self._stacks.values() if s.key == key), None)
        option = option.strip()
        self._phase = LinkState.PHASE_NO_PORT     # the rules, as for anybody
        why = self._refusal(stack, option, key)
        self._phase = None
        if why:
            self._event(EventLog.LEVEL_WARN, "connect rechazado: %s" % why)
            self._enter_no_port()
            return
        self._open(stack, option, wait_clock_nodes=True)

    def _open(self, stack, option, wait_clock_nodes):
        """C0: the port is set, the stack starts, the rest happens in the tick.

        With initial_port the clock nodes come up AFTER this node (the
        launcher starts it right after mode_manager and the watchdog, so
        Gazebo loads in parallel with everything else), and C3 must wait
        until they exist.
        """
        self._stack = stack
        self._port = stack.port
        # Resolved here, once (E-28): empty is "the default", and the stack
        # is who knows which one that is. /link_state then says what is
        # open -- "arm_world.sdf" -- and the screen does not have to know
        # the default to show it, nor paint "-- choose --" with a port open.
        self._option = stack.label(option)
        self._wait_clock_nodes = wait_clock_nodes
        self._recovering = False
        self._degraded = ""
        self._event(EventLog.LEVEL_INFO, "abriendo el puerto %s (%s)"
                    % (stack.name, self._option))
        self._start_up()
        self._set(phase=LinkState.PHASE_CONNECTING, attempt=0,
                  detail=stack.progress(self))

    def _start_up(self):
        self._up = self._stack.up(self._option)
        self._stop_clock()            # what it heard was the old /clock
        self._clock_pending = True
        self._clock_try = 0
        self._clock_why = self._clock_failed = ""
        # A stack this node raised has a /clock nobody is on yet: nothing
        # to ask, C3 always (E-13 is only about adopting).
        self._adopted = False
        self._drop_ask()
        self._motion_wait_at = 0.0
        self._step, self._step_at = "up", time.monotonic()

    # ================================================================ closing
    def _close(self):
        """P1: DISCONNECTING with port already NONE; the name goes in detail."""
        self._closing = self._stack
        procesos.terminar(self._up)
        procesos.terminar(self._part)
        self._up = self._part = None
        self._stop_clock()
        self._adopted = False
        self._drop_ask()
        text = "cerrando el puerto %s" % self._closing.name
        self._port = LinkState.PORT_NONE
        self._option = ""
        self._degraded = ""
        self._event(EventLog.LEVEL_INFO, text)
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
            # ALWAYS, whatever the port (D13.2): closing mirrors opening. The
            # watchdog was told in "drain" (--avisado if that went out).
            self._clock_proc = procesos.lanzar(self._clock_cmd("real"))
            self._step = "real"
        if self._step == "real":
            proc = self._clock_proc
            rc = proc.poll()
            if rc is None:
                return
            self._clock_proc = None
            if rc != 0:
                self._event(EventLog.LEVEL_WARN,
                            "los nodos de movimiento no volvieron en reloj de "
                            "pared: %s" % procesos.fallo(proc, rc))
            self._event(EventLog.LEVEL_INFO, "puerto cerrado")
            self._enter_no_port()

    def _enter_no_port(self):
        self._stack = self._closing = None
        self._port = LinkState.PORT_NONE
        self._option = ""
        self._step = ""
        self._clock_pending = False
        self._degraded = ""
        self._set(phase=LinkState.PHASE_NO_PORT, detail="", attempt=0)

    # ================================================================ the tick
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

        Not CONNECTED straight away any more (E-13): "ready" asks the clock
        nodes for use_sim_time and runs C3 unless all of them already run
        on this port's clock. A /link_ok that says false is LINK_LOST, as
        before, with the clock still pending for the ladder (E-20). No
        sample at all in the window is not a lost link but a watchdog that
        is not publishing yet -- seen on every adoption at the launcher's
        start: its first /link_ok came after the 3 s, and the adoption read
        "enlace perdido" and then "enlace recuperado" with nothing lost --
        so that is "ready" too, which waits for it (WAIT_WATCHDOG) with
        stack_timeout, as any connection does.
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

    # ---------------------------------------------------------------- bring-up
    def _bringup(self, now):
        """One step of [down ->] up -> ready -> clock -> beats.

        Returns RUNNING, DONE, or the text of the failure.
        """
        s = self._stack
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
                    return s.why_failed(self, up, None, now - self._step_at)
                return RUNNING
            self._up = None
            if rc != 0:
                return s.why_failed(self, up, rc, now - self._step_at)
            self._step, self._step_at = "ready", now
        if self._step == "ready":
            if not (s.ready(self) and self._link()):
                if now - self._step_at > self._stack_timeout:
                    if s.ready(self) and not self._link_heard():
                        # The stack is fine; who is missing is the watchdog
                        # (E-09). Not a clock failure: a late /link_ok is
                        # still listened for from FAILED.
                        return NO_WATCHDOG
                    return s.why_failed(self, None, None, now - self._step_at)
                return RUNNING
            if self._wait_clock_nodes and not self._motion_up():
                # motion_controller alone (E-08): tool_manager is optional,
                # and the launcher starts it BEFORE motion_controller, so
                # when there is one it is already up by now. Waiting for
                # both hung here forever under --sin-herramienta; and the
                # wait is bounded, counted from the stack being ready.
                if not self._motion_wait_at:
                    self._motion_wait_at = now
                elif now - self._motion_wait_at > self._stack_timeout:
                    return NO_MOTION % (now - self._motion_wait_at,
                                        procesos.LOG_NODOS)
                return RUNNING
            self._motion_wait_at = 0.0
            if not self._clock_pending:
                return DONE
            if self._adopted:
                # E-13: an adopted stack, and the clock nodes may or may not
                # be on its clock already. Ask; C3 only if they are not.
                on = self._clock_nodes_on(now, s.clock == "sim")
                if on is None:
                    return RUNNING
                self._adopted = False
                if on:
                    self.get_logger().info(
                        "pila adoptada: los nodos del reloj ya van en el suyo; "
                        "no los reinicio")
                    self._clock_pending = False
                    self._wait_clock_nodes = False
                    return DONE
                self.get_logger().info(
                    "pila adoptada: los nodos del reloj no van en el suyo; "
                    "los reinicio")
            # A /clock message before C3, when the port's clock is simulated
            # (E-10): heard, the script does not wait for it again; not
            # heard in CLOCK_LISTEN s, the script waits for it as in E-01.
            heard = False
            if s.clock == "sim":
                self._listen_clock(now)
                heard = self._clock_heard
                if not heard and now - self._clock_sub_at < CLOCK_LISTEN:
                    return RUNNING
                self._stop_clock()
            # C3: the clock nodes restart on this port's clock. Every run
            # tells the watchdog again: a retry comes up to 30 s after the
            # last warning, near the end of its restart window. The script
            # does not tell it a second time (--avisado).
            self._clock_try += 1
            self._had_tool = "tool_manager" in self.get_node_names()
            self._expect_restart()
            self._clock_proc = procesos.lanzar(self._clock_cmd(s.clock, heard))
            self._step, self._step_at = "clock", now
            self._set(detail=self._clock_detail())
            return RUNNING
        if self._step == "clock":
            proc = self._clock_proc
            rc = proc.poll()
            if rc is None:
                return RUNNING
            self._clock_proc = None
            if rc == CLOCK_RC_NO_CLOCK:
                # Retryable (E-01): nothing was touched, and a /clock that
                # was not heard may still be heard. Back to "ready", which
                # checks the stack again and runs C3 once more.
                self._clock_why = CLOCK_WHY_NO_CLOCK
                if self._clock_try < CLOCK_TRIES:
                    self._event(EventLog.LEVEL_WARN, "reloj: %s, intento %d de "
                                "%d; lo pido otra vez" % (
                                    CLOCK_WHY_NO_CLOCK, self._clock_try,
                                    CLOCK_TRIES))
                    self._step, self._step_at = "ready", now
                    return RUNNING
                return self._clock_fail("%s (%d intentos)" % (
                    CLOCK_WHY_NO_CLOCK, self._clock_try))
            if rc != 0:
                # What the script said last names the node that did not come
                # back and where that node wrote (E-11).
                self._clock_why = ("motion_controller o tool_manager no "
                                   "arrancaron: %s" % procesos.fallo(proc, rc))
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
                self._clock_why = ("sin latido de %s tras el reinicio"
                                   % " ni de ".join(missing))
                return self._clock_fail(self._clock_why)
            return RUNNING
        return RUNNING

    def _clock_fail(self, why):
        """The text of a failed clock step: CLOCK_FAIL and the reason.

        Kept too: if the ladder gives up later on this same /clock, FAILED
        says this, and not a shorter version of it.
        """
        self._clock_failed = "%s: %s" % (CLOCK_FAIL, why)
        return self._clock_failed

    def _clock_detail(self):
        """`detail` while C3 runs: which run, and why the one before failed."""
        if self._clock_try <= 1 or not self._clock_why:
            return CLOCK_DETAIL
        return "reloj: %s, intento %d de %d" % (
            self._clock_why, self._clock_try, CLOCK_TRIES)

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
        r = self._bringup(now)
        if r == DONE:
            self._connected()
        elif r != RUNNING:
            self._fail(r)
        elif now - self._last_detail_at >= 1.0:
            self._last_detail_at = now
            self._set(detail=self._connecting_detail())

    def _connected(self):
        text = ("enlace recuperado" if self._recovering
                else "conectado por %s" % self._stack.name)
        self._recovering = False
        self._degraded = ""
        self._step = ""
        self._event(EventLog.LEVEL_INFO, text)
        self._set(phase=LinkState.PHASE_CONNECTED, detail="", attempt=0)

    def _fail(self, text):
        self._step = ""
        # What gives up is the attempt, not the listening (D13.6)... except
        # when what failed was the clock restart itself: the stack is fine and
        # "arriving late" would be true at once, and listening would turn into
        # retrying from FAILED, which the ladder never does. The retries of
        # the clock step happen BEFORE this (CLOCK_TRIES), not after it.
        self._listen = not text.startswith(CLOCK_FAIL)
        self._event(EventLog.LEVEL_ERROR, text)
        self._set(phase=LinkState.PHASE_FAILED, detail=text)

    # ---------------------------------------------------------------- connected
    def _tick_connected(self, now):
        kind, detail, action = self._stack.check()
        if kind != "ok":
            # A dead clock source is repaired, expect_restart included, in
            # this very tick (D13.4): see _lose and _repair.
            self._lose(now, kind, detail, action)
        elif not self._link():
            self._lose(now, "ok", "", "")

    def _lose(self, now, kind, detail, action):
        s = self._stack
        self._lost_at = now
        self._recovering = True
        self._step = "wait"
        self._event(EventLog.LEVEL_WARN, "enlace perdido por %s" % s.name)
        if kind == "ok":
            # Rung 1: a blink or a pause comes back by itself.
            self._wait_until = now + s.grace
            self._set(phase=LinkState.PHASE_LINK_LOST, attempt=0,
                      detail="enlace perdido por %s, esperando" % s.name)
        else:
            # A dead process does not come back by waiting: straight to rung 2.
            self._wait_until = now
            self._set(phase=LinkState.PHASE_LINK_LOST, attempt=0,
                      detail=detail)
            self._repair(now, kind, detail, action)

    # ---------------------------------------------------------------- the ladder
    def _exhausted(self, now):
        return (self._attempt >= self._max_attempts
                or now - self._lost_at >= self._give_up_after)

    def _give_up(self):
        self._fail("sin respuesta por %s; cierra el puerto y prueba otro"
                   % self._stack.name)

    def _repair(self, now, kind, detail, action):
        """Rung 2: relaunch the piece that died, and count the attempt."""
        if self._exhausted(now):
            self._give_up()
            return
        s = self._stack
        attempt = self._attempt + 1
        self._event(EventLog.LEVEL_WARN, "intento %d de %d: %s"
                    % (attempt, self._max_attempts, action))
        if kind == "part":
            self._degraded = detail
            self._part = s.repair_part()
            self._step, self._step_at = "part", now
        else:
            # The source of the clock is gone: the nodes on it are about to go
            # quiet and will be restarted. Tell the watchdog before it notices.
            self._expect_restart()
            procesos.terminar(self._part)
            self._part = None
            procesos.terminar(self._up)
            self._up = None
            self._down = s.down()
            self._step, self._step_at = "down", now
        self._set(attempt=attempt, detail=detail)

    def _tick_lost(self, now):
        s = self._stack
        if self._step == "wait":
            kind, detail, action = s.check()
            if kind != "ok":
                if now >= self._wait_until:
                    self._repair(now, kind, detail, action)
                return
            if self._link() and s.ready(self):
                if self._clock_pending:
                    # E-20: the stack is back but its /clock is new and the
                    # clock nodes never moved to it (C3 failed after a
                    # relaunch). That is not "enlace recuperado": it is C3
                    # again, as one more attempt of the ladder.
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
            self._event(EventLog.LEVEL_WARN, "intento %d de %d: %s, esperando"
                        % (attempt, self._max_attempts, s.silent_detail))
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
                    # Same as in "wait" (E-20); the attempt was already
                    # counted by the repair of the piece.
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
                self._event(EventLog.LEVEL_WARN, r)
                self._step = "wait"
                self._wait_until = now + s.grace * self._attempt
                self._set(detail=r)

    def _clock_attempt(self, now):
        """E-20: one more attempt of the ladder, to run C3 again."""
        if now < self._wait_until:
            return
        if self._exhausted(now):
            self._fail(self._clock_failed or self._clock_fail(
                "la pila volvió y el reloj no se movió"))
            return
        attempt = self._attempt + 1
        self._event(EventLog.LEVEL_WARN, "intento %d de %d: %s de nuevo"
                    % (attempt, self._max_attempts, CLOCK_DETAIL))
        self._rerun_clock(now, attempt)

    def _rerun_clock(self, now, attempt=None):
        """Back to "ready" with a fresh count of CLOCK_TRIES: C3 again."""
        self._clock_try = 0
        self._motion_wait_at = 0.0
        self._step, self._step_at = "ready", now
        self._set(attempt=attempt, detail=CLOCK_DETAIL)

    # ---------------------------------------------------------------- failed
    def _tick_failed(self, now):
        """No more attempts, but a late arrival still counts (D13.6)."""
        s = self._stack
        if not self._listen:
            return
        if self._up is not None and self._up.poll() is None:
            return
        if not (s.check()[0] == "ok" and s.ready(self) and self._link()):
            return
        if self._clock_pending and self._wait_clock_nodes \
                and not self._motion_up():
            # Failed for NO_MOTION (E-08): the stack is fine and "ready"
            # would only wait for motion_controller again. What counts as
            # arriving late here is motion_controller itself.
            return
        if self._clock_pending:
            # The stack arrived after all, on a clock nobody has moved to yet.
            # A new C3 with a count of its own: the runs spent before the
            # failure were on another attempt, and carrying them over left
            # this one fewer than CLOCK_TRIES, or none.
            self._clock_try = 0
            self._motion_wait_at = 0.0
            self._step, self._step_at = "ready", now
            self._set(phase=LinkState.PHASE_CONNECTING, detail=CLOCK_DETAIL)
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
