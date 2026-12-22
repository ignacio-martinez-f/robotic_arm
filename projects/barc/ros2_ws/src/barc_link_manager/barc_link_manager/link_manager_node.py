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
  /tool_state (the tool the clock restart puts back), /execution_state
  (motion_controller: whether move_group plans for the fitted tool), /clock
  (only while the clock restart listens for it), /joint_states (only while
  USB or WiFi is in use: stack_arm.py counts the fresh samples to tell that
  the arm is talking again after a start or a relaunch) and the processes of
  its stack (processes.py).

WHAT IT SERVES
  ~/set_port, ~/disconnect, ~/rescan, called through input_router.
  ~/reset_world (Trigger): puts the simulator's loose objects back where the
  world file puts them. Only with the simulator CONNECTED, nothing moving and
  no tool change under way; any other time it refuses, saying why (see
  _srv_reset_world in connected.py).

WHAT IT CALLS
  system_watchdog/expect_restart (Trigger), before every restart of the clock
  nodes, and the clock nodes' get_parameters, to ask an adopted stack's nodes
  for use_sim_time. The stack and the clock restart themselves are scripts and
  launch files run as detached processes.

WHAT IT PUBLISHES
  /link_state (latched, on change only), /ui/event_log, /node_heartbeat.
  /link_state carries `reloading`: true while move_group is relaunched for the
  fitted tool (see _start_reload).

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

WHERE THINGS ARE
  link_manager_node.py  the map: header, wiring of every parameter, publisher, subscription, service and timer, the tick, main
  readings.py           what the node hears: /link_ok and its freshness, /system_state, /node_heartbeat
  reporting.py          what the node says: /link_state, its heartbeat state, a refusal in /ui/event_log
  rescan.py             which ports this machine offers: rescanning, the NO_PORT rescan, ~/rescan
  clock_restart.py      the clock restart's protocol: flags, exit codes, /clock, use_sim_time, the watchdog
  opening.py            opening a port: ~/set_port rules, the initial port, starting the stack, adopting
  closing.py            closing a port: ~/disconnect, DISCONNECTING, entering NO_PORT
  bringup.py            CONNECTING: the bring-up steps, a start that fails, the exits CONNECTED and FAILED
  connected.py          CONNECTED: watching for a loss, the planner's fitted tool, the world put back
  ladder.py             LINK_LOST and FAILED: the reconnection ladder, giving up, a late arrival
  processes.py          the processes of a port's stack, seen from outside ROS
  stack_sim.py          the SIM port: Gazebo's stack and the worlds it offers
  stack_arm.py          the real arm's stack, shared by USB and WiFi
  stack_usb.py          the USB port: serial devices and what is USB's own
  stack_wifi.py         the WiFi port: the arm over UDP on its own network
  world_file.py         what a world file says about its objects, for reset_world
"""

import os
import time

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from barc_utils.eventlog import EventLogger
from barc_utils.heartbeat import Heartbeat
from barc_utils.paths import repo_root
from barc_utils.qos import LATCHED
from barc_interfaces.msg import (ExecutionState, Heartbeat as HeartbeatMsg,
                                 LinkState, SystemState, ToolState)
from barc_interfaces.srv import SetPort

from barc_link_manager.stack_sim import StackSim
from barc_link_manager.stack_usb import StackUsb
from barc_link_manager.stack_wifi import StackWifi

from barc_link_manager.readings import ReadingsMixin
from barc_link_manager.reporting import ReportingMixin
from barc_link_manager.rescan import RescanMixin
from barc_link_manager.clock_restart import ClockRestartMixin
from barc_link_manager.opening import OpeningMixin
from barc_link_manager.closing import ClosingMixin
from barc_link_manager.bringup import BringupMixin
from barc_link_manager.connected import ConnectedMixin
from barc_link_manager.ladder import LadderMixin


def default_scripts_dir():
    """Folder of the stack scripts (projects/barc/scripts) in this checkout;
    the default of the script parameters.
    """
    return os.path.join(repo_root(), "projects", "barc", "scripts")


class LinkManager(ReadingsMixin, ReportingMixin, RescanMixin,
                  ClockRestartMixin, OpeningMixin, ClosingMixin,
                  BringupMixin, ConnectedMixin, LadderMixin, Node):
    """The link manager: the wiring and the tick; the rest is in the mixins."""

    # ---- Wiring: every parameter, publisher, subscription, service and timer ----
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

    # ---- The tick: each phase's work lives in its own module ----
    def _check(self):
        """The tick, every 1 / check_rate s: reap the helper processes that
        finished, then do the work of the current phase.
        """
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

    # Where each responsibility lives (one mixin per file, one titled block each):
    #   readings.py       /link_ok, /system_state, /node_heartbeat
    #   reporting.py      /link_state, the heartbeat state, refusals in the event log
    #   rescan.py         the ports on offer, ~/rescan
    #   clock_restart.py  the clock restart's protocol
    #   opening.py        ~/set_port, the initial port, starting, adopting
    #   closing.py        ~/disconnect, DISCONNECTING, NO_PORT
    #   bringup.py        CONNECTING, a start that fails, CONNECTED and FAILED as exits
    #   connected.py      CONNECTED, the planner's fitted tool, ~/reset_world
    #   ladder.py         LINK_LOST, the reconnection ladder, FAILED


def main(args=None):
    """Entry point of `link_manager`: spin the node until a signal or a
    shutdown ends it.
    """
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
