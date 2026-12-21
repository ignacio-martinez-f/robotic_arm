# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The clock restart's protocol with restart_clock_nodes.sh and the watchdog.

READS
  _ask, _ask_at, _clock_failed, _clock_sub, _clock_try, _clock_why,
  _expect_cli, _restart_cmd, _tool, _warned.

WRITES
  _ask, _ask_at, _clock_failed, _clock_heard, _clock_sub, _clock_sub_at, _tool,
  _warned.

CALLS (methods in other mixins or in the node file)
  (none)
"""

from rclpy.qos import QoSProfile, ReliabilityPolicy

from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Trigger


# The clock nodes the clock restart restarts. motion_controller is the one it
# cannot do without; tool_manager is optional (the launcher can leave it
# out), and the script restarts it only if it was up.
CLOCK_NODES = ("motion_controller", "tool_manager")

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


class ClockRestartMixin:
    """The clock restart's protocol with restart_clock_nodes.sh and the watchdog."""

    # ---- Inputs: /tool_state, /clock ----
    def _on_tool_state(self, msg):
        """Callback of /tool_state: keep the fitted tool's name, which the
        clock restart hands to the script.
        """
        self._tool = msg.name

    def _on_clock(self, msg):
        """Callback of /clock: note that the clock is being published."""
        self._clock_heard = True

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

    # ---- Running the script ----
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

    # ---- Asking the clock nodes about use_sim_time ----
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

    # ---- Telling the watchdog ----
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

    # ---- The texts of the clock step ----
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
