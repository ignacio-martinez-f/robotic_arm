# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The real arm as a port: what USB and WiFi share.

Where the simulator puts Gazebo, the real arm puts the micro-ROS agent: the
bridge between the arm's firmware (XRCE-DDS, over a serial line or over UDP)
and ROS 2. Beside it stand robot_state_publisher with the plain URDF,
move_group and arm_control (the trajectory server), all on the wall clock.
projects/barc/scripts/arm_stack.sh raises, lowers and relaunches the four; USB and
WiFi differ only in how the agent reaches the firmware and in what their
second row lists, so each is a subclass of StackArm (stack_usb.py,
stack_wifi.py) that says only that. The interface towards the node is
stack_sim.py's, listed there.

WHAT IT OWNS
  The stack, through arm_stack.sh: `up usb <device>` or `up wifi`, `down`.
  `up` starts only the pieces that are not up (its header), so relaunching
  the piece that died is running `up` again: repair_part() does exactly that
  and the pieces left standing are not touched.

  How the stack is judged:
    alive()    the agent on THIS port's transport, robot_state_publisher and
               move_group of the real stack (their mark, see
               real_stack.launch.py) and arm_control. An agent on the other
               transport is the other port's.
    check()    a dead agent is 'part': the firmware opens its session again by
               itself when the agent is back (it pings it), so the agent is
               relaunched alone. robot_state_publisher, move_group or
               arm_control dead is 'part' too. Never 'clock': the real arm
               has no /clock, and the wall clock does not die with anything.
    ready()    the four pieces up, move_action served, and FRESH
               /joint_states samples that arrived after the last start of the
               stack or of a piece of it (see below).

WHY READY LISTENS TO /joint_states ITSELF
  Neither of the two cheaper answers tells a relaunched agent from the one
  that just died. The graph keeps a dead agent's publisher for a while, and
  the watchdog's /link_ok stays true for up to its joint_state_timeout after
  the last sample: with both, an agent killed and relaunched at once reads as
  "link recovered" a tenth of a second later, and as lost again the moment
  the watchdog catches up -- two sessions for one outage (measured). So this
  module subscribes to /joint_states while its port is in use, from up() or
  from the first ready() of an adopted stack until down(), and ready() asks
  for JOINT_STATES_NEW samples that came after the last up() or
  repair_part(), the latest younger than JOINT_STATES_FRESH. Each of those
  two makes the subscription anew: a sample of the dead agent still queued in
  the old one would otherwise be taken after the start, stamped as new, and
  read as fresh for most of a second. The node still asks for /link_ok beside
  it.

WHY WAITING FOR THE SESSION IS NOT A FAILURE
  An agent that is up is a server waiting: the arm's session is the
  firmware's to open, when it is on, has the right firmware and can reach
  this machine. So "agent up and no session" is what CONNECTING says while it
  waits, what LINK_LOST says while the processes live and the arm is silent
  (silent_detail; the screen puts the attempt in front of it), and only past
  stack_timeout a failed start -- the stack relaunched as one more attempt,
  and in the end what FAILED says -- with the questions that fit the port,
  because the most likely cause is not in this machine at all.

WHY IT SAYS WHERE THE FAILURE IS WRITTEN
  What arm_stack.sh says goes to /tmp/arm_link_manager.log, the agent's own
  output to /tmp/arm_agent.log, robot_state_publisher's, move_group's and
  arm_control's to /tmp/arm_launch.log. why_failed() names the file that
  holds the reason: the script's last line when it exited with an error,
  else the piece that is missing and where that piece writes.

WHAT IT DOES NOT DO
  Reset the firmware. reset_p4.sh restarts it, and a firmware that restarts
  lets go of the drivers: on the arm, J2, J3 and J5 hold it against gravity, and
  a reset on a lost link would turn a bad cable into a fall. The ladder waits
  and relaunches this side; the reset stays a manual act. Nor does it talk to
  the firmware: it watches processes and the graph.
"""

import os
import time

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from barc_utils.link_env import link_env_path, load as load_link_env
from barc_interfaces.msg import LinkPort

from barc_link_manager import processes


FAIL = "the arm's stack did not come up"
WAIT_SESSION = "agent up, waiting for the arm's session"
JOINT_STATES = "/joint_states"
# A sample older than this is not the arm talking: the watchdog's own
# joint_state_timeout, so that the two judge freshness alike. The firmware
# publishes at tens of Hz.
JOINT_STATES_FRESH = 1.0
# How many samples must arrive after a start before the arm counts as talking:
# a single one could still be the dead agent's, delivered late. At the
# firmware's rate, three take about a tenth of a second.
JOINT_STATES_NEW = 3


class StackArm:
    """The micro-ROS agent and the wall-clock stack behind one port.

    A subclass sets port, key, name and transport (the agent's word for it on
    its command line: 'serial' or 'udp4'), and implements rescan(), summary(),
    option_error(), label(), _up_args() and _no_session().
    """

    clock = "real"
    silent_detail = WAIT_SESSION
    transport = ""

    def __init__(self, node, scripts_dir, grace):
        self._node = node
        node.declare_parameter(f"link_grace_{self.key}", grace)
        # Both ports raise the same stack with the same script, so the
        # parameter is declared by whichever of them comes first. A parameter
        # so a test or another install can point at its own copy.
        if not node.has_parameter("arm_stack_cmd"):
            node.declare_parameter(
                "arm_stack_cmd", os.path.join(scripts_dir, "arm_stack.sh"))
        self._cmd = node.get_parameter("arm_stack_cmd").value
        # link.env holds the chips, the UDP port, the arm's network and the
        # agent's address: facts of the firmware, shared with arm_stack.sh.
        # Without it this port cannot say what it offers, and says why.
        try:
            self._env = load_link_env()
            self._env_error = ""
        except (OSError, ValueError) as e:
            self._env = None
            self._env_error = f"cannot read {link_env_path()}: {e}"
        self._entry = LinkPort()
        self._joints = None   # the /joint_states subscription, while in use
        self._joints_at = 0.0  # when the last sample arrived (monotonic)
        self._joints_n = 0     # samples since the last start
        self._since = 0.0      # the last start of the stack or of a piece

    @property
    def grace(self):
        """Seconds of rung 1 for this port (parameter link_grace_<key>)."""
        return float(self._node.get_parameter(f"link_grace_{self.key}").value)

    def entry(self):
        """This port's LinkPort for /link_state."""
        return self._entry

    def _unavailable(self, reason):
        """An entry in grey with its reason, and nothing to choose."""
        return LinkPort(available=False, unavailable_reason=reason, options=[],
                        default_label="", help="", folder="")

    # ------------------------------------------------------------------
    # The stack
    # ------------------------------------------------------------------
    def up(self, option):
        """Start the stack with arm_stack.sh up and count /joint_states from
        now on. Returns the Popen.
        """
        self._listen()
        return processes.launch([self._cmd, "up"] + self._up_args(option))

    def down(self):
        """Stop counting /joint_states and run arm_stack.sh down. Returns the
        Popen.
        """
        if self._joints is not None:
            self._node.destroy_subscription(self._joints)
            self._joints = None
        return processes.launch([self._cmd, "down"])

    # The real stack's move_group, by its mark: never the simulator's.
    planner = processes.PATTERN_REAL_MOVEIT

    def repair_part(self):
        """Relaunch the missing pieces with arm_stack.sh up, which leaves the
        others alone. Returns the Popen.
        """
        # `up` again: it starts the missing pieces and leaves the rest alone.
        self._listen()
        return processes.launch([self._cmd, "up"] + self._up_args(None))

    def _listen(self):
        """Count /joint_states from now on; what came before does not count.

        The subscription is made anew each time: what the old one still holds
        may be the dead agent's last samples.
        """
        self._since = time.monotonic()
        self._joints_n = 0
        if self._joints is not None:
            self._node.destroy_subscription(self._joints)
        # Best effort matches a publisher of either reliability.
        self._joints = self._node.create_subscription(
            JointState, JOINT_STATES, self._on_joints, qos_profile_sensor_data)

    def _on_joints(self, msg):
        """Callback of /joint_states: count the sample and note when it
        arrived.
        """
        self._joints_at = time.monotonic()
        self._joints_n += 1

    def _fresh(self):
        """True when enough samples arrived since the last start and the latest
        is recent.
        """
        return (self._joints_n >= JOINT_STATES_NEW
                and self._joints_at > self._since
                and time.monotonic() - self._joints_at < JOINT_STATES_FRESH)

    def _agent_up(self):
        """The micro-ROS agent on this port's transport is running."""
        return any(f" {self.transport} " in f" {line} "
                   for line in processes.command_lines(processes.PATTERN_AGENT))

    def _missing_nodes(self):
        """The pieces of the real stack beside the agent that are not up."""
        return [name for name, pattern in (
            ("robot_state_publisher", processes.PATTERN_REAL_RSP),
            ("move_group", processes.PATTERN_REAL_MOVEIT),
            ("arm_control", processes.PATTERN_ARM_CONTROL))
            if not processes.alive(pattern)]

    def alive(self):
        """The agent and the other three pieces of the stack are all running.
        """
        return self._agent_up() and not self._missing_nodes()

    def check(self):
        """('ok', '', '') or ('part', detail, action) naming the piece that
        died; never 'clock'.
        """
        if not self._agent_up():
            return ("part", "micro-ROS agent closed, relaunching",
                    "relaunching the micro-ROS agent")
        missing = " and ".join(self._missing_nodes())
        if missing:
            return "part", f"{missing} closed, relaunching", f"relaunching {missing}"
        return "ok", "", ""

    def _session(self, node):
        """The arm's session is open: /joint_states has a publisher."""
        return node.count_publishers(JOINT_STATES) > 0

    def ready(self, node):
        """The stack serves motion: all pieces up, move_action served and fresh
        /joint_states.
        """
        if self._joints is None:
            # An adopted stack: nobody called up(), and listening starts here.
            self._listen()
        return (self._fresh() and self.alive()
                and processes.move_action_visible(node))

    def progress(self, node):
        """`detail` while connecting: the first thing that is not there yet."""
        if not self._agent_up():
            return "starting the micro-ROS agent"
        if self._missing_nodes() or not processes.move_action_visible(node):
            return "agent up, starting robot_state_publisher, move_group and arm_control"
        if not self._fresh():
            return WAIT_SESSION
        # Everything is there as the node sees it, and arm_stack.sh up is
        # still making sure of move_action on its own.
        return "the arm's session is open; waiting for arm_stack.sh to finish"

    def why_failed(self, node, proc, rc, waited):
        """`detail` of a stack that never came up: the script's failure if it
        exited with an error, else the first missing piece and the log that
        holds its output.
        """
        if rc:
            return f"{FAIL}: {processes.failure(proc, rc)}"
        missing = " and ".join(self._missing_nodes())
        if not self._agent_up():
            why = (f"the micro-ROS agent is not up; its output is in "
                   f"{processes.AGENT_LOG}")
        elif missing:
            why = f"{missing} not up; their output is in {processes.NODES_LOG}"
        elif not processes.move_action_visible(node):
            why = (f"no move_action; move_group's output is in "
                   f"{processes.NODES_LOG}")
        elif self._session(node):
            why = (f"the arm's session is open and {JOINT_STATES} is not "
                   f"arriving; the agent's output is in {processes.AGENT_LOG}")
        else:
            why = (f"no session from the arm: {self._no_session()}; the "
                   f"agent's output is in {processes.AGENT_LOG}")
        return f"{FAIL} in {waited:.0f} s: {why}"
