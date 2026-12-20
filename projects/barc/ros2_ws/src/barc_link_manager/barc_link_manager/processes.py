# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The processes of a port's stack, seen from outside ROS.

link_manager raises and lowers stacks it did not write -- Gazebo, move_group,
and for the real arm the micro-ROS agent and its robot_state_publisher and
move_group -- and has to know whether they are still there. None of them is a
node of this repo that could be asked over ROS, and asking over ROS is exactly
what fails when the thing is hung. So they are looked at the way the scripts
look at them: as processes, by their command line; arm_control, the one node
of this repo in a stack, with them.

WHY
  - Everything is launched in its own session (start_new_session). A stack
    must outlive the node that raised it: a link_manager that dies and comes
    back adopts what is up instead of taking the arm down with it. Same
    reason gazebo_gui.sh and sim_stack.sh use setsid.
  - Output goes to one log, /tmp/arm_link_manager.log, appended, never to the
    node's own stdout: a pipe nobody reads fills up and stalls the child.
    launch_barc.sh empties it when it starts, like /tmp/arm_launch.log, so it
    holds one session. Each launch opens with a header that says WHEN and
    WHAT (local ISO time, the script and its arguments): with several runs of
    the same script in one session, "the line of the failure" is only
    findable if the runs can be told apart. What the stack's NODES say
    (Gazebo, move_group, the relaunched clock nodes) is not here: the scripts
    send that to /tmp/arm_launch.log, with the rest of the nodes.
  - A failed script is reported with what it SAID, not with "look at the
    log": the Popen remembers where its own output starts in the log, and
    reason() reads back its last useful line for `detail`.

WHAT IT OWNS
  The process patterns, COPIES of projects/barc/scripts/nodes_common.sh under the same
  names: PATTERN_GZ_SERVER and PATTERN_MOVEIT for the simulator,
  PATTERN_AGENT, PATTERN_REAL_RSP, PATTERN_REAL_MOVEIT and PATTERN_ARM_CONTROL
  for the real arm.
  Two copies of a string is one too many, but a single consumer on the Python
  side does not justify a shared module; if a second one appears, these move
  to `barc` and the bash file points there. Why "gz sim" carries its space is
  explained there. The copies here carry no brackets: the bracket is for a
  pattern that can end up written on a shell's command line, and these are
  only ever an argument of the pgrep this module runs, which does not match
  itself.

  Gazebo is its SERVER, never the window: plain "gz sim" also matches
  `gz sim -g`, the window gazebo_gui.sh opens on demand, and with the window
  open and the server dead the ladder would take the dead source of /clock
  for a paused simulator instead of relaunching it. What serves /clock is the
  server, so that is what is looked for. gazebo.launch.py starts the server
  as `gz sim -s -r ...` (under a `/bin/sh -c ruby .../gz sim -s` wrapper),
  gazebo_gui.sh the window as `gz sim -g ...`; a launch that brings both
  shows them as `gz sim server` / `gz sim gui`.

WHAT IT DOES NOT DO
  Talk to the stack. move_action_visible() answers from the ROS graph, not
  from an action client: link_manager watches the stack and never talks to
  it, because motion_controller is the only client of move_group.
"""

import datetime
import os
import signal
import subprocess


# The stack scripts' own log. Named in `detail` when a script fails.
LOG = "/tmp/arm_link_manager.log"
# Where the nodes write, the stack's included. Only named, never written here.
NODES_LOG = "/tmp/arm_launch.log"
# Where the micro-ROS agent writes: the arm's sessions. Only named here.
AGENT_LOG = "/tmp/arm_agent.log"

# How the header of a launch starts; reason() stops reading at the next one.
HEADER = "== link_manager "
# Enough for any script's own words; what is beyond is not read back.
REASON_MAX = 64 * 1024
# A script line that ends like this introduces a log it quotes after it
# ("... The log:" and twenty lines of Gazebo): its last sentence is only the
# introduction, and what follows is not the script's words.
QUOTE_END = "log:"

# Copied from projects/barc/scripts/nodes_common.sh -- keep both in step. pgrep -f
# takes an extended regular expression, so the | is an alternative, as
# there.
PATTERN_GZ_SERVER = "gz sim -s|gz sim server"
PATTERN_MOVEIT = "moveit_ros_move_group/move_group"
# The node that holds Gazebo's copy of the arm, with the tool
# (barc_gazebo/launch/sim_arm.py): stopped before the arm is spawned again.
PATTERN_SIM_BODY = "__node:=sim_description"
# The real arm's stack: any micro-ROS agent, robot_state_publisher and
# move_group with the real stack's mark (link_manager's real_stack.launch.py),
# and arm_control by its install path.
PATTERN_AGENT = "micro_ros_agent"
PATTERN_REAL_RSP = "robot_state_publisher/robot_state_publisher .*barc_stack:=real"
PATTERN_REAL_MOVEIT = "moveit_ros_move_group/move_group .*barc_stack:=real"
PATTERN_ARM_CONTROL = "/lib/barc_arm_control/"

MOVE_ACTION_STATUS = "/move_action/_action/status"


# ----------------------------------------------------------------------
# Launching and reading back
# ----------------------------------------------------------------------
def launch(cmd):
    """Start cmd detached, in its own session, output appended to LOG.

    The header says when (local ISO time) and what (the command line). The
    returned Popen carries `log_from`, the offset in LOG where this run's own
    output begins, for reason().
    """
    stamp = datetime.datetime.now().astimezone().isoformat(timespec="seconds")
    with open(LOG, "ab") as log:
        log.write(f"\n{HEADER}{stamp}: {' '.join(cmd)}\n".encode())
        log.flush()
        log_from = log.tell()
        proc = subprocess.Popen(
            cmd, stdin=subprocess.DEVNULL, stdout=log,
            stderr=subprocess.STDOUT, start_new_session=True)
    proc.log_from = log_from
    return proc


def reason(proc):
    """The last useful line proc wrote to LOG, or '' if there is none.

    What a script says last is, by the scripts' own convention, why it
    stopped. Two things are not its words and are left out: another launch's
    output after it (reading stops at the next header), and a log it quotes
    after its own last line -- sim_stack.sh ends its timeout with a sentence
    that introduces twenty lines of Gazebo (QUOTE_END); the sentence before
    that introduction is the reason, what follows is Gazebo's.
    """
    log_from = getattr(proc, "log_from", None)
    if log_from is None:
        return ""
    try:
        with open(LOG, "rb") as log:
            log.seek(log_from)
            text = log.read(REASON_MAX).decode(errors="replace")
    except OSError:
        return ""
    last = ""
    for line in text.splitlines():
        line = line.strip()
        if line.startswith(HEADER):
            break
        if not line:
            continue
        if line.endswith(QUOTE_END):
            # The sentences before the introduction; a line that is only the
            # introduction leaves the line before it as the reason.
            cut = line.rfind(". ")
            if cut > 0:
                last = line[:cut].strip()
            break
        last = line
    # Without its full stop: it goes in the middle of a longer sentence.
    return last.rstrip(".")


def failure(proc, rc):
    """`<script> exited with <rc>: <its last line>; its output is in LOG`."""
    name = os.path.basename(proc.args[0]) if proc is not None else "?"
    line = reason(proc)
    said = f": {line}" if line else ""
    return f"{name} exited with {rc}{said}; its output is in {LOG}"


# ----------------------------------------------------------------------
# Looking at processes
# ----------------------------------------------------------------------
def alive(pattern):
    """True if some process's full command line matches pattern (pgrep -f)."""
    return subprocess.run(
        ["pgrep", "-f", "--", pattern],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    ).returncode == 0


def command_lines(pattern):
    """The full command lines of the processes that match pattern (pgrep -a -f).

    For telling apart two processes of the same program by their arguments:
    a micro-ROS agent on a serial device from one on UDP.
    """
    r = subprocess.run(["pgrep", "-a", "-f", "--", pattern],
                       capture_output=True, text=True)
    return [line.partition(" ")[2] for line in r.stdout.splitlines()]


def terminate(proc):
    """TERM the whole session of a process launch() started, if still running.

    Only for the helper scripts themselves (a sim_stack.sh still waiting for
    move_action when the port is closed). The stack they raised lives in yet
    another session and is lowered by its own `down`, never by this.
    """
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except OSError:
        pass


def kill(pattern, sig="TERM"):
    """Signal every process whose full command line matches pattern (pkill -f).

    Only for a piece of the port's own stack that has to go on purpose:
    move_group, to be started again with another tool (link_manager's
    _start_reload). The patterns are the stack's own, above.
    """
    subprocess.run(["pkill", f"-{sig}", "-f", "--", pattern],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def move_action_visible(node):
    """move_group's action is SERVED: its status topic has a publisher.

    The topic alone is not enough: an action client subscribes to it too, and
    motion_controller is always a client of move_action, so the name is in the
    graph whenever motion_controller is up, move_group or not. Only the server
    publishes status.
    """
    names = [name for name, _ in node.get_topic_names_and_types()]
    if MOVE_ACTION_STATUS not in names:
        return False
    return len(node.get_publishers_info_by_topic(MOVE_ACTION_STATUS)) > 0
