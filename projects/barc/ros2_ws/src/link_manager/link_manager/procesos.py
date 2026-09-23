"""The processes of a port's stack, seen from outside ROS.

link_manager raises and lowers stacks it did not write -- Gazebo, move_group,
later the micro-ROS agent -- and has to know whether they are still there.
None of them is a node of this repo that could be asked over ROS, and asking
over ROS is exactly what fails when the thing is hung. So they are looked at
the way the scripts look at them: as processes, by their command line.

Three rules, each learned somewhere else in this repo:

- Everything is launched in its own session (start_new_session). A stack must
  outlive the node that raised it: a link_manager that dies and comes back
  adopts what is up instead of taking the arm down with it (responsibility 7
  of the node). Same reason gazebo_gui.sh and sim_stack.sh use setsid.
- Output goes to one log, /tmp/arm_link_manager.log, appended, never to the
  node's own stdout: a pipe nobody reads fills up and stalls the child.
- The patterns are COPIES of scripts/barc/nodos_comun.sh (PATRON_GAZEBO,
  PATRON_MOVEIT). Two copies of a string is one too many, but a single
  consumer on the Python side does not yet justify a shared module; if a
  second one appears, these move to `barc` and nodos_comun.sh points there.
  Why "gz sim" carries its space is explained there.

move_action_visible() answers from the ROS graph, not from an action client:
link_manager watches the stack, it never talks to it (D11 of the protocol
note: motion_controller is the only client of move_group).
"""

import os
import signal
import subprocess


LOG = "/tmp/arm_link_manager.log"

# Copied from scripts/barc/nodos_comun.sh -- keep both in step.
PATRON_GAZEBO = "gz sim"
PATRON_MOVEIT = "moveit_ros_move_group/move_group"

MOVE_ACTION_STATUS = "/move_action/_action/status"


def lanzar(cmd):
    """Start cmd detached, in its own session, output appended to LOG."""
    with open(LOG, "ab") as log:
        log.write(("\n== link_manager: %s\n" % " ".join(cmd)).encode())
        log.flush()
        return subprocess.Popen(
            cmd, stdin=subprocess.DEVNULL, stdout=log,
            stderr=subprocess.STDOUT, start_new_session=True)


def vivo(patron):
    """True if some process's full command line matches patron (pgrep -f)."""
    return subprocess.run(
        ["pgrep", "-f", "--", patron],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    ).returncode == 0


def terminar(proc):
    """TERM the whole session of a process lanzar() started, if still running.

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
