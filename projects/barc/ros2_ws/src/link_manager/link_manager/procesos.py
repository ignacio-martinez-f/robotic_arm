"""The processes of a port's stack, seen from outside ROS.

link_manager raises and lowers stacks it did not write -- Gazebo, move_group,
later the micro-ROS agent -- and has to know whether they are still there.
None of them is a node of this repo that could be asked over ROS, and asking
over ROS is exactly what fails when the thing is hung. So they are looked at
the way the scripts look at them: as processes, by their command line.

Four rules, each learned somewhere else in this repo:

- Everything is launched in its own session (start_new_session). A stack must
  outlive the node that raised it: a link_manager that dies and comes back
  adopts what is up instead of taking the arm down with it (responsibility 7
  of the node). Same reason gazebo_gui.sh and sim_stack.sh use setsid.
- Output goes to one log, /tmp/arm_link_manager.log, appended, never to the
  node's own stdout: a pipe nobody reads fills up and stalls the child.
  launch_barc.sh empties it when it starts, like /tmp/arm_launch.log, so it
  holds one session. Each launch opens with a header that says WHEN and WHAT
  (local ISO time, the script and its arguments): with several runs of the
  same script in one session, "the line of the failure" is only findable if
  the runs can be told apart (E-11 of the selector audit). What the stack's
  NODES say (Gazebo, move_group, the relaunched clock nodes) is not here: the
  scripts send that to /tmp/arm_launch.log, with the rest of the nodes.
- A failed script is reported with what it SAID, not with "look at the log"
  (E-11): the Popen remembers where its own output starts in the log, and
  motivo() reads back its last useful line for `detail`.
- The patterns are COPIES of scripts/barc/nodos_comun.sh (PATRON_GZ_SERVIDOR,
  PATRON_MOVEIT). Two copies of a string is one too many, but a single
  consumer on the Python side does not yet justify a shared module; if a
  second one appears, these move to `barc` and nodos_comun.sh points there.
  Why "gz sim" carries its space is explained there.
- Gazebo is its SERVER, never the window (E-14 of the selector audit). The
  plain "gz sim" this file used to carry also matches `gz sim -g`, the
  window gazebo_gui.sh opens on demand: with the window open and the server
  dead, "Gazebo is up" was still true, and the ladder took the dead source
  of /clock for a paused simulator ("¿simulador en pausa?") instead of
  relaunching it. What serves /clock is the server, so that is what is
  looked for. Seen with ps on this machine: gazebo.launch.py starts the
  server as `gz sim -s -r ...` (under a `/bin/sh -c ruby .../gz sim -s`
  wrapper), gazebo_gui.sh the window as `gz sim -g ...`; a launch that
  brings both shows them as `gz sim server` / `gz sim gui`.

move_action_visible() answers from the ROS graph, not from an action client:
link_manager watches the stack, it never talks to it (D11 of the protocol
note: motion_controller is the only client of move_group).
"""

import datetime
import os
import signal
import subprocess


LOG = "/tmp/arm_link_manager.log"
# Where the nodes write, the stack's included. Only named, never written here.
LOG_NODOS = "/tmp/arm_launch.log"

# How the header of a launch starts; motivo() stops reading at the next one.
CABECERA = "== link_manager "
# Enough for any script's own words; what is beyond is not read back.
MOTIVO_MAX = 64 * 1024

# Copied from scripts/barc/nodos_comun.sh -- keep both in step. pgrep -f takes
# an extended regular expression, so the | is an alternative, as there.
PATRON_GZ_SERVIDOR = "gz sim -s|gz sim server"
PATRON_MOVEIT = "moveit_ros_move_group/move_group"

MOVE_ACTION_STATUS = "/move_action/_action/status"


def lanzar(cmd):
    """Start cmd detached, in its own session, output appended to LOG.

    The header says when (local ISO time) and what (the command line). The
    returned Popen carries `desde`, the offset in LOG where this run's own
    output begins, for motivo().
    """
    hora = datetime.datetime.now().astimezone().isoformat(timespec="seconds")
    with open(LOG, "ab") as log:
        log.write(("\n%s%s: %s\n" % (CABECERA, hora, " ".join(cmd))).encode())
        log.flush()
        desde = log.tell()
        proc = subprocess.Popen(
            cmd, stdin=subprocess.DEVNULL, stdout=log,
            stderr=subprocess.STDOUT, start_new_session=True)
    proc.desde = desde
    return proc


def motivo(proc):
    """The last useful line proc wrote to LOG, or '' if there is none.

    What a script says last is, by the scripts' own convention, why it
    stopped. Two things are not its words and are left out: another launch's
    output after it (reading stops at the next header), and a log it quotes
    after its own last line -- sim_stack.sh ends its timeout with "... El
    log:" and twenty lines of Gazebo; that line is the reason, what follows
    is Gazebo's.
    """
    desde = getattr(proc, "desde", None)
    if desde is None:
        return ""
    try:
        with open(LOG, "rb") as log:
            log.seek(desde)
            texto = log.read(MOTIVO_MAX).decode(errors="replace")
    except OSError:
        return ""
    ultima = ""
    for linea in texto.splitlines():
        linea = linea.strip()
        if linea.startswith(CABECERA):
            break
        if not linea:
            continue
        if linea.endswith("El log:"):
            return linea[:-len("El log:")].strip().rstrip(".")
        ultima = linea
    # Without its full stop: it goes in the middle of a longer sentence.
    return ultima.rstrip(".")


def fallo(proc, rc):
    """`<script> salió con <rc>: <its last line>; su salida, en LOG` (E-11)."""
    nombre = os.path.basename(proc.args[0]) if proc is not None else "?"
    linea = motivo(proc)
    return "%s salió con %d%s; su salida, en %s" % (
        nombre, rc, ": " + linea if linea else "", LOG)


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
