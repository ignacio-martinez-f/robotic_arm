"""The SIM port: everything link_manager knows about the simulator, and nothing else.

The application is three modes of operation in one program, one per port:
simulator, USB and WiFi. What is SPECIFIC to a port lives in its own module
with the same interface towards the common part -- this file for SIM,
stack_usb.py and stack_wifi.py in phase 5 (stack_pendiente.py stands in for
them until then) -- and link_manager_node.py only ever talks to that
interface. No `if port == SIM` in the node: when it needs something that
differs between ports, it asks the stack.

The interface, as the node uses it:

    port, key, name, clock   LinkState constant, parameter suffix ('sim'),
                             name for the operator ('SIM'), argument for
                             restart_clock_nodes.sh ('sim' | 'real')
    grace                    link_grace_<key>: rung 1 of the D12 ladder
    entry()                  this port's LinkPort for /link_state
    rescan() -> bool         look again at what this port can offer; True if
                             the list changed
    summary()                what the last rescan found, one line for
                             /ui/event_log after ↻ ("mundos: 2 en la carpeta")
    option_error(option)     '' if the option can be opened, else why not
    label(option)            what the option is called when empty is default
    up(option) / down()      Popen of the stack's own script
    alive()                  the whole stack is up (adopt it at birth)
    check()                  (kind, detail, action): 'ok', 'clock' (the
                             source of /clock died) or 'part' (a piece that
                             can be relaunched on its own died)
    ready(node)              the stack serves what motion needs
    progress(node)           `detail` while connecting
    repair_part()            Popen relaunching the 'part' piece alone
    silent_detail            processes alive and no data
    why_failed(node, proc, rc, waited)
                             `detail` when the stack never came up: rc is
                             the exit code of up()'s script, or None if it
                             is still running or exited 0 and the stack was
                             not ready in `waited` s. The reason itself, and
                             the file where it is written (E-11)

WHAT SIM IS. sim_stack.sh up|down: Gazebo headless with gz_ros2_control,
robot_state_publisher with Gazebo's URDF, the /clock bridge and move_group,
all from one sim_moveit.launch.py. Gazebo is the source of /clock, so losing it
means a new clock and a clock restart (D13.3); move_group is not, so it is
relaunched on its own (sim_move_group.launch.py, the move_group piece of
sim_moveit.launch.py) without touching Gazebo or anybody's clock.
"Gazebo" in this file is always its server, PATRON_GZ_SERVIDOR (E-14): the
window that gazebo_gui.sh opens is a client that neither serves /clock nor
belongs to the stack, and while it matched, a dead server with the window
open read as a paused simulator.

THE WORLDS (D14, D15.1, D15.2). The option of this port is the world. The list
is every *.sdf in robotic_arm_external/barc/worlds/, a folder this module
creates if it is missing and publishes in `folder` so the GUI can open it. The
default world, arm_world.sdf, is ALWAYS offered: if it is not in the folder it
is copied back from sim_gazebo's share before listing, so deleting it by hand
cannot leave the simulator without its reference world.

WHY IT DID NOT COME UP (E-11). "el simulador no levantó; mira
/tmp/arm_launch.log" sent the operator to the wrong file: what sim_stack.sh
says goes to /tmp/arm_link_manager.log, and only Gazebo's and move_group's own
output goes to /tmp/arm_launch.log. why_failed() says the reason and names
the file that holds it: sim_stack.sh's exit 2 is a world that does not exist
(its header); any other exit, the last line it wrote; still waiting, the
piece that is missing, which is Gazebo's and move_group's business.
"""

import os
import shutil

from ament_index_python.packages import get_package_share_directory

from barc.rutas import external_path
from barc_interfaces.msg import LinkOption, LinkPort, LinkState

from link_manager import procesos


DEFAULT_WORLD = "arm_world.sdf"

# sim_stack.sh up: "el mundo pedido no existe; no se lanza nada" (its header).
UP_RC_NO_WORLD = 2
FAIL = "el simulador no levantó"


class StackSim:
    """The simulator as a port."""

    port = LinkState.SIM
    key = "sim"
    name = "SIM"
    clock = "sim"

    silent_detail = "¿simulador en pausa?"

    def __init__(self, node, scripts_dir):
        self._node = node
        node.declare_parameter("link_grace_sim", 5.0)
        node.declare_parameter("worlds_folder", external_path("barc", "worlds"))
        node.declare_parameter(
            "sim_stack_cmd", os.path.join(scripts_dir, "sim_stack.sh"))
        self._folder = node.get_parameter("worlds_folder").value
        self._cmd = node.get_parameter("sim_stack_cmd").value
        self._share = os.path.join(
            get_package_share_directory("sim_gazebo"), "worlds")
        self._worlds = None
        self._world = DEFAULT_WORLD       # the one the last up() asked for
        self._entry = LinkPort()

    @property
    def grace(self):
        return float(self._node.get_parameter("link_grace_sim").value)

    # ------------------------------------------------------------ the list
    def entry(self):
        return self._entry

    def rescan(self):
        """Re-read the worlds folder, putting the default world back first."""
        try:
            os.makedirs(self._folder, exist_ok=True)
            mine = os.path.join(self._folder, DEFAULT_WORLD)
            shipped = os.path.join(self._share, DEFAULT_WORLD)
            if not os.path.isfile(mine) and os.path.isfile(shipped):
                shutil.copy2(shipped, mine)
                self._node.get_logger().info(
                    "repuesto %s en %s" % (DEFAULT_WORLD, self._folder))
            found = sorted(f for f in os.listdir(self._folder)
                           if f.endswith(".sdf")
                           and os.path.isfile(os.path.join(self._folder, f)))
        except OSError as e:
            self._node.get_logger().warning(
                "no pude leer la carpeta de mundos %s: %s" % (self._folder, e))
            found = []
        # The default always first, and always there: if the copy failed, the
        # shipped one is what sim_stack.sh will find anyway.
        worlds = [DEFAULT_WORLD] + [w for w in found if w != DEFAULT_WORLD]
        if worlds == self._worlds:
            return False
        self._worlds = worlds
        self._entry = LinkPort(
            available=True,
            unavailable_reason="",
            options=[LinkOption(value=w, text=w, available=True,
                                unavailable_reason="", signal_dbm=0)
                     for w in worlds],
            default_label=DEFAULT_WORLD,
            help=("Sin elegir se usa: %s. Los mundos propios van en %s."
                  % (DEFAULT_WORLD, self._folder)),
            folder=self._folder,
        )
        return True

    def summary(self):
        # The default counts: it is always offered, copied back or not.
        return "mundos: %d en la carpeta" % len(self._worlds or [])

    def option_error(self, option):
        if option and option not in (self._worlds or []):
            return "no existe el mundo %s" % option
        return ""

    def label(self, option):
        return option or DEFAULT_WORLD

    # ------------------------------------------------------------ the stack
    def up(self, option):
        self._world = self.label(option)
        return procesos.lanzar([self._cmd, "up", self._world])

    def down(self):
        return procesos.lanzar([self._cmd, "down"])

    def alive(self):
        return (procesos.vivo(procesos.PATRON_GZ_SERVIDOR)
                and procesos.vivo(procesos.PATRON_MOVEIT))

    def check(self):
        if not procesos.vivo(procesos.PATRON_GZ_SERVIDOR):
            return "clock", "Gazebo se cerró, relanzando", "relanzando Gazebo"
        if not procesos.vivo(procesos.PATRON_MOVEIT):
            return ("part", "move_group se cerró, relanzando",
                    "relanzando move_group")
        return "ok", "", ""

    def ready(self, node):
        return (procesos.vivo(procesos.PATRON_MOVEIT)
                and procesos.move_action_visible(node))

    def progress(self, node):
        if not procesos.vivo(procesos.PATRON_GZ_SERVIDOR):
            return "arrancando Gazebo"
        if not procesos.move_action_visible(node):
            return "Gazebo en pie, esperando move_action"
        return "move_action en pie, esperando los controladores"

    def why_failed(self, node, proc, rc, waited):
        if rc == UP_RC_NO_WORLD:
            return "%s: sim_stack.sh salió con %d: el mundo %s no existe; " \
                "su salida, en %s" % (FAIL, rc, self._world, procesos.LOG)
        if rc:
            return "%s: %s" % (FAIL, procesos.fallo(proc, rc))
        # Still waiting, or up and not ready: say which piece is missing.
        # That piece is a node, and nodes write to the other log.
        if not procesos.vivo(procesos.PATRON_GZ_SERVIDOR):
            falta = "Gazebo no está en pie"
        elif not procesos.vivo(procesos.PATRON_MOVEIT):
            falta = "move_group no está en pie"
        elif not procesos.move_action_visible(node):
            falta = "sin move_action"
        else:
            falta = "move_action en pie y sin /joint_states"
        return "%s en %.0f s: %s; la salida de Gazebo y move_group, en %s" % (
            FAIL, waited, falta, procesos.LOG_NODOS)

    def repair_part(self):
        return procesos.lanzar(
            ["ros2", "launch", "link_manager", "sim_move_group.launch.py"])
