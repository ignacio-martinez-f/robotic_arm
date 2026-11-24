"""The SIM port: everything link_manager knows about the simulator, and nothing else.

The application is three modes of operation in one program, one per port:
simulator, USB and WiFi. What is SPECIFIC to a port lives in its own module
with the same interface towards the common part -- this file for SIM,
stack_usb.py and stack_wifi.py for the real arm, both on stack_arm.py -- and
link_manager_node.py only ever talks to that interface. No `if port == SIM` in
the node: when it needs something that differs between ports, it asks the
stack.

THE INTERFACE, AS THE NODE USES IT
  port, key, name, clock   LinkState constant, parameter suffix ('sim'),
                           name for the operator ('SIM'), argument for
                           restart_clock_nodes.sh ('sim' | 'real')
  grace                    link_grace_<key>: rung 1 of the reconnection ladder
  entry()                  this port's LinkPort for /link_state
  rescan() -> bool         look again at what this port can offer; True if
                           the list changed
  summary()                what the last rescan found, one line for
                           /ui/event_log after a rescan ("worlds: 2 in the
                           folder")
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
  planner                  the pattern of this stack's move_group, which
                           link_manager stops to relaunch it with another tool
  body_differs()           whether the arm in the simulator has another tool
                           than the fitted one (only this stack has a body:
                           the real arm's tool is bolted on by hand)
  body                     the pattern of what holds that arm's model, stopped
                           before it is spawned again
  respawn_body()           Popen spawning the arm again with the fitted tool
  reset_world()            (ok, message): the world's loose objects back where
                           its file puts them, the simulator running on
  silent_detail            processes alive and no data
  why_failed(node, proc, rc, waited)
                           `detail` when the stack never came up: rc is the
                           exit code of up()'s script, or None if it is still
                           running or exited 0 and the stack was not ready in
                           `waited` s. The reason itself, and the file where
                           it is written

WHAT IT OWNS
  The stack: sim_stack.sh up|down, Gazebo headless with gz_ros2_control,
  robot_state_publisher with Gazebo's URDF, the /clock bridge and move_group,
  all from one sim_moveit.launch.py. Gazebo is the source of /clock, so losing
  it means a new clock and a clock restart; move_group is not, so it is
  relaunched on its own (sim_move_group.launch.py, the move_group piece of
  sim_moveit.launch.py) without touching Gazebo or anybody's clock. "Gazebo"
  in this file is always its server, PATTERN_GZ_SERVER: the window that
  gazebo_gui.sh opens is a client that neither serves /clock nor belongs to
  the stack, and a dead server with the window open must not read as a paused
  simulator.

  The worlds. The option of this port is the world. The list is every *.sdf in
  ~/.local/share/barc/worlds/, a folder this module creates if it is
  missing and publishes in `folder` so the GUI can open it. The worlds
  barc_gazebo ships (arm_world.sdf, the default, and the examples such as
  cube_stacking.sdf) are ALWAYS offered: one missing from the folder is
  copied back from barc_gazebo's share before listing, so deleting it by hand
  cannot leave the simulator without its reference world.

  Putting a world back (reset_world). The loose objects of the world open --
  every model that is not static, not the arm -- go back to the poses its
  file gives them, in one call to Gazebo (set_pose_vector), with the
  simulator running on: the arm, its clock and everything else stay. That is
  how the cubes of an example are put back for the next run.

WHY IT SAYS WHERE THE FAILURE IS WRITTEN
  What sim_stack.sh says goes to /tmp/arm_link_manager.log, and only Gazebo's
  and move_group's own output goes to /tmp/arm_launch.log. why_failed() says
  the reason and names the file that holds it: sim_stack.sh's exit 2 is a
  world that does not exist (its header); any other exit, the last line it
  wrote; still waiting, the piece that is missing, which is Gazebo's and
  move_group's business.
"""

import math
import os
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from barc_utils.fitted import gazebo_model, sim_model_id
from barc_utils.paths import data_path
from barc_interfaces.msg import LinkOption, LinkPort, LinkState

from barc_link_manager import processes


DEFAULT_WORLD = "arm_world.sdf"

# sim_stack.sh up exits with this when the world asked for does not exist,
# having launched nothing (its header).
UP_RC_NO_WORLD = 2
FAIL = "the simulator did not come up"


class StackSim:
    """The simulator as a port."""

    port = LinkState.SIM
    key = "sim"
    name = "SIM"
    clock = "sim"

    silent_detail = "simulator paused?"
    planner = processes.PATTERN_MOVEIT
    body = processes.PATTERN_SIM_BODY

    def __init__(self, node, scripts_dir):
        self._node = node
        # How long a silent link is waited for before anything is relaunched:
        # a Gazebo paused by hand, or loaded for a moment, comes back by itself.
        node.declare_parameter("link_grace_sim", 5.0)
        # Outside the repo, so worlds made or downloaded by the operator are
        # never versioned and survive a fresh clone.
        node.declare_parameter("worlds_folder", data_path("worlds"))
        # A parameter so a test or another install can point at its own copy;
        # by default, the script next to the others in projects/barc/scripts.
        node.declare_parameter(
            "sim_stack_cmd", os.path.join(scripts_dir, "sim_stack.sh"))
        g = node.get_parameter
        self._folder = g("worlds_folder").value
        self._cmd = g("sim_stack_cmd").value
        self._share = os.path.join(
            get_package_share_directory("barc_gazebo"), "worlds")
        self._worlds = None
        self._world = DEFAULT_WORLD       # the one the last up() asked for
        self._entry = LinkPort()

    @property
    def grace(self):
        return float(self._node.get_parameter("link_grace_sim").value)

    # ------------------------------------------------------------------
    # The list
    # ------------------------------------------------------------------
    def entry(self):
        return self._entry

    def rescan(self):
        """Re-read the worlds folder, putting the default world back first."""
        try:
            os.makedirs(self._folder, exist_ok=True)
            stock = sorted(f for f in os.listdir(self._share) if f.endswith(".sdf")) \
                if os.path.isdir(self._share) else [DEFAULT_WORLD]
            for name in stock:
                mine = os.path.join(self._folder, name)
                shipped = os.path.join(self._share, name)
                if not os.path.isfile(mine) and os.path.isfile(shipped):
                    shutil.copy2(shipped, mine)
                    self._node.get_logger().info(f"put {name} back in {self._folder}")
            found = sorted(f for f in os.listdir(self._folder)
                           if f.endswith(".sdf")
                           and os.path.isfile(os.path.join(self._folder, f)))
        except OSError as e:
            self._node.get_logger().warning(
                f"could not read the worlds folder {self._folder}: {e}")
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
            help=f"With nothing chosen: {DEFAULT_WORLD}. Own worlds: {self._folder}",
            folder=self._folder,
        )
        return True

    def summary(self):
        # The default counts: it is always offered, copied back or not.
        return f"worlds: {len(self._worlds or [])} in the folder"

    def option_error(self, option):
        if option and option not in (self._worlds or []):
            return f"world {option} does not exist"
        return ""

    def label(self, option):
        return option or DEFAULT_WORLD

    # ------------------------------------------------------------------
    # The stack
    # ------------------------------------------------------------------
    def up(self, option):
        self._world = self.label(option)
        return processes.launch([self._cmd, "up", self._world])

    def down(self):
        return processes.launch([self._cmd, "down"])

    def alive(self):
        return (processes.alive(processes.PATTERN_GZ_SERVER)
                and processes.alive(processes.PATTERN_MOVEIT))

    def check(self):
        if not processes.alive(processes.PATTERN_GZ_SERVER):
            return "clock", "Gazebo closed, relaunching", "relaunching Gazebo"
        if not processes.alive(processes.PATTERN_MOVEIT):
            return ("part", "move_group closed, relaunching",
                    "relaunching move_group")
        return "ok", "", ""

    def ready(self, node):
        return (processes.alive(processes.PATTERN_MOVEIT)
                and processes.move_action_visible(node))

    def progress(self, node):
        if not processes.alive(processes.PATTERN_GZ_SERVER):
            return "starting Gazebo"
        if not processes.move_action_visible(node):
            return "Gazebo up, waiting for move_action"
        return "move_action up, waiting for the controllers"

    def why_failed(self, node, proc, rc, waited):
        if rc == UP_RC_NO_WORLD:
            return (f"{FAIL}: sim_stack.sh exited with {rc}: world "
                    f"{self._world} does not exist; its output is in "
                    f"{processes.LOG}")
        if rc:
            return f"{FAIL}: {processes.failure(proc, rc)}"
        # Still waiting, or up and not ready: say which piece is missing.
        # That piece is a node, and nodes write to the other log.
        if not processes.alive(processes.PATTERN_GZ_SERVER):
            missing = "Gazebo is not up"
        elif not processes.alive(processes.PATTERN_MOVEIT):
            missing = "move_group is not up"
        elif not processes.move_action_visible(node):
            missing = "no move_action"
        else:
            missing = "move_action up and no /joint_states"
        return (f"{FAIL} in {waited:.0f} s: {missing}; Gazebo's and "
                f"move_group's output is in {processes.NODES_LOG}")

    def repair_part(self):
        return processes.launch(
            ["ros2", "launch", "barc_link_manager", "sim_move_group.launch.py"])

    @staticmethod
    def body_differs():
        """The tool Gazebo spawned the arm with is not the fitted one's.

        Gazebo's is written down when the arm is spawned, the fitted one's is
        the fingerprint of the files tool_manager writes (barc_utils.fitted).
        A Gazebo nobody wrote down for counts as different: spawning the arm
        again costs seconds, a wrong tool in the physics a crash.
        """
        return (gazebo_model() or "") != sim_model_id() or gazebo_model() is None

    def world_file(self):
        """The file of the world open: the folder's copy, else the shipped one."""
        for folder in (self._folder, self._share):
            path = os.path.join(folder, self._world or DEFAULT_WORLD)
            if os.path.isfile(path):
                return path
        return ""

    def reset_world(self):
        """(ok, message): the loose objects back where the world's file has them."""
        path = self.world_file()
        if not path:
            return False, f"the file of world {self._world} is not there"
        try:
            world, objects = loose_objects(path)
        except (OSError, ET.ParseError, ValueError) as exc:
            return False, f"cannot read world {os.path.basename(path)}: {exc}"
        if not objects:
            return True, f"world {os.path.basename(path)} has nothing loose to put back"
        req = " ".join(
            f'pose {{ name: "{name}" position {{ x: {p[0]} y: {p[1]} z: {p[2]} }} '
            f'orientation {{ x: {q[0]} y: {q[1]} z: {q[2]} w: {q[3]} }} }}'
            for name, p, q in objects)
        try:
            out = subprocess.run(
                ["gz", "service", "-s", f"/world/{world}/set_pose_vector",
                 "--reqtype", "gz.msgs.Pose_V", "--reptype", "gz.msgs.Boolean",
                 "--timeout", "3000", "--req", req],
                capture_output=True, text=True, timeout=10)
        except (OSError, subprocess.TimeoutExpired) as exc:
            return False, f"Gazebo did not answer: {exc}"
        if "data: true" not in out.stdout:
            return False, ("Gazebo refused to put the objects back: "
                           + (out.stdout.strip() or out.stderr.strip() or "no answer"))
        return True, (f"{len(objects)} object(s) of {os.path.basename(path)} put back: "
                      + ", ".join(n for n, _p, _q in objects))

    @staticmethod
    def respawn_body():
        return processes.launch(["ros2", "launch", "barc_gazebo", "sim_respawn.launch.py"])


def loose_objects(path):
    """(world name, [(model, (x, y, z), (qx, qy, qz, qw))]) of a world file.

    Every top-level <model> that is not static and every <include> that names
    one, with the pose the file gives it; the arm (spawned, never in the file)
    and static models (the ground, a mark on the floor) are not loose.
    """
    # Comments out before parsing: Gazebo's own parser lets a "--" stand
    # inside one, which strict XML does not, and the shipped worlds' notes
    # have them.
    with open(path, encoding="utf-8") as fh:
        text = re.sub(r"<!--.*?-->", "", fh.read(), flags=re.S)
    root = ET.fromstring(text.split("?>", 1)[1] if text.lstrip().startswith("<?xml") else text)
    world = root.find("world")
    if world is None:
        raise ValueError("no <world>")
    out = []
    for el in list(world):
        if el.tag == "model":
            name = el.get("name")
            if (el.findtext("static") or "").strip().lower() in ("true", "1"):
                continue
        elif el.tag == "include":
            name = (el.findtext("name") or "").strip()
            if (el.findtext("static") or "").strip().lower() in ("true", "1"):
                continue
        else:
            continue
        if not name or name == "arm":
            continue
        vals = [float(v) for v in (el.findtext("pose") or "0 0 0 0 0 0").split()]
        vals += [0.0] * (6 - len(vals))
        out.append((name, tuple(vals[:3]), _quat(*vals[3:6])))
    return world.get("name", "default"), out


def _quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)
