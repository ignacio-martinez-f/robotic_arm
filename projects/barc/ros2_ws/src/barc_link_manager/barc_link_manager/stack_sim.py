# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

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
  reset_world()            (ok, message): the world as its file says, the
                           simulator running on and the arm untouched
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

  The objects the worlds include. ~/.local/share/barc/models/ is the
  operator's folder of objects, next to worlds/, and barc_gazebo/models/ the
  examples'; both are on Gazebo's resource path (gazebo.launch.py, through
  barc_utils.paths.gz_resource_dirs), so a world includes one as
  model://NAME or ../models/NAME. A world with an include whose file is not
  found is offered greyed out, with the include named, and opening it is
  refused: Gazebo would not load it (error 14), and the port would spend its
  three attempts finding out.

  Putting a world back (reset_world). The world open becomes what its file
  says, with the simulator running on: the arm, its clock and everything
  else stay. Gazebo is asked which models it has; every one but the arm and
  the static ones of the file is removed -- the file's loose objects and
  whatever was added by hand or from Gazebo's window -- and the file's
  objects are created again where the file puts them (world_file reads it),
  in one call. Removing and creating, not moving: a model moved with
  set_pose keeps its velocity (a cube put back while sliding or falling goes
  on doing it), a new one starts at rest. It also brings back an object
  deleted by hand. The static ones of the file stay and are only moved back
  in place. That is how the cubes of an example are put back for the next
  run.

WHY IT SAYS WHERE THE FAILURE IS WRITTEN
  What sim_stack.sh says goes to /tmp/arm_link_manager.log, and only Gazebo's
  and move_group's own output goes to /tmp/arm_launch.log. why_failed() says
  the reason and names the file that holds it: sim_stack.sh's exit 2 is a
  world that does not exist (its header); any other exit, the last line it
  wrote; still waiting, the piece that is missing, which is Gazebo's and
  move_group's business.
"""

import os
import shutil
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from barc_utils.fitted import gazebo_model, sim_model_id
from barc_utils.paths import data_path, gz_resource_dirs
from barc_interfaces.msg import EventLog, LinkOption, LinkPort, LinkState

from barc_link_manager import processes
from barc_link_manager.world_file import ARM, read_world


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
        """Declare the parameters of the SIM port (grace, worlds folder,
        script) and read them.
        """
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
        self._listed = None               # [(world, why it cannot open)]
        self._world = DEFAULT_WORLD       # the one the last up() asked for
        self._entry = LinkPort()

    @property
    def grace(self):
        return float(self._node.get_parameter("link_grace_sim").value)

    # ------------------------------------------------------------------
    # The list
    # ------------------------------------------------------------------
    def entry(self):
        """This port's LinkPort for /link_state."""
        return self._entry

    def rescan(self):
        """Re-read the worlds folder, putting the default world back first."""
        try:
            os.makedirs(self._folder, exist_ok=True)
            # The operator's objects, next to the worlds that include them.
            os.makedirs(data_path("models"), exist_ok=True)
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
        # Each with why it cannot be opened, so the list greys out a world
        # whose include is missing, and shows it again once the object is
        # put in models/.
        listed = [(w, self._world_error(w)) for w in worlds]
        if listed == self._listed:
            return False
        self._worlds = worlds
        self._listed = listed
        self._entry = LinkPort(
            available=True,
            unavailable_reason="",
            options=[LinkOption(value=w, text=w, available=not why,
                                unavailable_reason=why, signal_dbm=0)
                     for w, why in listed],
            default_label=DEFAULT_WORLD,
            help=f"With nothing chosen: {DEFAULT_WORLD}. Own worlds: {self._folder}",
            folder=self._folder,
        )
        return True

    def summary(self):
        """One line for /ui/event_log after a rescan: how many worlds there
        are.
        """
        # The default counts: it is always offered, copied back or not.
        return f"worlds: {len(self._worlds or [])} in the folder"

    def option_error(self, option):
        """'' if the world `option` (empty: the default) can be opened, else
        why not.
        """
        if option and option not in (self._worlds or []):
            return f"world {option} does not exist"
        return self._world_error(self.label(option))

    def _world_error(self, name):
        """'' or why Gazebo would not load the world: an include not found.

        Gazebo does not load a world with one (error 14, "Unable to find
        uri") and the port would spend its three attempts finding out; this
        says which, before anything starts. A file that cannot be read at
        all is left to Gazebo, which says it louder.
        """
        path = self.world_file(name)
        if not path:
            return ""
        try:
            world = read_world(path, gz_resource_dirs())
        except (OSError, ET.ParseError, ValueError):
            return ""
        if not world.missing:
            return ""
        return f"world {name}: include not found: {', '.join(world.missing)}"

    def label(self, option):
        """The world's name: the default when the option is empty."""
        return option or DEFAULT_WORLD

    # ------------------------------------------------------------------
    # The stack
    # ------------------------------------------------------------------
    def up(self, option):
        """Run sim_stack.sh up for the world and remember it. Returns the
        Popen.
        """
        self._world = self.label(option)
        return processes.launch([self._cmd, "up", self._world])

    def _warn(self, text):
        """Say a warning in /ui/event_log when the node has its event log, else
        in the ROS log.
        """
        log = getattr(self._node, "_log", None)
        if log is not None:
            log(EventLog.LEVEL_WARN, text)
        else:
            self._node.get_logger().warning(text)

    def down(self):
        """Run sim_stack.sh down. Returns the Popen."""
        return processes.launch([self._cmd, "down"])

    def alive(self):
        """Gazebo's server and move_group are both running."""
        return (processes.alive(processes.PATTERN_GZ_SERVER)
                and processes.alive(processes.PATTERN_MOVEIT))

    def check(self):
        """('ok', '', ''), ('clock', ...) when Gazebo's server died, or
        ('part', ...) when move_group died.
        """
        if not processes.alive(processes.PATTERN_GZ_SERVER):
            return "clock", "Gazebo closed, relaunching", "relaunching Gazebo"
        if not processes.alive(processes.PATTERN_MOVEIT):
            return ("part", "move_group closed, relaunching",
                    "relaunching move_group")
        return "ok", "", ""

    def ready(self, node):
        """move_group is running and serves move_action."""
        return (processes.alive(processes.PATTERN_MOVEIT)
                and processes.move_action_visible(node))

    def progress(self, node):
        """`detail` while connecting: the first thing that is not there yet."""
        if not processes.alive(processes.PATTERN_GZ_SERVER):
            return "starting Gazebo"
        if not processes.move_action_visible(node):
            return "Gazebo up, waiting for move_action"
        return "move_action up, waiting for the controllers"

    def why_failed(self, node, proc, rc, waited):
        """`detail` of a stack that never came up: the script's failure, a
        missing world, or the first missing piece and the log that holds its
        output.
        """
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
        """Relaunch move_group alone (sim_move_group.launch.py). Returns the
        Popen.
        """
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

    def world_file(self, name=None):
        """The file of world `name` (the one open), found where Gazebo finds it.

        The shipped one first, then the folder's: the same order as
        GZ_SIM_RESOURCE_PATH and sim_stack.sh, so a copy of cube_stacking.sdf
        edited in the folder is not read while Gazebo runs the shipped one.
        """
        for folder in (self._share, self._folder):
            path = os.path.join(folder, name or self._world or DEFAULT_WORLD)
            if os.path.isfile(path):
                return path
        return ""

    def reset_world(self):
        """(ok, message): the world as its file says (header, reset_world).

        What cannot be read or placed is said in /ui/event_log, one line
        each, and the rest is put back all the same.
        """
        path = self.world_file()
        if not path:
            return False, f"the file of world {self._world} is not there"
        base = os.path.basename(path)
        try:
            world = read_world(path, gz_resource_dirs())
        except (OSError, ET.ParseError, ValueError) as exc:
            return False, f"cannot read world {base}: {exc}"
        for uri in world.missing:
            self._warn(f"world {base}: include not found: {uri}")
        for name, why in world.problems:
            self._warn(f"world {base}: {name} not put back: {why}")
        try:
            gz = GazeboWorld(world.name)
        except ImportError as exc:
            return False, f"the Gazebo Python bindings are missing: {exc}"

        present = gz.models()
        if present is None:
            return False, "Gazebo did not answer: no list of its models"
        # The file's static models that are there stay (they cannot have
        # moved by themselves); everything else but the arm goes.
        keep = {o.name for o in world.objects if o.static and o.name in present}
        remove = [m for m in present if m != ARM and m not in keep]
        create = [o for o in world.objects if o.name not in keep]
        if not remove and not create:
            return True, f"world {base} has nothing loose to put back"
        in_file = {o.name for o in world.objects}
        extras = [m for m in remove if m not in in_file]

        for name in remove:
            if not gz.remove(name):
                return False, f"Gazebo did not remove {name}"
        if remove and not gz.wait(lambda now: not set(remove) & now):
            left = sorted(set(remove) & (gz.models() or set()))
            return False, f"Gazebo did not remove {', '.join(left)}; is it paused?"
        if create:
            named = {o.name for o in create if o.name}
            if not gz.create(create):
                return False, f"Gazebo refused to create {', '.join(sorted(named))}"
            if not gz.wait(lambda now: named <= now):
                left = sorted(named - (gz.models() or set()))
                return False, f"Gazebo did not create {', '.join(left)}"
        statics = [o for o in world.objects if o.name in keep]
        if statics and not gz.set_poses(statics):
            self._warn(f"world {base}: Gazebo did not put its static models back in place")

        if create:
            msg = (f"{len(create)} object(s) of {base} put back: "
                   + ", ".join(o.name or o.sdf_filename for o in create))
        else:
            msg = f"nothing of {base} to put back"
        if extras:
            msg += "; removed, not in the file: " + ", ".join(extras)
        return True, msg

    @staticmethod
    def respawn_body():
        """Spawn the simulated arm again with the fitted tool (barc_gazebo's
        sim_respawn.launch.py). Returns the Popen.
        """
        return processes.launch(["ros2", "launch", "barc_gazebo", "sim_respawn.launch.py"])


class GazeboWorld:
    """The services of one Gazebo world, through gz-transport's Python bindings.

    The bindings and not the `gz service` command: a world is put back with
    one call per model removed, and each command is a second of start-up;
    and a model's SDF travels as a typed field instead of quoted into text.
    ImportError when they are not installed (they come with ROS 2 Jazzy's
    gz_transport_vendor and gz_msgs_vendor).
    """

    WAIT = 5.0      # s for Gazebo to show what it was asked to remove or create

    def __init__(self, world):
        """Import the bindings (ImportError if they are missing) and open a gz-
        transport node for `world`.
        """
        from gz.transport13 import Node
        from gz.msgs10 import (boolean_pb2, empty_pb2, entity_factory_v_pb2,
                               entity_pb2, pose_v_pb2, scene_pb2)
        self._m = {"Boolean": boolean_pb2.Boolean, "Empty": empty_pb2.Empty,
                   "EntityFactory_V": entity_factory_v_pb2.EntityFactory_V,
                   "Entity": entity_pb2.Entity, "Pose_V": pose_v_pb2.Pose_V,
                   "Scene": scene_pb2.Scene}
        self._node = Node()
        self._world = world

    def _call(self, service, req, rep_type, timeout=3000):
        """Request /world/<world>/<service>; the reply, or None if it failed or
        did not come in `timeout` ms.
        """
        ok, rep = self._node.request(f"/world/{self._world}/{service}", req,
                                     type(req), rep_type, timeout)
        return rep if ok else None

    def _ok(self, service, req):
        """Call a service whose reply is a Boolean; True only if it said true.
        """
        rep = self._call(service, req, self._m["Boolean"])
        return bool(rep is not None and rep.data)

    def models(self):
        """The names of the top-level models in the world, or None."""
        rep = self._call("scene/info", self._m["Empty"](), self._m["Scene"], 5000)
        return None if rep is None else {m.name for m in rep.model}

    def remove(self, name):
        """Remove the model `name`, waiting for Gazebo to do it. True if it
        did.
        """
        entity = self._m["Entity"]
        return self._ok("remove/blocking", entity(name=name, type=entity.MODEL))

    def create(self, objects):
        """Create all `objects` in one call, with the names the file gives.
        True if Gazebo accepted.
        """
        factories = self._m["EntityFactory_V"]()
        for o in objects:
            f = factories.data.add()
            if o.sdf:
                f.sdf = o.sdf
            else:
                f.sdf_filename = o.sdf_filename
            if o.name:
                f.name = o.name
            f.allow_renaming = False
            _fill_pose(f.pose, o.pose)
        return self._ok("create_multiple/blocking", factories)

    def set_poses(self, objects):
        """Put the named models at their poses in one call. True if Gazebo
        accepted.
        """
        poses = self._m["Pose_V"]()
        for o in objects:
            p = poses.pose.add()
            p.name = o.name
            _fill_pose(p, o.pose)
        return self._ok("set_pose_vector", poses)

    def wait(self, done):
        """Poll the model list until done(names) or WAIT s go by."""
        end = time.monotonic() + self.WAIT
        while True:
            now = self.models()
            if now is not None and done(now):
                return True
            if time.monotonic() > end:
                return False
            time.sleep(0.1)


def _fill_pose(msg, pose):
    """Write ((x, y, z), (qx, qy, qz, qw)) into a Pose message."""
    (x, y, z), (qx, qy, qz, qw) = pose
    msg.position.x, msg.position.y, msg.position.z = x, y, z
    msg.orientation.x, msg.orientation.y = qx, qy
    msg.orientation.z, msg.orientation.w = qz, qw
