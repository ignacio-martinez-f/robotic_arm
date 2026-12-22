> Spanish version: [../../es/packages/barc_utils.md](../../es/packages/barc_utils.md)
> Both files have the same structure; change them together.

# barc_utils

The little that every node in this system does the same way. It is a Python
library: no node, no entry point, no launch file. Other packages import its
modules, so the module paths and names are a boundary and do not change.

The package folder is `projects/barc/ros2_ws/src/barc_utils/`, and the Python
module is `barc_utils/` inside it.

## Why it exists

Each thing in it drifts silently when it is copied: nothing raises, the node
keeps running, and what reaches a person is a watchdog pointing at the wrong
node, an event panel naming the wrong source, a subscription that never
connects, an operator told there are no routines on a machine where there are,
or an arm that lands at a different angle from the one that was typed. One
module per answer gives every package the same one.

## Files

| File | What it offers | Imported by |
|------|----------------|-------------|
| `heartbeat.py` | `Heartbeat` | `barc_arm_control`, `barc_gamepad_driver`, `barc_input_router`, `barc_link_manager`, `barc_mode_manager`, `barc_motion_controller`, `barc_routine_manager`, `barc_system_watchdog`, `barc_tool_manager`, `barc_translator` |
| `eventlog.py` | `EventLogger` | the same ten packages as `heartbeat.py` |
| `qos.py` | `LATCHED` | `barc_gamepad_driver`, `barc_input_router`, `barc_link_manager`, `barc_mode_manager`, `barc_motion_controller`, `barc_routine_manager`, `barc_system_watchdog`, `barc_tool_manager`; `scripts/barc_cmd.sh` |
| `paths.py` | `repo_root`, `data_root`, `data_path`, `resolve`, `gz_resource_dirs` | `barc_gamepad_driver`, `barc_gazebo`, `barc_link_manager`, `barc_routine_manager`, `barc_tool_manager`, `barc_tool_sdk`; `scripts/sim_stack.sh` |
| `link_env.py` | `load`, `read_env`, `link_env_path`, `LinkEnv`, `SerialChip` | `barc_link_manager` |
| `rotations.py` | `rpy_to_quat`, `quat_to_rpy`, `rpy_to_matrix`, `matrix_to_rpy`, `quat_to_matrix`, `matrix_to_quat` | `barc_input_router`, `barc_mode_manager`, `barc_motion_controller`, `barc_routine_manager`, `barc_tool_manager` |
| `fitted.py` | `write_fitted`, `read_fitted`, `planner_model`, `sim_model`, `sim_model_id`, `set_gazebo_model`, `gazebo_model`, `moveit_mappings`, `MODEL_PARAM` | `barc_gazebo`, `barc_link_manager`, `barc_motion_controller`, `barc_tool_manager` |
| `base_correction.py` | `read_correction`, `base_mappings`, `planner_mappings`, `arm_description`, `report`, `correction_path` | `barc_gazebo`, `barc_link_manager`, `barc_description` (`display.launch.py`) |
| `tool_model.py` | `ToolModel`, `ModelError`, `arm_links`, `empty_view`, `model_id` | `barc_tool_manager`; `fitted.py` |

`paths.py` is also the base of `link_env.py` and `fitted.py`, and `rotations.py`
of `tool_model.py`. The tests are in `test/`, one file per module plus
`test_flake8.py`.

## Heartbeat

```python
from barc_utils.heartbeat import Heartbeat

self._hb = Heartbeat(self)                       # in __init__
self._hb.degraded("no /joint_states")            # when something is wrong
self._hb.ok()                                    # when it is not
```

Publishes `barc_interfaces/Heartbeat` on `/node_heartbeat`, every `period`
seconds (default 1.0) and at once on a change. Pass `callback_group=` on a node
with a `MultiThreadedExecutor`.

- **The timer lives inside**, so a node that forgets everything else still says
  it is alive. A heartbeat that depended on the node remembering to send it
  would go quiet for the same reasons the node did.
- **One shared topic**, not one per node: `system_watchdog` takes a single
  subscription and can name a node it was never told about.
- **Three states.** `ok`: nothing to report. `busy`: working, possibly slow to
  answer, not a fault. `degraded`: something is wrong, with a detail written in
  words an operator can act on (it reaches the GUI unchanged).
- **It reports, it does not decide.** `degraded()` is a symptom, not an alarm:
  `system_watchdog` debounces and judges. A node raising its own alarm would be
  setting policy from inside the thing being watched.
- **The timer runs on the steady clock**, not the node's. The question the
  heartbeat answers is whether the node's executor still turns, which has
  nothing to do with `/clock`: on the node's clock a node with `use_sim_time`
  would look hung whenever Gazebo is paused or absent. The stamp in the message
  stays on the node's clock; `system_watchdog` judges freshness by when a
  heartbeat arrives, never by the stamp. Every other timer of a `use_sim_time`
  node follows the node's clock and stops with `/clock`.

## EventLogger

```python
from barc_utils.eventlog import EventLogger

self._log = EventLogger(self).log                # in __init__
self._log(EventLog.LEVEL_WARN, "goal refused: ...")
```

Publishes `barc_interfaces/EventLog` on `/ui/event_log` (VOLATILE, queue of 20)
with `source` set to the node's name, the name its heartbeat carries, and
writes the same text to the node's own logger at the matching severity
(`error`, `warning` or `info`).

- The GUI's event panel and `barc_translator` read every node's lines alike,
  so the fields are filled alike. The text goes out in English, exactly as
  written; the translation is `barc_translator`'s job, and it matches that
  text.
- What the operator should not see goes to `get_logger()` directly.
- `/ui/event_log` is a stream, not a state: it stays VOLATILE so that a reader
  that joins later is not shown an old warning as if it were new.

## LATCHED

```python
from barc_utils.qos import LATCHED

self.create_publisher(SystemState, "/system_state", LATCHED)
self.create_subscription(LinkState, "/link_state", self._on_link, LATCHED)
```

KEEP_LAST 1, RELIABLE, TRANSIENT_LOCAL. A state topic is read by whoever arrives
later, and several are published only when they change, so the kept sample is
the only news a late reader gets. TRANSIENT_LOCAL has to be on **both** ends:
a VOLATILE reader never receives the kept sample, and the mismatch does not
raise.

State topics that use it include `/system_state`, `/link_state`,
`/active_alarms`, `/estop_button`, `/tool_state`, `/tool_library`,
`/tool_description`, `/teach_state`, `/routine_catalogue`, `/playback_state`,
`/routine_values`, `/controller_bindings`, and `/robot_description` (read by
`motion_controller`).

Not for events: `/link_ok` is republished every watchdog cycle from a VOLATILE
publisher, and `/ui/event_log` is a stream. Asking TRANSIENT_LOCAL of either
makes the reader incompatible with its publisher.

## paths

```python
from barc_utils.paths import data_path, repo_root, resolve

library = resolve(g("library_path").value, "BARC_ROUTINES_DIR", "routines")
worlds = data_path("worlds")
scripts = os.path.join(repo_root(), "projects", "barc", "scripts")
```

Taught routines, the tool library, the pad's profiles, the extra worlds and the
fitted tool are the operator's data, not code, so they live outside the repo,
in the data folder:

```
~/.local/share/barc/          <- data_root()
    routines/  tools/  controller_profiles.yaml  worlds/  models/  fitted_tool.*
```

| Function | Answer |
|----------|--------|
| `repo_root()` | The checkout this workspace was built from: seven directories up from `barc_utils`' installed `share/barc_utils`. The count is anchored on `barc_utils`' own share directory, so every caller gets the same answer whatever the depth of its own package; the walk is written out level by level in `paths.py`. |
| `data_root()` | `$BARC_DATA_DIR` when set; else `$XDG_DATA_HOME/barc`; else `~/.local/share/barc`. Absolute. It does not depend on where the repo was cloned. |
| `data_path(*parts)` | `data_root()` joined with `parts`. |
| `resolve(param, env_var, *parts)` | The order every node that reads a library follows: the parameter when it is not empty (what a launch file passes), then the environment variable when set, then `data_path(*parts)`. The first two are expanded (`~`) and made absolute. |
| `gz_resource_dirs()` | Gazebo's resource path, in order: the parent of `barc_description`'s share, `barc_gazebo/models` and the data `models/`, `barc_gazebo/worlds` and the data `worlds/`, then whatever `GZ_SIM_RESOURCE_PATH` held. A package that is not installed is left out. |

Rules:

- **Nothing is checked for existence.** A missing folder comes back as the path
  to create; what to do with a missing file (seed it, report it, refuse) is the
  caller's decision.
- **The workspace has to be sourced.** `repo_root()` asks ament where
  `barc_utils` is installed, with no guard: if it is not there, the environment
  was never set up, and failing loudly is better than returning a path nobody
  can account for.
- A derivation one directory short still returns a string and raises nothing,
  which is why the count lives in one place.

Who asks:

| Caller | What it asks for |
|--------|------------------|
| `routine_manager` (node and launch) | `routines`: parameter `library_path`, then `$BARC_ROUTINES_DIR` |
| `tool_manager` (node and launch), `barc_tool_sdk` | `tools`: parameter `library_dir`, then `$BARC_TOOL_LIBRARY`; `repo_root()/projects/barc/config` |
| `gamepad_driver` (`profiles.py`) | `controller_profiles.yaml`: then `$BARC_CONTROLLER_PROFILES` |
| `barc_gazebo/gazebo.launch.py`, `link_manager` (`stack_sim.py`), `scripts/sim_stack.sh` | `worlds` and `models`, and `gz_resource_dirs()` |
| `link_manager` | `repo_root()/projects/barc/scripts`, the scripts it runs |

## link_env

```python
from barc_utils.link_env import load

env = load()
env.agent_udp_port                 # 8888
env.agent_address                  # "192.168.4.2"
env.arm_network                    # "ArmNet"
env.serial_chips["1a86:55d3"]      # SerialChip(vid_pid, chip, baud, stty)
```

`projects/barc/config/link.env`, read the way `scripts/arm_stack.sh` reads it.
The serial chips' baud rates, the agent's UDP port and address and the arm's
network are facts about the hardware and the firmware; a second copy in Python
would drift from the script's.

- `read_env(path)` returns the `KEY=value` pairs, with double-quoted multi-line
  values; `load(path)` turns them into a `LinkEnv`. `path` defaults to
  `link_env_path()`, the file of the repo the workspace was built from.
- It does not expand anything and has no defaults. A missing file, a missing
  key (`SERIAL_CHIPS`, `AGENT_UDP_PORT`, `ARM_NETWORK`, `AGENT_ADDRESS`), an
  unclosed quote or a `SERIAL_CHIPS` row that is not `VID:PID chip baud stty`
  raises `ValueError`. Which ports can be offered without the file is the
  caller's decision.

## rotations

```python
from barc_utils.rotations import rpy_to_quat, quat_to_matrix, matrix_to_quat

qx, qy, qz, qw = rpy_to_quat(roll, pitch, yaw)       # radians
R = quat_to_matrix(pose.orientation)                 # 3x3 numpy array
```

Fixed axes X, then Y, then Z: `R = Rz(yaw) Ry(pitch) Rx(roll)`, the convention
of `rpy="..."` in a URDF origin and of the RPY that tf2 prints. Quaternions are
`(x, y, z, w)`, as in `geometry_msgs`. Radians throughout.

The same three angles are written in one node and read in another: an operator
types `rpy:0,90,0` at `input_router`, a taught point stores `orientation_rpy`
for `motion_controller`, a tool's `tcp_rotation_rpy` becomes `tool_manager`'s
TCP frame. They land the arm in the same place only if every node turns angles
into a rotation the same way.

- `rpy_to_quat` is closed form; the others go through the matrix.
  `quat_to_matrix` normalises its input and takes a zero quaternion as no
  rotation.
- `matrix_to_rpy` puts everything in yaw at pitch of +-90 degrees, where roll
  and yaw name the same turn. The tests check the round trip away from that
  point.
- Of the two quaternions of one rotation (`q` and `-q`) a function returns
  whichever its formula gives. It never takes degrees.

## fitted

```python
from barc_utils.fitted import read_fitted, write_fitted, planner_model
```

`move_group`'s model is a parameter read once, when it starts, and the launch
files that start it run before any topic can be heard, so neither `/tool_state`
nor TF can tell it which tool is on. `tool_manager` writes the fitted tool to
`fitted_tool.yaml` in the data folder (`name`, `tcp_m`, `tcp_rpy_rad` from the
flange, `model`) on every fit and removal, each file atomically.

- `read_fitted()` returns the file as a dict, or `None` when there is no file,
  it does not parse or its numbers are not three: the TCP is then the flange.
- `planner_model()` returns the xacro mappings of the robot and of the
  semantic, and the model's fingerprint, for `move_group`'s parameter
  `barc_tool_model` (`MODEL_PARAM`). The launch files that call it are
  `sim_moveit.launch.py` (`barc_gazebo`), `real_stack.launch.py` and
  `sim_move_group.launch.py` (`barc_link_manager`). The tool's model goes to
  xacro as copies named by the fingerprint, so a file rewritten while a launch
  runs cannot mix two tools. `motion_controller` compares the fingerprint
  `move_group` was started with against the fitted one.
- When the tool has a 3D model, `write_fitted(..., planner=(urdf, srdf))` also
  writes `fitted_tool.urdf` and `fitted_tool.srdf` beside the YAML (the tool
  frozen for the planner, and its pairs never to check), and `model` holds their
  fingerprint (`tool_model.model_id`). With `sim=(urdf, control, controllers)`
  it writes the three `fitted_tool.sim*` files for the simulator.
- `sim_model()` returns the xacro mappings of those files for `barc_gazebo`'s
  `arm.gazebo.xacro` and the joints `tool_controller` drives; `sim_model_id()`
  is their fingerprint. `set_gazebo_model()` and `gazebo_model()` write down and
  read which tool the arm in Gazebo was spawned with, so a respawn happens when
  it is not the fitted one.
- `moveit_mappings()` returns the `tcp_xyz` and `tcp_rpy` arguments of
  `barc_moveit_config`'s `arm.urdf.xacro`. Nothing outside the tests calls it.

The same file is what a tool being on the arm means across a restart: the tool
stays bolted on when BARC is closed, so `tool_manager` with no `fitted_tool`
fits the one written here, and `launch_barc.sh` fits `ar4_gripper` only when the
file does not exist.

## base_correction

```python
from barc_utils.base_correction import read_correction, planner_mappings
```

The arm's base correction, read from `base_correction.yaml` in the data folder.
What it is and how to write the file is in
[`../barc/base_correction.md`](../barc/base_correction.md).

- `read_correction()` returns the correction in millimetres and the reason the
  file was ignored, or an empty reason.
- `base_mappings(xyz)` returns the xacro arguments of `arm.urdf.xacro`, empty at
  zero.
- `planner_mappings(xyz)` returns the same plus `arm_urdf` for
  `barc_moveit_config`, empty at zero.
- `arm_description(xyz)` returns the URDF text for the real arm's
  `robot_state_publisher`: the flat file at zero, else the xacro expanded.
- `report(xyz, problem, path)` returns whether it is a warning and the English text for the event log, or
  nothing when there is nothing to say.
- `correction_path()` returns where the file is in the data folder.

## tool_model

```python
from barc_utils.tool_model import ToolModel, ModelError

m = ToolModel(path, arm_links)        # raises ModelError with the reason
m.planner_fragment("end_efector")     # frozen, for xacro
m.planner_srdf("end_efector")         # the pairs never to check
m.view_description("end_efector")     # with its joints, for RViz
m.transforms("end_efector", {"jaw_joint": 0.01})   # for TF
m.sim_fragment("end_efector")         # moving joints free, for Gazebo
```

A tool sheet may name a URDF: the tool's own links and joints, rooted at the
face of the flange, and nothing of the arm. `ToolModel` checks it (one tree with
one root, joint types, limits, mimics that resolve, meshes that exist, no link
or joint name of the arm's or BARC's) and joins it to the arm three ways, which
want different things:

- **The planner** gets the tool frozen: every moving joint turned into a fixed
  one at its upper limit, which a sheet's URDF writes as open, so a planner that
  avoids the open gripper avoids the closed one too. The SRDF disables the
  collisions of the tool's links with each other and with the flange.
- **The view** (RViz) gets the URDF with its joints intact on a topic of its
  own, and `tool_manager` publishes the transforms of every joint from the
  outputs' values. The arm's own models are never touched.
- **The simulator** (Gazebo) gets the tool with every moving joint free, a
  mimic too, since Gazebo does not follow mimics, plus the `ros2_control` joints
  and the controllers file. `tool_controller` drives an effort through a PID
  whose gains `sim_gains()` works out from the mass or inertia the joint moves,
  so the loop is stable at the controller manager's rate
  (`SIM_CONTROL_PERIOD`, the `update_rate` of `barc_gazebo/config/controllers.yaml`;
  change both together). A jaw closing on a part squeezes it with a bounded
  force instead of going through it.

Meshes are written as absolute `file://` paths: a tool's meshes are files beside
its URDF, not in a ROS package. The module reads no ROS and writes no files
(`tool_manager` does both), so its tests run bare. It stays one file because it
has one responsibility, one tool URDF parsed and checked once and joined to the
arm three ways from the same parsed joints.

## If you are extending this

Something belongs here when **every node has to do it identically for the system
to work**: the watchdog's judgement is only as good as the uniformity of what it
watches; the event panel reads every node's lines alike; both ends of a state
topic ask for the same profile; the nodes name files inside one tree and turn
the same angles into the same rotation.

A convenience shared between two nodes does not qualify. That is a library, and
this package is not one. Keep it small enough that reading it whole is quick.
