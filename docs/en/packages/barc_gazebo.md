> Spanish version: [../../es/packages/barc_gazebo.md](../../es/packages/barc_gazebo.md)
> Both files have the same structure; change them together.

# barc_gazebo

The simulator layer of the arm: Gazebo Harmonic with `gz_ros2_control`. Gazebo
provides the physics used by the dynamic studies and takes the place of the
real arm: the same `FollowJointTrajectory` action and `/joint_states` that
`barc_arm_control` serves on the real ports are served here by
`joint_trajectory_controller` and `joint_state_broadcaster`. The package is
exclusive to the simulator. The real arm reuses the shared `barc_description`
model with its firmware and `arm_control`, and has no physics engine.

The package folder is `projects/barc/ros2_ws/src/barc_gazebo/`. It holds data
and launch files only; the one Python module, `launch/sim_arm.py`, is imported
by two launch files.

## Files

| File | What it is |
|------|------------|
| [`urdf/arm.gazebo.xacro`](../../../projects/barc/ros2_ws/src/barc_gazebo/urdf/arm.gazebo.xacro) | The simulation assembly: includes the shared model from `barc_description`, the fitted tool, the `ros2_control` layer, and paints the arm orange for the simulator only. |
| [`urdf/arm.ros2_control.xacro`](../../../projects/barc/ros2_ws/src/barc_gazebo/urdf/arm.ros2_control.xacro) | The `ros2_control` system (`GazeboSimSystem`), the fixed `world` anchor, and the `gz_ros2_control` plugin with its remapping to `/sim_description/robot_description`. |
| [`urdf/no_tool.urdf`](../../../projects/barc/ros2_ws/src/barc_gazebo/urdf/no_tool.urdf) | The empty stand-in included when the fitted tool has no model. |
| [`config/controllers.yaml`](../../../projects/barc/ros2_ws/src/barc_gazebo/config/controllers.yaml) | `controller_manager` at 200 Hz, `joint_state_broadcaster` and `arm_controller` (`JointTrajectoryController`). |
| [`config/gui.config`](../../../projects/barc/ros2_ws/src/barc_gazebo/config/gui.config) | The Gazebo window's layout: the stock one, with the 3D view's ambient light at 0.15. |
| [`worlds/arm_world.sdf`](../../../projects/barc/ros2_ws/src/barc_gazebo/worlds/arm_world.sdf) | The default world: the physics and plugins of the stock `empty.sdf`, lighting under our control, a 4 ms step. |
| [`worlds/cube_stacking.sdf`](../../../projects/barc/ros2_ws/src/barc_gazebo/worlds/cube_stacking.sdf) | The pick-and-place example: `arm_world.sdf` plus three cubes and a square, with a 2 ms step. |
| [`models/red_cube/`](../../../projects/barc/ros2_ws/src/barc_gazebo/models/red_cube/) | An object a world includes as `model://red_cube` (100 mm, 0.2 kg). |
| [`launch/gazebo.launch.py`](../../../projects/barc/ros2_ws/src/barc_gazebo/launch/gazebo.launch.py) | Gazebo, `robot_state_publisher`, the `/clock` bridge, the arm and its controllers. Nothing else. |
| [`launch/sim_moveit.launch.py`](../../../projects/barc/ros2_ws/src/barc_gazebo/launch/sim_moveit.launch.py) | The above plus MoveIt `move_group` and, optionally, RViz. `sim_stack.sh` starts this one when `link_manager` opens the SIM port. |
| [`launch/sim_respawn.launch.py`](../../../projects/barc/ros2_ws/src/barc_gazebo/launch/sim_respawn.launch.py) | Spawns the arm again after a tool change, keeping the world. |
| [`launch/sim_arm.py`](../../../projects/barc/ros2_ws/src/barc_gazebo/launch/sim_arm.py) | Shared by the two above: `sim_description`, the spawn, the controller spawners in order, and `read_joints`. Not a launch file. |
| [`test/test_respawn_posture.py`](../../../projects/barc/ros2_ws/src/barc_gazebo/test/test_respawn_posture.py) | Tests that the joints of the old arm go into the new one's model. |

## Run

Full simulator, physics and planning together:

```
ros2 launch barc_gazebo sim_moveit.launch.py                       # Gazebo window + RViz
ros2 launch barc_gazebo sim_moveit.launch.py rviz:=false \
     gz_args:="-s -r -v1"                                          # headless
ros2 launch barc_gazebo sim_moveit.launch.py rviz:=false \
     gz_args:="-s -r -v1" world:=my_world.sdf                      # another world
```

The world is its own argument, `world` (default `arm_world.sdf`), appended by
`gazebo.launch.py` after `gz_args`; `gz_args` does not name it. A bare name is
looked up in this package's `worlds/` and then in
`~/.local/share/barc/worlds/`, the operator's own worlds, outside git, which
the launch file creates if it is missing. Headless is the usual way:
`sim_stack.sh up` runs the second form unless given `--window`, and the scene
can be opened afterwards with `projects/barc/scripts/gazebo_gui.sh`, a client
whose closing does not stop the simulation.

The simulated clock starts at `initial_sim_time` seconds (default `0`, Gazebo's
own start). `gazebo.launch.py` adds it to `gz_args` as `--initial-sim-time`, and
`sim_moveit.launch.py` passes it down like `world`. `sim_stack.sh up` passes the
wall time of that moment (`date +%s`), so each Gazebo stamps later than the
last. The nodes that outlive the port (the GUI, `mode_manager`) keep tf buffers
across connections; a clock that restarted from zero would stamp every new
transform as older than the last one they held, and tf2 would discard them.

```
ros2 launch barc_gazebo sim_moveit.launch.py rviz:=false \
     gz_args:="-s -r -v1" initial_sim_time:=$(date +%s)            # as sim_stack.sh
```

Gazebo on its own, with no MoveIt:

```
ros2 launch barc_gazebo gazebo.launch.py                           # Gazebo window
ros2 launch barc_gazebo gazebo.launch.py gz_rviz:=true             # + RViz
ros2 launch barc_gazebo gazebo.launch.py gz_args:="-s -r -v1"      # headless
```

### Commanding a pose, with nothing above Gazebo

```
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
'{joint_names: [joint_1,joint_2,joint_3,joint_4,joint_5,joint_6],
  points: [{positions: [0.8,0.5,0.6,0.0,0.7,0.0], time_from_start: {sec: 3}}]}'
```

This hands a trajectory straight to the `JointTrajectoryController`: the
shortest way to find out whether the model, the controllers and the physics are
alive. Use it only while nothing else commands the arm. With the application
layer up (`launch_barc.sh`), `motion_controller` is the only holder of a
`FollowJointTrajectory` client and `mode_manager` decides whether motion is
allowed; this publish goes round both, so the arm moves with the system in
IDLE and with the emergency stop latched. Nothing in this package knows about
the stop (`grep -rni estop urdf/ launch/ config/ worlds/` returns nothing),
since the safety lives in the layer above. Once the whole system is up, the way
in is `input_router`; the service calls are in
[`projects/barc/README.md`](../../../projects/barc/README.md) and the reasoning
behind the door in [`architecture.md`](../barc/architecture.md).

## The RViz argument is `gz_rviz`, and it is not a typo

`sim_moveit.launch.py` declares an argument called `rviz` and includes
`gazebo.launch.py`. An included launch file inherits the parent's launch
configurations, so if the child's argument were also called `rviz`, asking the
parent for RViz would reach the child as well and open a second identical
window. The child's is therefore `gz_rviz`.

`ros2 launch` accepts an argument that no launch file declares: it does not
warn, it ignores it and exits 0. So `gazebo.launch.py rviz:=true` starts Gazebo
without RViz and reports success. `--show-args` lists what a launch file really
accepts:

```
ros2 launch barc_gazebo gazebo.launch.py --show-args
```

`gz_rviz` also appears in `sim_moveit.launch.py --show-args`, because launch
introspects the include, and passing it there still opens a second window. The
distinct name removes the accident, not the possibility.

## The fitted tool is in the simulator

Gazebo gets the arm with the fitted tool when the tool has a 3D model (its
sheet's `model`). `tool_manager` writes the tool for the simulator beside
`fitted_tool.yaml` (`fitted_tool.sim.urdf`, `.sim_control.urdf`,
`.sim_controllers.yaml`; `barc_utils.fitted`), and the launch files read it
when the port opens (`sim_model()`, called from `sim_arm.arm_actions`).

- **Two copies of the model.** `robot_state_publisher` keeps the bare arm on
  `/robot_description`, which is what the rest of the system reads; the tool is
  drawn in RViz by `tool_manager`, as with the real arm. Gazebo's copy, with the
  tool, is held by a node of its own, `sim_description`, on
  `/sim_description/robot_description`. The spawn reads it from there, and so
  does the controller manager (a remapping in `arm.ros2_control.xacro`).
- **The tool's joints are driven like a servo.** Each takes an effort through a
  PID: `tool_controller`, a `JointTrajectoryController` with gains. It pushes
  towards where it is sent, as hard as the joint's effort limit in the URDF and
  no harder, so a jaw stops on a part and squeezes it. (A position command is
  not used: `gz_ros2_control` turns it into a velocity command, and the jaws
  stay where they are.)
- **The gains come from what the joint moves** (`ToolModel.sim_gains` in
  `barc_utils/tool_model.py`). The controller writes an effort once per period
  (`SIM_CONTROL_PERIOD`, 5 ms, matching `update_rate` 200 in
  `config/controllers.yaml`) and Gazebo holds it until the next, so the loop is
  stable only well below that rate. The gains put its natural frequency at
  `SIM_OMEGA_T / SIM_CONTROL_PERIOD` = 100 rad/s, critically damped
  (`SIM_ZETA` 1): `p = m w^2`, `d = 2 m w`, with `m` the mass (prismatic) or the
  inertia about the axis (revolute) of the joint's child and everything that
  hangs from it, from the URDF's `<inertial>`. The moving links need their
  masses. A joint and its mimics share the gains of the lightest of them, so
  two jaws squeeze alike and hold a part centred; the lightest, because the
  damping runs out of room first and gains from the heavier jaw would put the
  lighter one near that limit. A gain fixed well above this, such as p 2000
  and d 10 on a 12.7 g jaw, puts the loop at 400 rad/s, two radians per
  period, and the jaws shake.
- **The integral is the squeeze.** A loop that slow is a soft spring: `p` alone
  pushes with `p` times how far the jaw is short of where it was sent, and the
  cubes slip out. So the PID has an integral, `SIM_I_SLOWER` (5) times slower
  than the loop: while a part holds a jaw back it pushes harder, as a servo
  does, up to `SIM_SQUEEZE` (2 N for a prismatic joint, 0.1 N m for a revolute
  one) or the joint's effort limit if that is less. The clamp is
  `i_clamp_max`/`i_clamp_min` with `antiwindup_strategy: legacy`, which bounds
  the integral term itself, in effort units. A jaw moving freely follows its
  point closely, so the integral barely builds there.
- **Never sent onto a limit.** `tool_manager` sends each joint
  `SIM_LIMIT_MARGIN` (1 %) of its travel inside its limits
  (`ToolModel.sim_target`). Sent exactly onto the stop, a jaw that lagged on a
  long move arrives with its integral loaded and cannot unload it, since its
  target is the stop itself; it pushes into the stop for good, and in the
  physics that made the wrist (joint_6) swing about 50 degrees either way every
  two seconds with the gripper open (measured 2026-11-26).
- Changing `update_rate` means changing `SIM_CONTROL_PERIOD` with it.
- **An action ends when the jaws are at rest** in Gazebo, arrived or stopped on
  a part, and not only after the time the sheet's speed gives: they follow
  through the PID a little behind, and a routine that moved on would lift
  before the grip.
- **The path is the real arm's.** `motion_controller` decides when,
  `tool_manager` what: it turns the outputs' values (at the sheet's speed) into
  joint positions through the outputs' `joint` and sends them to
  `/tool_controller/joint_trajectory`, mimic joints included (Gazebo does not
  follow mimics). Where the joints get to comes back on
  `/tool_state_broadcaster/joint_states`, and that is what the 3D view draws.
- **`/joint_states` stays the arm's six joints**: `joint_state_broadcaster`
  lists them in `config/controllers.yaml`. The nodes that read it (the GUI's
  joint list, `arm_control`) expect the arm and nothing else.
- **Changing tools with the simulator open spawns the arm again.** Gazebo
  records which tool the arm was spawned with (`fitted.gazebo_model`). When the
  tool changes and the planner is relaunched (TOOL_CHANGE), `link_manager`
  compares that with the fitted tool (`stack_sim.body_differs`) and, if they
  differ, stops `sim_description` and runs `sim_respawn.launch.py`: the old arm
  leaves the world (its controller manager and every controller with it, the
  old tool's included) and a new one is spawned with the fitted tool and its
  controllers (`sim_arm.py`, shared with `gazebo.launch.py`). The world is
  kept. The arm comes back where it was, as the real arm does not move when its
  tool is changed: `sim_arm.read_joints` takes the old arm's joints from
  `/joint_states` before it is removed, and the new one starts with them
  (`initial_value` of each joint, the xacro argument `initial_joints`). If none
  can be read it starts at its zeros and says so in `/tmp/arm_link_manager.log`.
  An arm at its zeros has the wrist straight, which is singular, and BARC would
  still take it as armed and homed, so the next cartesian jog would find no IK
  (-31). TOOL_CHANGE holds until the new arm's joints are heard again
  (`LinkState.reloading`). A Gazebo opened with files older than the fitted tool
  (the first start after a change) is put right the same way.

## The cube world: a pick-and-place example

`worlds/cube_stacking.sdf` is `arm_world.sdf` plus three 20 mm cubes (red,
green, blue) in a row at y -0.15 (x 0.25, 0.30, 0.35) and a grey square at
(0.30, 0.12) where the stack goes; base_link, metres. The routines
`config/examples/routines/stack_cubes.yaml` and `unstack_cubes.yaml` stack them
with `ar4_gripper` (gripper pointing down, `grip` 20 mm on a 20 mm cube) and
put them back. Open the simulator with it from the port's world list
(`link_manager` copies the shipped worlds into the data folder), or with
`barc_headless.sh sim cube_stacking.sdf`.

- **Two ways back to the start.** The routine that unstacks them, or
  **Utilities → Put the world back** (the door's `reset_world`), which works with
  any world (see below). It is refused while the arm moves.
- **The physics step is 2 ms here**, not `arm_world.sdf`'s 4 ms: a gripper
  closing on a part needs it, and a coarser step lets a gripped cube slip. The
  cubes are 10 g with friction 1.5, as a printed face against the gripper's
  printed pads.
- **The routines start and end at `ready`**, a posture in joints with the wrist
  bent. The IK of each point starts from the one before it, and from the
  straight wrist of the zero posture "gripper down" can come out with the wrist
  turned half a turn, joint_4 at the end of its travel.
- **For the real arm**, the cubes have to be at the same places from the arm's
  base: a plate with the squares marked, measured once against it.

## Performance

Measured on 2026-11-26. Gazebo headless with the cube world, `ar4_gripper`
fitted, no GUI and no pad (`barc_headless.sh sim cube_stacking.sdf`), on the
8-thread laptop BARC is developed on. Gazebo's real-time factor was read from
`/world/cube_stacking/stats`, the jaws from `/tool_state_broadcaster/joint_states`,
the CPU with `top` over 10 s (% of one core). `stack_cubes` ran five times in
one session with `reset_world` between; a stack counts as good when each cube
is within 10 mm of its place and at its height.

| Measure | Value |
|---|---|
| Jaws at mid-travel, nothing between them | still, 0 mm/s |
| Jaws holding a cube | 0.6-1.7 mm/s rms |
| Real-time factor while gripping (mean, worst) | 0.99, 0.59 |
| Real-time factor over `stack_cubes`, five runs | 0.996-0.998 |
| Stacks good | 5 of 5, under 0.3 mm off |
| `stack_cubes` duration | about 50 s |
| CPU at rest: `gz sim`, `motion_controller`, `tool_manager` | 79, 95, 87 % |

What these figures rest on, as design reasons:

- The gains come from the masses with an integral for the squeeze (see the fitted
  tool above). Both jaws take the lightest one's gains: the heavier one's put
  the lighter jaw near its damping limit and it shook.
- The jaws are collision boxes, not their meshes. Gripping a mesh against a
  cube costs the simulator real-time factor; a box does not.
- The 2 ms step is needed. At 4 ms a cube slipped out of the gripper. DART's
  `bullet` collision detector was worse (real-time factor down to 0.09).

At rest, with nothing moving, `gz sim` takes about 80 % of a core and the two
nodes on simulated time 95 and 87 %, because the 2 ms step puts `/clock` at
500 Hz ([`architecture.md`](../barc/architecture.md), "The two clocks"). The dips of the real-time factor
(0.5-0.7 for a moment) come with the whole machine busy and appear with nothing
gripped as well. What this costs, and what remains to study, is in
[`not_done.md`](../barc/not_done.md).

## Putting any world back (`reset_world`)

The world that is open becomes what its file says, with the simulator running
(`link_manager`, `barc_link_manager/world_file.py` and `stack_sim.py`):

1. Gazebo is asked which models it has.
2. Every one is removed except the arm and the file's static models: the file's
   loose objects, and whatever was added while it ran, by hand or from Gazebo's
   window (the event log names those).
3. The file's objects are created again where the file puts them, in one call.
   Static ones still there are only moved back into place.

They are removed and created, not moved: `set_pose` leaves a model with the
velocity it had, and a new one starts at rest. It also brings back an object
deleted by hand.

The file is read the way Gazebo reads it:

- `<model>`s written in the world, nested models included (they come with the
  model that holds them), and `<include>`s: `model://NAME`, a path relative to
  the world's folder, a model folder (`model.config`, else `model.sdf`), or a
  Fuel URL.
- An include's pose, else the pose in the model's own file. Poses
  `relative_to` a `<frame>` (whose own pose is relative to `attached_to`) or to
  another top-level model; `degrees="true"`; `rotation_format="quat_xyzw"`.
- Not followed: a pose relative to a frame inside a model (`table::top`); that
  object is reported and left as it is. Nor `<placement_frame>`, or an
  include's own `<plugin>`s: the object is created as its file has it.

**Objects for your worlds** go in `~/.local/share/barc/models/NAME/`
(`model.sdf`, and optionally `model.config`), next to `worlds/`. That folder and
this package's `models/` are both on `GZ_SIM_RESOURCE_PATH`, so a world
includes one as

```xml
<include>
  <uri>model://red_cube</uri>
  <pose>0.50 -0.30 0.05 0 0 0</pose>
</include>
```

or as `../models/red_cube`. `red_cube` (100 mm, 0.2 kg) ships here. A world
with an include whose file is not found shows greyed out in the port's list,
with the include named, and opening it is refused: Gazebo does not load such a
world (error 14, "Unable to find uri").

## Numbers that are decisions, not defaults

| Setting | Where | Why it is not a default |
|---------|-------|-------------------------|
| 4 ms physics step | `worlds/arm_world.sdf` | sets the rate of `/clock`, which every node on simulated time pays for |
| scene lighting | `worlds/arm_world.sdf` | the stock world's bright ambient washes 40 % of the saturation out of the arm |
| arm colour | `urdf/arm.gazebo.xacro` | Gazebo wants **linear** RGB; the same numbers typed as sRGB come out cream |
| 200 Hz controller loop | `config/controllers.yaml` | the same CPU argument as the step size |

Each is argued where it lives, in the file that holds it. Changing any of them
is a decision about how much of the machine the simulator may use, or about
whether the study still looks like the one it was compared against.

## If the arm spawns with no geometry

`gazebo.launch.py` sets `GZ_SIM_RESOURCE_PATH` to the parent of
`barc_description`'s share directory, and that is the only reason Gazebo
resolves the `package://` mesh URIs in the model. Visual and collision both
point at the same STL files, so a routine that skips this launch file, spawning
into a hand-started `gz sim` or a world that embeds the model, gets an arm with
no geometry at all rather than a degraded one.

The same variable also carries this package's `models/` and `worlds/`
directories and their twins in `~/.local/share/barc/` (the list is
`barc_utils.paths.gz_resource_dirs`), which is why a world includes
`model://red_cube` and `world` can be a bare `arm_world.sdf` instead of a path.
Without this launch file the bare world name stops resolving too. A variable
exported before launching is kept: the launch file adds its own entries to it
rather than replacing it.
