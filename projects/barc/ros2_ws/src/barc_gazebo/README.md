# barc_gazebo

Gazebo Harmonic simulation layer for the 6-DOF arm. Gazebo provides the physics
used by the dynamic studies; this package is **exclusive to the simulator** — the
real arm (BARC's USB and WiFi ports) reuses the shared `barc_description` model
with its firmware and `arm_control` in place of the physics engine and its
controller.

## Contents
- `urdf/arm.gazebo.xacro` — simulation assembly: includes the shared model from
  `barc_description` and adds the Gazebo layer.
- `urdf/arm.ros2_control.xacro` — `ros2_control` system (gz_ros2_control), the
  fixed `world` anchor, and the gz_ros2_control plugin.
- `config/controllers.yaml` — `joint_state_broadcaster` + `arm_controller`
  (`JointTrajectoryController`), and the 200 Hz the whole graph pays for.
- `worlds/arm_world.sdf` — the world: the same physics and plugins as the stock
  `empty.sdf`, with the lighting under our control and a 4 ms step;
  `worlds/cube_stacking.sdf`, the pick-and-place example. An operator's own
  worlds and models go in the data folder (`~/.local/share/barc/worlds`,
  `models`), as the probe tower's do (`projects/probe_tower`, outside BARC).
- `models/` — objects worlds include as `model://NAME` (`red_cube`).
- `config/gui.config` — camera and panels of the Gazebo window.
- `launch/gazebo.launch.py` — Gazebo, the arm and the controllers, nothing else.
- `launch/sim_moveit.launch.py` — the above **plus** MoveIt2 `move_group` and
  RViz with the MotionPlanning plugin. This is what `projects/barc/scripts/sim_stack.sh`
  starts when `link_manager` opens the SIM port.

## Run

Full simulator, physics and planning together:
```
ros2 launch barc_gazebo sim_moveit.launch.py                       # Gazebo window + RViz
ros2 launch barc_gazebo sim_moveit.launch.py rviz:=false \
     gz_args:="-s -r -v1"                                         # headless
ros2 launch barc_gazebo sim_moveit.launch.py rviz:=false \
     gz_args:="-s -r -v1" world:=my_world.sdf                     # another world
```
The world is its own argument, `world` (default `arm_world.sdf`), appended by
`gazebo.launch.py` after `gz_args`; `gz_args` does not name it. A bare name
is looked up in this package's `worlds/` and then in
`~/.local/share/barc/worlds/`, the operator's own worlds out of git,
which the launch file creates if it is missing.
Headless is the usual one: `sim_stack.sh up` runs that second form unless
asked with `--window`, because the server without a window costs
noticeably less machine and the scene can be opened afterwards with
`projects/barc/scripts/gazebo_gui.sh` — which is a client, so closing it does not
stop the simulation.

The simulated clock starts where `initial_sim_time` says (seconds, default
`0`, which is Gazebo's own start); `gazebo.launch.py` adds it to `gz_args` as
`--initial-sim-time`, and `sim_moveit.launch.py` hands it down like `world`.
`sim_stack.sh up` passes the wall time of that moment (`date +%s`), with and
without the window, so each Gazebo stamps later than the last and no buffer
that outlives the port sees time go backwards. The nodes that outlive the
port — the GUI, mode_manager — keep tf buffers across connections, and a
clock that started again from zero would stamp every new transform as older
than the last one they held: tf2 would throw them away and the arm would
freeze in the previous pose. Simulated and wall time stay together apart from
the real-time factor's drift.
```
ros2 launch barc_gazebo sim_moveit.launch.py rviz:=false \
     gz_args:="-s -r -v1" initial_sim_time:=$(date +%s)          # as sim_stack.sh
```

Gazebo on its own, with no MoveIt (model, controllers and physics only):
```
ros2 launch barc_gazebo gazebo.launch.py                                     # Gazebo window
ros2 launch barc_gazebo gazebo.launch.py gz_rviz:=true                       # + RViz
ros2 launch barc_gazebo gazebo.launch.py gz_args:="-s -r -v1"                # headless
```

### Commanding a pose, with nothing above Gazebo

```
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
'{joint_names: [joint_1,joint_2,joint_3,joint_4,joint_5,joint_6],
  points: [{positions: [0.8,0.5,0.6,0.0,0.7,0.0], time_from_start: {sec: 3}}]}'
```

This hands a trajectory straight to the `JointTrajectoryController`, and that
is the point of it: the shortest way to find out whether the model, the
controllers and the physics are alive, without needing anything else in the
repository to work. Under `gazebo.launch.py` nothing else is commanding at
all; under `sim_moveit.launch.py`, `move_group` commands only while a plan is
executing, so between plans this is still the only voice.

**Stop using it the moment the application layer is up.**
`projects/barc/scripts/launch_barc.sh` starts `mode_manager`,
`motion_controller` and `input_router`, and from then on this publish is a
second commander on the same controller:

- `motion_controller` is the only node in the workspace holding a
  `FollowJointTrajectory` client, and `mode_manager` is what decides whether
  motion is allowed at all. This publish goes round both, so the arm moves
  with the system in IDLE and with the e-stop latched.
- Nothing between this topic and the joints has ever heard of the stop, and
  that is deliberate rather than an oversight. From this package's directory,
  `grep -rni estop urdf/ launch/ config/ worlds/` returns nothing: the model,
  the launch files, the controller config and the world know how to move
  joints and nothing else, and the safety lives in the layer above. Name the
  four directories rather than grepping `.` — this README says `estop`
  repeatedly, so a grep over the whole package answers with the very sentence
  claiming there is no match. There is no second line of defence down here to
  catch the publish.
- Two commanders on one controller do not announce themselves. It is the same
  failure `launch_barc.sh` warns about for a duplicate
  `motion_controller`: they do not fail, they fight, and the symptom looks
  nothing like the cause.

Once the whole system is up, the way in is `input_router` — the one door an
operator command comes through. The service calls that go through it are
written out under *Commanding it with no screen* in
[`projects/barc/README.md`](../../../README.md) and are not repeated
here, so there is one place to correct the day they change. The reasoning
behind the door, and the door's own interface, are in
[`ARCHITECTURE.md`](../../../ARCHITECTURE.md).

## The fitted tool is in the simulator

Gazebo gets the arm WITH the fitted tool, when the tool has a 3D model (its
sheet's `model`): tool_manager writes the tool for the simulator beside
`fitted_tool.yaml` (`fitted_tool.sim.urdf`, `.sim_control.urdf`,
`.sim_controllers.yaml`; `barc_utils.fitted`), and `gazebo.launch.py` reads it
when the port opens (`sim_model()`).

- **Two copies of the model.** robot_state_publisher keeps the bare arm on
  `/robot_description`, which is what the rest of the system reads; the tool
  is drawn in RViz by tool_manager, as with the real arm. Gazebo's copy, with
  the tool, is held by a node of its own, `sim_description`, on
  `/sim_description/robot_description`: the spawn reads it from there, and
  the controller manager too (a remapping in `arm.ros2_control.xacro`).
- **The tool's joints are driven like a servo.** Each one takes an EFFORT
  through a PID: `tool_controller`, a JointTrajectoryController with gains.
  It pushes towards where it is sent, as hard as the joint's effort limit in
  the URDF and no harder, so a jaw stops on a part and squeezes it. A position
  command was tried first: gz_ros2_control makes it a velocity command, and it
  left the jaws where they were.
- **The gains come from what the joint moves** (`ToolModel.sim_gains`): the
  controller writes an effort once per period (5 ms, `update_rate` 200 in
  `config/controllers.yaml`) and Gazebo holds it until the next, so the loop
  is only stable well below that rate. They put its natural frequency at
  `SIM_OMEGA_T / SIM_CONTROL_PERIOD` = 100 rad/s, critically damped:
  `p = m w^2`, `d = 2 m w`, with `m` the mass (prismatic) or the inertia
  about the axis (revolute) of the joint's child and what hangs from it, from
  the URDF's `<inertial>` -- give the moving links their masses. A joint and
  its mimics share the gains of the LIGHTEST of them, so two jaws squeeze
  alike and hold a part centred; the lightest because the damping runs out
  of room first (`d T / m` under about 2), and gains from the heavier jaw put
  the lighter one near that limit. For the AR4 gripper (jaws of 12.7 and
  8 g) that is p 80 N/m and d 1.6 N s/m. The fixed gains before (p 2000,
  d 10) put the loop at 400 rad/s, two radians per period: the jaws shook
  +-0.15 mm at ~75 Hz with nothing between them -- in the 3D view too, which
  draws them where Gazebo has them -- and kept shaking against a part, which
  made every grip cost the simulator (see "Performance" below).
- **The integral is the squeeze.** A loop that slow is a soft spring: p alone
  pushes with p times how far the jaw is short of where it was sent, 0.16 N
  for the 2 mm of `close_to 16` on a 20 mm cube, and the cubes slipped out on
  the way. So the PID has an integral, five times slower than the loop
  (`SIM_I_SLOWER`): while a part holds a jaw back it pushes harder and
  harder, as a servo does, up to `SIM_SQUEEZE` -- 2 N for a prismatic joint,
  0.1 N m for a revolute one -- or the joint's effort limit if that is less.
  The clamp is `i_clamp_max`/`i_clamp_min` with `antiwindup_strategy:
  legacy`, the strategy that bounds the integral term itself, in effort
  units (control_toolbox 4 says legacy goes in Kilted; it is there in Jazzy).
  A jaw moving freely follows its point closely, so the integral barely
  builds there.
- **Never sent onto a limit.** tool_manager sends each joint 1 % of its travel
  inside its limits (`ToolModel.sim_target`, `SIM_LIMIT_MARGIN`): 0.15 mm for
  the AR4 jaws. Sent exactly onto the stop, a jaw that lagged on a long move
  arrived with its integral loaded and could not unload it -- its target was
  the stop itself -- so it pushed 2 N into the stop for good, and the physics
  turned that into the wrist (joint_6) swinging ±50° every two seconds with
  the gripper open (measured 2026-11-26; closed, or opened by a little, it
  did not happen). With the margin, joint_6 stays at 0.0°.
- Changing `update_rate` means changing `SIM_CONTROL_PERIOD` with it (a test
  checks the two agree).
- **An action ends when the jaws are at rest** in Gazebo -- arrived, or
  stopped on a part -- and not only after the time the sheet's speed gives:
  they follow through the PID a little behind, and a routine that moved on
  would lift before they grip.
- **The path is the real arm's.** motion_controller decides when, tool_manager
  what: it turns the outputs' values (at the sheet's speed) into joint
  positions through the outputs' `joint` and sends them to
  `/tool_controller/joint_trajectory`, mimic joints included (Gazebo does not
  follow mimics). Where the joints get to comes back on
  `/tool_state_broadcaster/joint_states`, and that is what the 3D view draws.
- **`/joint_states` stays the arm's six joints**: `joint_state_broadcaster`
  lists them in `config/controllers.yaml`. Nodes that read it (the GUI's joint
  list, arm_control) expect the arm and nothing else.
- **Changing tools with the simulator open spawns the arm again.** Gazebo
  writes down which tool the arm was spawned with (`fitted.gazebo_model`).
  When the tool changes and the planner is relaunched (TOOL_CHANGE),
  link_manager also compares that with the fitted tool (`stack_sim.body_differs`)
  and, if they differ, stops `sim_description` and runs
  `sim_respawn.launch.py`: the old arm leaves the world (its controller
  manager and every controller with it, the old tool's included) and a new
  one is spawned with the fitted tool and its controllers (`sim_arm.py`,
  shared with `gazebo.launch.py`). **The world is kept**, and **the arm comes
  back where it was** (the owner, 2026-12-04), as the real arm does not move
  when its tool is changed: `sim_arm.read_joints` takes the old arm's joints
  from `/joint_states` before it is removed, and the new one starts with them
  (`initial_value` of each joint, the xacro argument `initial_joints`). If
  none can be read it starts at its zeros and says so in
  `/tmp/arm_link_manager.log`. It used to come back at its zeros always: the
  wrist straight, singular, with BARC still armed and homed, so the next
  cartesian jog found no IK (-31). TOOL_CHANGE holds until the new
  arm's joints are heard again (`LinkState.reloading`). About 10-15 s.
  A Gazebo opened with files older than the fitted tool (the first start
  after a change) is put right the same way.

## The cube world: a pick-and-place example

`worlds/cube_stacking.sdf` is `arm_world.sdf` plus three 20 mm cubes (red,
green, blue) in a row at y -0.10 (x 0.17, 0.22, 0.27) and a grey square at
(0.22, 0.10) where the stack goes; base_link, metres (moved in on 2026-12-09:
with the joint limits of that date the gripper pointing down reaches the
table only out to ~0.31 m). The routines
`config/examples/routines/stack_cubes.yaml` and `unstack_cubes.yaml` stack
them with `ar4_gripper` (gripper pointing down, `grip` 20 mm on a 20 mm
cube: 166 µs past it) and put them back. Open the simulator with it from the port's world
list (link_manager copies the shipped worlds into the data folder), or
`barc_headless.sh sim cube_stacking.sdf`.

- **Two ways back to the start.** The routine that unstacks them, or
  **Extras → Put the world back** (the door's `reset_world`), which works
  with any world, see below. Refused with the arm moving.
- **The physics step is 2 ms here**, not arm_world's 4: a gripper closing on a
  part needs it. Headless it runs in real time; with Gazebo's window open this
  machine draws it at about a third of that.
- **The routines start and end at `ready`**, a posture in joints with the
  wrist bent. The IK of each point starts from the one before it, and from
  the straight wrist of the zero posture "gripper down" can come out with the
  wrist turned half a turn, joint_4 at the end of its travel.
- **For the real arm**, the cubes have to be at the same places from the
  arm's base: a plate with the squares marked, measured once against it.

## Performance (measured on 2026-11-26)

Gazebo headless with the cube world, `ar4_gripper` fitted, no GUI and no pad
(`barc_headless.sh sim cube_stacking.sdf`), on the 8-thread laptop BARC is
developed on. Gazebo's real-time factor read from
`/world/cube_stacking/stats`, the jaws from
`/tool_state_broadcaster/joint_states`, CPU with `top` over 10 s (% of one
core), `stack_cubes` run five times in one session with `reset_world`
between, a stack counted good when each cube is within 10 mm of its place
and at its height.

| | Before (gains p 2000, d 10; jaws as meshes) | Now (gains from the masses, integral; jaws as boxes) |
|---|---|---|
| Jaws still at mid-travel, nothing between them | shaking, ±0.15 mm at ~75 Hz, 50 mm/s rms | still, 0 mm/s |
| Jaws holding a cube | 50 mm/s rms | 0.6-1.7 mm/s rms |
| Real-time factor while gripping (mean, worst) | 0.86, 0.53 | 0.99, 0.59 |
| Real-time factor over `stack_cubes`, five runs | 0.91-0.93 | 0.996-0.998 |
| Stacks good | 5 of 5, cubes up to 1.5 mm off | 5 of 5, under 0.3 mm off |
| `stack_cubes` | ~60 s | ~50 s |
| The tool key's first press after starting | `close`, on jaws already closed | `open` |
| CPU at rest: `gz sim`, `motion_controller`, `tool_manager` | 80, 96, 89 | 79, 95, 87 |

What made the difference, one change at a time (one run each unless said):

| Variant | Real-time factor | Stacks | Note |
|---|---|---|---|
| gains from each jaw's mass, no integral; meshes | 0.94 gripping (worst 0.46) | 1 of 1 | the shaking is gone; gripping a mesh still costs |
| the same, jaws as thin boxes (5 mm, a test) | 1.00 gripping (worst 0.74) | 1 of 1 | the cost of gripping is the mesh |
| boxes, both jaws on the HEAVIER's gains | 0.99 | 0 of 1 | the lighter jaw near its damping limit shook again (0.85 → 2.1 mm/s rms holding) |
| boxes, both jaws on the lighter's gains | 0.99-1.00 | **2 of 5** | p 80 N/m squeezes 0.16 N: cubes slipped out |
| + the integral (the squeeze); meshes | 0.90-0.96 | 5 of 5 | holds; a mesh against a cube still costs |
| + the integral; the finger's whole box | 0.995-0.998 | 5 of 5 | **what is in place** |
| 4 ms step instead of 2 (own gains, no integral, meshes) | 1.00; CPU `gz sim` 47, the two clock nodes 60 and 54 | 0 of 1 | a cube slipped out: contact needs the 2 ms |
| DART's `bullet` collision detector (the same) | down to 0.09 | 0 of 1 | worse |

What it still costs, and is left to study (ROADMAP, "What the cube world
still costs at rest"): at rest, with nothing moving, `gz sim` takes 80 % of a
core, and the two nodes on simulated time 95 and 87 %, because the 2 ms step
puts `/clock` at 500 Hz (ARCHITECTURE.md, "The two clocks"). The worst-case
dips of the real-time factor (0.5-0.7 for a moment) come with the whole
machine busy and appear with nothing gripped as well.

## Putting any world back (`reset_world`)

The world open becomes what its file says, with the simulator running on
(link_manager, `barc_link_manager/world_file.py` and `stack_sim.py`):

1. Gazebo is asked which models it has.
2. Every one is removed but the arm and the file's static models: the file's
   loose objects, and **whatever was added while it ran**, by hand or from
   Gazebo's window (the event log names those).
3. The file's objects are created again where the file puts them, in one
   call. Static ones still there are only moved back into place.

Removed and created, not moved: `set_pose` leaves a model with the velocity
it had (a cube put back while falling went on falling at 4 m/s), and a new
one starts at rest. It also brings back an object deleted by hand.

The file is read the way Gazebo reads it:

- `<model>`s written in the world, nested models included (they come with
  the model that holds them), and `<include>`s: `model://NAME`, a path
  relative to the world's folder, a model folder (`model.config`, else
  `model.sdf`), or a Fuel URL.
- An include's pose, else the pose in the model's own file. Poses
  `relative_to` a `<frame>` (whose own pose is relative to `attached_to`)
  or to another top-level model; `degrees="true"`;
  `rotation_format="quat_xyzw"`.
- Not followed: a pose relative to a frame inside a model (`table::top`):
  that object is reported and left as it is. Nor `<placement_frame>`, or an
  include's own `<plugin>`s: the object is created as its file has it.

**Objects for your worlds** go in `~/.local/share/barc/models/NAME/`
(`model.sdf`, and optionally `model.config`), next to `worlds/`. Both that
folder and `models/` of this package are on `GZ_SIM_RESOURCE_PATH`, so a
world includes one as

```xml
<include>
  <uri>model://red_cube</uri>
  <pose>0.50 -0.30 0.05 0 0 0</pose>
</include>
```

or as `../models/red_cube`. `red_cube` (100 mm, 0.2 kg) ships here. A world
with an include whose file is not found shows greyed out in the port's list,
with the include named, and opening it is refused: Gazebo does not load such
a world (error 14, "Unable to find uri"), and the port would otherwise spend
its three attempts finding out.

## The RViz argument is `gz_rviz`, and it is not a typo

`sim_moveit.launch.py` declares an argument called `rviz` and includes
`gazebo.launch.py`. An included launch file inherits the parent's launch
configurations, so if this file's argument were also called `rviz`, asking the
parent for RViz would reach the child as well and open a second identical
window.

**Do not rename it to `rviz`**, and be careful with that spelling for
`gazebo.launch.py`: `ros2 launch` accepts an argument that no launch file declares. It
does not warn, it does not fail, it ignores it and exits 0. So
`gazebo.launch.py rviz:=true` starts Gazebo without RViz and reports success —
which reads as a broken RViz rather than a wrong argument.

The check is `--show-args`, which lists what a launch file really accepts:

```
ros2 launch barc_gazebo gazebo.launch.py --show-args
```

`gz_rviz` also appears in `sim_moveit.launch.py --show-args`, because launch
introspects the include. Passing it there still opens that second window. The
distinct name does not remove the possibility; it removes the accident.

## Numbers that are decisions, not defaults

| Setting | Where | Why it is not a default |
|---------|-------|-------------------------|
| 4 ms physics step | `worlds/arm_world.sdf` | sets the rate of `/clock`, which every node on simulated time pays for |
| scene lighting | `worlds/arm_world.sdf` | the stock world's bright ambient washed 40 % of the saturation out of the arm |
| arm colour | `urdf/arm.gazebo.xacro` | Gazebo wants **linear** RGB; the same numbers typed as sRGB come out cream |
| 200 Hz controller loop | `config/controllers.yaml` | the same CPU argument as the step size |

Each is argued where it lives, in the file that holds it. Changing any of them
is a decision about how much of the machine the simulator is allowed to eat, or
about whether the study still looks like the study it was compared against.

## If the arm spawns with no geometry

`gazebo.launch.py` sets `GZ_SIM_RESOURCE_PATH` to the parent of
`barc_description`'s share directory, and that is the only reason Gazebo resolves
the `package://` mesh URIs in the model. Visual and collision both point at the
same STL files, so a routine that skips this launch file — spawning into a
hand-started `gz sim`, or a world that embeds the model — gives an arm with no
geometry at all rather than a degraded one.

The same variable also carries this package's `models/` and `worlds/`
directories and their twins in `~/.local/share/barc/` (the list is
`barc_utils.paths.gz_resource_dirs`), which is why a world includes
`model://red_cube` and `world` can name the world as a bare
`arm_world.sdf` instead of a path. Reproduce that routine by hand, without
this launch file, and the bare world name stops resolving too. Exporting the
variable yourself before launching takes nothing away, though: the launch file
appends whatever you had set to its own entries rather than replacing it.
