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
  `empty.sdf`, with the lighting under our control and a 4 ms step.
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
`robotic_arm_external/barc/worlds/`, the operator's own worlds out of git,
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
same STL files, so a route that skips this launch file — spawning into a
hand-started `gz sim`, or a world that embeds the model — gives an arm with no
geometry at all rather than a degraded one.

The same variable also carries this package's `worlds/` directory and
`robotic_arm_external/barc/worlds/`, which is why `world` can name the world as
a bare `arm_world.sdf` instead of a path. Reproduce that route by hand, without
this launch file, and the bare world name stops resolving too. Exporting the
variable yourself before launching takes nothing away, though: the launch file
appends whatever you had set to its own three entries rather than replacing it.
