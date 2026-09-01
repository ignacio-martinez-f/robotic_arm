# sim_gazebo

Gazebo Harmonic simulation layer for the 6-DOF arm. Gazebo provides the physics
used by the dynamic studies; this package is **exclusive to the simulator** — the
real arm (`projects/arm_control`) reuses the shared `arm_description` model with
its own encoder/ESP32 hardware layer and no physics engine.

## Contents
- `urdf/arm.gazebo.xacro` — simulation assembly: includes the shared model from
  `arm_description` and adds the Gazebo layer.
- `urdf/arm.ros2_control.xacro` — `ros2_control` system (gz_ros2_control), the
  fixed `world` anchor, and the gz_ros2_control plugin.
- `config/controllers.yaml` — `joint_state_broadcaster` + `arm_controller`
  (`JointTrajectoryController`), and the 200 Hz the whole graph pays for.
- `worlds/arm_world.sdf` — the world: the same physics and plugins as the stock
  `empty.sdf`, with the lighting under our control and a 4 ms step.
- `config/gui.config` — camera and panels of the Gazebo window.
- `launch/gazebo.launch.py` — Gazebo, the arm and the controllers, nothing else.
- `launch/sim_moveit.launch.py` — the above **plus** MoveIt2 `move_group` and
  RViz with the MotionPlanning plugin. This is the entry point everything else
  starts from, `scripts/simulator/launch_simulator.sh` included.

## Run

Full simulator, physics and planning together:
```
ros2 launch sim_gazebo sim_moveit.launch.py                       # Gazebo window + RViz
ros2 launch sim_gazebo sim_moveit.launch.py rviz:=false \
     gz_args:="-s -r -v1 arm_world.sdf"                           # headless
```
Headless is the usual one: `launch_simulator.sh` runs that second form unless
asked with `--con-ventana`, because the server without a window costs
noticeably less machine and the scene can be opened afterwards with
`scripts/simulator/gazebo_gui.sh` — which is a client, so closing it does not
stop the simulation.

Gazebo on its own, with no MoveIt (model, controllers and physics only):
```
ros2 launch sim_gazebo gazebo.launch.py                                     # Gazebo window
ros2 launch sim_gazebo gazebo.launch.py gz_rviz:=true                       # + RViz
ros2 launch sim_gazebo gazebo.launch.py gz_args:="-s -r -v1 arm_world.sdf"  # headless
```

Command a pose:
```
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
'{joint_names: [joint_1,joint_2,joint_3,joint_4,joint_5,joint_6],
  points: [{positions: [0.8,0.5,0.6,0.0,0.7,0.0], time_from_start: {sec: 3}}]}'
```

## The RViz argument is `gz_rviz`, and it is not a typo

`sim_moveit.launch.py` declares an argument called `rviz` and includes
`gazebo.launch.py`. An included launch file inherits the parent's launch
configurations, so while this file's argument was also called `rviz`, asking
the parent for RViz reached the child as well and opened a second identical
window.

**Do not rename it back**, and be careful copying the old spelling out of an
older note: `ros2 launch` accepts an argument that no launch file declares. It
does not warn, it does not fail, it ignores it and exits 0. So
`gazebo.launch.py rviz:=true` starts Gazebo without RViz and reports success —
which reads as a broken RViz rather than a wrong argument.

The check is `--show-args`, which lists what a launch file really accepts:

```
ros2 launch sim_gazebo gazebo.launch.py --show-args
```

`gz_rviz` also appears in `sim_moveit.launch.py --show-args`, because launch
introspects the include. Passing it there still opens that second window. The
rename did not remove the possibility; it removed the accident.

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
`arm_description`'s share directory, and that is the only reason Gazebo resolves
the `package://` mesh URIs in the model. Visual and collision both point at the
same STL files, so a route that skips this launch file — spawning into a
hand-started `gz sim`, or a world that embeds the model — gives an arm with no
geometry at all rather than a degraded one.
