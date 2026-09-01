# simulator — external dependencies

Third-party code is NOT vendored here — only how to obtain it. Every item below
is a distribution package: install it once, system-wide (it is shared with the
other subprojects), and no file in the repo has to be edited afterwards.

`config/simulator/paths.env` ships **fully commented out**, and a clone that
kept the bootstrap layout never has to open it: the path this subproject needs
outside the repo is *derived*, not written down, and
[The external tree](#the-external-tree) below says how. What is left in the file
is the two things the derivation cannot know — an external tree that is not
beside the repo (`ARM_EXTERNAL_ROOT`) and the language the interface opens in
(`ARM_LANG`). Nothing sources it for you, either: those values are read straight
out of the inherited environment, by the nodes and by `launch_simulator.sh`, so
it is the shell that runs the launcher that has to `source` the file.
`config/README.md` covers it alongside the other two config files.

After cloning, create that out-of-git tree with:

    ./scripts/bootstrap.sh

## Platform

**ROS 2 Jazzy on Ubuntu 24.04.** Everything below is either a `ros-jazzy-*`
binary from `packages.ros.org` or a plain Ubuntu package, so install ROS first
(official Jazzy instructions), and the rest is one `apt install` line.

`common/` has to be checked out alongside `projects/simulator/`: the workspace's
`src/arm_description` is a symlink to `common/arm_description`, which holds the
URDF and the meshes. A sparse checkout therefore needs

    git sparse-checkout set common scripts config docs projects/simulator

## What the simulator needs

Checks assume `source /opt/ros/jazzy/setup.bash`. `ros2 pkg prefix <pkg>` prints
a path when the package is there and fails loudly when it is not.

| Dependency | What this project does with it | apt package | Check |
|---|---|---|---|
| Gazebo Sim 8 (Harmonic) | the physics engine; the arm is spawned into `sim_gazebo/worlds/arm_world.sdf` | `ros-jazzy-ros-gz-sim` (pulls `ros-jazzy-gz-sim-vendor`) | `gz sim --version` |
| `ros_gz_sim` | `gazebo.launch.py` includes its `gz_sim.launch.py`, and spawns the arm with its `create` executable | `ros-jazzy-ros-gz-sim` | `ros2 pkg prefix ros_gz_sim` |
| `ros_gz_bridge` | exactly one bridge: `/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock`. Joint state does not come through it — it comes from ros2_control | `ros-jazzy-ros-gz-bridge` | `ros2 pkg prefix ros_gz_bridge` |
| `gz_ros2_control` | the `gz_ros2_control/GazeboSimSystem` hardware plugin named in `sim_gazebo/urdf/arm.ros2_control.xacro`. This is the piece that makes the simulated joints a ros2_control system, and the piece the real arm will swap out | `ros-jazzy-gz-ros2-control` | `ros2 pkg prefix gz_ros2_control` |
| `controller_manager` | its `spawner` starts the two controllers; `sim_gazebo/config/controllers.yaml` runs its update loop at 200 Hz | `ros-jazzy-ros2-control` | `ros2 pkg prefix controller_manager` |
| `joint_trajectory_controller` | `arm_controller`, the FollowJointTrajectory endpoint MoveIt executes into | `ros-jazzy-ros2-controllers` | `ros2 pkg prefix joint_trajectory_controller` |
| `joint_state_broadcaster` | publishes `/joint_states` — which is the single signal `system_watchdog` reads as "the arm is answering" | `ros-jazzy-ros2-controllers` | `ros2 pkg prefix joint_state_broadcaster` |
| MoveIt 2 | `move_group` does the planning; `motion_controller` is a client of `/move_action` | `ros-jazzy-moveit` | `ros2 pkg prefix moveit_ros_move_group` |
| Pilz industrial motion planner | LIN, CIRC and blended routes. See below — it is easy to install a MoveIt that does not include it | `ros-jazzy-pilz-industrial-motion-planner` | `ros2 pkg prefix pilz_industrial_motion_planner` |
| `xacro` | `arm.gazebo.xacro` is expanded at launch into `robot_description`; `arm_description`'s test also re-flattens `arm.urdf.xacro` and diffs it, and refuses to skip if xacro is absent | `ros-jazzy-xacro` | `command -v xacro` |
| `joy` | reads the gamepad and publishes `/joy`. **`joy`, never `joy_linux`** — see below | `ros-jazzy-joy` | `ros2 pkg prefix joy` |
| Qt5 Widgets | `barc_gui` is a Qt5 application: `find_package(Qt5 REQUIRED COMPONENTS Widgets)`, and `CMAKE_AUTOMOC` on top | `qtbase5-dev` | `dpkg -s qtbase5-dev` |
| `rviz_common`, `rviz_rendering` | `barc_gui` embeds the 3D view *natively* — it builds a `VisualizationManager` on an rviz `RenderPanel` inside its own window. It does not launch `rviz2` and reads no `.rviz` file | `ros-jazzy-rviz-common`, `ros-jazzy-rviz-rendering` | `ros2 pkg prefix rviz_common` |
| `rviz_default_plugins` | the displays that view creates **by name** at runtime: `Grid`, `RobotModel`, `TF`, `Axes`, plus the `MoveCamera` tool and the `Orbit` view. Nothing links against it, so if it is missing the build still succeeds and the 3D pane just comes up empty | `ros-jazzy-rviz-default-plugins` | `ros2 pkg prefix rviz_default_plugins` |
| `rviz2` | only for `arm_description/launch/display.launch.py` (the URDF viewer, no physics) and for `sim_moveit.launch.py rviz:=true`. The launcher runs with `rviz:=false` | `ros-jazzy-rviz2` | `ros2 pkg prefix rviz2` |
| `joint_state_publisher_gui` | the sliders in that same `display.launch.py`. Not used by the simulator proper | `ros-jazzy-joint-state-publisher-gui` | `ros2 pkg prefix joint_state_publisher_gui` |
| PyQt5 | `sim_gui`, the older Python interface, for as long as it stays in the tree (`--gui-vieja`). `barc_gui` does not use it | `python3-pyqt5` | `python3 -c "import PyQt5.QtWidgets"` |
| NumPy | `motion_controller` and nowhere else: pose and quaternion arithmetic | `python3-numpy` | `python3 -c "import numpy"` |
| PyYAML | every file the operator edits is YAML — `route_manager` (the routes), `tool_manager` (`tools.yaml`), `gamepad_driver` (`controller_profiles.yaml`) | `python3-yaml` | `python3 -c "import yaml"` |
| colcon | the workspace is built with `colcon build --symlink-install` | `python3-colcon-common-extensions` | `command -v colcon` |
| pytest | `colcon test` needs it for the Python packages; `mode_manager/setup.py` declares `extras_require={"test": ["pytest"]}` so that colcon picks the pytest runner instead of setup.py's own | `python3-pytest` | `python3 -c "import pytest"` |

`ros-jazzy-desktop` already brings `rviz2`, `rviz-common`, `rviz-rendering`,
`rviz-default-plugins`, `joy`, `robot-state-publisher`, `tf2-ros` and the ament
test tooling (`ament-cmake-pytest`, `ament-cmake-gtest`, `ament-copyright`,
`ament-flake8`, `ament-pep257`). It brings **no Gazebo simulation package
whatsoever** — no `ros-gz-sim`, no `ros-gz-bridge`, no `gz-sim-vendor`,
no `gz-ros2-control`. The three `gz-*-vendor` libraries that *do* turn up in its
dependency closure (`gz-math-vendor`, `gz-utils-vendor`, `gz-cmake-vendor`) are
pulled in by `rviz-default-plugins` and simulate nothing. It also brings
**none** of ros2_control, **not** MoveIt, and — less obviously — **not**
`xacro` and **not** `joint-state-publisher-gui`. Those have to be asked for by
name.

## Install line

```bash
sudo apt install \
  ros-jazzy-desktop \
  ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-moveit ros-jazzy-pilz-industrial-motion-planner \
  ros-jazzy-xacro ros-jazzy-joy ros-jazzy-joint-state-publisher-gui \
  qtbase5-dev python3-pyqt5 python3-numpy python3-yaml \
  python3-colcon-common-extensions python3-rosdep python3-pytest
```

## Gazebo arrives with ROS, not from a second apt repository

The usual Gazebo Harmonic instructions add `packages.osrfoundation.org` and
install `gz-harmonic`. **Do not do that here.** On Jazzy the Gazebo libraries
are vendored inside the ROS distribution — `ros-jazzy-ros-gz-sim` depends on
`ros-jazzy-gz-sim-vendor`, `gz-transport-vendor`, `sdformat-vendor` and the rest
— and the `gz` command itself comes from `ros-jazzy-gz-tools-vendor`, living at

    /opt/ros/jazzy/opt/gz_tools_vendor/bin/gz

which is why `gz` is not on `PATH` at all until ROS is sourced, and why
`scripts/simulator/gazebo_gui.sh` pins `--force-version 8` when it opens the
window. Adding a standalone Gazebo on top leaves two installations on one
machine and a `gz` whose identity depends on the order the setup files were
sourced.

Version in use: **Gazebo Sim 8.11.0** (Harmonic).

## Pilz is what LIN, CIRC and routes are made of

`motion_controller` names the pipeline explicitly, in two places:

- a single goal with `path_type` LIN or CIRC sets
  `goal.request.pipeline_id = "pilz_industrial_motion_planner"` and a
  `planner_id` of `LIN` or `CIRC`. A PTP goal does not — it goes to the default
  pipeline, which is OMPL;
- every route segment goes to the `/sequence_move_group` action, so the whole
  sequence is planned at once with blend radii instead of stopping dead at each
  taught point.

Nothing in `sim_moveit_config` declares that pipeline. `MoveItConfigsBuilder`
loads it from MoveIt's own defaults,
`/opt/ros/jazzy/share/moveit_configs_utils/default_configs/pilz_industrial_motion_planner_planning.yaml`,
and that same file is where the sequence action comes from:

    capabilities: >-
        pilz_industrial_motion_planner/MoveGroupSequenceAction
        pilz_industrial_motion_planner/MoveGroupSequenceService

So whether the pipeline exists is decided entirely by whether the plugin package
is installed, and no config file in this repo can tell you it is not. Joint moves
are the only thing that survives it missing, for the reason above: PTP names no
pipeline and lands on the default, which `MoveItConfigsBuilder` sets to `ompl`
whenever OMPL is among the pipelines it loaded. A straight or arc move fails on
`/move_action`, and a route fails one step earlier still, before any planning at
all, as

    /sequence_move_group is not available

`ros-jazzy-moveit` is enough — it depends on `ros-jazzy-moveit-planners`, which
depends on `ros-jazzy-pilz-industrial-motion-planner`. Installing instead only
the pieces `sim_gazebo/package.xml` names one by one
(`moveit_ros_move_group`, `moveit_planners_ompl`, `moveit_kinematics`,
`moveit_simple_controller_manager`) leaves Pilz out, and that trimmed install is
exactly the one where straight moves and routes fail while everything else looks
healthy. The package is listed separately in the table so that a trimmed install
still gets it. `rosdep` does not reproduce that trap, for what it is worth:
`sim_moveit_config/package.xml` asks for the `moveit_planners` metapackage, so
resolving the workspace drags Pilz in through it. The hand-picked install is the
one to watch out for.

`sim_moveit_config/config/pilz_cartesian_limits.yaml` belongs to this planner;
that package's README explains why its numbers are what they are.

## The gamepad: `joy`, never `joy_linux`

Both packages publish `sensor_msgs/Joy`, which is what makes them look
interchangeable. `joy` is the one that arrives with `ros-jazzy-desktop`;
`joy_linux` is a separate package that nothing here pulls in, and that plenty of
gamepad tutorials tell you to `apt install`. That is the road by which the wrong
one gets in, and it costs an afternoon.
`gamepad_driver/launch/gamepad_driver.launch.py` starts `joy`, and says why:
**`joy_linux` does not reconnect over Bluetooth, so the pad dies silently the
first time it goes to sleep.** No error, no warning — `/joy` simply stops
updating.

The difference is visible in what they are built on: `ros-jazzy-joy` depends on
`libsdl2` and `ros-jazzy-sdl2-vendor` and lets SDL enumerate devices, while
`ros-jazzy-joy-linux` has no such dependency and reads one `/dev/input/js*`
node directly.

The pad is genuinely optional. The whole system runs without one —
`system_watchdog` keeps `gamepad_driver` in its OPTIONAL list precisely so that
an installation with no pad does not raise an alarm — and `launch_simulator.sh`
asks which peripherals to start. Note also that `joy_node` is started by
`gamepad_driver.launch.py` and by nothing else: two `joy_node` publishing on
`/joy` do not fail, they duplicate every message.

## The external tree

Taught routes, the tool library and the pad's profiles are runtime data rather
than code, so they live **beside** the repo, not inside it:

    <umbrella>/robotic_arm/            <- this repo
    <umbrella>/robotic_arm_external/   <- runtime data
        simulator/
            routes/                    taught routes, one YAML each
            tools.yaml                 the tool library
            controller_profiles.yaml   the pad's bindings

`scripts/bootstrap.sh` creates `robotic_arm_external/simulator/` (along with the
other subprojects' directories). It is idempotent, so re-running it is safe.

The launch files never write that path down. They ask `sim_common/rutas.py`:

    from sim_common.rutas import external_path
    library = external_path("simulator", "routes")

`external_root()` answers in two steps — **`ARM_EXTERNAL_ROOT` first**, and if
that is unset, a derivation eight levels up from `sim_common`'s own installed
`share/` directory. Setting the variable is the only way to say "my external
tree is somewhere else" (a shared disk, a second checkout being compared against
this one):

    ARM_EXTERNAL_ROOT=/srv/arm_data ros2 launch route_manager route_manager.launch.py

The derivation assumes colcon's default **isolated** install layout, where
sim_common's share directory is
`.../ros2_ws/install/sim_common/share/sim_common`. `colcon build --merge-install`
puts it one level shallower and the derived root comes out one directory wrong —
which does not raise anything, because a wrong path is still a string. Build
without `--merge-install`, or set `ARM_EXTERNAL_ROOT`.

Three consumers use it, and each also takes explicit overrides so one file can be
kept elsewhere without touching the tree:

| Consumer | Default | Overrides, in order |
|---|---|---|
| `route_manager.launch.py` | `<external>/simulator/routes` | launch arg `library_path`, then `ARM_ROUTES_DIR` |
| `tool_manager.launch.py` | `<external>/simulator/tools.yaml` | launch arg `library_file`, then `ARM_TOOL_LIBRARY` |
| `gamepad_driver_node.py` | `<external>/simulator/controller_profiles.yaml` | parameter `profiles_file`, then `ARM_CONTROLLER_PROFILES` |

Only `ARM_CONTROLLER_PROFILES` actually bites when the system is started the
normal way: `gamepad_driver.launch.py` declares `profiles_file` with an *empty*
default, so the variable is next in line. The other two launch files resolve the
path themselves and hand it down as a node parameter, and in the node the
parameter is checked before the environment — so `ARM_ROUTES_DIR` and
`ARM_TOOL_LIBRARY` only apply to a bare `ros2 run route_manager route_manager`
with no parameter set. That bare invocation is also the one case where the tree
is not derived at all: with neither parameter nor variable, `route_manager` and
`tool_manager` end on a literal `~/tesis_robotic_arm/robotic_arm_external/...`,
which is one particular machine's layout and probably not yours. Start them
through their launch files — which is what `launch_simulator.sh` does — and that
branch is never reached.

### What is created for you, and what is not

**`tools.yaml` and `controller_profiles.yaml` are written on first run.** Both
nodes seed a starter file if none is there, so the tool panel and the pad work
before anyone has authored anything, and the file that appears documents its own
format.

**`routes/` is not.** `route_manager` creates the directory only when the first
route is *saved*; on startup, a missing library folder is simply an empty
catalogue. That is quiet on purpose — a fresh install has no routes and should
not complain — but it is also what a misconfigured `ARM_EXTERNAL_ROOT` looks
like: an operator is told there are no routes on a machine where there plainly
are. If the catalogue is empty when it should not be, check where the node is
looking before assuming the routes are gone.

## rosdep, and the one key it cannot resolve

`rosdep` is a useful second opinion on the install line above. Installing
`python3-rosdep` is not enough to run it: the tool has no package database until
it is initialised, once per machine, and until then every command answers

    ERROR: your rosdep installation has not been initialized yet.

So, once:

    sudo rosdep init
    rosdep update

Then it gets far enough to stop on a key that does not exist for Jazzy:

    ERROR[sim_moveit_config]: Cannot locate rosdep definition for [warehouse_ros_mongo]

`warehouse_ros_mongo` is a leftover from the MoveIt Setup Assistant. Nothing in
the simulator touches it: the only file that mentions the warehouse at all is
`sim_moveit_config/launch/warehouse_db.launch.py`, generated with the package and
included by no launch chain. Skip the key:

    cd projects/simulator/ros2_ws
    rosdep install --from-paths src --ignore-src -y --skip-keys warehouse_ros_mongo

With that one key skipped it reports `All system dependencies have been
satisfied` against the list above.

## From nothing to a moving arm

```bash
# 0. ROS 2 Jazzy on Ubuntu 24.04, per the official instructions, then:
sudo apt install \
  ros-jazzy-desktop \
  ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-moveit ros-jazzy-pilz-industrial-motion-planner \
  ros-jazzy-xacro ros-jazzy-joy ros-jazzy-joint-state-publisher-gui \
  qtbase5-dev python3-pyqt5 python3-numpy python3-yaml \
  python3-colcon-common-extensions python3-rosdep python3-pytest

# 1. Put the repo under an umbrella directory of your choosing. The name of the
#    umbrella is free; what matters is that robotic_arm_external/ becomes its
#    sibling, which is what step 2 arranges.
mkdir -p ~/arm && cd ~/arm
git clone <repo> robotic_arm        # or copy the tree; there is no remote yet
cd robotic_arm

# 2. Create the out-of-git tree beside the repo.
./scripts/bootstrap.sh

# 3. Build. NOT --merge-install (see "The external tree").
#    The source is not optional in a fresh shell: without it every single
#    package fails with 'Could not find a package configuration file provided
#    by "ament_cmake"', which reads like a broken repo and is not.
source /opt/ros/jazzy/setup.bash
cd projects/simulator/ros2_ws
colcon build --symlink-install

# 4. Launch. Sources ROS and the workspace itself, so no manual source needed.
cd ../../..
./scripts/simulator/launch_simulator.sh --gui      # or --ambos, --mando, --ninguno

# 5. Stop everything.
./scripts/simulator/stop.sh
```

`bootstrap.sh` also reports the `test_bench` infrastructure (micro-ROS agent,
ESP-IDF, Pico SDK) as missing. The simulator needs none of it; ignore those
lines, or see `projects/test_bench/dependencies.md` if you want the bench too.

`launch_simulator.sh` starts nothing that is already up and kills nothing, ever
— `stop.sh` is the only thing that brings the *system* down. `stop_gui.sh` is
the other half of that: it closes the interface and its translator and leaves
Gazebo, MoveIt and the application layer running, because closing a screen does
not stop an arm. It is what the interface runs when you close its window and
answer "only the interface" — the launcher hands both scripts to the GUI as its
`stop_command` and `stop_gui_command` parameters, and the dialog offers exactly
the ones it was given. Run `--ayuda` for the options and `--estado` to see what
is currently running. Gazebo starts headless by default; its window is opened on
demand from the interface's Extras menu.

Read `stop.sh`'s header before running it on a machine with other ROS
workspaces alive: nodes from this workspace are matched by their install path,
but `robot_state_publisher`, `rviz2`, `joy_node` and `parameter_bridge` carry no
such mark and are matched by name alone.
