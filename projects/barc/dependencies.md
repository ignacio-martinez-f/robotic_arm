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

`./scripts/bootstrap.sh` lays that tree out after cloning. For the simulator it
is a convenience and not a prerequisite: the nodes create what they need the
first time they write, and
[What is created for you, and what is not](#what-is-created-for-you-and-what-is-not)
says exactly what running it buys.

## Platform

**ROS 2 Jazzy on Ubuntu 24.04.** Everything below is either a `ros-jazzy-*`
binary from `packages.ros.org` or a plain Ubuntu package, so install ROS first
(official Jazzy instructions), and the rest is one `apt install` line.

`common/` has to be checked out alongside `projects/simulator/`: the workspace's
`src/arm_description` is a symlink to `common/arm_description`, which holds the
URDF and the meshes. A sparse checkout therefore needs

    git sparse-checkout set common scripts config docs projects/simulator

### The step the ROS instructions call optional

Install `ros-dev-tools` alongside ROS. The official Jazzy page labels that
package **optional**; for this workspace it is not, because it is the only thing
on that page that brings a C++ compiler:

    ros-dev-tools -> ros-build-essential -> build-essential, cmake, git

Nothing else in the install line below asks for one. Resolve the other eighteen
packages' *hard* dependencies — 1854 of them on this machine —

    apt-cache depends --recurse --no-recommends --no-suggests --no-conflicts \
        --no-breaks --no-replaces --no-enhances <the other eighteen packages> \
      | grep -oP '^[a-z0-9][a-z0-9+.-]*$' | sort -u

— and `cmake`, `make`, `gcc` and even `libstdc++-13-dev` are among them, but
`g++` is not, `build-essential` is not, and `git` is not. The C++ *headers*
arrive without the compiler that reads them, and Ubuntu 24.04 ships no `g++` of
its own.

A desktop machine usually gets away with it, and that is exactly the trap: a
compiler turns up as a **Recommends**, twice over and by accident.
`python3-matplotlib` pulls `python3-fonttools`, which depends on
`python3-scipy`, which *recommends* `g++ | c++-compiler`; `qtbase5-dev` pulls
`tcl8.6-dev`, which depends on `dpkg-dev`, which *recommends* `build-essential`.
Both chains vanish the moment the install runs with `--no-install-recommends`,
or on a machine whose apt carries `APT::Install-Recommends "false"`. A compiler
that arrives by way of a font library is not a dependency; it is luck. Nothing
in the closure names `git` at all, in Depends or in Recommends.

Without a compiler the build stops on the *first* package colcon orders
(`colcon list --topological-order --names-only`), which is `arm_description` — a
package that installs meshes and a URDF and compiles nothing whatsoever:

    CMake Error at CMakeLists.txt:2 (project):
      No CMAKE_CXX_COMPILER could be found.

`project()` with no `LANGUAGES` clause enables C and CXX, which is why even that
package fails, and why the message reads like a broken repository. It is not.
Five of the fifteen packages are `ament_cmake` — `arm_description`,
`sim_interfaces`, `barc_gui`, `sim_gazebo`, `sim_moveit_config` — and two of
them compile C++ for real: `sim_interfaces`, through `rosidl_generator_cpp`, and
`barc_gui`, eleven `.cpp` files against Qt5 and rviz.

`git` bites one step earlier still: step 1 of
[From nothing to a moving arm](#from-nothing-to-a-moving-arm) is a `git clone`.

## What the simulator needs

Checks assume `source /opt/ros/jazzy/setup.bash`. `ros2 pkg prefix <pkg>` prints
a path when the package is there and fails loudly when it is not.

| Dependency | What this project does with it | apt package | Check |
|---|---|---|---|
| C++ toolchain and `git` | five packages are `ament_cmake` and two of them compile C++; the tree is obtained with `git clone`. Not a hard dependency of anything else in this table — see [above](#the-step-the-ros-instructions-call-optional) | `ros-dev-tools` (brings `build-essential`, `cmake`, `git`) | `g++ --version`, `git --version` |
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

`ros-dev-tools` heads the list on purpose, and it is the one entry that is not
here for a node: it is the C++ toolchain and `git`, which nothing else in the
line depends on and which
[the step the ROS instructions call optional](#the-step-the-ros-instructions-call-optional)
explains. Leave it out and the first `ament_cmake` package answers
`No CMAKE_CXX_COMPILER could be found`.

```bash
sudo apt install \
  ros-dev-tools \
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
than code, so they live **beside** the repo, not inside it. This is the page
that draws the whole layout, and `projects/simulator/README.md` links here
instead of redrawing it: a shape copied into every document that mentions it is
one more thing to keep the same.

    <umbrella>/robotic_arm/            <- this repo
    <umbrella>/robotic_arm_external/   <- runtime data
        simulator/
            routes/                    taught routes, one YAML each
            tools.yaml                 the tool library
            controller_profiles.yaml   the pad's bindings

`scripts/bootstrap.sh` creates `robotic_arm_external/simulator/` (along with the
other subprojects' directories). It is idempotent, so re-running it is safe.
Its other two jobs — the firmware's micro-ROS component symlink, and the report
on the micro-ROS agent, ESP-IDF and the Pico SDK — belong to `test_bench`. For
this subproject it only ever makes that one directory, which is why
[What is created for you, and what is not](#what-is-created-for-you-and-what-is-not)
below can call it optional.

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

**Running `bootstrap.sh` is optional for the simulator.** All it does here is
make one empty directory ahead of time; every consumer makes its own the first
time it writes, and none of them checks first:

    tool_manager_node.py:160      os.makedirs(os.path.dirname(self._lib_file), exist_ok=True)
    gamepad_driver_node.py:610    os.makedirs(os.path.dirname(self._profiles_file), exist_ok=True)
    route_manager_node.py:314     os.makedirs(self._path, exist_ok=True)

Nor does anything upstream of them test for the tree: `route_manager.launch.py`
and `tool_manager.launch.py` ask `external_path()` for a string and pass it
straight down as a node parameter with no `isdir()` in between, and
`launch_simulator.sh` never mentions the external tree at all — grepping it for
`external` comes back empty. So run `bootstrap.sh` if you would rather see the
layout before the first save; skip it and the first taught route makes the
directory. Nothing in this subproject breaks either way.

**`tools.yaml` and `controller_profiles.yaml` are written on first run.** Both
nodes seed a starter file if none is there, so the tool panel and the pad work
before anyone has authored anything, and the file that appears documents its own
format.

**`routes/` is not seeded.** `route_manager` creates the directory only when the
first route is *saved*; on startup, a missing library folder is simply an empty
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

It is only a second opinion, and it has one blind spot worth knowing: rosdep
resolves what the `package.xml` files declare, and no `package.xml` here
declares a compiler — the five `ament_cmake` packages name `ament_cmake` (and
`sim_interfaces` also `rosidl_default_generators`) and nothing else at build
tool level. So rosdep says everything is satisfied on a machine with no `g++`,
and the build still stops at the first package. `ros-dev-tools` is not something
rosdep can tell you about.

## From nothing to a moving arm

This is the only complete walk-through in the repo. Everywhere else that shows a
handful of commands is a reminder for somebody who has already done this once;
this is the page to follow on a machine that has never seen the project.

### 0. Toolchain and packages

ROS 2 Jazzy on Ubuntu 24.04, per the official instructions — and take
`ros-dev-tools` with them, which that page marks optional and this workspace
needs. Then the line from [Install line](#install-line):

```bash
sudo apt install \
  ros-dev-tools \
  ros-jazzy-desktop \
  ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-moveit ros-jazzy-pilz-industrial-motion-planner \
  ros-jazzy-xacro ros-jazzy-joy ros-jazzy-joint-state-publisher-gui \
  qtbase5-dev python3-pyqt5 python3-numpy python3-yaml \
  python3-colcon-common-extensions python3-rosdep python3-pytest
```

### 1. Get the tree

```bash
mkdir -p ~/arm && cd ~/arm
git clone <source> robotic_arm
cd robotic_arm
```

The umbrella name (`~/arm` here) is free. What matters is that
`robotic_arm_external/` ends up as a *sibling* of `robotic_arm/`, because that
is the layout `sim_common/rutas.py` derives — see
[The external tree](#the-external-tree).

`<source>` is normally the remote, a private GitHub repository, so the clone
needs an ssh key the account knows:

    git clone git@github.com:ignacio-martinez-f/robotic_arm.git robotic_arm

The repo's own `README.md` covers the two routes that do not go through GitHub
— for work not pushed yet, or a machine without a key. In short, either clone
over ssh from the machine that has it,

    git clone ssh://<user>@<host>/home/<user>/tesis_robotic_arm/robotic_arm robotic_arm

or carry a bundle across — `git bundle create arm.bundle --all` there,
`git clone arm.bundle robotic_arm` here. Both give a real repository with its
history: measured here the bundle is 3.8 MB and the clone made from it 11 MB,
which is the number `README.md` quotes for the same operation. Cloning by local
path on the machine that already holds the repo is the one case that measures
differently — 23 MB, because git hardlinks the object store instead of sending a
fresh pack, so it inherits the original's 17 MB `.git`. That is not the size you
will see on the machine you are setting up.

If instead you copy the working tree by hand (`scp -r`, a USB stick), **delete
`projects/simulator/ros2_ws/build/`, `install/` and `log/` before anything
else.** All three are in `.gitignore`, so a clone never carries them and a hand
copy always does — 309 MB of CMake caches and absolute paths pointing at the
machine you copied from.

### 2. Build

The source is not optional in a fresh shell: without it every single package
fails with `Could not find a package configuration file provided by
"ament_cmake"`, which reads like a broken repo and is not.

```bash
source /opt/ros/jazzy/setup.bash
cd projects/simulator/ros2_ws
colcon build --symlink-install
```

**Not `--merge-install`.** [The external tree](#the-external-tree) says why: the
derived root comes out one directory wrong and nothing raises, because a wrong
path is still a string.

What it costs, measured here with `du -sh`: `build/` 218 MB, `install/` 16 MB,
and `log/` one directory per colcon invocation at up to 1.7 MB each — the 340
of them accumulated on this machine add up to 75 MB. Call it 300 MB of build
output on top of an 11 MB checkout. The apt side is the larger bill by far:
summing `Installed-Size` out of `/var/lib/dpkg/status` over the 1734 packages of
that dependency closure that are actually installed here gives **4.5 GiB**, of
which the 417 `ros-jazzy-*` ones account for 563 MiB and `/opt/ros/jazzy`
measures 644 MiB on disk. Most of the remainder is the X, Qt and Python a
desktop Ubuntu already has, so what it *adds* to a desktop install is far less
than that — but on a bare server or a container image, budget for the whole of
it.

### 3. The external tree — optional

```bash
cd ~/arm/robotic_arm
./scripts/bootstrap.sh
```

Skippable for the simulator: it only brings forward a directory the nodes make
themselves, as
[What is created for you, and what is not](#what-is-created-for-you-and-what-is-not)
shows. If you do run it, it will also report the `test_bench` infrastructure
(micro-ROS agent, ESP-IDF, Pico SDK) as missing. The simulator needs none of it;
ignore those lines, or see `projects/test_bench/dependencies.md` if you want the
bench too.

### 4. Start it

```bash
cd ~/arm/robotic_arm
./scripts/simulator/launch_simulator.sh --gui      # or --ambos, --mando, --ninguno
```

The `cd` is not decoration: step 2 ends inside `ros2_ws`, and from there the
relative path above answers `No such file or directory`. Step 3 opens with the
same line precisely so that skipping it — and it is skippable — changes nothing
here. The *script* itself does run from anywhere: it sources ROS and the
workspace by locating them from its own path (`SCRIPT_DIR`, then `REPO_ROOT` two
levels up), never from the working directory, so an absolute path to it works in
any shell. It is only the relative form typed above that assumes the repo root.
If the workspace is not built the launcher says so and stops rather than
half-starting.

**`--gui` and `--ambos` want a graphical session logged in on THAT machine and a
usable OpenGL stack.** Two separate requirements, and both are easy to miss from
a terminal:

- *The session.* Before starting anything the launcher sets `DISPLAY` to `:0` if
  it is unset, forces `QT_QPA_PLATFORM=xcb`, and replaces `XAUTHORITY`
  unconditionally with the newest `$XDG_RUNTIME_DIR/.mutter-Xwaylandauth.*` —
  GNOME's cookie, whose suffix changes with every graphical login, which is why
  it is discovered rather than written down. Over `ssh -X` that fails in a shape
  that is hard to read: only `DISPLAY` steps aside when it already has a value
  (`${DISPLAY:-:0}`), so the forwarded display survives while the credentials
  for it are thrown away, and the window cannot authenticate against a display
  that plainly exists. `ssh -X` is not a way to run `--gui`.
- *OpenGL.* `barc_gui` builds an rviz `RenderPanel` inside its own window
  (`barc_gui/src/vista.cpp:88`), which is OGRE, which needs a GL context; the
  Gazebo window opened later from the Extras menu needs one too. A VM or a
  container with no acceleration is where this bites. `glxinfo -B` (from
  `mesa-utils`, not installed by the line above) answers it; a renderer reading
  `llvmpipe` is software rendering — it draws, but it will not keep up.

Neither applies to `--ninguno`, and `--ninguno` is not a degraded mode: it
starts the entire system minus the two peripherals, and the launcher's own menu
says what it is for — *"para mandar ordenes desde otro sitio: ssh, HTTP..."*.
Gazebo is started headless — `gz_args:="-s -r -v1 arm_world.sdf"`, and the `-s`
there is *server only* — unless you ask for its window with `--con-ventana`,
which passes no `gz_args` at all and lets `sim_moveit.launch.py` fall back to
its own, the one that brings the window up. And `arm_world.sdf` declares no
camera and no lidar and loads no `Sensors` system — its only plugins are
`Physics`, `Contact`, `SceneBroadcaster` and `UserCommands` — so the physics
server renders nothing and asks for no GL at all. Over ssh, `--ninguno` is the
option.

### 5. Check that it came up

The launcher already waits for `move_action` to appear before it starts the
application layer, and gives up after two minutes with the tail of the log. Then
it prints

    Todo arriba. Ctrl+C para cerrar el vigilante; el resto sigue en marcha.

and **does not come back**. Its last line runs `system_watchdog` in the
foreground, so on a machine that had nothing up — which is the machine this page
is written for — the prompt stays taken for as long as the watchdog lives. That
is not a hang. Either leave that terminal alone and open a second one for
everything below, or press Ctrl+C there, which closes the watchdog and nothing
else: Gazebo, MoveIt and the application layer stay up, and the prompt comes
back. In whichever shell you end up with:

```bash
source /opt/ros/jazzy/setup.bash
ros2 node list
ros2 action list
ros2 topic echo /joint_states --once
```

`ros2 node list` must show the six application nodes, whichever peripherals you
chose — `route_manager` and `tool_manager` are started unless you pass
`--sin-rutas` or `--sin-herramienta`:

    /mode_manager   /motion_controller   /input_router
    /route_manager  /tool_manager        /system_watchdog

and, from the layers beneath them, `/move_group`, `/robot_state_publisher`,
`/controller_manager` and the two controllers, `/joint_state_broadcaster` and
`/arm_controller`. Those names are not free-form: `controller_manager` and
`arm_controller` are the two top-level keys `sim_gazebo/config/controllers.yaml`
hangs its parameters under, and those parameters only reach anything because the
nodes carry exactly those names; `joint_state_broadcaster` is the name its
spawner is called with. `--gui` adds `/barc_gui`, `/sim_translator` and
`/barc_gui_vista` — that third one is the interface's own second node, built by
its embedded 3D view because `rviz_common::ros_integration::RosNodeAbstraction`
makes its own node and will not take one already running (`barc_gui/src/vista.cpp:85`),
so one interface answers to two names. `--mando` adds `/gamepad_driver` and
`/joy_node`. The two
`controller_manager spawner` processes exit once they have done their job, so
their absence is normal.

`ros2 action list` must contain

    /move_action                             move_group plans destinations here
    /sequence_move_group                     Pilz, a whole route planned at once
    /arm_controller/follow_joint_trajectory  what both of the above execute into

If `/sequence_move_group` is missing, Pilz is missing, and the failure is
lopsided: joint moves keep working while straight moves and routes do not. See
[Pilz is what LIN, CIRC and routes are made of](#pilz-is-what-lin-circ-and-routes-are-made-of).

`/joint_states` answering is the single signal `system_watchdog` reads as "the
arm is there"; `--once` blocks until a message arrives, so a hang there is the
answer rather than a missing one. After that, move it — `--estado` lists what is
up at any moment, and everything every node said is in `/tmp/arm_launch.log`.

### 6. Stop it

```bash
cd ~/arm/robotic_arm
./scripts/simulator/stop.sh
```

Same terminal as step 5 — the second one, or the launcher's own once Ctrl+C has
given the watchdog back. The launcher's terminal cannot be typed into before
that, and the `cd` is here for the same reason as in step 4: the path is
relative to the repo root.

`launch_simulator.sh` starts nothing that is already up and kills nothing, ever
— `stop.sh` is the only thing that brings the *system* down. `stop_gui.sh` is
the other half of that: it closes the interface and its translator and leaves
Gazebo, MoveIt and the application layer running, because closing a screen does
not stop an arm. It is what the interface runs when you close its window and
answer "only the interface" — the launcher hands both scripts to the GUI as its
`stop_command` and `stop_gui_command` parameters, and the dialog offers exactly
the ones it was given. Run `--ayuda` for the whole list of options.

Read `stop.sh`'s header before running it on a machine with other ROS
workspaces alive: nodes from this workspace are matched by their install path,
but `robot_state_publisher`, `rviz2`, `joy_node` and `parameter_bridge` carry no
such mark and are matched by name alone.
