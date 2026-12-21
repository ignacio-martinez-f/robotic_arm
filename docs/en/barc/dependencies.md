> Spanish version: [../../es/barc/dependencies.md](../../es/barc/dependencies.md)
> Both files have the same structure; change them together.

# BARC: external dependencies and installation by hand

Everything BARC needs outside the repository, in the order it has to be done.
Third-party code is not vendored: every item below is a distribution package or
an external workspace, and no file in the repository has to be edited
afterwards.

This is the only cold-start recipe in the manual; the other pages link here
rather than repeat it. If you only want BARC running, run `install.sh`
(section 0) and come back here when it stops: the sections below are what the
script does, step by step, for doing it by hand or understanding a failure.
The short tour is [getting_started.md](getting_started.md); the manual's
contents are in [../index.md](../index.md).

## 0. The short way: `install.sh`

Sections 1 to 7 are also one command, run from the clone:

```bash
./projects/barc/scripts/install.sh               # check, print the plan, ask once, do it
./projects/barc/scripts/install.sh --check       # only check and report; changes nothing
./projects/barc/scripts/install.sh --yes         # do not ask (the plan is still printed)
./projects/barc/scripts/install.sh --arm         # also section 7: micro-ROS agent, dialout group
./projects/barc/scripts/install.sh --test        # also colcon test
./projects/barc/scripts/install.sh --no-launcher # no desktop icon
```

It checks every step below first, prints what is missing (marking the steps
that need `sudo`), asks once, and then does exactly those steps, in this order,
with these commands. Run again, it finds everything done and only rebuilds. A
tree copied by hand (its `build/` was made on another machine) and a
`--merge-install` layout (section 4) are detected and rebuilt from scratch. It
ends with the data folder (section 5) and the desktop icon (section 6). It must
be run as your user, not as root: it asks for `sudo` itself where it needs it.
`--check` exits 1 when something is missing.

**Which machines.** What decides it is whether ROS 2 Jazzy exists as binary
packages, and packages.ros.org builds Jazzy for one base only: Ubuntu 24.04
"noble", amd64 or arm64. Every distribution built on it says so in
`/etc/os-release` (`UBUNTU_CODENAME=noble`) and installs natively: Ubuntu 24.04
and its flavours, Linux Mint 22, Pop!_OS 24.04, Zorin OS 18, elementary OS 8,
KDE neon. The script reads that field, not the distribution's name.

On any other distribution (Debian, Fedora, Arch, openSUSE, another Ubuntu
release) there is no Jazzy to install. There the script offers a **distrobox**
instead: it installs `distrobox` and `podman` with the distribution's own
package manager (apt, dnf, zypper or pacman), creates an Ubuntu 24.04 box called
`barc`, runs itself inside it (where it finds noble and does the native
installation), and puts the icon on the host's desktop with every command going
into the box. The box shares the home, the display, the GPU (`--nvidia` when the
host has `nvidia-smi`), `/dev` and the network; the pad's Bluetooth pairing and
the arm's WiFi are done on the host, as usual, and the `dialout` group is the
host's. The box costs about 4-5 GB of disk on top of the native installation.
This route follows the same steps as the native one but has not been run end to
end on a non-noble machine.

## 1. System

Ubuntu 24.04 (Noble), amd64 or arm64, with a desktop session: the interface and
Gazebo's window need a display.

```bash
sudo apt update
sudo apt install -y software-properties-common curl git
sudo add-apt-repository -y universe
```

## 2. ROS 2 Jazzy

```bash
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $UBUNTU_CODENAME)_all.deb"
sudo dpkg -i ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-dev-tools
```

`install.sh` downloads that `.deb` to a temporary file and deletes it after
installing; by hand, the file lands in the current directory and can be removed
afterwards.

The `ros2-apt-source` package writes the key and the source
(`/etc/apt/sources.list.d/ros2.sources`); it is the official ROS 2 Jazzy
"Ubuntu (deb packages)" way, so if that page changes, follow it up to this point
and nothing below changes. On a machine that already has `ros2.sources`, skip
the first three commands: a second source for `packages.ros.org` with another key
(a hand-written `ros2.list`) makes every `apt update` fail with `Conflicting
values set for option Signed-By`; `install.sh` warns about that case. Install
ROS in `/opt/ros/jazzy`: the scripts source `/opt/ros/jazzy/setup.bash`
literally.

**`ros-dev-tools` is not optional here**, although the official page marks it
so. It is what brings a C++ compiler and `git` into this recipe
(`ros-dev-tools -> ros-build-essential -> build-essential, cmake, git`); a
desktop usually gets `g++` by accident, as a Recommends of an unrelated library,
and loses it on any machine that installs without recommends. Without it the
build stops at the first package, `barc_description`, with `No CMAKE_CXX_COMPILER
could be found`, which reads like a broken repository and is not. rosdep cannot
warn about it: no `package.xml` declares a compiler.

## 3. Packages

```bash
sudo apt install -y \
  ros-jazzy-moveit ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-joy ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
  qtbase5-dev python3-numpy python3-yaml python3-pytest python3-flake8 \
  python3-colcon-common-extensions python3-rosdep
sudo rosdep init        # once per machine; "already exists" is fine
rosdep update
```

| Packages | What for |
|---|---|
| ros-jazzy-desktop | rclpy, rclcpp, launch, tf2, the message packages, RViz (`barc_gui` embeds it), `joy` |
| ros-jazzy-moveit | move_group, the OMPL and Pilz planners, kinematics, moveit_configs_utils |
| ros-jazzy-ros2-control, ros2-controllers | controller_manager, joint_trajectory_controller, joint_state_broadcaster |
| ros-jazzy-ros-gz, gz-ros2-control | Gazebo Harmonic, ros_gz_sim, ros_gz_bridge (`/clock`), the gz_ros2_control plugin |
| ros-jazzy-joy | the pad read by `barc_gamepad_driver` |
| ros-jazzy-xacro, joint-state-publisher-gui | `barc_description` (its test re-flattens the xacro) and its model viewer |
| qtbase5-dev | `barc_gui` (C++, Qt 5) |
| python3-numpy, python3-yaml | `barc_motion_controller`; `barc_routine_manager`, `barc_tool_manager`, `barc_gamepad_driver` |
| python3-pytest, python3-flake8 | `colcon test`: the Python tests and each package's `test_flake8.py` |
| ros-dev-tools, colcon, rosdep | building; rosdep cannot see them, so they are listed here |

`ros-jazzy-desktop` brings no Gazebo simulation package, no ros2_control, no
MoveIt, no `xacro` and no `joint-state-publisher-gui`: those have to be asked
for by name, as above.

**Gazebo comes with ROS, not from a second repository.** The usual Gazebo
Harmonic instructions add `packages.osrfoundation.org` and install
`gz-harmonic`; do not do that here. On Jazzy the Gazebo libraries are vendored
inside the ROS distribution (`ros-jazzy-ros-gz-sim` depends on
`ros-jazzy-gz-sim-vendor` and the rest), and `gz` itself lives under
`/opt/ros/jazzy/opt/gz_tools_vendor/bin/`, which is why it is not on `PATH`
until ROS is sourced and why `gazebo_gui.sh` pins `--force-version 8`. A second
Gazebo on top leaves a `gz` whose identity depends on the order the setup files
were sourced.

**Pilz comes with `ros-jazzy-moveit`**, through `moveit-planners`. It is what
straight moves, arcs and routines are made of: a single goal with `lin` or
`circ` names the Pilz pipeline, and every routine goes to its
`/sequence_move_group` action. Nothing in `barc_moveit_config` declares the
pipeline (it comes from MoveIt's own defaults when the plugin is installed), so
a trimmed install of only some MoveIt pieces leaves joint moves working and
straight moves and routines failing (`/sequence_move_group is not available`).
Install the metapackage. See [../packages/barc_moveit_config.md](../packages/barc_moveit_config.md).

**`joy`, never `joy_linux`.** Both publish `sensor_msgs/Joy` and gamepad
tutorials often install the second; `joy_linux` does not reconnect over
Bluetooth, so the pad dies silently the first time it sleeps.
`gamepad_driver.launch.py` starts `joy`
([../packages/barc_gamepad_driver.md](../packages/barc_gamepad_driver.md)).

## 4. Workspace

Any parent directory works: BARC's data folder does not live in the clone
(section 5).

```bash
mkdir -p ~/arm && cd ~/arm
git clone https://github.com/ignacio-martinez-f/robotic_arm.git robotic_arm
cd robotic_arm

cd projects/barc/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y --skip-keys warehouse_ros_mongo
colcon build --symlink-install
colcon test && colcon test-result --verbose
```

- The repository is public: the clone over https needs no account. The root
  `README.md` has the routines that do not go through GitHub (a clone over ssh
  from a machine that has the tree, and a bundle).
- `--skip-keys warehouse_ros_mongo`: `barc_moveit_config`, generated by the
  MoveIt Setup Assistant, declares it for its generated `warehouse_db.launch.py`,
  and Jazzy has no rosdep rule for it. No BARC launch opens the warehouse.
- The `source` is not optional in a fresh shell: without it every package fails
  with `Could not find a package configuration file provided by "ament_cmake"`.
- **Not `--merge-install`.** `barc_utils.paths` derives the repository by
  counting up from `barc_utils`' installed `share/` directory in the default
  isolated layout; a merged install puts it one level shallower, and the derived
  paths come out one directory off without anything raising. Build isolated, or
  set `BARC_DATA_DIR` (section 5) for the data folder.
- The Python packages may print `UserWarning: Unbuilt egg for pytest-repeat`
  while building; it is harmless.
- A tree copied by hand (`scp -r`, a USB stick) rather than cloned carries
  `build/`, `install/` and `log/` with absolute paths of the machine it came
  from: delete the three in `projects/barc/ros2_ws` before building. A clone
  never has them.
- To rebuild a workspace that is already set up, run
  `colcon build --symlink-install` again in `projects/barc/ros2_ws`; the
  launcher refuses to start without `install/setup.bash` and prints that same
  command.

## 5. Data folder

Routines, the tool library, the pad's profiles and the extra worlds are the
operator's data, outside git, in the data folder of the desktop:

```
~/.local/share/barc/                 ($XDG_DATA_HOME/barc when it is set)
    routines/                        taught routines, one YAML each   (routine_manager)
    tools/                           the tool sheets, one YAML each   (tool_manager)
    fitted_tool.yaml                 the tool fitted at the last stop (tool_manager)
    controller_profiles.yaml         the pad's bindings               (gamepad_driver)
    NEW_PAD.md, NEW_PAD.es.md        guide: profiles and a new pad    (gamepad_driver)
    worlds/                          extra Gazebo worlds              (link_manager)
    models/                          extra Gazebo models              (link_manager)
```

```bash
cd ~/arm/robotic_arm
./projects/barc/scripts/bootstrap.sh
```

`bootstrap.sh` creates the folder and reports whether the micro-ROS agent
workspace exists (section 7). A folder made for the first time also gets the
examples of `projects/barc/config/examples/routines/`: `ejemplo_rutinas.yaml`,
`stack_cubes.yaml` and `unstack_cubes.yaml`. They are copied only into a
`routines/` that does not exist yet, so nothing of the operator's is ever
overwritten and a routine deleted on purpose is not brought back.

It is optional: the nodes fill the folder on first use (`controller_profiles.yaml`
and `NEW_PAD.md` and `NEW_PAD.es.md` beside it, `worlds/` and the tool sheets when their node
starts, `routines/<name>.yaml` when a point is taught). An empty routine
catalogue on a machine that has routines means the nodes are looking somewhere
else: `routine_manager` logs the folder it scanned at start-up. To keep the data
elsewhere, set `BARC_DATA_DIR` to that folder in the shell that runs the
launcher (see `projects/barc/config/paths.env`; nothing sources that file for
the nodes). Every package finds the folder through `barc_utils.paths`
(`data_root`, `data_path`); see [../packages/barc_utils.md](../packages/barc_utils.md).

## 6. Launcher

```bash
cd ~/arm/robotic_arm
./projects/barc/scripts/install_launcher.sh              # optional: desktop icon
./projects/barc/scripts/launch_barc.sh --port sim
```

The layer comes up on the wall clock with no port. `link_manager` then opens the
simulator port (Gazebo and MoveIt, through `sim_stack.sh`), and CONNECTED
arrives once the stack is up (`sim_stack.sh` waits up to 120 s for MoveIt). That
terminal is the program's console: the launcher waits there, and Ctrl+C in it,
or closing it, closes the whole program through `stop.sh`. Without `--port`
nothing is connected: choose a port in the link panel and press Open. With no
peripheral option, as here or from the desktop entry, the launcher starts the
interface alone; the pad is switched on from its Utilities menu. Over ssh, with
no screen, `./projects/barc/scripts/barc_headless.sh sim` starts the whole
system without interface or pad and waits for CONNECTED
([terminal.md](terminal.md)). Every launcher option is in [scripts.md](scripts.md).

The interface wants a graphical session logged in on that machine and working
OpenGL. The launcher sets `DISPLAY` to `:0` if it is unset and takes
`XAUTHORITY` from the newest `$XDG_RUNTIME_DIR/.mutter-Xwaylandauth.*`, so
`ssh -X` is not a way to run it. The 3D view is OGRE inside `barc_gui` and needs
a GL context; a `llvmpipe` renderer (`glxinfo -B`) draws, but slowly, and
`install.sh` warns about it.

Checks, from a second terminal after
`source /opt/ros/jazzy/setup.bash; source projects/barc/ros2_ws/install/setup.bash`:

- `ros2 node list` shows the seven application nodes (`/mode_manager`,
  `/system_watchdog`, `/link_manager`, `/tool_manager`, `/routine_manager`,
  `/input_router`, `/motion_controller`), plus `/barc_gui`, `/barc_gui_view` and
  `/barc_translator` with the interface, and the stack's `/move_group`,
  `/robot_state_publisher` and `/controller_manager` once the port is open.
- `ros2 action list` shows `/move_action`, `/sequence_move_group` and
  `/arm_controller/follow_joint_trajectory` once a port is open: served by
  Gazebo's controller with the simulator, by `arm_control` with USB or WiFi.
  Without `/sequence_move_group`, Pilz is missing (section 3).
- `./projects/barc/scripts/launch_barc.sh --status` lists what is up and the link
  state.

Gazebo runs as a server only; its window comes from the interface's Utilities
menu or `./projects/barc/scripts/gazebo_gui.sh`. `./projects/barc/scripts/stop.sh`
stops everything. Logs: `/tmp/arm_launch.log` (the nodes),
`/tmp/arm_link_manager.log` (the port's stack scripts), `/tmp/barc_gui.log` (the
interface); the watchdog writes on the launcher's terminal.

## 7. Optional: the micro-ROS agent and the arm's firmware (USB and WiFi ports)

Not needed for the simulator port. The USB and WiFi ports talk to the arm's
firmware through the micro-ROS agent, which `projects/barc/scripts/arm_stack.sh`
runs from `$MICROROS_WS` (`~/microros_ws`, set in
`projects/barc/config/paths.env`). It is built from source with
`micro_ros_setup`, on its Jazzy branch, in a workspace of its own outside the
repository. `install.sh --arm` does exactly this:

```bash
mkdir -p ~/microros_ws/src && cd ~/microros_ws
git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build
source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
```

- `create_agent_ws.sh` clones the agent's sources into `src/uros/` and runs
  rosdep over them itself. With section 3 installed it asks for nothing.
- `build_agent.sh` builds `micro_ros_msgs` and `micro_ros_agent`, and downloads
  eProsima's Micro XRCE-DDS Agent and `spdlog` while it builds: this step needs
  the network too. colcon reports "1 package had stderr output:
  micro_ros_agent"; that output is those two `git clone`s, not an error.
- The result is the file `arm_stack.sh` looks for,
  `~/microros_ws/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent`.
  Without it `arm_stack.sh up` exits 3, launches nothing, and `link_manager`
  quotes that when USB or WiFi fails to open.

Check it by hand, and stop it before opening a port (only one agent may hold the
UDP port or the serial device):

```bash
source ~/microros_ws/install/local_setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888   # Ctrl+C to stop
```

Two things outside the workspace:

- **The serial device belongs to the `dialout` group**, so USB needs the user in
  it: `sudo usermod -aG dialout $USER`, then log in again. `install.sh --arm`
  does it.
- **WiFi needs NetworkManager** (`nmcli`, present on Ubuntu desktop), which
  `link_manager` reads to learn which network this machine is on. Joining the
  arm's network is done in the system's own network settings: its name is
  `ARM_NETWORK` in `projects/barc/config/link.env` (`ArmNet`), and this machine
  has to hold `AGENT_ADDRESS` there (`192.168.4.2`, which the arm's access point
  hands to the first machine that joins). The agent listens on UDP port
  `AGENT_UDP_PORT` (`8888`).

The agent writes to `/tmp/arm_agent.log`, one header per start; that is where to
look to learn whether the arm opened a session.

### The arm's firmware: `arm_interfaces` in its micro-ROS library

The firmware speaks `arm_interfaces` (the contract, version 3; the messages are
listed in [../packages/arm_interfaces.md](../packages/arm_interfaces.md)), so its
micro-ROS library has to be built with that package inside. The central's
firmware (`projects/barc/firmware/central`, on `micro_ros_espidf_component`) does
it on every build, with no step by hand:

| Step | Done by | When |
|---|---|---|
| fetch micro-ROS at its pinned commits, with BARC's `colcon.meta` | `firmware/tools/fetch_micro_ros.sh` | every configure; nothing to do when the lock and the meta did not change |
| copy `arm_interfaces` into the build and remove what was built from an older copy, so `libmicroros.a` is rebuilt | `firmware/tools/sync_arm_interfaces.sh` | every configure, and the configure runs again whenever a file of `arm_interfaces` changes |
| fail when the library does not carry the package as it is in the repository | `firmware/tools/check_arm_interfaces.sh` | at the end of `central/build.sh`, and in the CI |
| check every constant the firmware's logic uses against the generated headers | `firmware/central/main/contract_check.c` | at compile time |

```bash
cd projects/barc/firmware          # from the repository's root
bash central/build.sh mock         # or hw, or all
```

Both firmware variants, their build and the other boards are in
[../firmware/overview.md](../firmware/overview.md) and
[../firmware/central.md](../firmware/central.md). Flashing and calibration are in
[../firmware/first_flash.md](../firmware/first_flash.md).

- **The first build needs the network** and several minutes: it fetches the
  micro-ROS sources and builds `libmicroros.a`. Later builds are incremental,
  and a change of `arm_interfaces` rebuilds only what depends on it.
- **A firmware built from another copy of the contract still connects**, because
  the agent matches topics by type name only, and then reads the new layout
  wrong. The firmware reports the contract version it was built with
  (`FirmwareInfo`), and BARC refuses to arm another one.
- **A trajectory chunk is larger than one XRCE-DDS frame**, so the reliable
  streams of the firmware's session have to hold a fragmented message. In
  `firmware/central/micro_ros/colcon.meta`, `RMW_UXRCE_STREAM_HISTORY_INPUT` and
  `RMW_UXRCE_STREAM_HISTORY_OUTPUT` are 16. The entity limits in the same file
  count the contract's topics on top of the firmware's own:
  `RMW_UXRCE_MAX_PUBLISHERS` and `RMW_UXRCE_MAX_SUBSCRIPTIONS` are both 10.

### Optional: a test firmware for the arm's controller board

To try USB and WiFi without the arm, the **`mock` variant** of the central's
firmware (`firmware/central`, built as above into `central/build_mock`) runs on
the controller board (an ESP32-P4) with no motors and no encoders. It opens the
micro-ROS session, honours `arm_interfaces` and plays each trajectory with its
own clock, so goals, jog, routines, pause and stop can be exercised end to end.
How it is tried with BARC is in
[../packages/barc_link_manager.md](../packages/barc_link_manager.md), under
"Trying USB and WiFi without the arm".

- Building it needs ESP-IDF at the version pinned in
  `projects/barc/firmware/toolchains.env` (`central/build.sh` loads it from
  `$IDF_PATH` or `~/esp/esp-idf`) and, the first time, the network.
- `central/flash.sh hw|mock [port]` loads a variant through the board's USB-serial
  bridge (default `/dev/ttyACM0`). Flash with the port closed and the agent down:
  only one process can hold the serial device, and the script refuses when
  another process holds it.
- When the board goes to WiFi it is the access point `ArmNet`; join it from the
  system's network settings (NetworkManager does not always rejoin by itself
  after the board restarts) before opening WiFi.
