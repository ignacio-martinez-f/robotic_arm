# BARC — external dependencies and installation

Everything BARC needs outside its three folders (`projects/barc`,
`projects/barc/scripts`, `projects/barc/config`), in the order it has to be done. Third-party
code is not vendored: every item below is a distribution package or an
external workspace, and no file in the repo has to be edited afterwards.
Checked from a clean sparse clone: the 17 packages build from scratch in about
two minutes, `colcon test` passes, and the simulator port connects in about
25 s.

This is the only cold-start recipe in the repo; the other documents link here
rather than repeat it.

## 0. The short way: `install.sh`

Sections 1 to 7 are also one command, run from the clone:

```bash
./projects/barc/scripts/install.sh            # check, print the plan, ask once, do it
./projects/barc/scripts/install.sh --check    # only check and report
./projects/barc/scripts/install.sh --arm      # also section 7: micro-ROS agent, dialout
./projects/barc/scripts/install.sh --test     # also colcon test
```

It checks every step below first, prints what is missing (marking the steps
that need `sudo`), asks once, and then does exactly those steps, in this
order, with these commands. Run again, it finds everything done and only
rebuilds (about 10 s). A copied tree's `build/` and a `--merge-install`
layout (section 4) are detected and rebuilt from scratch. It ends with the
data folder (section 5) and the desktop icon (section 6).

**Which machines.** What decides it is whether ROS 2 Jazzy exists as binary
packages, and packages.ros.org builds Jazzy for one base only: Ubuntu 24.04
"noble", amd64 or arm64. Every distribution built on it says so in
`/etc/os-release` (`UBUNTU_CODENAME=noble`) and installs natively: Ubuntu
24.04 and its flavours, Linux Mint 22, Pop!_OS 24.04, Zorin OS 18,
elementary OS 8, KDE neon. The script reads that field, not the
distribution's name.

On any other distribution (Debian, Fedora, Arch, openSUSE, another Ubuntu
release) there is no Jazzy to install. There the script offers a
**distrobox** instead: it installs `distrobox` and `podman` with the
distribution's own package manager, creates an Ubuntu 24.04 box called
`barc`, runs itself inside it (where it finds noble and does the native
installation), and puts the icon on the host's desktop with every command
going into the box. The box shares the home, the display, the GPU (`--nvidia`
when the host has `nvidia-smi`), `/dev` and the network; the pad's Bluetooth
pairing and the arm's WiFi are done on the host, as usual, and the `dialout`
group is the host's. Cost: about 4-5 GB of disk on top. This routine is written
to the same steps but, unlike the native one, has not been run end to end on
a non-noble machine yet.

The sections below are what the script does, step by step, for doing it by
hand or understanding a failure.

## 1. System

Ubuntu 24.04 (Noble), x86_64, with a desktop session: the GUI and Gazebo's
window need a display.

```bash
sudo apt update
sudo apt install -y software-properties-common curl git
sudo add-apt-repository -y universe
```

## 2. ROS 2 Jazzy

```bash
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $UBUNTU_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-dev-tools
```

The `ros2-apt-source` package writes the key and the source
(`/etc/apt/sources.list.d/ros2.sources`); it is the official ROS 2 Jazzy
"Ubuntu (deb packages)" way, so if it changes, follow that page up to this
point and nothing below changes. On a machine that already has
`ros2.sources`, skip the first three commands: a second source for
`packages.ros.org` with another key (a hand-written `ros2.list`) makes every
`apt update` fail with `Conflicting values set for option Signed-By`. Install
ROS in `/opt/ros/jazzy`: the scripts source `/opt/ros/jazzy/setup.bash`
literally.

**`ros-dev-tools` is not optional here**, although the official page marks it
so. It is the only package in this guide that brings a C++ compiler and `git`
(`ros-dev-tools -> ros-build-essential -> build-essential, cmake, git`); a
desktop usually gets `g++` by accident, as a Recommends of an unrelated
library, and loses it on any machine that installs without recommends.
Without it the build stops at the first package, `barc_description`, with
`No CMAKE_CXX_COMPILER could be found` — which reads like a broken repository
and is not. rosdep cannot warn about it: no `package.xml` declares a compiler.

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
| ros-jazzy-desktop | rclpy, rclcpp, launch, tf2, the message packages, RViz (barc_gui embeds it), `joy` |
| ros-jazzy-moveit | move_group, the OMPL and Pilz planners, kinematics, moveit_configs_utils |
| ros-jazzy-ros2-control, ros2-controllers | controller_manager, joint_trajectory_controller, joint_state_broadcaster |
| ros-jazzy-ros-gz, gz-ros2-control | Gazebo Harmonic, ros_gz_sim, ros_gz_bridge (`/clock`), the gz_ros2_control plugin |
| ros-jazzy-joy | the pendant read by gamepad_driver |
| ros-jazzy-xacro, joint-state-publisher-gui | barc_description (its test re-flattens the xacro) and its model viewer |
| qtbase5-dev | barc_gui (C++, Qt 5) |
| python3-numpy, python3-yaml | motion_controller; routine_manager, tool_manager, gamepad_driver |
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
Gazebo on top leaves a `gz` whose identity depends on the order the setup
files were sourced. Version in use: Gazebo Sim 8.15.0.

**Pilz comes with `ros-jazzy-moveit`**, through `moveit-planners`. It is what
straight moves, arcs and routines are made of: a single goal with `lin` or `circ`
names the Pilz pipeline, and every routine goes to its `/sequence_move_group`
action. Nothing in `barc_moveit_config` declares the pipeline — it comes from
MoveIt's own defaults when the plugin is installed — so a trimmed install of
only the MoveIt pieces `barc_gazebo` names leaves joint moves working and
straight moves and routines failing (`/sequence_move_group is not available`).
Install the metapackage.

**`joy`, never `joy_linux`.** Both publish `sensor_msgs/Joy` and gamepad
tutorials often install the second; `joy_linux` does not reconnect over
Bluetooth, so the pad dies silently the first time it sleeps.
`gamepad_driver.launch.py` starts `joy`.

## 4. Workspace

Any parent directory works: BARC's data folder is created next to the clone.

```bash
mkdir -p ~/arm && cd ~/arm
git clone --sparse git@github.com:ignacio-martinez-f/robotic_arm.git robotic_arm
cd robotic_arm
git sparse-checkout set projects/barc

cd projects/barc/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y --skip-keys warehouse_ros_mongo
colcon build --symlink-install
colcon test && colcon test-result --verbose
```

- The repository is private: the clone needs a key the account knows. The
  root `README.md` has the two routines that do not go through GitHub (a clone
  over ssh from a machine that has the tree, and a bundle).
- `--skip-keys warehouse_ros_mongo`: `barc_moveit_config`, generated by the
  MoveIt Setup Assistant, declares it for its generated `warehouse_db.launch.py`,
  and Jazzy has no rosdep rule for it. No BARC launch opens the warehouse. With
  the key skipped, `rosdep check` answers "All system dependencies have been
  satisfied".
- The `source` is not optional in a fresh shell: without it every package fails
  with `Could not find a package configuration file provided by "ament_cmake"`.
- **Not `--merge-install`.** `barc_utils.paths` derives the repo and the data folder
  by counting up from `barc`'s installed `share/` in the default isolated
  layout; a merged install puts it one level shallower, and the derived paths
  come out one directory off without anything raising. Build isolated, or set
  `BARC_DATA_DIR` (section 5).
- The Python packages may print `UserWarning: Unbuilt egg for pytest-repeat`
  while building; it is harmless.
- A tree copied by hand (`scp -r`, a USB stick) rather than cloned carries
  `build/`, `install/` and `log/` with absolute paths of the machine it came
  from: delete the three in `projects/barc/ros2_ws` before building. A clone
  never has them.

## 5. Data folder

Routines, the tool library, the pendant profiles and the extra worlds are the
operator's data, outside git, in the data folder of the desktop:

```
~/.local/share/barc/               ($XDG_DATA_HOME/barc when it is set)
    routines/                        taught routines, one YAML each  (routine_manager)
    tools.yaml                     the tool library              (tool_manager)
    controller_profiles.yaml       the pendant's bindings        (gamepad_driver)
    NEW_PAD.md                     guide: profiles and a new pad (gamepad_driver)
    worlds/                        extra Gazebo worlds           (link_manager)
```

```bash
cd ~/arm/robotic_arm
./projects/barc/scripts/bootstrap.sh
```

It creates the folder and reports whether the micro-ROS agent workspace
exists (section 7). A folder made for the first time also gets the examples
of `projects/barc/config/examples/` (one routine, `ejemplo_rutinas`, that plays
in the simulator); they are copied only into a `routines/` that does not exist
yet, so nothing of the operator's is ever overwritten. A machine that ran a
version before 0.3.3 kept this data beside the repo, in
`robotic_arm_external/barc/`: the first run copies it from there and leaves
the old folder as it was.

It is optional: the nodes fill the folder on first use — `tools.yaml`,
`controller_profiles.yaml` (and `NEW_PAD.md` beside it) and `worlds/` when their node starts,
`routines/<name>.yaml` when a point is taught. An empty routine catalogue on a
machine that has routines means the nodes are looking somewhere else:
`routine_manager` logs the folder it scanned at startup. To keep the data
elsewhere, set `BARC_DATA_DIR` to that folder in the shell that runs the
launcher (see `projects/barc/config/paths.env`).

## 6. Launcher

```bash
cd ~/arm/robotic_arm
./projects/barc/scripts/install_launcher.sh              # optional: desktop icon
./projects/barc/scripts/launch_barc.sh --port sim
```

The layer comes up on wall time with no port. `link_manager` then opens the
simulator port (Gazebo and MoveIt, through `sim_stack.sh`), and CONNECTED
arrives about 25 s after the start. That terminal is the program's console:
the launcher waits there, and Ctrl+C in it, or closing it, closes the whole
program through `stop.sh`. Without `--port` nothing is connected: choose a port
in the link panel and press Open. With no peripheral option, as here or from
the desktop entry, the launcher starts the interface alone; the pad is
switched on from its Utilities menu. Over ssh, with no screen,
`./projects/barc/scripts/barc_headless.sh sim` starts the whole system without GUI or
pad and waits for CONNECTED (`projects/barc/scripts/TERMINAL.md`).

The interface wants a graphical session logged in on that machine and working
OpenGL. The launcher sets `DISPLAY` to `:0` if it is unset and takes
`XAUTHORITY` from the newest `$XDG_RUNTIME_DIR/.mutter-Xwaylandauth.*`, so
`ssh -X` is not a way to run it. The 3D view is OGRE inside `barc_gui` and
needs a GL context; a `llvmpipe` renderer (`glxinfo -B`) draws, but slowly.

Checks, from a second terminal after
`source /opt/ros/jazzy/setup.bash; source projects/barc/ros2_ws/install/setup.bash`:

- `ros2 node list` shows the seven application nodes (`/mode_manager`,
  `/system_watchdog`, `/link_manager`, `/tool_manager`, `/routine_manager`,
  `/input_router`, `/motion_controller`), plus `/barc_gui`, `/barc_gui_view`
  and `/barc_translator` with the interface, and the stack's `/move_group`,
  `/robot_state_publisher` and `/controller_manager` once the port is open.
- `ros2 action list` shows `/move_action`, `/sequence_move_group` and
  `/arm_controller/follow_joint_trajectory` once a port is open: served by
  Gazebo's controller with the simulator, by `arm_control` with USB or WiFi.
  Without `/sequence_move_group`, Pilz is missing (section 3).
- `./projects/barc/scripts/launch_barc.sh --status` lists what is up and the link state.

Gazebo runs as a server only; its window comes from the interface's Utilities
menu, `./projects/barc/scripts/gazebo_gui.sh` or `sim_stack.sh up --window`.
`./projects/barc/scripts/stop.sh` stops everything (10-15 s). Logs: `/tmp/arm_launch.log`
(the nodes), `/tmp/arm_link_manager.log` (the port's stack scripts),
`/tmp/barc_gui.log` (the GUI); the watchdog writes on the launcher's terminal.

## 7. Optional: the micro-ROS agent and the arm's firmware (USB and WiFi ports)

Not needed for the simulator port. The USB and WiFi ports talk to the arm's
firmware through the micro-ROS agent, which `projects/barc/scripts/arm_stack.sh` runs
from `$MICROROS_WS` (default `~/microros_ws`, set in `projects/barc/config/paths.env`).
It is built from source with `micro_ros_setup`, on its Jazzy branch, in a
workspace of its own outside the repo:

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

- Checked step by step in an empty workspace on an 8-core machine: about a
  minute and a half in all, 70 s of it `build_agent.sh`. Every step exits 0.
- `create_agent_ws.sh` clones the agent's sources into `src/uros/`
  (`micro-ROS-Agent` and `micro_ros_msgs` on their `jazzy` branches, and
  `drive_base`) and runs rosdep over them itself. With section 3 installed,
  both rosdep calls answer "All required rosdeps installed successfully" and
  ask for nothing.
- `build_agent.sh` builds `micro_ros_msgs` and `micro_ros_agent`, and the
  second downloads eProsima's Micro XRCE-DDS Agent (v2.4.3) and `spdlog`
  while it builds: this step needs the network too. colcon reports "1 package
  had stderr output: micro_ros_agent"; that output is those two `git clone`s,
  not an error.
- The result is the file `arm_stack.sh` looks for,
  `~/microros_ws/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent`.
  Without it `arm_stack.sh up` exits 3, launches nothing, and `link_manager`
  quotes that when USB or WiFi fails to open.

Check it by hand, and stop it before opening a port (only one agent may hold
the UDP port or the serial device):

```bash
source ~/microros_ws/install/local_setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888   # "running... | port: 8888"; Ctrl+C
```

Two things outside the workspace:

- **The serial device belongs to the `dialout` group**, so USB needs the user
  in it: `sudo usermod -aG dialout $USER`, then log in again.
- **WiFi needs NetworkManager** (`nmcli`, present on Ubuntu desktop), which
  `link_manager` reads to learn which network this machine is on. Joining the
  arm's network is done in the system's own network settings: its name is
  `ARM_NETWORK` in `projects/barc/config/link.env` (`ArmNet`), and this machine has to
  hold `AGENT_ADDRESS` there (`192.168.4.2`, which the arm's access point
  hands to the first machine that joins).

The agent writes to `/tmp/arm_agent.log`, one header per start; that is
where to look to learn whether the arm opened a session.

### The arm's firmware: `arm_interfaces` in its micro-ROS library

The firmware speaks `arm_interfaces` — the trajectory chunks, the status, the
stop of a trajectory, the emergency stop — so its micro-ROS library has to be built with that package inside.
With micro-ROS for ESP-IDF (`micro_ros_espidf_component`, which the
controller board's firmware builds on), a package placed in the component's
`extra_packages/` folder is built into `libmicroros.a` with the rest:

```bash
cd <firmware>/<path of the component>/micro_ros_espidf_component
rm -rf extra_packages/arm_interfaces
cp -r ~/arm/robotic_arm/projects/barc/ros2_ws/src/arm_interfaces extra_packages/
make -f libmicroros.mk clean
cd <firmware> && idf.py build
```

- Checked on the USB build of the test firmware below (ESP-IDF v5.3.5,
  ESP32-P4, micro-ROS on its Jazzy branches): every step exits 0, and the
  build takes about three minutes on an 8-core machine. It needs the
  network: `clean` also removes the micro-ROS sources, and the build clones
  them again. colcon builds 75 packages in the component, `arm_interfaces`
  among them in about 20 s, with nothing on its stderr but rosidl's
  deprecation warning. The headers land in the component's
  `include/arm_interfaces/arm_interfaces/msg/` (`trajectory_chunk.h`,
  `exec_status.h`, `exec_command.h`, `estop.h`), and `libmicroros.a`
  carries the four type supports
  (`rosidl_typesupport_c__get_message_type_support_handle__arm_interfaces__msg__TrajectoryChunk`
  and its three siblings).
- **The clean is not optional.** The component copies `extra_packages/` into
  its micro-ROS workspace only when it creates that workspace, and ESP-IDF
  does not clean a make-based component, so a changed copy is otherwise
  built from the old one. Do it after every change of `arm_interfaces`, in
  every build of the firmware (one per transport, if it has several): a
  firmware with an older copy still connects, because the agent matches
  topics by type name only, and reads the new layout wrong.
- **A chunk is about 1.5 KB**, more than one XRCE-DDS frame, so the reliable
  streams of the firmware's session have to hold a fragmented message. In
  the component's `colcon.meta`, `RMW_UXRCE_STREAM_HISTORY_INPUT` and
  `RMW_UXRCE_STREAM_HISTORY_OUTPUT` at 16: with the 512-byte frames a chunk
  is four of them, and the agent sends up to 16 before it waits for an
  acknowledgement. The entity limits in the same file
  (`RMW_UXRCE_MAX_PUBLISHERS`, `RMW_UXRCE_MAX_SUBSCRIPTIONS`) have to count
  the four topics of the contract on top of the firmware's own.

### Optional: a test firmware for the arm's controller board

To try USB and WiFi without the arm, a firmware for its controller board (an
ESP32-P4) with no motors and no encoders speaks the controller's side of
both ports: it opens the micro-ROS session, publishes `/joint_states` and
`/estop_button`, honours `arm_interfaces` and plays each trajectory with its
own clock, reporting the sample it plays as its joint states, so goals, jog,
routines, pause and stop can be exercised end to end; test scenarios on
`~/test_knob` drop a chunk, run the ring dry, press the physical stop or
silence the status. It is not part of this repository, and nothing in BARC
needs it: it is an ESP-IDF project of its own, kept in its own folder,
`barc_link_mock/`, with one build per transport (`usb` at 921600 baud, the
rate `link.env` gives the CH343; `wifi`) and a `flash.sh usb|wifi` that
writes the prebuilt images with esptool. What it speaks, and what it lets
you exercise, is in `link_manager`'s README (*Trying USB and WiFi without
the arm*); what `arm_control` measured with it, in `arm_control`'s README.

- Building it needs ESP-IDF v5.3 (`. ~/esp/esp-idf/export.sh`), a few
  minutes per variant; each variant carries its own copy of the micro-ROS
  component, with `arm_interfaces` in its `extra_packages/` as above.
  Flashing needs only the images in its `bins/`.
- Flash with the port closed and the agent down: only one process can hold
  the serial device.
- After flashing the `wifi` build the board is the access point `ArmNet`;
  join it from the system's network settings (NetworkManager does not always
  rejoin by itself after the board restarts) before opening WiFi.
