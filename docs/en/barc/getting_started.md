> Spanish version: [../../es/barc/getting_started.md](../../es/barc/getting_started.md)
> Both files have the same structure; change them together.

# Getting started

## What BARC is

BARC is the program that drives a 6-degree-of-freedom robotic arm, and its
digital twin. An application layer (modes, motion, routines, tools, operator
input, supervision and the port) sits on top, and underneath it one of three
ports reaches the arm: the simulator (Gazebo Harmonic for the physics, MoveIt 2
for the planning), USB or WiFi. The port is chosen at run time, from the
interface's port selector or through the door, and the same application layer
serves all three. The system is 21 ROS 2 packages on ROS 2 Jazzy, plus the
firmware of the arm's two boards. How the layers talk is in
[architecture.md](architecture.md); each package has a page in
[../packages/](../packages/barc_utils.md); the whole manual is listed in
[../index.md](../index.md).

## Install

On Ubuntu 24.04, or a distribution built on it, from a fresh clone:

```bash
./projects/barc/scripts/install.sh
```

It checks the machine, prints what is missing (marking the steps that need
`sudo`), asks once, installs ROS 2 Jazzy and the rest, builds the workspace
with `colcon build --symlink-install`, creates the data folder and puts a
desktop icon on the desktop. The first build takes a few minutes; run again, it
finds everything done and only rebuilds. Its options:

| Option | Effect |
|---|---|
| `--check` | Only check and report; changes nothing. Exits 1 if something is missing. |
| `--yes`, `-y` | Do not ask; the plan is still printed. |
| `--arm` | Also build the micro-ROS agent and add you to the `dialout` group, for the USB and WiFi ports. |
| `--test` | Also run `colcon test` after building. |
| `--no-launcher` | No desktop icon. |
| `--help`, `-h` | Print the usage. |

On a distribution that is not built on Ubuntu 24.04 the script offers a
distrobox instead. Which machines work, what each step does and how to do it by
hand when the script stops are in [dependencies.md](dependencies.md).

## First run: the simulator

```bash
./projects/barc/scripts/launch_barc.sh --port sim
```

![BARC's window with the simulator connected and the arm at HOME](../../media/barc_status_en.png)

Or double-click the BARC icon, which starts the interface alone, and choose the
simulator in the port selector. The launcher brings up the application layer
with no port, then asks `link_manager` to open the simulator: Gazebo, MoveIt and
the arm's controller come up, and the link reaches CONNECTED. The interface
opens in Spanish unless `BARC_LANG=en` is set in the shell (it can also be
changed from its menu). The launcher's terminal is the program's console:
Ctrl+C in it, or closing it, closes everything. From another terminal,
`./projects/barc/scripts/stop.sh` stops it all and
`./projects/barc/scripts/launch_barc.sh --status` says what is up.

The launcher never kills anything: it leaves running whatever is already up and
says so ([scripts.md](scripts.md)). The pad is switched on and off while the
rest runs, from the interface's Utilities menu or with `barc_cmd.sh pad on` and
`barc_cmd.sh pad off` ([terminal.md](terminal.md)). Gazebo runs as a server
only; its window opens from the same menu.

With no screen, over ssh:

```bash
./projects/barc/scripts/barc_headless.sh sim
```

starts the system with no interface and no pad, and waits for CONNECTED.
[terminal.md](terminal.md) lists every command that can then be given.

To teach and replay a routine see [routines_guide.md](routines_guide.md); to
fit a tool, [tools.md](tools.md).

## First run: the real arm

The USB and WiFi ports need the micro-ROS agent and the arm's firmware.

1. Install with `./projects/barc/scripts/install.sh --arm`. It builds the agent
   in `~/microros_ws` and adds you to the `dialout` group; log out and in again
   before using USB ([dependencies.md](dependencies.md), section 7).
2. Flash the arm's two boards and calibrate the arm:
   [../firmware/first_flash.md](../firmware/first_flash.md). The boards are
   described in [../firmware/overview.md](../firmware/overview.md). The
   firmware speaks contract version 3 of `arm_interfaces`
   ([../packages/arm_interfaces.md](../packages/arm_interfaces.md)); BARC
   refuses to arm a firmware built with another one.
3. Start BARC with the port:

```bash
./projects/barc/scripts/launch_barc.sh --port usb    # the first serial device of a known chip
./projects/barc/scripts/launch_barc.sh --port wifi   # the arm's network, which this machine has to be on
```

For USB, the chips BARC knows and their baud rate are in
`projects/barc/config/link.env`. For WiFi, this machine has to be on the
network named by `ARM_NETWORK` in that file (`ArmNet`, the arm's access point)
and hold `AGENT_ADDRESS` (`192.168.4.2`) there; nothing searches for the arm.
A port this machine cannot offer is refused by `link_manager` with its reason,
and the layer stays with no port. Only one process can hold the serial device
or the UDP port, so a flashing tool and BARC are never open on the same device
at the same time. The real arm's stack and its logs are in [scripts.md](scripts.md);
arming and what the interface asks of the operator are in
[architecture.md](architecture.md).

## Where the operator's data lives

Taught routines, the tool library, the pad's profiles and the extra worlds are
the operator's data, not code, so they live outside the repository, in
`~/.local/share/barc/` (`$XDG_DATA_HOME/barc` when the session sets it;
`BARC_DATA_DIR` overrides both):

| In the data folder | Kept by |
|---|---|
| `routines/` (one YAML per routine) | `routine_manager` |
| `tools/` (one YAML sheet per tool) and `fitted_tool.yaml` (the tool fitted at the last stop) | `tool_manager` |
| `controller_profiles.yaml`, `NEW_PAD.md` and `NEW_PAD.es.md` | `gamepad_driver` |
| `worlds/` and `models/` | `link_manager` |

`install.sh` runs `projects/barc/scripts/bootstrap.sh`, which creates the folder.
A folder made for the first time also gets the example routines of
`projects/barc/config/examples/routines/`: `ejemplo_rutinas.yaml`,
`stack_cubes.yaml` and `unstack_cubes.yaml`. They are copied only into a
`routines/` folder that does not exist yet, so nothing of the operator's is ever
overwritten. Running `bootstrap.sh` is optional: every node creates what it
needs the first time it writes. All of them find the folder through
`barc_utils.paths.data_path()`, which honours `BARC_DATA_DIR`
([../packages/barc_utils.md](../packages/barc_utils.md)).
`projects/barc/config/paths.env` is where a machine writes that variable and
`BARC_LANG` down; it has to be sourced in the shell that runs the launcher. On a
machine that never ran BARC the launcher fits the `ar4_gripper` tool on the
first start; afterwards the tool fitted at the last stop is fitted again.

The correction of the arm's base along X, Y and Z is zero in the repository: an
installation keeps its measured values in this folder, outside it.

## What it costs to run

The cost is mostly timestamping, not work. A node that subscribes to the
simulator's `/clock` wakes at its rate, and two rates set the bill:

| Set in | Value | What it feeds |
|---|---|---|
| `barc_gazebo/worlds/arm_world.sdf`, `max_step_size` | 4 ms | `/clock`, which every node on simulated time subscribes to |
| `barc_gazebo/config/controllers.yaml`, `update_rate` | 200 Hz | the `controller_manager` loop, and with it `/joint_states` |

Raising either multiplies the load of every node on simulated time. Hence the
rule of this workspace: a node that does not deal with the simulator directly
does not use its clock. `barc_motion_controller` and `barc_tool_manager` are the
only application nodes that run on simulated time, and only while the simulator
port is open; the launcher starts them on the wall clock and `link_manager`
restarts them on the port's clock when it opens or closes the port
(`restart_clock_nodes.sh`). Gazebo always starts without its window, because the
3D view is already inside the interface. The real arm needs no simulator, so
USB and WiFi run on the wall clock only. A graphical session with working
OpenGL is needed for the interface; with a software renderer it draws slowly.
The number of cores a given machine spends depends on the machine; measure it
with `top` with the simulator connected.
