> Spanish version: [../../es/barc/scripts.md](../../es/barc/scripts.md)
> Both files have the same structure; change them together.

# The scripts of BARC

`projects/barc/scripts/` holds the fifteen files that install, start, stop and
repair BARC on a machine. Each one carries a header that explains its own
reasoning. This page is the map between them: which calls which, which is run by
hand, which is a button in the interface, what the launcher decides, where each
log is, and how the real arm's stack is configured.

It is written for whoever maintains the start-up. To run BARC from a terminal
with no interface, start and stop it and give it orders, read
[terminal.md](terminal.md). To install it, read
[getting_started.md](getting_started.md) and, for the by-hand steps,
[dependencies.md](dependencies.md). How the nodes fit together is in
[architecture.md](architecture.md). The table of contents of the manual is
[../index.md](../index.md).

Every script resolves its paths from its own location (`${BASH_SOURCE[0]}` to
`SCRIPT_DIR` to `REPO_ROOT`), so the folder works from any checkout: no path to
the repository and no home directory is written in it. A few literals are
written all the same: `/opt/ros/jazzy`, and the logs in `/tmp`
(`arm_launch.log`, `arm_link_manager.log`, `barc_gui.log`, `arm_agent.log`,
`barc_headless.log`). They are covered below. The one file that needs a full
absolute path, the desktop entry, is generated and not stored: see
`install_launcher.sh`.

All the scripts run with `set -u`, loosened only around the `source` of ROS's
setup files. The three installation scripts, `install.sh`, `bootstrap.sh` and
`install_launcher.sh`, also run with `set -e` and say so in their header.

`bootstrap.sh` and `reset_p4.sh` are BARC's own copies of two tools the test
bench also carries. They are duplicated on purpose: either project can be checked
out alone and still work.

## The files

| File | Invoked | What it does |
|------|---------|--------------|
| `launch_barc.sh` | By hand, from the desktop entry, or from `barc_headless.sh` (`--none --port ...`). | Brings up `mode_manager`, then `system_watchdog` (in the background, its output on the terminal, with `link_manager` among its core nodes and `gamepad_driver` as its on-demand node), then `link_manager`, `tool_manager`, `routine_manager`, `input_router` and `motion_controller` (all on the wall clock), then the peripherals. With no peripheral option it starts the interface alone, without asking; `--gui`, `--pad`, `--both` and `--none` choose otherwise. Finally it waits on the watchdog. It connects to nothing: without `--port` the layer stays with no port, and with `--port sim[:world]`, `usb` or `wifi` it hands the port to `link_manager` as `initial_port`, and `link_manager` raises the stack. It skips whatever is already running, checks each node after starting it, takes the roll call again at the end and closes by naming everything that is not there and where each log is. `--status` reports and exits without starting anything. |
| `stop.sh` | By hand; from the interface's close dialog; desktop action "Stop BARC"; `launch_barc.sh` becomes it (`exec`) on Ctrl+C or when its terminal is closed. | The only script that brings the whole thing down. See [stop.sh](#stopsh). |
| `restart_app.sh` | From the interface's alarms dialog, button "Restart the layer"; by hand. | Restarts only the application nodes and the pad. See [Restarting](#restarting-the-layer-and-the-clock-nodes). |
| `restart_clock_nodes.sh` | By hand; from `link_manager` on every connection and every close. | Restarts only `motion_controller` and `tool_manager`, on the port's clock. See [Restarting](#restarting-the-layer-and-the-clock-nodes). |
| `gazebo_gui.sh` | From the interface, Utilities menu, "Gazebo window"; by hand. | Attaches Gazebo's own 3D window to the server that is already running, detached with `setsid` so it outlives whoever opened it. It does nothing if a window is already open (`Gazebo's window is already open`), and refuses, exit 1, if no server is running. Closing the window does not stop the simulation. Its log is `${TMPDIR:-/tmp}/gazebo_gui.log`. |
| `gamepad.sh` | From the interface, Utilities menu, "Pad"; from `barc_cmd.sh pad on\|off\|status`; by hand. | `start`, `stop` or `status` of the pad (`gamepad_driver` with its `joy_node`) while the rest runs. `start` says so when no pad is plugged in (no `/dev/input/js*`), writes the line to `arm_launch.log` and starts the driver anyway: `joy_node` takes the pad when it appears. `stop` first calls `/system_watchdog/expect_stop/gamepad_driver`, so switching it off raises no alarm, then brings down the driver and the `joy_node` of its own session, never another workspace's. A pad that dies on its own gets no notice: the watchdog raises a NOTICE that blocks nothing. Exit 0 done, 1 did not start or stop, 2 bad argument. |
| `barc_headless.sh` | By hand, from a terminal. | BARC with no interface and no pad: `sim [world]`, `usb [device]` or `wifi` is required (without it, the usage and exit 1). Runs `launch_barc.sh --none --port ...` detached, its output in `/tmp/barc_headless.log`, and waits for CONNECTED, printing each node started and each step of `/link_state`. Exit 0 connected, 1 not connected (the reason printed), 2 BARC was already up and nothing was started. See [terminal.md](terminal.md). |
| `barc_cmd.sh` | By hand, from a terminal. | Orders to a running BARC: `<action> [argument]` calls `/input_router/ui_action` and prints `accepted` or `refused` with the reason, then the `/ui/event_log` lines of the next moment. Its own commands are `status`, `gui [on\|off]`, `pad on\|off\|status` (`gamepad.sh`) and `help` (from the command catalogue; it works with BARC down). See [terminal.md](terminal.md). |
| `sim_stack.sh` | From `link_manager` when the simulator port opens or closes; from `stop.sh` (`down`); by hand. | The simulator port's stack on its own. See [The simulator's stack](#the-simulators-stack). |
| `arm_stack.sh` | From `link_manager` when the USB or WiFi port opens or closes, and to relaunch a piece of it that died; from `stop.sh` (`down`); by hand. | The real arm's stack. See [The real arm's stack](#the-real-arms-stack-and-linkenv). |
| `nodes_common.sh` | `source`d by the scripts above, never executed. | Every process pattern (`PATTERN_*`) and the functions everything else is built on. See [nodes_common.sh](#nodes_commonsh). |
| `install.sh` | Once, by hand, on a new machine; again whenever (it skips what is done). | The installation in one command. It reads `/etc/os-release` and installs natively where ROS 2 Jazzy has packages (`UBUNTU_CODENAME=noble`: Ubuntu 24.04, Mint 22, Pop!_OS, Zorin and the like), or in an Ubuntu 24.04 distrobox anywhere else. It checks every step of [dependencies.md](dependencies.md) first, prints the plan marking what needs `sudo`, asks once, then does only what is missing: the ROS apt source, the packages, rosdep, `colcon build --symlink-install`, `bootstrap.sh --quiet` and `install_launcher.sh`. `--check` only reports (exit 1 if something is missing), `--yes` does not ask, `--arm` adds the micro-ROS agent and the `dialout` group, `--test` runs `colcon test`, `--no-launcher` skips the icon. |
| `install_launcher.sh` | Once, by hand; from `install.sh`. | Writes `barc.desktop` into the desktop folder (`xdg-user-dir DESKTOP`, else `~/Desktop` or `~/Escritorio`) and the same entry into `~/.local/share/applications`, so it is also in the applications menu. With `--box NAME` every command goes through `distrobox enter NAME --`. A double click runs `launch_barc.sh` (the interface alone), and the right-click actions are **BARC** and **Stop BARC**. No entry opens a port: BARC comes up with no port and the port is chosen in the interface. It marks the entry trusted with `gio`, because GNOME refuses an untrusted launcher silently: the icon appears and double-clicking does nothing. |
| `bootstrap.sh` | Once, by hand; from `install.sh` (`--quiet`). | Creates the operator's data folder (`~/.local/share/barc`, see [Environment variables](#environment-variables)) and fills `routines/` from `projects/barc/config/examples/routines/` when the folder has none. Nothing existing is replaced. It is optional: the nodes create what they need the first time they write. It starts nothing, and reports whether the micro-ROS agent workspace exists. |
| `reset_p4.sh` | By hand; nothing in BARC calls it. | Firmware reset of last resort for the ESP32-P4: `usb` toggles DTR and RTS on the serial device, `wifi` sends a UDP packet to the board's candidate addresses, `both` tries both. It is for a board that is hung and cannot reconnect by itself. |

Call graph:

```
~/Desktop/barc.desktop        <- written by install_launcher.sh
   |  double click, or its right-click actions
   +--> launch_barc.sh   (double click and "BARC": no option, so the
   |                      interface alone, no port)
   +--> stop.sh          ("Stop BARC")

barc_headless.sh --> launch_barc.sh --none --port ...   (detached)
barc_cmd.sh      --> /input_router/ui_action            (every action)
barc_cmd.sh      --> gamepad.sh start|stop|status       (pad on|off|status)
gamepad.sh       --> /system_watchdog/expect_stop/gamepad_driver   (before stop)

launch_barc.sh  --> link_manager         (initial_port with --port)
launch_barc.sh  ==> stop.sh              (exec: Ctrl+C or closing its terminal)
link_manager    --> sim_stack.sh up|down (opening or closing the SIM port)
link_manager    --> arm_stack.sh up|down (opening or closing USB or WiFi;
                                          `up` again relaunches a dead piece)
link_manager    --> restart_clock_nodes.sh sim|real
stop.sh         --> arm_stack.sh down    (last, after every node)
stop.sh         --> sim_stack.sh down    (last, after every node)

launch_barc.sh, or barc_cmd.sh gui
   |  starts barc_gui, handing it the paths of four other scripts
   v
barc_gui
   +--> restart_app.sh    alarms dialog, "Restart the layer"
   +--> stop.sh           close dialog, "Close BARC"
   +--> gazebo_gui.sh     Utilities menu, "Gazebo window"
   +--> gamepad.sh        Utilities menu, "Pad" (start / stop)

nodes_common.sh  is sourced by launch_barc.sh, stop.sh, restart_app.sh,
                 restart_clock_nodes.sh, gazebo_gui.sh, gamepad.sh,
                 barc_headless.sh, barc_cmd.sh, sim_stack.sh and
                 arm_stack.sh, and executed by none of them.
```

## The launcher

### Options

| Option | Effect |
|--------|--------|
| `--gui` / `--pad` / `--both` / `--none` | Which peripherals. Without one of these, the interface alone. |
| `--port sim[:world]` / `usb` / `wifi` | Have `link_manager` open that port as soon as it is up: `initial_port`, and the text after the colon as `initial_option` (`--port sim:cube_stacking.sdf`). Without it, nothing is connected. `usb` opens the first serial device of a known chip, `wifi` the arm's network, which this machine has to be on already. A port this machine cannot offer is refused by `link_manager` with its reason, and the layer stays with no port. |
| `--no-routines` | Do not start `routine_manager`. |
| `--no-tool` | Do not start `tool_manager`. |
| `--status` | Only report what is running and the link, then exit. |
| `--help`, `-h` | Usage. |

`BARC_LANG=es|en` picks the language the interface opens in (default `es`); see
[Environment variables](#environment-variables).

`--none` is not a degraded mode. The whole system runs with no peripheral at all,
because `input_router` is a door and not a GUI backend: an installation that
takes orders over ssh or HTTP wants neither a screen nor a pad.
`barc_headless.sh` is that installation's entry point.

### What it starts, and in what order

1. `mode_manager`, which publishes the system state before anything reads it.
2. `system_watchdog`, in the background of the launcher's own terminal. It goes
   second because it is the only publisher of `/link_ok` and the one that answers
   `expect_restart`, and `link_manager` cannot restart the clock nodes without
   both. For its `startup_grace` (20 s by default) it publishes `/link_ok` and
   judges nobody, so the nodes launched after it can come up unjudged.
3. `link_manager` (with `initial_port` and `initial_option` when `--port` is
   given).
4. `tool_manager` (unless `--no-tool`). It is started with
   `fitted_tool:=ar4_gripper` only when `fitted_tool.yaml` does not exist in the
   data folder; otherwise it fits the tool it wrote down.
5. `routine_manager` (unless `--no-routines`).
6. `input_router`, then `motion_controller`.
7. The peripherals: `gamepad_driver` for `--pad` or `--both`; `barc_translator`
   and `barc_gui` for the interface.

Every node but the watchdog starts with `setsid`, in a session of its own, the
way `link_manager` starts the stack and `gazebo_gui.sh` the window, and
`restart_app.sh` restarts the layer. That keeps them out of reach of the SIGINT
the terminal sends to its whole process group: `rclpy` and `ros2 launch` install
their own handler, so that SIGINT would take the nodes down all at once and in no
order (and not Gazebo or `move_group` at all). With `setsid` it reaches only the
launcher and the watchdog, and the close is `stop.sh`'s, in its order, checked at
the end.

Nothing starts on the simulated clock. The launcher brings every node up on the
wall clock, because with `use_sim_time` and no `/clock` the timers never fire.
`motion_controller` and `tool_manager` are moved onto the simulator's clock by
`link_manager`, through `restart_clock_nodes.sh sim`, once the port is open and
`/clock` exists.

### The watchdog's lists

The watchdog gets three lists. Its core nodes are `mode_manager`, `link_manager`,
`motion_controller` and `input_router`. Its optional nodes are what this launch
asks for (`routine_manager`, `tool_manager`, and `barc_gui` with
`barc_translator` when the interface is wanted) plus whatever was already
running. The pad is in neither: it is always passed as on demand
(`on_demand_nodes`), because it is switched on and off while the rest runs.
`gamepad.sh stop` announces the stop and nothing is raised, and a pad that dies
on its own is a NOTICE.

A requested optional node that fails to start raises no alarm for it: the
watchdog only misses a core node that never beat, and says something about an
optional one only if it beat and then went quiet. The closing roll call still
names it. If the watchdog is already up, the launcher cannot change its list, so
it says so and tells you to run `stop.sh` first.

### The launcher never kills anything

`launch_barc.sh` checks every node before starting it and leaves whatever is
already up exactly as it is, saying so (`already up, left alone: ...`). It has no
`pkill` in it. Bringing something down is `stop.sh`'s job and only `stop.sh`'s,
also when the launcher itself is closed with Ctrl+C: it does not kill anything
then either, it becomes `stop.sh`.

The reason is that a launcher that starts blind gives two interfaces talking to
the same arm, or two `motion_controller` commanding it at once. The second one
does not fail, it fights the first, so the symptom looks nothing like the cause.
Forcing a restart to go through `stop.sh` means there is no way to relaunch on top
of something that was still alive without noticing.

Before starting anything the launcher counts instances and warns, once, naming
only what is duplicated:

```
   WARNING: more than one instance of: motion_controller(2)
   There should be one of each. Bring it all down and launch again:
      .../projects/barc/scripts/stop.sh
```

`--status` prints the full roll call instead, one line per node, and marks the
duplicated ones inside it:

```
   [!!] motion_controller  -- 2 instances, there should be one
```

The same rule holds inside `restart_app.sh` and `restart_clock_nodes.sh`: if a
node survives both `-TERM` and `-KILL`, they print `survived the stop; not
starting another on top` and leave it.

### The launcher's terminal is the program's console

The launcher stays waiting on `system_watchdog` at the end of the launch, with
its output on the terminal. Ctrl+C there (SIGINT), closing its window (SIGHUP) or
a SIGTERM to the launcher closes the whole program: every node, Gazebo and
`move_group`. The traps are armed before the first node starts, so a Ctrl+C
half-way through start-up leaves everything down too. The launcher prints
`== closing the whole program (stop.sh)` and turns into `stop.sh` with `exec`,
whose output and exit code follow on the same terminal.

It is `exec` and not a call because `stop.sh` first kills any launcher still
running: a launcher waiting on its own `stop.sh` would be killed by it, leaving
the stop orphaned. After the `exec` the process is `bash .../stop.sh` and there is
no launcher left to match. The `exec`'d `stop.sh` ignores SIGINT and SIGHUP, so a
second, impatient Ctrl+C or the late SIGHUP of a window being closed cannot cut
the close half-way. When the TERM comes from a `stop.sh` that is already running
(by hand, the interface's close dialog, the desktop action "Stop BARC") the
launcher just exits, rather than start a second close on top.

From the desktop entry the launcher runs inside `bash -c "launch_barc.sh ...;
read -p 'Press Enter to close...'"`, so the window stays open while the program
runs. Closing that window closes the program, exactly like Ctrl+C. After a
Ctrl+C the window stays open on `Press Enter to close...` with the output of the
close above it. Started with `nohup` or in the background there is no console to
close: `stop.sh` is the way down, as always.

### The closing roll call

Starting something in the background says nothing about whether it survived: a
missing dependency or a mistyped parameter kills the process in the first second
and the `&` is none the wiser. So each node is checked again once it has been
started, and at the very end the whole roll call is taken afresh. Whatever was
not visible at its own margin gets a second look once the margins of everything
launched after it have gone by, because a slow node is not a dead one. Whatever
was visible gets looked at again too, because it was seen at its own margin and
nothing checked on it since. The closing count has three headings, because the
cures differ:

| Heading | What happened | Where the reason is written |
|---------|---------------|-----------------------------|
| `DID NOT START` | This launch started it and never saw it at all. | `/tmp/arm_launch.log`; `/tmp/barc_gui.log` for the interface. |
| `STARTED AND DIED` | This launch started it, saw it, and it died while the rest was coming up. | `/tmp/arm_launch.log`; `/tmp/barc_gui.log` for the interface. |
| `FELL ON THE WAY` | It was already up when the launch began, so it was neither touched nor relaunched, and it is gone by the end. | Not here: whatever started it earlier has it. This log was emptied at the start of this launch; the way back is `stop.sh` and a clean run. |

With any of the three lists non-empty the last line says `Up is what the count
says, NOT everything` instead of `All up`. When `--port` was given and
`link_manager` left the layer with no port, the count adds that
`link_manager` did NOT open that port.

### What the launcher sets for the interface

The interface opens on the machine's own screen, never on your terminal. Before
starting anything the launcher sets `DISPLAY` to `:0` if it is unset, exports
`QT_QPA_PLATFORM=xcb`, and replaces `XAUTHORITY` with the newest
`$XDG_RUNTIME_DIR/.mutter-Xwaylandauth.*` when there is one: GNOME's cookie,
whose suffix changes with every graphical login, which is why it is discovered
and not written down. So `--gui` needs a graphical session logged in on that
machine, and `ssh -X` is not a way to get one: the forwarded `DISPLAY` survives
while its credentials are replaced (see [dependencies.md](dependencies.md),
section 6).

The launcher refuses to start without the built workspace: with no
`projects/barc/ros2_ws/install/setup.bash` it says so and prints the `colcon
build` line.

### Gazebo starts without its window

`sim_stack.sh up` passes `gz_args:="-s -r -v1"` and `world:=<the world>`, which
overrides the launch file's own default (that one brings the window). The 3D view
is already inside `barc_gui`, and with the window maximised there is nowhere to
put Gazebo's own. The launcher has no window option. By hand,
`sim_stack.sh up --window` passes no `gz_args` at all and lets the launch file's
default win, and `gazebo_gui.sh` opens the window later.

## stop.sh

`stop.sh` is the only script that brings the whole thing down. In order:

1. The scripts that start nodes on their own. They are the helpers `link_manager`
   runs in their own session (`restart_clock_nodes.sh`, `sim_stack.sh up`, and an
   `arm_stack.sh up` half-way), which outlive `link_manager`, and a
   `launch_barc.sh` or `restart_app.sh` still half-way. Left alone they would
   relaunch nodes or keep raising the stack after the stop. The launchers are
   matched as the script's own process and never the desktop entry's `bash -c`
   wrapper, so its terminal still waits for Enter. A launcher that has turned into
   `stop.sh` does not match, so the stop never kills itself.
2. The peripherals: the watchdog, the interface, the translator and the pad.
3. The application layer: `input_router`, `motion_controller`, `routine_manager`,
   `tool_manager`, `link_manager` and `mode_manager`.
4. The processes of external tools. A tool that runs its own process records its
   process group in `${TMPDIR:-/tmp}/barc_tool_groups_<uid>`; `stop.sh` sends each
   group SIGINT, waits 3 s and sends SIGKILL, and deletes the file.
5. The ports' stacks, through `arm_stack.sh down` and `sim_stack.sh down`.

Each pass is `-TERM` first, then `-KILL`. After them it runs `ros2 daemon stop`
and then checks: the nodes, the helpers, Gazebo, `move_group` and the micro-ROS
agent. It exits non-zero and names what survived, or prints `BARC stopped`. It also
deletes the pad's state file, so the next start begins from the defaults.

### stop.sh reaches outside this repository

The nodes of this workspace are caught by their install path, `/lib/<package>/`,
which cannot match a workspace whose packages are called something else. Two
checkouts of this repository are another matter: both install to
`.../install/barc_routine_manager/lib/barc_routine_manager/`, the pattern has
nothing in it that names one tree rather than the other, and `stop.sh` in one
brings down the other's nodes as well.

Other processes have no protection at all. `stop.sh` also kills, by bare name
(`joy_node` itself, the rest through `sim_stack.sh down` and `arm_stack.sh down`,
which print them the same way):

| Pattern | Where it comes from |
|---------|---------------------|
| `robot_state_publisher` | Package `robot_state_publisher`, started by `barc_gazebo/launch/gazebo.launch.py`. |
| `parameter_bridge`, `ros_gz_bridge` | Package `ros_gz_bridge`, same launch file. |
| `rviz2` | Package `rviz2`. Two launch files can open one: `sim_moveit.launch.py` on `rviz:=true` and `gazebo.launch.py` on `gz_rviz:=true`. `sim_stack.sh` always passes `rviz:=false`, so this pattern is for an RViz opened by hand. |
| `joy_node` | Package `joy`, started by `gamepad_driver.launch.py`. |
| `micro_ros_agent` | The micro-ROS agent, started by `arm_stack.sh up`. |
| `gz sim`, `gz-sim-server`, `gz-sim-gui`, `moveit_ros_move_group/move_group`, `sim_moveit.launch.py` | Gazebo and MoveIt. |

None of these carries any mark of the workspace it belongs to in its command line,
so there is no reliable way to tell BARC's `robot_state_publisher` from another
one's. If the test bench or another ROS workspace is running on the same machine,
stopping BARC takes their `robot_state_publisher` and `rviz2` with it, and the
first thing seen over there is an RViz with no TF.

Rather than hide that, `stop.sh` prints every foreign process it finds, with its
PID, immediately before killing it:

```
  foreign TERM -> PID 4711: /opt/ros/jazzy/lib/rviz2/rviz2 ...
```

The second pass, the `-KILL` one, lists whatever did not obey the `-TERM`. If a
node goes missing in another workspace, that listing is the only evidence that
this script took it.

## Restarting the layer and the clock nodes

**`restart_app.sh`** restarts only the application layer's own nodes:
`mode_manager`, `input_router`, `motion_controller`, and `routine_manager` and
`tool_manager` if they were up, and the pad with its `joy_node` if it was on. The
port's stack, `link_manager`, the interface and the watchdog stay up, because a
remedy that kills whoever asked for it leaves the operator staring at a dead
screen. It calls `/system_watchdog/expect_restart` first, so the cure does not
raise its own alarm. It puts back exactly what was up, never more:

- `motion_controller` and `tool_manager` come back on the clock of the open port
  as `/link_state` gives it: simulated for SIM in CONNECTED or LINK_LOST, wall
  otherwise, and wall too if `link_manager` does not answer. The clock is never
  asked of `motion_controller`, which may be the hung node.
- `tool_manager` comes back with the tool it had on, read from `/tool_state`. If
  it cannot be read, `tool_manager` fits the one it wrote down in
  `fitted_tool.yaml`.

It refuses, touching nothing and saying why (exit 2, also written to
`arm_launch.log`), while the port is CONNECTING or DISCONNECTING or
`restart_clock_nodes.sh` is running: `link_manager` is restarting those same two
nodes then. Exit 1 means a node did not start after the restart; the arm does not
move because of any of it.

**`restart_clock_nodes.sh`** restarts only the two nodes that live on the
executor's clock, `motion_controller` and `tool_manager`: `sim` with
`use_sim_time:=true`, `real` with the wall clock. `link_manager` runs it on every
connection and every close: `sim` when the simulator port opens or Gazebo is
relaunched, `real` when it closes and when USB or WiFi opens or closes.

- `sim` first waits for a `/clock` message (up to 3 tries of 10 s) and exits 3
  without touching anything if none arrives, because with simulated time and no
  `/clock` their timers never fire.
- It calls `/system_watchdog/expect_restart` first, and brings `tool_manager` back
  only if it was up, with the tool it had on (read from `/tool_state`; if it
  cannot be read, the one `tool_manager` wrote down in `fitted_tool.yaml`).
- The caller can say what it already knows and skip those CLI round trips:
  `--warned` (the watchdog was told), `--clock-heard` (a `/clock` message was
  heard), `--tool=NAME` (the tool; empty for none). `link_manager` passes all
  three.
- After `-TERM` it waits for both to go (3 s at most, then `-KILL` and 2 s more),
  and then up to 20 s for both to come back.
- Exit 0 up, 1 one did not come up, 2 bad argument, 3 no `/clock`.

`mode_manager`, `input_router` and `routine_manager` are never touched: a
connection must not lose the virtual e-stop or which peripheral holds the arm.

## The simulator's stack

`sim_stack.sh` is the simulator port's stack on its own:

```
sim_stack.sh up [--window] [world]
sim_stack.sh down
sim_stack.sh status
```

- `up` starts `sim_moveit.launch.py` detached with `setsid`, headless unless
  `--window`, with `rviz:=false`, and the world `arm_world.sdf` unless one is
  named. The world is a file name looked up in `barc_gazebo/worlds` and in the
  `worlds/` folder of the data folder, or a path. `up` then waits up to 120 s for
  `move_action` and `arm_controller/follow_joint_trajectory` to have a server.
  `move_action` alone is not enough: `move_group` does not depend on Gazebo, so it
  comes up even when Gazebo died on a broken world. Exit 0 up, 1 not up in time
  (the end of the log is printed), 2 no such world. If the simulator is already up
  it says `already up, left alone` and touches nothing.
- `down` is `-TERM` then `-KILL` on Gazebo, MoveIt, `robot_state_publisher`, the
  bridge and RViz, printing each PID first. It exits 1 if anything survives.
- `status` reports and starts nothing.

Its output goes to `arm_launch.log`, appended.

## The real arm's stack, and `link.env`

`arm_stack.sh` is `sim_stack.sh`'s counterpart for USB and WiFi:

```
arm_stack.sh up usb <device>
arm_stack.sh up wifi
arm_stack.sh down
arm_stack.sh status
```

Where the simulator puts Gazebo, the real arm puts the micro-ROS agent, the
bridge between the arm's firmware (XRCE-DDS over a serial line or over UDP) and
ROS 2. Beside it run `robot_state_publisher` with the plain URDF, `move_group`
and `arm_control`, all on the wall clock, from `link_manager`'s
`real_stack.launch.py`. `arm_control` is the controller of this stack: it serves
`/arm_controller/follow_joint_trajectory`, the role of the controller inside
Gazebo, and feeds each trajectory to the firmware, which plays it (see
[../packages/barc_arm_control.md](../packages/barc_arm_control.md)).

- **`up` does not wait for the arm.** It is done when the agent is still alive 2 s
  after starting, `robot_state_publisher` runs and `move_action` and the
  trajectory action have a server (up to 60 s). The arm's session, and
  `/joint_states`, are `link_manager`'s to wait for. Run again, it starts only the
  pieces that are missing, which is how `link_manager` relaunches the one that
  died.
- **Exit codes of `up`**: 0 up, 1 not up, 2 no such device, 3 agent not built,
  4 chip not in `link.env`, 5 taken (the device open elsewhere, the UDP port
  bound by another process, an agent on the other transport, or the simulator's
  stack up).
- **Its pieces carry a mark.** `robot_state_publisher` and `move_group` are
  started with `barc_stack:=real` on their command line, because otherwise they
  look exactly like the simulator's. `PATTERN_REAL_RSP` and `PATTERN_REAL_MOVEIT`
  in `nodes_common.sh` match it, and `down` takes only those. `arm_control` needs
  none: it is a node of this repository that only this stack runs, found by its
  install path (`PATTERN_ARM_CONTROL`). The agent has no such mark: `PATTERN_AGENT`
  is its bare name, and `down` lists it with its PID first, like `stop.sh` does.
- **The agent comes from outside the repository**, from the workspace that
  `MICROROS_WS` names in `projects/barc/config/paths.env` (`~/microros_ws` by
  default). Not built there: exit 3, launching nothing. Building it is section 7
  of [dependencies.md](dependencies.md).
- **Its log is `/tmp/arm_agent.log`**, appended, one header per `up` with the time
  and the transport. The launcher does not truncate it.
- `down` is `-TERM` and, if anything is left, `-KILL`, on the agent and the three
  pieces, printing each PID first. `status` reports each piece and whether
  `/joint_states` has a publisher.

`arm_stack.sh` by hand is for looking at the stack, not for connecting: the port
is `link_manager`'s, and a stack raised by hand is only adopted by a
`link_manager` that starts after it. `arm_stack.sh up` refuses to start beside the
simulator's stack (exit 5). `sim_stack.sh up` does not look for the agent, so do
not raise it by hand while the real arm's stack is up: run `arm_stack.sh down`
first.

### `link.env`

`projects/barc/config/link.env` holds what the agent needs that is a fact of the
hardware and the firmware, not of this program, written once so the script and the
nodes cannot disagree. `arm_stack.sh` sources it, and the nodes parse the same
file through `barc_utils.link_env`, which is why it is plain `KEY=value` with no
shell expansion at all.

| Key | What | Used by |
|-----|------|---------|
| `SERIAL_CHIPS` | One line per USB-serial chip: `VID:PID`, a name, the baud rate its firmware speaks, and extra `stty` flags (`-` for none). | `arm_stack.sh up usb` looks the device's chip up by the ids `udevadm` reports and starts the agent at that rate, after `stty raw -echo` plus the flags. `link_manager` lists the devices with their chip, and a device of an unknown chip in grey. |
| `AGENT_UDP_PORT` | The UDP port the agent listens on (`8888`). | `arm_stack.sh up wifi`. |
| `ARM_NETWORK` | The network the arm opens as its access point (`ArmNet`). | `link_manager`: WiFi can be opened only on it (parameter `arm_network`). |
| `AGENT_ADDRESS` | The address the firmware sends its session to (`192.168.4.2`). | `link_manager`: this machine has to hold it on the arm's network. |

The two chips it lists are the CH343 (the ESP32-P4 board, `1a86:55d3`, 921600
baud, `-hupcl`) and the CP210x (the ESP32-S3 boards, `10c4:ea60`, 921600 baud, no
extra flags).

No device path is written in it: the device is named by whoever opens the port, by
its `/dev/serial/by-id` link, which survives replugging where `/dev/ttyACM0` can
come back as `ttyACM1`. The CH343 line carries `-hupcl` for a reason: on that
board DTR and RTS drive the chip's reset and boot pins, and a hang-up every time
the agent stops would restart the firmware under the arm. `AGENT_UDP_PORT` and
`AGENT_ADDRESS` are also in the firmware's own build configuration: changing one
end means changing the other.

Nothing here joins a network. Which WiFi this machine is on is the operating
system's business, set in its own network settings. `link_manager` only reads it
from NetworkManager and says whether it is the arm's.

## When something does not come up: the logs

Everything the launcher and the port's scripts start is started in the background
with its output redirected to a file, one per kind of writer, so each error sends
you to the file that holds its reason.

| File | Who writes to it | Look here for |
|------|------------------|---------------|
| `/tmp/arm_launch.log` | Every node: the ones the launcher starts, and the ones the scripts start (Gazebo and `move_group` from `sim_stack.sh`; `robot_state_publisher`, `move_group` and `arm_control` from `arm_stack.sh`; the two clock nodes from `restart_clock_nodes.sh`; the layer from `restart_app.sh`; the pad from `gamepad.sh`). | Why a node died. |
| `/tmp/arm_link_manager.log` | The scripts `link_manager` runs (`sim_stack.sh up` and `down`, `arm_stack.sh up` and `down`, `restart_clock_nodes.sh sim` and `real`, the `move_group` relaunch), each run under a header with its local time and its command line. | Why a port did not open or close. `link_manager`'s `detail` quotes the script's last useful line and names this file. |
| `/tmp/arm_agent.log` | The micro-ROS agent `arm_stack.sh` starts, each `up` under a header with its local time and transport. Only appended, never truncated. | Whether the arm opened a session, and why the agent did not stay up. |
| `/tmp/barc_headless.log` | The launcher itself when `barc_headless.sh` runs it detached: its roll call and the watchdog's lines, which would otherwise be on its terminal. Emptied by every `barc_headless.sh`. | Why a headless start did not reach CONNECTED. |
| `/tmp/barc_gui.log` | The interface, alone. | Why the interface did not come up or what it complained about. |
| `${TMPDIR:-/tmp}/gazebo_gui.log` | `gazebo_gui.sh`. | Gazebo's window. |

The paths are set once, in `nodes_common.sh` (`LOG_NODES`, `LOG_LINK`, `LOG_GUI`,
`LOG_AGENT`, `LOG_HEADLESS`), and `barc_link_manager/barc_link_manager/processes.py` carries a copy
of the paths of the first, second and third. The watchdog is the exception: it
writes on the launcher's own terminal. The launcher's last lines say where each
log is.

Two things are worth knowing before you need them:

- **The launcher's own logs are emptied at every launch** (`LOG_NODES` and
  `LOG_LINK` always, `LOG_GUI` if it exists, before the first node is started). A
  launch that went wrong is erased by the launch run to see what went wrong, so
  copy the logs first. `sim_stack.sh up` on its own only appends to
  `arm_launch.log`.
- `restart_app.sh` and `restart_clock_nodes.sh` append to the same
  `arm_launch.log`, so a restarted layer leaves its reasons underneath the
  original launch.

## nodes_common.sh

`nodes_common.sh` holds the process functions `is_up`, `count_up`, `is_sim_up`,
`kill_node`, `start_node`, `wait_down` and `stop_pad`, and the patterns they match
on. It also holds `read_link` (port, phase and detail from `/link_state`, for
`launch_barc.sh`, `restart_app.sh` and `barc_headless.sh`), `read_tool` (the tool
on `/tool_state`, for the two restart scripts), the peripherals' command lines
(`PAD_COMMAND`, `gui_command`, `display_env`, one copy for every script that
starts them) and the paths of the logs.

One rule holds it up: **a node of this repository is recognised by its install
path, `/lib/<package>/`, and never by its name.** In ROS the name of one node
turns up inside the command line of another: the watchdog is started with
`-p optional_nodes:=[routine_manager,tool_manager,barc_gui]`, so a search for
`routine_manager` finds the watchdog. Both mistakes that follow are silent:
killing by name takes down the very node that was there to see whether the layer
came back, and asking by name answers "already running" for something that is not
there. Gazebo and MoveIt come out of no package of this repository, so they carry
patterns of their own, with the server and the window kept apart.

`is_sim_up` asks for the server (`PATTERN_GZ_SERVER`): plain `gz sim` also matches
an open Gazebo window, which would keep the simulator "up" with its server dead,
and `link_manager`, which watches the stack with a copy of the same pattern, would
take the dead source of `/clock` for a paused simulator. Plain `gz sim`
(`PATTERN_GAZEBO`) is what `sim_stack.sh down` and `stop.sh` bring down and list,
because there the window has to go too.

Every pattern lives there and nowhere else. The ones that could end up written on
a command line carry a bracket (`restart_clock_node[s]\.sh`), so the line that
names them does not match itself. The header of the file has the reasoning behind
each pattern. Never swap a path pattern for a bare name.

## The interface's buttons are these scripts

The launcher passes them to `barc_gui` as parameters (`gui_command` in
`nodes_common.sh`). The interface runs a command it was given. It does not know
how to stop or restart anything on its own, and if a parameter is empty the
corresponding control is not offered:

| Parameter | Script | Where it is in the interface |
|-----------|--------|------------------------------|
| `restart_command` | `restart_app.sh` | Alarms dialog, "Restart the layer". |
| `stop_command` | `stop.sh` | Closing the window: its dialog, "Close BARC". |
| `gazebo_gui_command` | `gazebo_gui.sh` | Utilities menu, "Gazebo window". |
| `gamepad_command` | `gamepad.sh` | Utilities menu, "Pad": checkable, and its mark follows `gamepad_driver`'s heartbeat, not the click. |
| `log_folder`, `version`, `repo_url` | none: read by `gui_command` | File menu and About: the folder of the logs, the branch and commit of this tree, and the repository's address. |
| `language` | none: `BARC_LANG` | The language the interface opens in. |

Closing the window closes BARC: the whole system comes down, after one question
with Cancel as the default. The interface alone is closed from a terminal, with
the system left up, by `barc_cmd.sh gui off`.

This is why an interface launched by hand without those parameters closes its own
window and nothing more: guessing how to bring down a system is worse than not
offering it.

## Environment variables

BARC honours these variables. Each is read straight out of the environment its
process inherited, and nothing loads them from a file, so they have to be exported
in the shell that runs the launcher, or in `~/.profile`.
`projects/barc/config/paths.env` documents the first five with the same
distinction and ships with every one of those lines commented out.

| Variable | Read by | Bites on the launcher's own path? |
|----------|---------|------------------------------------|
| `BARC_LANG` | `gui_command` in `nodes_common.sh`, as `${BARC_LANG:-es}` | Yes. |
| `BARC_DATA_DIR` | `barc_utils.paths.data_root()`, so everything that resolves the data folder, and the launcher's check for `fitted_tool.yaml` | Yes. |
| `BARC_CONTROLLER_PROFILES` | `barc_gamepad_driver/barc_gamepad_driver/profiles.py` | Yes: `gamepad_driver.launch.py` defaults `profiles_file` to empty, so the node falls through to the environment. |
| `BARC_ROUTINES_DIR` | `routine_manager_node.py` | No. |
| `BARC_TOOL_LIBRARY` | `tool_manager_node.py` | No. |
| `BARC_OS_RELEASE` | `install.sh`, in place of `/etc/os-release` | Not part of the launcher: it lets `install.sh --check` be tried against another machine's release file. |

The last two of the first five are read only when their node is started bare, with
`ros2 run <pkg> <pkg>` and no parameter. The launcher does not do that: it goes
through `routine_manager.launch.py` and `tool_manager.launch.py`, and both hand the
path down as a node parameter, which the node checks before the environment.

The data folder is `~/.local/share/barc` (`$XDG_DATA_HOME/barc` if the session sets
it). It holds `routines/`, `tools.yaml`, `controller_profiles.yaml`, `worlds/` and
`fitted_tool.yaml`.

Only `arm_stack.sh` and `bootstrap.sh` source anything from `config/`:
`paths.env` (for `MICROROS_WS`) and, for `arm_stack.sh`, `link.env`. In the
ordinary case there is nothing to configure.

`DISPLAY`, `XAUTHORITY`, `XDG_RUNTIME_DIR` and `QT_QPA_PLATFORM` are set by
`display_env` for the interface (see above), and `TMPDIR` moves the Gazebo
window's log and the tool groups file.

## Facts that belong to this folder

- **`/opt/ros/jazzy` is written literally** in the ten scripts that source ROS:
  `launch_barc.sh`, `stop.sh`, `restart_app.sh`, `restart_clock_nodes.sh`,
  `sim_stack.sh`, `arm_stack.sh`, `gazebo_gui.sh`, `gamepad.sh`,
  `barc_headless.sh` and `barc_cmd.sh`. A ROS installed anywhere else means
  editing those ten. `nodes_common.sh` (only sourced), `install_launcher.sh`
  (it only writes the `.desktop`), `bootstrap.sh` and `reset_p4.sh` do not source
  ROS and do not care.
- **The launcher refuses to start without the built workspace**, as described above.
- **`install_launcher.sh` is optional.** Run it if you want the desktop entry;
  everything here works without it.
- The install recipe lives in [dependencies.md](dependencies.md), and it is not
  repeated here: an order written in two places drifts apart, and a pointer
  cannot.

## Recipes

Run them from `projects/barc/scripts/`, or with the full path. It makes no
difference: the scripts find themselves.

```bash
# The interface alone, as the desktop icon does; the pad from its Utilities menu
./launch_barc.sh

# Everything, interface and pad
./launch_barc.sh --both

# No interface, from a terminal, connected to the simulator (terminal.md)
./barc_headless.sh sim
./barc_cmd.sh help
./barc_cmd.sh help run_routine --es
./barc_cmd.sh help pinza

# The pad on and off, on a running system
./barc_cmd.sh pad on
./barc_cmd.sh pad off

# No peripherals: to command it over ssh, or from another node
./launch_barc.sh --none

# Lighter still: no routine library, no tool
./launch_barc.sh --none --no-routines --no-tool

# Interface, and open the simulator port right away
./launch_barc.sh --gui --port sim

# The same with another world
./launch_barc.sh --gui --port sim:cube_stacking.sdf

# Interface, and open the real arm over USB (the first device of a known chip)
# or over WiFi (this machine must already be on the arm's network)
./launch_barc.sh --gui --port usb
./launch_barc.sh --gui --port wifi

# What is up right now. Starts nothing, safe at any moment
./launch_barc.sh --status

# Gazebo's own window, on the server that is already running
./gazebo_gui.sh

# Restart the application layer only
./restart_app.sh

# Restart only motion_controller and tool_manager, in simulated or wall time
./restart_clock_nodes.sh sim
./restart_clock_nodes.sh real

# Bring everything down
./stop.sh

# The simulator alone: up (optionally another world), what is up, down
./sim_stack.sh up
./sim_stack.sh up --window cube_stacking.sdf
./sim_stack.sh status
./sim_stack.sh down

# The real arm's stack alone: the agent on a serial device or on UDP, what is
# up (and whether the arm publishes /joint_states), down
./arm_stack.sh up usb /dev/serial/by-id/usb-1a86_USB_Single_Serial_<serial>-if00
./arm_stack.sh up wifi
./arm_stack.sh status
./arm_stack.sh down
```
