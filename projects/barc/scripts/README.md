# projects/barc/scripts

The thirteen files that install, start, stop and repair BARC on a machine. Each one
carries a header explaining its own reasoning; this file is the map between
them — which calls which, which is run by hand, which is a button in the
interface, and in what order they get touched.

**To run BARC from a terminal, with no interface** — start it, stop it, and
every order it takes, with an example of each — read
[TERMINAL.md](TERMINAL.md).

Beside those thirteen live BARC's own copies of two tools the test bench also
carries: `bootstrap.sh` (the out-of-git tree) and `reset_p4.sh` (the firmware
reset for the USB and WiFi ports). They are duplicated on purpose: either
project can be checked out alone and still work.

Every script resolves its paths from its own location (`${BASH_SOURCE[0]}` →
`SCRIPT_DIR` → `REPO_ROOT`), so the folder works from any checkout: there is no
path to the repo, and no hard-coded home directory, anywhere in it. A few
literals are written down all the same — `/opt/ros/jazzy`, the logs in `/tmp`
(`arm_launch.log`, `arm_link_manager.log`, `barc_gui.log`, `arm_agent.log`) —
and they are dealt with below. The one file that does need a full absolute
path, the desktop entry, is generated rather than stored: see the last row.

All of them run with `set -u`, loosened only around the `source` of ROS's
setup files. The three installation scripts, `install.sh`, `bootstrap.sh`
and `install_launcher.sh`, also run with `set -e` and say so in their header.

## The thirteen files

| File | Invoked | What it does |
|------|---------|--------------|
| `launch_barc.sh` | by hand, from the desktop entry, or from `barc_headless.sh` (`--none --port ...`) | Brings up `mode_manager`, then `system_watchdog` (in the background, output on the terminal, with `link_manager` among its core nodes and `gamepad_driver` as its on-demand node), then `link_manager`, `tool_manager`, `routine_manager`, `input_router`, `motion_controller` (all on the wall clock), then the peripherals: with no peripheral option **the interface alone, without asking**; `--gui`, `--pad`, `--both` and `--none` choose otherwise. Finally it **waits on the watchdog**. Its terminal is the program's console: Ctrl+C there, or closing that window, brings the **whole program** down, in order, by turning the launcher into `stop.sh` (`exec`) — during start-up too (see the end of *Recipes*). It connects to nothing: without `--port` the layer stays in NO_PORT; with `--port sim[:world]`, `usb` or `wifi` it hands the port to `link_manager` as `initial_port`, and `link_manager` raises the stack. Skips whatever is already running, checks each node after starting it, takes the roll call again at the end, and closes by naming everything that is not there and where each of the three logs is. `--status` reports and exits without starting anything. |
| `stop.sh` | by hand; from the interface's close dialog ("The whole system"); desktop action "Stop BARC"; `launch_barc.sh` becomes it (`exec`) on Ctrl+C or when its terminal is closed | The only script that brings the whole thing down: first the scripts that start nodes on their own — the helpers `link_manager` runs in their own session (`restart_clock_nodes.sh`, `sim_stack.sh up`, and an `arm_stack.sh up` half-way), which outlive `link_manager`, and a `launch_barc.sh` or `restart_app.sh` still half-way — which would otherwise relaunch nodes or keep raising the stack after the stop (the launchers are matched as the script's own process, never the desktop entry's `bash -c` wrapper, so its terminal still waits for Enter; a launcher that has turned into `stop.sh` does not match, so the stop never kills itself); then peripherals, application layer (`link_manager` included), and last the ports' stacks through `arm_stack.sh down` and `sim_stack.sh down`. `-TERM` first, then `-KILL`, then `ros2 daemon stop`, then it **checks** — `link_manager`, the stack helpers and the micro-ROS agent too — and exits non-zero if anything survived. |
| `restart_app.sh` | from the interface's alarms dialog, button "Restart the layer"; by hand | Restarts only the five application nodes (`mode_manager`, `tool_manager`, `routine_manager`, `input_router`, `motion_controller`), and the pad with its `joy_node` if it was on (it comes back on). Calls `/system_watchdog/expect_restart` first, so the cure does not raise its own alarm. Puts back exactly what was up, never more: `motion_controller` and `tool_manager` on the clock of the open port as `/link_state` gives it (simulated for SIM in CONNECTED or LINK_LOST, wall otherwise, wall too if `link_manager` does not answer), never asked of `motion_controller`, which may be the hung node; `tool_manager` with the tool it had on, read from `/tool_state` (if it cannot be read, the one `tool_manager` wrote down in `fitted_tool.yaml`). Refuses, touching nothing and saying why (exit 2, also written to `arm_launch.log`), while the port is CONNECTING or DISCONNECTING or `restart_clock_nodes.sh` is running: `link_manager` is restarting those same two nodes then. The arm does not move because of it. |
| `restart_clock_nodes.sh` | by hand; from `link_manager` on every connection and every close: `sim` when the simulator port opens or Gazebo is relaunched, `real` when it closes and when USB or WiFi opens or closes | Restarts only the two nodes that live on the executor's clock, `motion_controller` and `tool_manager`: `sim` with `use_sim_time:=true`, `real` with the wall clock. `sim` first waits for a `/clock` message (up to 3 x 10 s) and exits 3 without touching anything if none arrives (with simulated time and no `/clock` their timers never fire). Calls `/system_watchdog/expect_restart` first, brings `tool_manager` back only if it was up and with the tool it had on (read from `/tool_state`; if it cannot be read, the one `tool_manager` wrote down in `fitted_tool.yaml`). The caller can say what it already knows and skip those CLI round trips: `--warned` (the watchdog was told), `--clock-heard` (a `/clock` message was heard), `--tool=NAME` (the tool; empty for none) — `link_manager` passes all three. After `-TERM` it polls every 0.2 s until both are gone (3 s at most, then `-KILL` and 2 s more). Exit 0 up, 1 one did not come up, 2 bad argument, 3 no `/clock`. `mode_manager`, `input_router` and `routine_manager` are never touched: a connection must not lose the virtual e-stop or which peripheral holds the arm. |
| `gazebo_gui.sh` | from the interface, Utilities menu → "Gazebo window"; by hand | Attaches Gazebo's own 3D window to the server that is already running, detached with `setsid` so it outlives whoever opened it. Does nothing if a window is already open, and refuses if no server is running. Closing the window does not stop the simulation. |
| `gamepad.sh` | from the interface, Utilities menu → "Pad"; from `barc_cmd.sh pad on\|off\|status`; by hand | `start`, `stop` or `status` of the pad (`gamepad_driver` with its `joy_node`) while the rest runs. `start` says so when no pad is plugged in (no `/dev/input/js*`) and writes the line to `arm_launch.log`, and starts the driver anyway: `joy_node` takes the pad when it appears. `stop` first calls `/system_watchdog/expect_stop/gamepad_driver`, so switching it off raises no alarm, then brings down the driver and the `joy_node` of **its own session** (`stop_pad`), never another workspace's. A pad that dies on its own gets no notice: a `NOTICE` that blocks nothing, which `stop` also clears. Exit 0 done, 1 did not start or stop, 2 bad argument. |
| `barc_headless.sh` | by hand, from a terminal | BARC with no interface and no pad: `sim [world]`, `usb [device]` or `wifi` is **required** (without it, the usage and exit 1). Runs `launch_barc.sh --none --port ...` detached (its output in `/tmp/barc_headless.log`) and waits for CONNECTED, printing each node started and each step of `/link_state`. Exit 0 connected, 1 not connected (the reason printed), 2 BARC was already up and nothing was started. See [TERMINAL.md](TERMINAL.md). |
| `barc_cmd.sh` | by hand, from a terminal | Orders to a running BARC: `<action> [argument]` calls `/input_router/ui_action` and prints `accepted` or `refused` with the reason, then the `/ui/event_log` lines of the next moment; `status` (mode, port and phase, routine in progress, peripherals); `gui` (the interface on the running system, with the launcher's parameters); `pad on\|off\|status` (`gamepad.sh`); `help [topic\|command\|word] [--es\|--en]` (all of it, one topic, one command with its example, or a search by word, in English or Spanish, from the command catalogue `barc_input_router/config/commands.yaml`; works with BARC down). See [TERMINAL.md](TERMINAL.md). |
| `sim_stack.sh` | from `link_manager` when the simulator port opens or closes; from `stop.sh` (`down`); by hand | The simulator port's stack on its own: `up [--window] [world]` starts `sim_moveit.launch.py` detached with `setsid` (headless unless `--window`; world `arm_world.sdf` unless named, looked up in `barc_gazebo/worlds` and `~/.local/share/barc/worlds`) and waits up to 120 s for `move_action` and `arm_controller/follow_joint_trajectory` to have a server (`move_action` alone comes up even when Gazebo died on a broken world) — exit 0 up, 1 timed out, 2 no such world; says `already up` and touches nothing if it is already up. `down` is `-TERM` then `-KILL` on Gazebo, MoveIt, `robot_state_publisher`, the bridge and RViz, printing each PID first. `status` reports and starts nothing. |
| `arm_stack.sh` | from `link_manager` when the USB or WiFi port opens or closes, and to relaunch a piece of it that died; from `stop.sh` (`down`); by hand | The real arm's stack, for the USB and WiFi ports: `up usb <device>` or `up wifi` starts, detached with `setsid`, the micro-ROS agent (serial at the baud rate and `stty` flags `projects/barc/config/link.env` gives the device's chip, looked up by its USB `VID:PID`; or UDP on the port from the same file), and `link_manager`'s `real_stack.launch.py`: `robot_state_publisher` with the plain URDF and `move_group`, both marked `barc_stack:=real`, and `arm_control`, the server of `/arm_controller/follow_joint_trajectory`, all three on the wall clock. Starts only the pieces that are missing, and waits up to 60 s for `move_action` and the trajectory action to have a server; it does not wait for the arm's session. Exit 0 up, 1 not up, 2 no such device, 3 agent not built, 4 chip not in `link.env`, 5 taken (device open elsewhere, UDP port bound, an agent on the other transport, the simulator's stack up). `down` is `-TERM` then `-KILL` on the agent and the three pieces, printing each PID first. `status` reports each piece and whether `/joint_states` has a publisher. |
| `nodes_common.sh` | `source`d by the scripts above — never executed | Every process pattern (`PATTERN_*`) and the functions everything else is built on: `is_up`, `count_up`, `is_sim_up`, `kill_node`, `start_node`, `wait_down`, `stop_pad`. Also `read_link` (port, phase and detail from `/link_state`, for `launch_barc.sh`, `restart_app.sh` and `barc_headless.sh`), `read_tool` (the tool on `/tool_state`, for the two restart scripts), the peripherals' command lines (`PAD_COMMAND`, `gui_command`, `display_env`, one copy for every script that starts them) and the paths of the logs (`LOG_NODES`, `LOG_LINK`, `LOG_GUI`, `LOG_AGENT`, `LOG_HEADLESS`). |
| `install.sh` | once, by hand, on a new machine; again whenever (it skips what is done) | The installation in one command: reads `/etc/os-release` and installs natively where ROS 2 Jazzy has packages (`UBUNTU_CODENAME=noble`: Ubuntu 24.04, Mint 22, Pop!_OS, Zorin...), or in an Ubuntu 24.04 distrobox anywhere else. Checks every step of `projects/barc/dependencies.md` first, prints the plan marking what needs `sudo`, asks once, then does only what is missing: the ROS apt source, the packages, rosdep, `colcon build --symlink-install` (cleaning a copied tree's `build/` or a merged install), `bootstrap.sh --quiet`, `install_launcher.sh`. `--check` only reports (exit 1 if something is missing), `--yes` does not ask, `--arm` adds the micro-ROS agent and the `dialout` group, `--test` runs `colcon test`, `--no-launcher` skips the icon. |
| `install_launcher.sh` | once, by hand; from `install.sh` | Writes `barc.desktop` into the desktop folder (`xdg-user-dir DESKTOP`, else `~/Desktop` or `~/Escritorio`) and the same entry into `~/.local/share/applications`, so it is also in the applications menu; with `--box NAME` every command goes through `distrobox enter NAME --`: a double click runs `launch_barc.sh` (the interface alone), and the right-click actions are **BARC** and **Stop BARC**. No entry opens a port: BARC comes up in NO PORT and the port is chosen in the interface. Marks it trusted with `gio`, because GNOME refuses an untrusted launcher silently: the icon appears and double-clicking does nothing. |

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
   +--> stop.sh           close dialog, "The whole system"
   +--> gazebo_gui.sh     Utilities menu, "Gazebo window"
   +--> gamepad.sh        Utilities menu, "Pad" (start / stop)

nodes_common.sh  is sourced by launch_barc.sh, stop.sh, restart_app.sh,
                 restart_clock_nodes.sh, gazebo_gui.sh, gamepad.sh,
                 barc_headless.sh, barc_cmd.sh, sim_stack.sh and
                 arm_stack.sh, and executed by none of them.
```

## The launcher never kills anything

`launch_barc.sh` checks every node before starting it and leaves whatever is
already up exactly as it is, saying so (`already up, left alone: …`). It has no
`pkill` in it at all. Bringing something down is `stop.sh`'s job and only
`stop.sh`'s job — also when the launcher itself is closed with Ctrl+C: it does
not kill anything then either, it becomes `stop.sh` (see the end of *Recipes*).

That is not timidity, it is the point. A launcher that starts blind gives you two
interfaces talking to the same arm, or two `motion_controller` commanding it at
once — and the second one does not fail, it fights the first, so the symptom
looks nothing like the cause. Forcing a restart to go through `stop.sh` means
there is no way to relaunch on top of something that was still alive without
noticing.

The launcher does not stay silent about it either, and it says it in two
different places. Before starting anything it counts instances and warns, once,
naming only what is duplicated:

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

## When something does not come up: the logs

Everything the launcher and the port's scripts start is started in the
background with its output redirected to a file, one per kind of writer, so
each error sends you to the file that holds its reason.

| File | Who writes to it | Look here for |
|------|------------------|---------------|
| **`/tmp/arm_launch.log`** | every node: the ones the launcher starts, and the ones the scripts start (Gazebo and `move_group` from `sim_stack.sh`, `robot_state_publisher`, `move_group` and `arm_control` from `arm_stack.sh`, the two clock nodes from `restart_clock_nodes.sh`, the layer from `restart_app.sh`) | why a node died |
| **`/tmp/arm_link_manager.log`** | the scripts `link_manager` runs (`sim_stack.sh up` and `down`, `arm_stack.sh up` and `down`, `restart_clock_nodes.sh sim` and `real`, the `move_group` relaunch), each run under a header with its local time and its command line: `== link_manager <ISO local time>: .../sim_stack.sh up arm_world.sdf` | why a port did not open or close; `link_manager`'s `detail` quotes the script's last useful line and names this file |
| **`/tmp/arm_agent.log`** | the micro-ROS agent `arm_stack.sh` starts, each `up` under a header with its local time and transport; only appended, never truncated | whether the arm opened a session, and why the agent did not stay up |
| **`/tmp/barc_headless.log`** | the launcher itself when `barc_headless.sh` runs it detached: its roll call and the watchdog's lines, which would otherwise be on its terminal; emptied by every `barc_headless.sh` | why a headless start did not reach CONNECTED |
| **`/tmp/barc_gui.log`** | the interface, alone; RViz's own messages go through ROS logging under `barc_gui.rviz`, so its debug is filtered at INFO like everybody's | why the interface did not come up or what it complained about |

The paths are set once, in `nodes_common.sh` (`LOG_NODES`, `LOG_LINK`,
`LOG_GUI`, `LOG_AGENT`); `barc_link_manager/processes.py` carries a copy of
`LOG_NODES`, `LOG_LINK` and `LOG_AGENT`.

The watchdog is the exception: it writes on the launcher's own terminal. So is
Gazebo's window: `gazebo_gui.sh` outlives the launcher, and logs to
`${TMPDIR:-/tmp}/gazebo_gui.log`. The launcher's last lines say where each log
is.

Two things about them are worth knowing before you need them:

- **The launcher's three are truncated at every launch** (`: > "$LOG_NODES"`
  and its two siblings in launch_barc.sh, before the first node; `barc_gui.log`
  only if it exists). The launch that went wrong is erased by the launch you run to see
  what went wrong. Copy them first. `sim_stack.sh up` only appends to
  `arm_launch.log`, so run on its own it leaves the simulator's account below
  whatever was there.
- `restart_app.sh` and `restart_clock_nodes.sh` append to the *same*
  `arm_launch.log`, so a restarted layer leaves its reasons underneath the
  original launch.

The launcher does not leave you to work out *which* node to look for, either.
Starting something in the background says nothing about whether it survived: a
missing dependency or a mistyped parameter kills the process in the first second
and the `&` is none the wiser. So each node is checked again once it has been
started — and then, at the very end, the whole roll call is taken afresh.

Both halves of that matter. Whatever was still not visible at its own margin
gets a second look once the margins of everything launched after it have gone by
too, because a slow node is not a dead one. And whatever *was* visible gets
looked at again as well, because it was seen at its own margin and nothing had
checked on it since: `mode_manager` goes first and is looked at two seconds after
it is started, which on a full launch leaves it the twenty seconds of everybody
else's margins to die in with nobody watching. The closing count is what that
second roll call prints:

```
Started:  input_router motion_controller barc_translator
Already up: system_watchdog

   DID NOT START: barc_gui
   They were launched and never showed up, not even with everyone
   else's margins ahead of them. The reason is in this launch's log:
      /tmp/arm_launch.log   (the interface: /tmp/barc_gui.log)

   STARTED AND DIED: mode_manager
   They were seen up when their margin ran out and are gone: they
   died while the rest was coming up. This launch started them, so
   what they said when they died IS in the log:
      /tmp/arm_launch.log   (the interface: /tmp/barc_gui.log)
```

There are three of those headings, and the reason they are three rather than one
is that the cures differ:

| Heading | What happened | Where the reason is written |
|---------|---------------|-----------------------------|
| `DID NOT START` | this launch started it and never saw it at all | `/tmp/arm_launch.log`; `/tmp/barc_gui.log` for the interface |
| `STARTED AND DIED` | this launch started it, saw it, and it died while the rest was coming up | `/tmp/arm_launch.log`; `/tmp/barc_gui.log` for the interface |
| `FELL ON THE WAY` | it was already up when the launch began, so it was neither touched nor relaunched — and it is gone by the end | not here: whatever started it earlier has it |

The first two are a problem with that node, and this log is the account of it.
The third is not: that process belongs to an earlier launch, this log was
truncated at the start of *this* one, and the way back is `stop.sh` and a clean
run. With any of the three lists non-empty the last line says `Up is what the
count says, NOT everything` instead of `All up`, because that would not be true.

The watchdog is in that roll call too, like any other node: it is started
second, right after `mode_manager` (see below), so a watchdog that died is
named there as well.

## What the other scripts get from `nodes_common.sh`

The process functions — `is_up`, `count_up`, `is_sim_up`, `kill_node`,
`start_node`, `wait_down` — and the patterns they match on. One rule holds them
up: **a node of this repo is recognised by its install path, `/lib/<package>/`,
and never by its name.** In ROS the name of one node turns up inside the
command line of another: the watchdog is started with
`-p optional_nodes:=[routine_manager,tool_manager,barc_gui]`, so a search for
`routine_manager` finds the watchdog. Both mistakes that follow are silent —
killing by name takes down the very node that was there to see whether the layer
came back, and asking by name answers "already running" for something that is
not there. Gazebo and MoveIt come out of no package of this repo, so they carry
patterns of their own, with the server and the window kept apart.
`is_sim_up` asks for the **server** (`PATTERN_GZ_SERVER`): plain `gz sim` also
matches an open Gazebo window, which would keep the simulator "up" with its
server dead, and `link_manager`, which watches the stack with a copy of the same
pattern, would take the dead source of `/clock` for a paused simulator. Plain
`gz sim` (`PATTERN_GAZEBO`) is what `sim_stack.sh down` and `stop.sh` bring down
and list, because there the window has to go too.

Every pattern lives there and nowhere else, and the ones that could end up
written on a command line carry a bracket (`restart_clock_node[s]\.sh`), so the
line that names them does not match itself.

The file's header has the reasoning behind each pattern, worked example by
worked example, and it is the piece of this folder most easily broken while
tidying: never swap a path pattern for a bare name.

## stop.sh reaches outside this repo

The nodes of this workspace are caught by `/lib/<package>/`, which cannot match
a workspace whose packages are called something else. Two checkouts of **this**
repo are another matter: both install to
`.../install/barc_routine_manager/lib/barc_routine_manager/`, the pattern has nothing in it
that names one tree rather than the other, and `stop.sh` in one brings down the
other's nodes as well. The rest have no protection at all. `stop.sh` also kills,
by bare name (all but `joy_node` through `sim_stack.sh down`, and the agent
through `arm_stack.sh down`, which print them the same way):

| Pattern | Where it comes from |
|---------|---------------------|
| `robot_state_publisher` | package `robot_state_publisher`, started by `barc_gazebo/launch/gazebo.launch.py` |
| `parameter_bridge`, `ros_gz_bridge` | package `ros_gz_bridge`, same launch file |
| `rviz2` | package `rviz2`. Two launch files can open one: `sim_moveit.launch.py` on `rviz:=true` (its default, but `sim_stack.sh` always passes `rviz:=false`) and `gazebo.launch.py` on `gz_rviz:=true` (default false). Under the launcher neither fires, so this pattern is here for an RViz opened by hand |
| `joy_node` | package `joy`, started by `gamepad_driver.launch.py` |
| `micro_ros_agent` | the micro-ROS agent, started by `arm_stack.sh up` |
| `gz sim`, `gz-sim-server`, `gz-sim-gui`, `moveit_ros_move_group/move_group`, `sim_moveit.launch.py` | Gazebo and MoveIt |

None of these carries any mark of the workspace it belongs to in its command
line, so there is no reliable way to tell BARC's `robot_state_publisher`
from another one's. **If you have the test bench or another ROS workspace
running on the same machine, stopping BARC takes their
`robot_state_publisher` and `rviz2` with it**, and the first thing you will see
over there is an RViz with no TF without having touched anything.

Rather than hide that, `stop.sh` prints every foreign process it finds, with its
PID, immediately before killing it:

```
  foreign TERM -> PID 4711: /opt/ros/jazzy/lib/rviz2/rviz2 ...
```

The second pass, the `-KILL` one, lists whatever did not obey the `-TERM`. If a
node goes missing in another workspace tomorrow, that listing is the only
evidence that this script took it rather than it dying on its own.

## The interface's buttons are these scripts

The launcher passes them to `barc_gui` as parameters. The interface runs a
command it was given; it does not know how to stop or restart anything on its
own, and if a parameter is empty the corresponding control is disabled instead of
guessed:

| Parameter | Script | Where it is in the interface |
|-----------|--------|------------------------------|
| `restart_command` | `restart_app.sh` | alarms dialog, "Restart the layer" |
| `stop_command` | `stop.sh` | closing the window: its dialog, "Close BARC" |
| `gazebo_gui_command` | `gazebo_gui.sh` | Utilities menu, "Gazebo window" |
| `gamepad_command` | `gamepad.sh` | Utilities menu, "Pad": checkable, and its mark follows `gamepad_driver`'s heartbeat, not the click. Without the parameter the entry is not shown |
| `log_folder`, `version` | none: read by `gui_command` | File menu and About: the folder of these logs, and the branch and commit of this tree |

Closing the window closes BARC: the whole system comes down, after one
question with Cancel as the default. The interface alone is closed from a
terminal, with the system left up: `barc_cmd.sh gui off` (see TERMINAL.md).

This is why an installation that launches the interface by hand, without those
parameters, gets an interface that closes its own window and nothing more. That
is deliberate: guessing how to bring down a system is worse than not offering it.

## What the launcher decides for you, and is worth knowing

**Gazebo starts headless.** `sim_stack.sh up` passes `gz_args:="-s -r -v1"` and
`world:=arm_world.sdf`, which overrides the launch file's own default (that one
brings the window). With the 3D view embedded in `barc_gui` and the window
maximised there is nowhere to put Gazebo's own window, and a server without a
window costs noticeably less machine. The launcher has no window option: by
hand, `sim_stack.sh up --window` passes no `gz_args` at all and lets the launch
file's default win; `gazebo_gui.sh` is the other way to get the window, later.

**Nothing starts on the simulated clock.** The launcher brings every node up on
the wall clock, because with `use_sim_time` and no `/clock` the timers never
fire; `motion_controller` and `tool_manager` are moved onto the simulator's
clock by `link_manager`, through `restart_clock_nodes.sh sim`, once the port is
open and `/clock` exists. Nothing else carries the simulated clock, and that is
not free to get wrong: what it costs is in
[`../../projects/barc/README.md`](../README.md),
*What it costs to run*, and in `routine_manager/launch/routine_manager.launch.py`
beside the node it was measured on.

**The interface opens on the machine's own screen, never on your terminal.**
Before starting anything the launcher sets `DISPLAY` to `:0` if it is unset,
exports `QT_QPA_PLATFORM=xcb`, and replaces `XAUTHORITY` with the newest
`$XDG_RUNTIME_DIR/.mutter-Xwaylandauth.*` when there is one — GNOME's cookie,
whose suffix changes with every graphical login, which is why it is discovered
rather than written down. So `--gui` needs a graphical session logged in on
that machine, and `ssh -X` is not a way to get one: the forwarded `DISPLAY`
survives while its credentials are replaced
(`projects/barc/dependencies.md`, section 6).

**The watchdog starts second, before `link_manager`**, not last. It is the only
publisher of `/link_ok` and the one that answers `expect_restart`, and with
`--port sim` `link_manager` cannot restart the clock nodes without both: last,
behind about 21 s of fixed margins, it would keep a ready stack with
`/joint_states` flowing waiting 9-15 s on every start from the icon. Not
judging a half-started system is the watchdog's own job: for its
`startup_grace` (20 s) it publishes `/link_ok` and judges nobody, and the core
nodes launched after it beat well within that.

Its list of optional nodes is therefore **what you asked for, plus whatever was
already running** — there is nothing to look at yet. The pad is not in it: it
is always passed as **on demand** (`on_demand_nodes`), because it is switched
on and off while the rest runs; `gamepad.sh stop` announces the stop and
nothing is raised, and a pad that dies on its own is a `NOTICE`. A requested node that
fails to start raises no alarm for it: the watchdog only misses a *core* node
that never beat, and says something about an optional one only if it beat and
then went quiet. The closing roll call still names it. If the watchdog is
already up, the launcher cannot change its list, so it says so and tells you to
`stop.sh` first.

## The real arm's stack, and `projects/barc/config/link.env`

`arm_stack.sh` is `sim_stack.sh`'s counterpart for USB and WiFi. Where the
simulator puts Gazebo, the real arm puts the **micro-ROS agent**, the bridge
between the arm's firmware (XRCE-DDS over a serial line or over UDP) and ROS 2;
beside it, `robot_state_publisher` with the plain URDF, `move_group` and
`arm_control`, all on the wall clock, from `link_manager`'s
`real_stack.launch.py`. `arm_control` is the controller of this stack: it
serves `/arm_controller/follow_joint_trajectory`, the role of the controller
inside Gazebo, and feeds each trajectory to the firmware, which plays it
(`arm_control`'s README says how).

- **`up` does not wait for the arm.** It is done when the agent is still alive
  2 s after starting, `robot_state_publisher` runs and `move_action` and the
  trajectory action have a server; the arm's session, and `/joint_states`,
  are `link_manager`'s to wait for. Run again, it starts only the pieces
  that are missing, which is how `link_manager` relaunches the one that died.
- **Its pieces carry a mark.** `robot_state_publisher` and `move_group` are
  started with `barc_stack:=real` on their command line, because otherwise they
  look exactly like the simulator's; `PATTERN_REAL_RSP` and
  `PATTERN_REAL_MOVEIT` in `nodes_common.sh` match it, and `down` takes only
  those. `arm_control` needs none: it is a node of this repo that only this
  stack runs, found by its install path (`PATTERN_ARM_CONTROL`). The agent has
  no such mark: `PATTERN_AGENT` is its bare name, and
  `down` lists it with its PID first, like `stop.sh` does.
- **The agent comes from outside the repo**, from the workspace `MICROROS_WS`
  names in `projects/barc/config/paths.env` (`~/microros_ws` by default). Not built
  there: exit 3, launching nothing. Building it is section 7 of
  [`projects/barc/dependencies.md`](../dependencies.md).
- **Its log is `/tmp/arm_agent.log`**, appended, one header per `up` with the
  time and the transport; the launcher does not truncate it.

`projects/barc/config/link.env` holds what the agent needs that is a fact of the
hardware and the firmware, not of this program, written once so the script and
the nodes cannot disagree. `arm_stack.sh` sources it; the nodes parse the same
file through `barc_utils.link_env`, which is why it is plain `KEY=value` with no
shell expansion at all.

| Key | What | Used by |
|---|---|---|
| `SERIAL_CHIPS` | one line per USB-serial chip: `VID:PID`, a name, the baud rate its firmware speaks, and extra `stty` flags (`-` for none) | `arm_stack.sh up usb` looks the device's chip up by the ids `udevadm` reports and starts the agent at that rate, after `stty raw -echo` plus the flags; `link_manager` lists the devices with their chip, and a device of an unknown chip in grey |
| `AGENT_UDP_PORT` | the UDP port the agent listens on | `arm_stack.sh up wifi` |
| `ARM_NETWORK` | the network the arm opens as its access point | `link_manager`: WiFi can be opened only on it (parameter `arm_network`) |
| `AGENT_ADDRESS` | the address the firmware sends its session to | `link_manager`: this machine has to hold it on the arm's network |

No device path is written in it: the device is named by whoever opens the port,
by its `/dev/serial/by-id` link, which survives replugging where
`/dev/ttyACM0` can come back as `ttyACM1`. The CH343 line carries `-hupcl` for
a reason worth keeping: on that board DTR and RTS drive the chip's reset and
boot pins, and a hang-up every time the agent stops would restart the firmware
under the arm. `AGENT_UDP_PORT` and `AGENT_ADDRESS` are also in the firmware's
own build configuration: changing one end means changing the other.

Nothing here joins a network. Which WiFi this machine is on is the operating
system's business, set in its own network settings; `link_manager` only reads
it from NetworkManager and says whether it is the arm's.

## Recipes

Run them from this folder, or with the full path — it makes no difference, they
find themselves.

```bash
# The interface alone, as the desktop icon does; the pad from its Utilities menu
./launch_barc.sh

# Everything, interface and pad
./launch_barc.sh --both

# No interface, from a terminal, connected to the simulator (TERMINAL.md)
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
./launch_barc.sh --gui --port sim:arm_world_cubo.sdf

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
./sim_stack.sh up --window my_world.sdf
./sim_stack.sh status
./sim_stack.sh down

# The real arm's stack alone: the agent on a serial device or on UDP, what is
# up (and whether the arm publishes /joint_states), down
./arm_stack.sh up usb /dev/serial/by-id/usb-1a86_USB_Single_Serial_<serial>-if00
./arm_stack.sh up wifi
./arm_stack.sh status
./arm_stack.sh down
```

`arm_stack.sh` by hand is for looking at the stack, not for connecting: the
port is `link_manager`'s, and a stack raised by hand is only adopted by a
`link_manager` that starts after it. `arm_stack.sh up` refuses to start beside
the simulator's stack (exit 5); `sim_stack.sh up` does not look for the agent,
so do not raise it by hand while the real arm's stack is up: `arm_stack.sh down`
first.

The rest of the options: `--gui` (the interface, as with no option), `--pad` (pad only), `--port sim[:world]|usb|wifi`
(have `link_manager` open that port on start-up; without it the layer stays in
NO_PORT; a port this machine cannot offer is refused with its reason and the
layer stays in NO_PORT), `--help`.
`BARC_LANG=es|en` picks the language the interface opens in, `es` by default; it
can also be changed from its menu once open.

**With no peripheral option the launcher starts the interface alone** and
asks nothing, so a double click goes straight to the arm and a script needs no
option. The pad is switched on later, from the interface's Utilities menu or with
`barc_cmd.sh pad on`; with no screen at all, `barc_headless.sh` passes `--none`.

The launcher stays waiting on `system_watchdog` at the end of the launch, with
its output on the terminal: **that terminal is the program's console.** Ctrl+C
there (SIGINT), closing its window (SIGHUP) or a SIGTERM to the launcher closes
the whole program — every node, Gazebo and `move_group` — and the traps are
armed before the first node starts, so a Ctrl+C half-way through start-up
leaves everything down too. The launcher prints `== closing the whole program
(stop.sh)` and turns into `stop.sh` with `exec`, whose output and exit code
follow on the same terminal. It is `exec` and not a call because `stop.sh`
first kills any launcher still running: a launcher waiting on its own
`stop.sh` would be killed by it, leaving the stop orphaned; after the `exec`
the process is `bash .../stop.sh` and there is no launcher left to match. The
`exec`'d `stop.sh` ignores SIGINT and SIGHUP, so a second, impatient Ctrl+C or
the late SIGHUP of a window being closed cannot cut the close half-way; SIGTERM
still stops it. When the TERM comes from a `stop.sh` that is already running
(by hand, the interface's close dialog, the desktop action "Stop BARC") the
launcher just exits, rather than start a second close on top.

Every node but the watchdog starts with `setsid`, in a session of its own, the
way `link_manager` starts the stack and `gazebo_gui.sh` the window, and
`restart_app.sh` restarts the layer: out of reach of the SIGINT the terminal
sends to its whole process group. `rclpy` and `ros2 launch` install their own
handler even though a background `&` leaves SIGINT ignored, so that SIGINT
would take the nodes down all at once and in no order (and not Gazebo or
`move_group` at all); with `setsid` it reaches only the launcher and the
watchdog, and the close is `stop.sh`'s, in its order, checked at the end.

From the desktop entry the launcher runs inside `bash -c "launch_barc.sh ...;
read -p 'Press Enter to close...'"`, so the window stays open while the program
runs. Closing that window closes the program, exactly like Ctrl+C. After a
Ctrl+C the window stays open on `Press Enter to close...` with the output of the
close above it. Started with `nohup` or in the background there is no console
to close: `stop.sh` is the way down, as always.

## On a machine that has never run this

**The install recipe lives in `projects/barc/dependencies.md`.** Follow it
there, start to finish: it opens with the `apt` lines — the part no reading of
these scripts can give you — and does not stop until the system is up and
checked. Not
repeated here, not even as a summary: an order written in two places drifts
apart, and a pointer cannot.

Three facts that belong to this folder rather than to that recipe:

- **`/opt/ros/jazzy` is written down literally**, in the ten scripts that
  source ROS (`launch_barc.sh`, `stop.sh`, `restart_app.sh`,
  `restart_clock_nodes.sh`, `sim_stack.sh`, `arm_stack.sh`, `gazebo_gui.sh`,
  `gamepad.sh`, `barc_headless.sh`, `barc_cmd.sh`).
  A ROS installed anywhere else means editing those ten. `nodes_common.sh`
  (only `source`d, never run), `install_launcher.sh` (it only writes the
  `.desktop`), `bootstrap.sh` and `reset_p4.sh` do not source ROS and do not
  care.
- **The launcher refuses to start without the built workspace.** No
  `projects/barc/ros2_ws/install/setup.bash`, no launch: it says so and
  prints the `colcon build` line, so a build that was never run reads as one
  sentence instead of a wall of ROS errors.
- **`./install_launcher.sh` is optional and is not part of that recipe.** Run it
  if you want the desktop entry; everything here works without it.

Only `arm_stack.sh` and `bootstrap.sh` source anything from `config/`
(`projects/barc/config/paths.env`, for `MICROROS_WS`; `arm_stack.sh` also
`projects/barc/config/link.env`), and in the ordinary case there is
nothing to configure. BARC honours five environment variables, and every one
of them is read straight out of the environment its process inherited —
nothing loads them from a file — so all five have to be exported in the shell
that runs the launcher, or in `~/.profile`.

| Variable | Read by | Bites on the launcher's own path? |
|----------|---------|------------------------------------|
| `BARC_LANG` | `launch_barc.sh`, as `${BARC_LANG:-es}` | yes |
| `BARC_DATA_DIR` | `barc_utils.paths.data_root()`, i.e. everything that resolves the data folder | yes |
| `BARC_CONTROLLER_PROFILES` | `barc_gamepad_driver/profiles.py` | yes — `gamepad_driver.launch.py` defaults `profiles_file` to empty, so the node falls through to the environment |
| `BARC_ROUTINES_DIR` | `routine_manager_node.py` | no |
| `BARC_TOOL_LIBRARY` | `tool_manager_node.py` | no |

The last two are read only when their node is started bare, with
`ros2 run <pkg> <pkg>` and no parameter. The launcher does not do that: it goes
through `routine_manager.launch.py` and `tool_manager.launch.py`, and both hand
the path down as a node **parameter**, which the node checks before the
environment. `projects/barc/config/paths.env` documents all five, with the same
distinction, and ships with every line commented out.
