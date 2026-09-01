# scripts/simulator

The seven files that start, stop and repair the simulator on a machine. Each one
already carries a long header explaining its own reasoning; this file is the map
between them — which calls which, which is run by hand, which is a button in the
interface, and in what order they get touched.

Every script resolves its paths from its own location (`${BASH_SOURCE[0]}` →
`SCRIPT_DIR` → `REPO_ROOT`), so the folder works from any checkout: there is no
path to the repo, and no hard-coded home directory, anywhere in it. What *is*
written down literally is `/opt/ros/jazzy`, in the five scripts that source ROS
— a ROS installed somewhere else means editing those five — and the log,
`/tmp/arm_launch.log`. The one file that does need a full absolute path, the
desktop entry, is generated rather than stored — see the last row.

## The seven files

| File | Invoked | What it does |
|------|---------|--------------|
| `launch_simulator.sh` | by hand, or from the desktop entry | Brings up Gazebo + MoveIt (waiting for `move_action` to appear, up to 2 min), then `mode_manager`, `tool_manager`, `route_manager`, `input_router`, `motion_controller`, then the peripherals you asked for, and finally `system_watchdog` **in the foreground**. Skips whatever is already running, checks each node again after starting it, and closes by naming the ones that are not there. `--estado` reports and exits without starting anything. |
| `stop.sh` | by hand; from the interface's close dialog ("The whole system"); desktop action "Parar el simulador" | The only script that brings the whole thing down: peripherals, application layer, Gazebo, MoveIt. `-TERM` first, then `-KILL`, then `ros2 daemon stop`, then it **checks** and exits non-zero if anything survived. |
| `stop_gui.sh` | from the interface's close dialog ("This window only"); by hand | Closes `barc_gui` / `sim_gui` and `sim_translator`, and nothing else. Gazebo, MoveIt, the application layer and the watchdog keep running: closing a screen does not stop an arm. |
| `restart_app.sh` | from the interface's alarms dialog, button "Restart the layer"; by hand | Restarts only the five application nodes (`mode_manager`, `tool_manager`, `route_manager`, `input_router`, `motion_controller`). Calls `/system_watchdog/expect_restart` first, so the cure does not raise its own alarm. Puts back exactly what was up, never more. The arm does not move because of it. |
| `gazebo_gui.sh` | from the interface, Extras menu → "Gazebo window"; by hand | Attaches Gazebo's own 3D window to the server that is already running, detached with `setsid` so it outlives whoever opened it. Refuses if a window is already open, or if no server is running. Closing the window does not stop the simulation. |
| `nodos_comun.sh` | `source`d by the five scripts above — never executed | The process patterns and the four functions everything else is built on: `esta_activo`, `cuantos_activos`, `esta_activo_sim`, `matar_nodo`. |
| `instalar_lanzador.sh` | once, by hand | Writes `simulador-brazo.desktop` into `~/Desktop` (or `~/Escritorio` if that is what exists), with right-click actions for each peripheral selection and one for stopping. Marks it trusted with `gio`, because GNOME refuses an untrusted launcher silently: the icon appears and double-clicking does nothing. |

Call graph:

```
~/Desktop/simulador-brazo.desktop        <- written by instalar_lanzador.sh
   |  double click, or one of its right-click actions
   +--> launch_simulator.sh   (no options on a double click, so it asks; the
   |                          right-click actions pass --ambos / --gui /
   |                          --mando / --ninguno)
   +--> stop.sh               ("Parar el simulador")

launch_simulator.sh
   |  starts barc_gui, handing it the paths of the other four scripts
   v
barc_gui
   +--> restart_app.sh    alarms dialog, "Restart the layer"
   +--> stop.sh           close dialog, "The whole system"
   +--> stop_gui.sh       close dialog, "This window only"
   +--> gazebo_gui.sh     Extras menu, "Gazebo window"

nodos_comun.sh   is sourced by launch_simulator.sh, stop.sh, stop_gui.sh,
                 restart_app.sh and gazebo_gui.sh, and executed by none of them.
```

## The launcher never kills anything, ever

`launch_simulator.sh` checks every node before starting it and leaves whatever is
already up exactly as it is, saying so (`ya en pie, no lo toco: …`). It has no
`pkill` in it at all. Bringing something down is `stop.sh`'s job and only
`stop.sh`'s job.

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
   AVISO: hay mas de una instancia de: motion_controller(2)
   Deberia haber una de cada. Bajalo todo y relanza:
      .../scripts/simulator/stop.sh
```

`--estado` prints the full roll call instead, one line per node, and marks the
duplicated ones inside it:

```
   [!!] motion_controller  -- 2 instancias, deberia haber una
```

The same rule holds inside `restart_app.sh`: if a node survives both `-TERM` and
`-KILL`, it prints `sobrevivio al cierre; no arranco otro encima` and leaves it.

## When a node does not come up: `/tmp/arm_launch.log`

Everything the launcher starts is started in the background with its output
redirected to **`/tmp/arm_launch.log`**, and that file is the whole account of
why one of them died. Two things about it are worth knowing before you need it:

- **It is truncated at every launch** (`: > "$LOG"`, before the first node). The
  launch that went wrong is erased by the launch you run to see what went wrong.
  Copy it first.
- `restart_app.sh` appends to the *same* file, so a restarted layer leaves its
  reasons underneath the original launch. Gazebo's own window is the exception:
  `gazebo_gui.sh` outlives the launcher, and logs to
  `${TMPDIR:-/tmp}/gazebo_gui.log`.

The launcher does not leave you to work out *which* node to look for, either.
Starting something in the background says nothing about whether it survived: a
missing dependency or a mistyped parameter kills the process in the first second
and the `&` is none the wiser. So each node is checked again once it has been
started, and whatever is still not visible is checked a second time at the very
end, when the margins of everything launched after it have gone by too — a slow
node is not a dead one. The closing count names what is missing:

```
Levantados:  mode_manager input_router motion_controller sim_translator
Ya estaban: simulador

   NO ARRANCARON: barc_gui
   Se lanzaron y no aparecieron, ni con los margenes de los demas
   por delante. El motivo esta en el log de este lanzamiento:
      /tmp/arm_launch.log
```

`NO ARRANCARON` is what the launcher started and never saw. `SE CAYERON POR EL
CAMINO` is the other half: nodes that were already up when it began, which it
therefore did not touch and does not relaunch — their reason is *not* in this
log, because something else started them. With either list non-empty the last
line stops saying `Todo arriba`, because it would not be true.

The point of the distinction is that the two have different cures. Something
that never started is a problem with that node; something that fell while the
rest was coming up was already running from an earlier launch, and the way back
is `stop.sh` and a clean run.

## A node is recognised by `/lib/<package>/`, never by its name

`pgrep -f` and `pkill -f` match against the **complete command line**, and in ROS
the name of one node appears inside the command line of others. The watchdog is
launched like this:

```
ros2 run system_watchdog system_watchdog --ros-args \
    -p optional_nodes:=[route_manager,tool_manager,sim_gui]
```

Searching for `route_manager` finds the watchdog. Two consequences, both bad:
killing by that pattern takes the watchdog down — restarting the application
layer would kill precisely the node that checks whether the layer comes back —
and asking by that pattern answers "yes, already running" when `route_manager`
does not exist, so the launcher skips it.

What does distinguish them is the installation path each node runs from:

```
.../install/route_manager/lib/route_manager/route_manager
```

`/lib/<package>/` appears only in that node's own line, never inside somebody
else's parameter list. The `ros2` wrapper is caught separately, with the verb in
front (`ros2 run <pkg>`, `ros2 launch <pkg>`), which does not appear inside a
parameter list either — hence the third argument of `matar_nodo`, which is `run`
or `launch` depending on how the node was started.

This is the easiest thing in the folder to break while "simplifying". Do not
replace it with a bare name.

Gazebo and MoveIt get their own patterns (`PATRON_GAZEBO`, `PATRON_MOVEIT`)
because they do not come out of a package of this repo. The Gazebo server and
its window are two more patterns again, `PATRON_GZ_SERVIDOR` and
`PATRON_GZ_VENTANA`, each with two spellings: launched on their own they appear
as `gz sim -s` / `gz sim -g`, and launched together by the launch file they
appear as child processes `gz sim server` / `gz sim gui`. `gz sim` on its own
matches both, so with that pattern you cannot ask whether the window is open
without being told yes because the server is.

## stop.sh reaches outside this repo

The nodes of this workspace are caught by `/lib/<package>/`, which cannot match
a workspace whose packages are called something else. Two checkouts of **this**
repo are another matter: both install to
`.../install/route_manager/lib/route_manager/`, the pattern has nothing in it
that names one tree rather than the other, and `stop.sh` in one brings down the
other's nodes as well. The rest have no protection at all. `stop.sh` also kills,
by bare name:

| Pattern | Where it comes from |
|---------|---------------------|
| `robot_state_publisher` | package `robot_state_publisher`, started by `sim_gazebo/launch/gazebo.launch.py` |
| `parameter_bridge`, `ros_gz_bridge` | package `ros_gz_bridge`, same launch file |
| `rviz2` | package `rviz2`. Two launch files can open one: `sim_moveit.launch.py` on `rviz:=true` (its default, but the launcher always passes `rviz:=false`) and `gazebo.launch.py` on `gz_rviz:=true` (default false). Under the launcher neither fires, so this pattern is here for an RViz opened by hand |
| `joy_node` | package `joy`, started by `gamepad_driver.launch.py` |
| `gz sim`, `gz-sim-server`, `gz-sim-gui`, `moveit_ros_move_group/move_group`, `sim_moveit.launch.py` | Gazebo and MoveIt |

None of these carries any mark of the workspace it belongs to in its command
line, so there is no reliable way to tell the simulator's `robot_state_publisher`
from another one's. **If you have `test_bench`, `brazo_urdf_ws` or another ROS
workspace running on the same machine, stopping the simulator takes their
`robot_state_publisher` and `rviz2` with it**, and the first thing you will see
over there is an RViz with no TF without having touched anything.

Rather than hide that, `stop.sh` prints every foreign process it finds, with its
PID, immediately before killing it:

```
  ajeno TERM -> PID 4711: /opt/ros/jazzy/lib/rviz2/rviz2 ...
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
| `stop_command` | `stop.sh` | close dialog, "The whole system" |
| `stop_gui_command` | `stop_gui.sh` | close dialog, "This window only" |
| `gazebo_gui_command` | `gazebo_gui.sh` | Extras menu, "Gazebo window" |

`sim_gui`, the old Python interface kept behind `--gui-vieja`, gets the first
three; it has no Extras menu and no `gazebo_gui_command`.

This is why an installation that launches the interface by hand, without those
parameters, gets an interface that closes its own window and nothing more. That
is deliberate: guessing how to bring down a system is worse than not offering it.

## What the launcher decides for you, and is worth knowing

**Gazebo starts headless.** The default is `gz_args:="-s -r -v1 arm_world.sdf"`,
which overrides the launch file's own default (that one brings the window). With
the 3D view embedded in `barc_gui` and the window maximised there is nowhere to
put Gazebo's own window, and a server without a window costs noticeably less
machine. `--con-ventana` passes no `gz_args` at all and lets the launch file's
default win; `gazebo_gui.sh` is the other way to get the window, later.

**Only `motion_controller` is given `use_sim_time` from the command line.** A
node that does not deal with the simulator directly has no reason to carry its
clock. `motion_controller` coordinates the two clocks, and `tool_manager` needs
it because it publishes TF — put it on the wall clock and `base_link->tcp` stops
resolving, with `Lookup would require extrapolation into the past`. Everything
else runs on the wall clock on purpose, and this is not free to get wrong:
`route_manager/launch/route_manager.launch.py` records the measurement, 49.6 % of
a core spent listening to `/clock` and nothing else, arm standing still.

**The interface opens on the machine's own screen.** Before starting anything the
launcher exports `DISPLAY=:0`, `QT_QPA_PLATFORM=xcb`, and hunts down
`XAUTHORITY` by taking the newest `$XDG_RUNTIME_DIR/.mutter-Xwaylandauth.*`.
That file is created by GNOME's compositor and its suffix changes with every
graphical login, which is why it is discovered rather than written down.

Only `DISPLAY` steps aside when it already has a value (`${DISPLAY:-:0}`);
`XAUTHORITY` is replaced unconditionally whenever a local cookie exists. So over
`ssh -X` the forwarded display survives but the credentials for it do not, and
the window fails to authenticate against it. In practice `--gui` opens the
window on the machine, not on your terminal — and it needs a graphical session
logged in there.

**The watchdog's list of optional nodes is built from what is actually running**
at the end of the launch, not from what you asked for — a node that was requested
and failed to start must not be listed as expected, or the watchdog alarms about
an absence nobody can explain. The flip side: if the watchdog is already up, the
launcher cannot change its list, so it says so and tells you to `stop.sh` first.

## Recipes

Run them from this folder, or with the full path — it makes no difference, they
find themselves.

```bash
# Everything, interface and pad
./launch_simulator.sh --ambos

# Interface only
./launch_simulator.sh --gui

# No peripherals: to command it over ssh, or from another node
./launch_simulator.sh --ninguno

# Lighter still: no route library, no tool
./launch_simulator.sh --ninguno --sin-rutas --sin-herramienta

# What is up right now. Starts nothing, safe at any moment
./launch_simulator.sh --estado

# Gazebo's own window, on the server that is already running
./gazebo_gui.sh

# Close the interface, leave the system running
./stop_gui.sh

# Restart the application layer only
./restart_app.sh

# Bring everything down
./stop.sh
```

The rest of the options: `--mando` (pad only), `--sin-ventana` (Gazebo headless
— the default, spelled out), `--con-ventana` (Gazebo with its window from the
start), `--gui-vieja` (the Python `sim_gui` instead of `barc_gui`), `--ayuda`.
`ARM_LANG=es|en` picks the language the interface opens in, `es` by default; it
can also be changed from its menu once open.

**With no peripheral option the launcher asks on stdin**, so an unattended or
scripted invocation must pass one of `--gui`, `--mando`, `--ambos`, `--ninguno`
or `--estado`.

`system_watchdog` runs in the foreground at the end of the launch. Ctrl+C there
closes the watchdog and nothing else: the simulator and every other node keep
running, and `stop.sh` is still the way to bring them down.

## On a machine that has never run this

**The install recipe lives in `projects/simulator/dependencies.md`, section "From
nothing to a moving arm".** Follow it there: the `apt` line — which is the part
no reading of these scripts can give you — where to put the repo so the external
tree lands beside it, `bootstrap.sh`, the build, the launch, the stop, in the
order they have to happen in. An order written down in two places drifts apart:
this side had the build and `bootstrap.sh` the wrong way round, which is why it
is a pointer now and not a second list.

Three facts that belong to this folder rather than to that recipe:

- **`/opt/ros/jazzy` is written down literally**, in the five scripts that source
  ROS. A ROS installed anywhere else means editing those five.
  `nodos_comun.sh` (only `source`d, never run) and `instalar_lanzador.sh` (it
  only writes the `.desktop`) do not source ROS and do not care.
- **The launcher refuses to start without the built workspace.** No
  `projects/simulator/ros2_ws/install/setup.bash`, no launch: it says so and
  prints the `colcon build` line, so a build that was never run reads as one
  sentence instead of a wall of ROS errors.
- **`./instalar_lanzador.sh` is optional and is not part of that recipe.** Run it
  if you want the desktop entry; everything here works without it.

No script in this folder sources anything from `config/`, and in the ordinary
case there is nothing to configure. The simulator honours five environment
variables, and every one of them is read straight out of the environment its
process inherited — nothing loads them from a file — so all five have to be
exported in the shell that runs the launcher, or in `~/.profile`.

| Variable | Read by | Bites on the launcher's own path? |
|----------|---------|------------------------------------|
| `ARM_LANG` | `launch_simulator.sh`, as `${ARM_LANG:-es}` | yes |
| `ARM_EXTERNAL_ROOT` | `sim_common.rutas.external_root()`, i.e. everything that resolves the external tree | yes |
| `ARM_CONTROLLER_PROFILES` | `gamepad_driver_node.py` | yes — `gamepad_driver.launch.py` defaults `profiles_file` to empty, so the node falls through to the environment |
| `ARM_ROUTES_DIR` | `route_manager_node.py` | no |
| `ARM_TOOL_LIBRARY` | `tool_manager_node.py` | no |

The last two are read only when their node is started bare, with
`ros2 run <pkg> <pkg>` and no parameter. The launcher does not do that: it goes
through `route_manager.launch.py` and `tool_manager.launch.py`, and both hand
the path down as a node **parameter**, which the node checks before the
environment. `config/simulator/paths.env` documents all five, with the same
distinction, and ships with every line commented out.
