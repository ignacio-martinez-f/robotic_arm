# link_manager

**Which port the arm is reached through, and in what phase that is.** The
program has three ports -- the simulator, USB and WiFi -- and this is the node
that knows which one is chosen and raises what stands behind it. It publishes
that on `/link_state`, latched, and every other part of the system learns
about ports from there and nowhere else.

It is the only node that starts and stops a port's stack: the simulator, and
the real arm's micro-ROS agent behind USB and WiFi. "Who raised Gazebo" is
answered with one name, the way "who moved the arm" is.

Why not the GUI: it is a peripheral and does not decide; a `--none` install
driven over ssh has to be able to connect too. Why not the watchdog: it judges
and does not execute, and a `ros2 launch` that hangs would stall its check
loop.

## What it does, and only this

1. **Is the only one that knows which port is chosen and in what phase.** It
   publishes it on `/link_state`, latched, with the session number (see
   "One connection, one session" below).
2. **Raises and lowers the port's stack**: `sim_stack.sh up|down`, and with it
   Gazebo, gz_ros2_control, robot_state_publisher, the `/clock` bridge and
   move_group; for USB and WiFi, `arm_stack.sh up|down`, the counterpart of
   `sim_stack.sh`: the micro-ROS agent, and robot_state_publisher and
   move_group on the wall clock.
3. **Restarts the two clock nodes** (`motion_controller`, `tool_manager`) on
   the port's clock after every connection, and on the wall clock after every
   disconnection (`restart_clock_nodes.sh sim|real`), telling the watchdog
   first with `expect_restart` -- once, and handing the script what it
   already knows so it asks for nothing over the CLI (see "The clock
   restart, short" below).
4. **Enforces the two rules**: a port is opened only from `NO_PORT`; a port is
   closed only with `motion_active` false -- except in `LINK_LOST` and
   `FAILED`, where closing is always accepted (nothing ROS can see is moving).
5. **Watches what it raised**, at `check_rate` (5 Hz): the processes, the
   start-up progressing, `/link_ok`. From that come `CONNECTING`, `CONNECTED`,
   `LINK_LOST` and `FAILED`; in `LINK_LOST`, and when a start does not come
   up, it works its way back through the same port with the reconnection
   ladder below, until it gets there, gives up or somebody closes the port.
6. **Says which ports this machine can offer**, and why not the others.
7. **Starts by looking, not by assuming.** A stack found up at birth is
   adopted, never duplicated, and its clock nodes are restarted only if they
   are not on its `/clock` already (see "Adopting a stack" below). That is
   what lets a `link_manager` that dies and comes back leave the arm alone. The
   stacks are launched detached (`setsid`) for the same reason.

## What it does NOT do

It does not authorise or decide modes (`mode_manager`); does not judge faults
or raise alarms (`system_watchdog`); does not move the arm and holds no client
of `FollowJointTrajectory` or `MoveGroup` (`motion_controller` is the only
one); does not talk to the firmware; does not know which peripheral asked
(the door, `input_router`, hides that); and kills nothing outside its stack
(`stop.sh` is the only full stop). **It never resets the P4**:
`reset_p4.sh` is never called from an automatism.

## Who it reports to

| What | Through | Who reads it |
|---|---|---|
| Its STATE: port, phase, detail, what each port offers, the session | `/link_state`, latched | `mode_manager` (`NO_PORT` / `DISCONNECTED`), `system_watchdog` (the session), `barc_gui` (the selector) |
| Its SYMPTOMS: `busy` while connecting or closing, `degraded` when a piece of its stack died while `CONNECTED` | `/node_heartbeat`, via `barc.heartbeat` | `system_watchdog`, which judges |
| What the operator should read | `/ui/event_log` | the interfaces |
| The answer to each request: accepted or refused, and why | `SetPort.message`, `Trigger.message` | `input_router`, which passes it on |

## Interfaces

| | Type | |
|---|---|---|
| `/link_state` | `barc_interfaces/LinkState` | published, TRANSIENT_LOCAL + RELIABLE + KEEP_LAST 1, on every change |
| `/ui/event_log` | `barc_interfaces/EventLog` | published |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | published (and read: the clock restart waits for the clock nodes to beat again) |
| `/link_ok` | `std_msgs/Bool` | read; a sample older than 2 s counts as false, and no fresh sample at all as "no watchdog" |
| `/system_state` | `barc_interfaces/SystemState` | read, latched QoS, for `motion_active` |
| `/tool_state` | `barc_interfaces/ToolState` | read, latched QoS: the tool the clock restart puts back (`--tool=`) |
| `/clock` | `rosgraph_msgs/Clock` | read, best effort, only while the clock restart waits for it (`--clock-heard`) |
| `~/set_port` | `barc_interfaces/SetPort` | open a port: `port` = `LinkState.SIM/USB/WIFI`, `option` empty = the default |
| `~/disconnect` | `std_srvs/Trigger` | close the port |
| `~/rescan` | `barc_interfaces/SetPort` | look again at what `port` offers (`option` ignored) |
| `system_watchdog/expect_restart` | `std_srvs/Trigger` | called, never waited on |

Refusals, in `message`: `close the port first`, `wait: the port is closing`,
`unknown port: N`, the port's `unavailable_reason`, `world X does not exist`;
`stop first`, `no port is open` and `the port is already closing` for
`disconnect`; and `wait: adopting the stack` for both, during the first
seconds of an adoption. Every refusal is also written once to `/ui/event_log`
by this node, "connect refused: ...", "disconnect refused: ...", "rescan
refused: ...", and `input_router` does not repeat it.

## Phases

```
          +-- stack did not come up: down, wait, up, "attempt N of M" --+
          v                                                            |
NO_PORT --set_port--> CONNECTING --stack up, /link_ok, clock nodes back--> CONNECTED
                          |                                                  |
                          +--ladder spent, the clock   --> FAILED   /link_ok lost or a piece died
                             restart spent its tries,      ^                 v
                             or no watchdog/motion         +-- ladder spent -- LINK_LOST
any phase but NO_PORT --disconnect--> DISCONNECTING (port already NONE) --> NO_PORT
```

**Opening SIM**: `sim_stack.sh up <world>` detached; `detail` at 1 Hz
("Gazebo up, waiting for move_action"...); once `move_action` is served,
`/link_ok` is true and a `/clock` message is heard: `expect_restart`,
`restart_clock_nodes.sh sim`, `detail` "setting the clock of the motion
nodes"; once both clock nodes beat again: `CONNECTED`. If the stack does not
come up it is lowered and raised again, with the ladder below; when the
ladder is spent: `FAILED` with the reason of the last attempt and the file
that holds it (see "Why it failed, and where it is written" below), port
still set, whatever came up left up.

**A start that does not come up climbs the ladder too.** A stack fails to
come up for the same kind of reasons a link is lost -- a controller spawner
that died while Gazebo was loading, an agent that fell while the arm opened
its session -- and one more start is what brings it back. So a failure of the
stack itself (its script exited with an error, `stack_timeout` spent, a piece
of it found dead once its script is done, or the stack ready and `/link_ok`
still false after `link_up_timeout`, which is `move_action` served and no
`/joint_states`) is not `FAILED` at once:

1. the reason goes to `/ui/event_log` as a warning, and then "attempt N of M:
   relaunching the SIM stack";
2. the stack is lowered (`sim_stack.sh down`, or `arm_stack.sh down`),
   `link_grace_<port>` x N is waited, and it is raised again from `up`, with
   `detail` "attempt N of M: <the step>" all the way;
3. at `max_attempts`, or `give_up_after` s after the first failure of this
   start, `FAILED` with the reason of the last attempt.

The watchdog missing, `motion_controller` not appearing and a failed clock
restart are not failures of the stack: relaunching it would not bring them,
and they go straight to `FAILED`.

With `initial_port` the stack starts at birth and the clock restart waits
until `motion_controller` exists (`detail` "waiting for motion_controller")
-- for it alone: `tool_manager` is optional, the launcher starts it before
`motion_controller` when there is one, and the script restarts it only if it
was up, so `--no-tool` does not leave the port in `CONNECTING`. The wait has
its own `stack_timeout`, counted from the moment the stack is ready:
"motion_controller did not appear in 120 s; its output is in
/tmp/arm_launch.log", and a `motion_controller` that turns up later still
counts from `FAILED`.

**`/link_ok` comes from the watchdog, and `detail` says so.** While the stack
is ready and there is no fresh `/link_ok` at all, `detail` is "waiting for the
watchdog (/link_ok)"; "waiting for /joint_states" is kept for a watchdog that
is there and says false. The launcher starts the watchdog before this node,
so on a normal start the first one is never seen. A `stack_timeout` spent
with the stack ready and no watchdog fails as "the watchdog (system_watchdog)
is not publishing /link_ok; it writes to the launcher's terminal" (the
watchdog is the one node that does not log to `/tmp/arm_launch.log`), not as
"the simulator did not come up", and a late `/link_ok` is still listened for
from `FAILED`.

**The clock restart, short.** It is on the path of every connection: the icon
goes through it exactly like Open in the selector, and the clock nodes are
never started on simulated time to skip it. Run alone, the script would spend
most of its time on `ros2` CLI calls that discover the graph from scratch
(`sim_stack.sh` stops the daemon). This node has a warm participant, so it
hands the script what it knows:

- `--warned`: it has just called `expect_restart` itself (if the service
  was there), so the script does not call it again -- one "restart
  announced" in `/ui/event_log` per restart, not two. Closing does the same
  for `restart_clock_nodes.sh real`.
- `--tool=NAME`: the tool on `/tool_state`, read by subscription
  (empty = none), instead of the script's `echo --once`.
- `--clock-heard`: once everything else is ready, it listens to `/clock` for
  up to `CLOCK_LISTEN` (3 s; `detail` "waiting for /clock") and passes this
  on the first message, which cannot be a stale publisher or an unfinished
  discovery. Not heard in that time, the script runs without it and waits for
  `/clock` itself, exit 3 and the retries below included. The subscription
  exists only for that wait: `/clock` runs at the simulator's rate.

Whatever it does not know the script finds out by itself: the flags save
time, they never change the outcome. The script also polls every 0.2 s for
the two nodes to be gone instead of sleeping a fixed time.

**The clock restart is retried when nobody is heard on `/clock`.** A new
Gazebo can take longer than one wait to publish its first `/clock`.
`restart_clock_nodes.sh sim` waits for a `/clock` MESSAGE before touching
anything (up to 3 x 10 s) and exits 3, having touched nothing, if none
arrives. The node then runs it up to `CLOCK_TRIES` (3) times, telling the
watchdog again each time, and `detail` says why and which run it is
("clock: nobody publishes /clock, try 2 of 3"). Only when they are spent does
it fail, with the reason after the fixed prefix: "could not set the clock of
the motion nodes: nobody publishes /clock (3 tries)". The other failures of
the clock restart are not retried -- the nodes were killed and did not come
back ("... motion_controller or tool_manager did not start:
restart_clock_nodes.sh exited with 1: did NOT start: tool_manager (see
/tmp/arm_launch.log); its output is in /tmp/arm_link_manager.log"), or came
back and do not beat ("... no heartbeat from motion_controller after the
restart") -- and none of them is listened for from `FAILED`: the stack is
fine, so "arriving late" would be true at once.

**Closing**: `DISCONNECTING` with `port` = NONE and "closing the SIM port" in
`detail`; `expect_restart`; `sim_stack.sh down`; `restart_clock_nodes.sh real
--warned`, ALWAYS, because closing mirrors opening; `NO_PORT`. While it lasts
`set_port` is refused. A failed `real` is a warning on `/ui/event_log` with
the script's own last line ("the motion nodes did not come back on the wall
clock: restart_clock_nodes.sh exited with 1: ...; its output is in
/tmp/arm_link_manager.log"), and the port closes anyway.

**Why it failed, and where it is written.** What the scripts this node runs
say goes to `/tmp/arm_link_manager.log`, and only the NODES they start
(Gazebo, `move_group`, the clock nodes) write to `/tmp/arm_launch.log`. Every
failure carries its reason and names the right file:

| Where it stopped | `detail` |
|---|---|
| `sim_stack.sh up` exited 2 | "the simulator did not come up: sim_stack.sh exited with 2: world X does not exist; its output is in /tmp/arm_link_manager.log" |
| `sim_stack.sh up` exited with anything else | "the simulator did not come up: sim_stack.sh exited with N: <its last useful line>; its output is in /tmp/arm_link_manager.log" |
| `stack_timeout` spent waiting (script still running, or up and not ready), a piece found dead once the script is done, or `link_up_timeout` spent with the stack ready and `/link_ok` false | "the simulator did not come up in 120 s: <the missing piece>; Gazebo's and move_group's output is in /tmp/arm_launch.log"; the piece is "Gazebo is not up", "move_group is not up", "no move_action" or "move_action up and no /joint_states" (the seconds are those since the script was done, or since it started while it runs) |
| `restart_clock_nodes.sh` exited 1 | as in the clock restart above: its last line, and this file |

"Its last useful line" is read back from the log by `processes.reason()`: the
Popen remembers where its own output starts, reading stops at the next
launch's header, and a log the script quotes after its own words
(`sim_stack.sh`'s timeout ends with "... The log:" and twenty lines of
Gazebo) is left out.

**The reconnection ladder in `LINK_LOST`**, by layers:

1. **Wait** `link_grace_<port>` (5 s SIM, 3 s USB, 10 s WiFi). If `/link_ok`
   comes back: `CONNECTED`, nothing touched ("link recovered").
2. **Diagnose and repair the layer**. Processes alive and no data: "simulator
   paused?", keep waiting, relaunch nothing (a paused simulator and a hung
   one look the same; closing the port is what clears a hang). move_group
   dead: relaunch move_group alone (`sim_move_group.launch.py`), and say
   `degraded` in the heartbeat. Gazebo dead: `expect_restart` in the same tick
   it is seen, then `sim_stack.sh down` + `up <world>` +
   `restart_clock_nodes.sh sim` -- a new `/clock` is born. A dead process is
   repaired at once: waiting does not bring it back.
3. **Count the attempt** ("attempt N of M: ..."), waiting grace x attempt
   between attempts. A relaunched Gazebo whose clock restart failed is back
   with a `/clock` the clock nodes never moved to: when `/link_ok` returns
   that is NOT "link recovered" but one more attempt, which runs the clock
   restart again. Only a clock restart that ends well goes to `CONNECTED`.
4. **Give up** at `max_attempts` or `give_up_after`: `FAILED` "no answer over
   SIM; close the port and try another", stack left up -- or, if what is
   missing is the clock restart, the clock failure with its reason. A late
   `/link_ok` still counts and goes to `CONNECTED`; there are no retries from
   `FAILED`. A late arrival on a clock nobody moved to yet goes back to
   `CONNECTING` for the clock restart, with a fresh count of `CLOCK_TRIES`:
   the runs spent before the failure do not eat into it.

"Gazebo dead" means its **server** (`gz sim -s`, or `gz sim server` from a
launch that brings both), never its window (`gz sim -g`, opened by
`gazebo_gui.sh`). Plain `gz sim` would also match the window, and with the
window open and the server dead the ladder would take the dead source of
`/clock` for a paused simulator and relaunch nothing until it gave up.
`processes.PATTERN_GZ_SERVER` is a copy of the one in
`scripts/barc/nodes_common.sh`, which `is_sim_up` uses for the same question.

The ladder never moves the arm: an emergency stop latched when the link was
lost stays latched underneath and shows again on reconnecting.

## Adopting a stack

A stack found up at birth has two stories behind it that look the same from
here: this node died and came back, with the clock nodes on the stack's clock
since the connection that raised it; or the stack was raised by hand
(`sim_stack.sh up`) or survived a partial stop, and then the launcher starts
the clock nodes on the wall clock, always. Going straight into `CONNECTED` is
right for the first and, for the second, would leave `motion_controller` on
wall time next to a simulated `move_group`, where every plan fails. So:

1. `/link_state` says `CONNECTING`, "adopting the SIM stack found up", at
   once, and for up to 3 s -- until the first `/link_ok` sample -- `set_port`
   and `disconnect` are refused with "wait: adopting the stack". A disconnect
   accepted in that window would be overwritten by the adoption (port NONE
   with the stack up).
2. With `/link_ok`: "ready", which waits for `motion_controller` as above and
   then asks the clock nodes that are up for `use_sim_time`, asynchronously
   (up to 5 s). All of them already on the port's clock: `CONNECTED`, nobody
   restarted -- a clock restart there would take `motion_controller` down in
   the middle of whatever it was doing. Anything else, or no answer: the
   clock restart, as on any connection.
3. With a `/link_ok` that says false: `LINK_LOST`, with the clock still
   pending, so the ladder asks and restarts the same way when the link comes
   back. No sample at all in the 3 s is a watchdog not publishing yet -- what
   happens on an adoption at the launcher's start -- and goes on to "ready"
   too, which waits for it ("waiting for the watchdog (/link_ok)"), rather
   than logging "link lost" and "link recovered" with nothing lost.

## One connection, one session

**A connection is a session; what depends on time is emptied with it, what is
a decision survives it.**

The nodes that are not restarted with the port -- `barc_gui`, `mode_manager`,
`system_watchdog` -- keep state derived from time across connections: a tf
buffer, RViz's clock, the last joints and the last arm fault seen. A new port
is a new clock under them. Two pieces keep them coherent:

- **`session` in `/link_state`**: 0 until the first connection, and +1 every
  time the phase reaches `CONNECTED` -- from `CONNECTING`, `LINK_LOST`,
  `FAILED` or on adopting a stack -- which is always after the clock nodes
  were restarted on the port's clock, when there was a restart to do. It is
  counted in `_set`, the one place where a phase becomes what `/link_state`
  says, so no road to `CONNECTED` can forget it. A node that sees it
  **change** empties its time-derived state; the stop latch, the base mode,
  the work zeros, the tool and the route library are decisions and are never
  emptied -- they live in nodes that are not restarted precisely for that.
  Compare for a change, not for growth: a `link_manager` that restarts counts
  from 0 again.
- **The port's clock starts from the wall clock**: `sim_stack.sh up` starts
  Gazebo with `initial_sim_time:=$(date +%s)`, so each session stamps later
  than the one before and the buffers accept the new data instead of
  discarding it as old (`TF_OLD_DATA`). USB and WiFi will do the same by
  construction: the host bridge stamps with the wall clock.

## The ports

One module per port, with the same interface towards the common part:
`stack_sim.py` for the simulator, `stack_usb.py` and `stack_wifi.py` for the
real arm, both on `stack_arm.py`, which raises and watches `arm_stack.sh`'s
stack. The node never asks which port it is dealing with, it asks the stack.

**USB's option is the serial device**, by its `/dev/serial/by-id` link, with
its chip looked up by USB ids in `config/barc/link.env`; the default is the
first device of a known chip, and with none the port is not available.
**WiFi has one entry**: the network this machine is on, read from
NetworkManager, with the signal of its own link; it can be opened only when
it is the arm's network (`arm_network`, `ARM_NETWORK` in `link.env`) and this
machine holds the address the firmware sends its session to
(`AGENT_ADDRESS`). Nothing searches for the arm: the agent waits for it.

**SIM's option is the world**: every `*.sdf` in
`robotic_arm_external/barc/worlds/` (the folder is created if missing and
published in `folder`), and always `arm_world.sdf`, copied back from
`sim_gazebo`'s share if somebody deleted it. The list is re-read on
`~/rescan`, on entering `NO_PORT` and every `rescan_period` s while there;
`/link_state` is republished only if it changed. A `~/rescan` asked for leaves
one INFO line in `/ui/event_log` whether the list changed or not, "worlds: 2
in the folder; SIM list unchanged" (`summary()` of the stack: "serial devices:
1, 1 of a known chip" for USB, "WiFi network: ArmNet" for WiFi); the
periodic one does not.

`active_option` in `/link_state` is the option already resolved: opened with
the default, it says `arm_world.sdf`, not an empty string. `max_attempts`
travels in `/link_state` too, so the screen shows the real M of "attempt N
of M".

## Parameters

| Name | Default | |
|---|---|---|
| `initial_port` | `''` | `sim`, `usb` or `wifi` opens it at birth; a port that is not available is refused with its reason |
| `initial_option` | `''` | its option; empty = the default |
| `link_grace_sim` / `_usb` / `_wifi` | 5.0 / 3.0 / 10.0 | rung 1 of the ladder, s |
| `max_attempts` | 3 | relaunches of the ladder, in `LINK_LOST` and in a start that does not come up |
| `give_up_after` | 120.0 | s since the link was lost, or since the first failure of a start |
| `stack_timeout` | 120.0 | s for a stack to come up |
| `link_up_timeout` | 30.0 | s for `/link_ok` to turn true once the stack is ready and the watchdog is heard; past it the attempt failed |
| `check_rate` | 5.0 | Hz |
| `rescan_period` | 5.0 | s, while in `NO_PORT` |
| `worlds_folder` | `robotic_arm_external/barc/worlds` | via `barc.paths.external_path` |
| `sim_stack_cmd`, `restart_clock_cmd` | `scripts/barc/...` | the scripts it calls |

Output of everything it launches goes to `/tmp/arm_link_manager.log`,
appended, each run under a header with its local time and command line
(`== link_manager <ISO time>: .../sim_stack.sh up arm_world.sdf`);
`launch_barc.sh` empties it at every launch, like `/tmp/arm_launch.log`. The
stack's nodes (Gazebo, `move_group`) and the clock nodes log to
`/tmp/arm_launch.log`, with every other node.

## Running it

`stop.sh` takes it down with the rest. On its own, against a system already
up (it adopts the simulator if it is there):

```
ros2 run link_manager link_manager
ros2 topic echo /link_state --once
ros2 service call /link_manager/disconnect std_srvs/srv/Trigger
ros2 service call /link_manager/set_port barc_interfaces/srv/SetPort "{port: 1, option: ''}"
```
