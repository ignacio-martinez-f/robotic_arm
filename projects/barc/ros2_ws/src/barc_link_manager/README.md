# barc_link_manager

**Which port the arm is reached through, and in what phase that is.** The
program has three ports -- the simulator, USB and WiFi -- and this is the node
that knows which one is chosen and raises what stands behind it. It publishes
that on `/link_state`, latched, and every other part of the system learns
about ports from there and nowhere else.

It is the only node that starts and stops a port's stack: the simulator, and
the real arm's micro-ROS agent and trajectory server behind USB and WiFi. "Who raised Gazebo" is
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
   `sim_stack.sh`: the micro-ROS agent, and robot_state_publisher, move_group
   and arm_control (the server of the trajectory action) on the wall clock.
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
| Its SYMPTOMS: `busy` while connecting or closing, `degraded` when a piece of its stack died while `CONNECTED` | `/node_heartbeat`, via `barc_utils.heartbeat` | `system_watchdog`, which judges |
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
| `/execution_state` | `barc_interfaces/ExecutionState` | read, only `model`: whether `move_group` plans for the fitted tool (see *Giving the planner the tool*) |
| `/clock` | `rosgraph_msgs/Clock` | read, best effort, only while the clock restart waits for it (`--clock-heard`) |
| `/joint_states` | `sensor_msgs/JointState` | read, best effort, only while USB or WiFi is in use: whether the arm's samples arrive after the last start of the agent |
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

**Opening USB or WiFi**: `arm_stack.sh up usb <device>` or `arm_stack.sh up
wifi` detached, which starts the micro-ROS agent on the serial device or on
UDP, and `robot_state_publisher`, `move_group` and `arm_control` (the
trajectory server) on the wall clock. `detail` follows the stack as it comes:
"starting the micro-ROS agent", "agent up, starting robot_state_publisher,
move_group and arm_control", and then "agent up, waiting for the arm's
session" -- the agent is a server, and the session is the firmware's to open.
The stack is ready when its four pieces are up,
`move_action` is served and `/joint_states` samples arrive that came after
this start (see "Why ready listens to /joint_states itself" in
`stack_arm.py`); with `/link_ok` true it is `expect_restart`,
`restart_clock_nodes.sh real` -- the port's clock is the wall clock, and the
clock nodes are restarted all the same, because opening is one path for the
three ports -- and `CONNECTED` once both beat again. With the arm on and
the firmware for that transport, `CONNECTED` comes some 12 s after Open. An
agent waiting with no session is not a failure until `stack_timeout` is
spent; then the stack goes down and up again as one more attempt, and the
last reason asks what fits the port ("no session from the arm: is the arm
on, and does it run the firmware for the serial line?").

**A start that does not come up climbs the ladder too**, on every port. A
stack fails to come up for the same kind of reasons a link is lost -- a
controller spawner that died while Gazebo was loading, an agent that fell
while the arm opened its session -- and one more start is what brings it
back. So a failure of the stack itself (its script exited with an error,
`stack_timeout` spent, a piece of it found dead once its script is done, or
the stack ready and `/link_ok` still false after `link_up_timeout`, which is
`move_action` served and no `/joint_states`) is not `FAILED` at once:

1. the reason goes to `/ui/event_log` as a warning, and then "attempt N of M:
   relaunching the SIM stack" (or the USB or WiFi stack);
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
`detail`; `expect_restart`; `sim_stack.sh down` (`arm_stack.sh down` for USB
and WiFi, which lets go of the serial device); `restart_clock_nodes.sh real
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
| `arm_stack.sh up` exited with an error | "the arm's stack did not come up: arm_stack.sh exited with N: <its last useful line>; its output is in /tmp/arm_link_manager.log" -- 2 no such device, 3 the agent is not built, 4 a chip not in `link.env`, 5 the device, the UDP port or the place taken by something else (its header) |
| `stack_timeout` spent on USB or WiFi | "the arm's stack did not come up in 120 s: <the missing piece>", which is the agent ("its output is in /tmp/arm_agent.log"), `robot_state_publisher`, `move_group` or `arm_control` ("their output is in /tmp/arm_launch.log"), `move_action`, or "no session from the arm: <the question for that port>; the agent's output is in /tmp/arm_agent.log" |

For USB and WiFi the three files are `/tmp/arm_link_manager.log` for what
`arm_stack.sh` says, `/tmp/arm_agent.log` for the agent (each `up` under a
header with its time and transport: whether the arm opened a session is read
there), and `/tmp/arm_launch.log` for `robot_state_publisher`, `move_group`
and `arm_control`.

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
   repaired at once: waiting does not bring it back. On USB and WiFi:
   processes alive and no data is "agent up, waiting for the arm's session",
   and nothing is relaunched -- the firmware pings the agent and opens its
   session again by itself; a dead agent, `robot_state_publisher`,
   `move_group` or `arm_control` is relaunched alone (`arm_stack.sh up` again,
   which starts only what is missing), with `degraded` in the heartbeat. The arm has no
   `/clock`, so nothing there is ever the clock source dying. A relaunched
   agent counts as back only when `/joint_states` samples arrive that came
   after the relaunch: the graph keeps the dead agent's publisher for a while,
   and the watchdog's `/link_ok` stays true for a second after the last
   sample.
3. **Count the attempt** ("attempt N of M: ..."), waiting grace x attempt
   between attempts. A relaunched Gazebo whose clock restart failed is back
   with a `/clock` the clock nodes never moved to: when `/link_ok` returns
   that is NOT "link recovered" but one more attempt, which runs the clock
   restart again. Only a clock restart that ends well goes to `CONNECTED`.
4. **Give up** at `max_attempts` or `give_up_after`: `FAILED` "no answer over
   SIM; close the port and try another" (USB, WiFi), stack left up -- or, if what is
   missing is the clock restart, the clock failure with its reason. A late
   `/link_ok` still counts and goes to `CONNECTED`; there are no retries from
   `FAILED`. A late arrival on a clock nobody moved to yet goes back to
   `CONNECTING` for the clock restart, with a fresh count of `CLOCK_TRIES`:
   the runs spent before the failure do not eat into it.

**Giving the planner the tool.** `move_group`'s model ends at a `tcp` link
built, when it starts, from the tool `tool_manager` last wrote down
(`barc_utils.fitted`; `sim_move_group.launch.py` and `real_stack.launch.py`
read it). A tool changed with the port open therefore reaches the planner only
through a new `move_group`. While `CONNECTED`, when `/execution_state` has said
`MODEL_STALE` for 1.5 s and nothing is moving, this node stops `move_group` and
starts it again through the stack's `repair_part()`, the same relaunch as rung
2 above, done on purpose: nothing else of the stack is touched. It is not a
loss of the link: the phase stays `CONNECTED`, the session does not change, and
what tells everybody is `mode_manager`'s TOOL_CHANGE. Up to two tries per tool.

"Gazebo dead" means its **server** (`gz sim -s`, or `gz sim server` from a
launch that brings both), never its window (`gz sim -g`, opened by
`gazebo_gui.sh`). Plain `gz sim` would also match the window, and with the
window open and the server dead the ladder would take the dead source of
`/clock` for a paused simulator and relaunch nothing until it gave up.
`processes.PATTERN_GZ_SERVER` is a copy of the one in
`projects/barc/scripts/nodes_common.sh`, which `is_sim_up` uses for the same question.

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

The real arm's stack is adopted the same way: the agent on one transport,
with `robot_state_publisher` and `move_group` carrying the real stack's mark
(`real_stack.launch.py`) and `arm_control` up, is that port's stack, and for USB the device is the
one the running agent has open, so a relaunch of the agent opens it again.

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
  the work zeros, the tool and the routine library are decisions and are never
  emptied -- they live in nodes that are not restarted precisely for that.
  Compare for a change, not for growth: a `link_manager` that restarts counts
  from 0 again.
- **The port's clock starts from the wall clock**: `sim_stack.sh up` starts
  Gazebo with `initial_sim_time:=$(date +%s)`, so each session stamps later
  than the one before and the buffers accept the new data instead of
  discarding it as old (`TF_OLD_DATA`). Over USB and WiFi the arm's
  `/joint_states` carry the firmware's own stamps, and its clock starts again
  when it restarts. A restart drops the link, and the session that follows
  it empties those buffers.

## The ports

Three ports, one program: the simulator, and the real arm over a serial line
(USB) or over its own WiFi network. What stands behind each:

| Port | Its stack | Its option | Its clock |
|---|---|---|---|
| SIM | `sim_stack.sh`: Gazebo with `gz_ros2_control`, `robot_state_publisher`, the `/clock` bridge, `move_group` | the world | simulated, from Gazebo |
| USB | `arm_stack.sh up usb <device>`: the micro-ROS agent on the serial device, `robot_state_publisher` with the plain URDF, `move_group`, `arm_control` | the serial device | the wall clock |
| WiFi | `arm_stack.sh up wifi`: the same, with the agent on UDP | the network this machine is on | the wall clock |

**The module contract.** One module per port, with the same interface
towards the common part: `stack_sim.py` for the simulator, `stack_usb.py` and
`stack_wifi.py` for the real arm, both on `stack_arm.py`, which raises and
watches `arm_stack.sh`'s stack. The node never asks which port it is dealing
with, it asks the stack. The interface is listed in full in `stack_sim.py`'s
header; in short, a port module gives:

- `port`, `key`, `name`, `clock`: its `LinkState` constant, the suffix of its
  parameters (`link_grace_<key>`), its name for the operator, and the
  argument for `restart_clock_nodes.sh` (`sim` or `real`);
- `grace`: rung 1 of the ladder;
- `entry()`, `rescan()`, `summary()`: what it offers, as a `LinkPort` for
  `/link_state`; looking again, saying whether it changed; and one line of
  what was found, for `/ui/event_log`;
- `option_error(option)`, `label(option)`: why an option cannot be opened
  (empty if it can), and what an empty option resolves to;
- `up(option)`, `down()`, `repair_part()`: the stack's own script, detached;
- `alive()`, `check()`, `ready(node)`: the whole stack up (to adopt it); what
  died (`ok`, `part` for a piece that can be relaunched alone, `clock` for
  the source of `/clock`); and whether it serves what motion needs;
- `progress(node)`, `silent_detail`, `why_failed(...)`: what `detail` says
  while connecting, while alive and silent, and when the stack never came
  up, with the file that holds the reason.

**USB's option is the serial device**, by its `/dev/serial/by-id` link, which
survives replugging, with its chip looked up by USB ids in the
`SERIAL_CHIPS` table of `projects/barc/config/link.env`: the baud rate and the line
flags go with the chip and are never chosen. The default is the first device
of a known chip; a device whose chip is not in the table is listed in grey
(its rate is unknown), and with none of a known chip the port is not
available, with what was found as the reason.

**WiFi has one entry, and the network is the system's.** The arm's
controller is the access point of its own network (`arm_network`, by default
`ARM_NETWORK` in `link.env`), and joining it is the operating system's
business, done in its own network settings: this node reads which network
this machine is on from NetworkManager (`nmcli`) and never joins, leaves or
scans. The second row shows that one network with the signal of this
machine's own link to the access point -- which, with the arm as the access
point, is the arm's signal -- in dBm; the help line says which network this
machine is on. The entry is available when it is the arm's network and this
machine holds the agent's address there; otherwise it is in grey with the
reason ("this PC is on 'Home', not on 'ArmNet'"), Open stays dim, and a
`connect wifi` is refused with the same words. ↻ reads NetworkManager
again.

**The firmware carries the agent's address.** The session is opened by the
firmware, towards a fixed address and UDP port written in its own build
configuration: the address the access point hands to the first machine that
joins, and the port the agent listens on. `link.env` holds the same two
values (`AGENT_ADDRESS`, `AGENT_UDP_PORT`) so the two ends cannot disagree
unnoticed: `arm_stack.sh` starts the agent on that port, and this node checks
the address before opening. Nothing searches for the arm: the agent waits
for it, and a machine that holds another address would wait for a session
that goes somewhere else.

**SIM's option is the world**: every `*.sdf` in
`~/.local/share/barc/worlds/` (the folder is created if missing and
published in `folder`), and always `arm_world.sdf`, copied back from
`barc_gazebo`'s share if somebody deleted it. The list is re-read on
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

## Trying USB and WiFi without the arm

A test firmware for the arm's controller board (an ESP32-P4) speaks the
controller's side of both ports with no motors and no encoders. It opens the
micro-ROS session, and it executes trajectories the way the real controller
does: `arm_control` feeds its ring, it plays the samples with its own clock
and reports the sample it plays as its joint states, so the model on the
screen follows the planned path. It is the **`mock` variant of the central's
firmware**, in this repository: `projects/barc/firmware/central`, whose
README has what it speaks and how to build and flash it. It speaks contract
version 2, and it is the contract's reference on the firmware side.

**One build for both ports**, chosen at boot: the board looks for the agent
on USB for 10 s, and with no answer raises its access point and goes over
WiFi; the choice holds until the board resets.

| Port | Transport | Network |
|---|---|---|
| USB | micro-ROS serial on the board's USB-UART bridge (a CH343, `1a86:55d3`), 921600 baud; nothing else goes out on that line | none |
| WiFi | micro-ROS UDP to `192.168.4.2:8888` | the board is the access point `ArmNet` (192.168.4.1); it also restarts on a UDP packet to port 9999, the one `reset_p4.sh wifi` sends |

So a board already married to one port does not answer on the other: reset
it (`reset_p4.sh usb` or `wifi`, or its button) with BARC's port of choice
open (`firmware/central/README.md`, *The connection protocol*).

It speaks as node `barc_link_mock`, the default of `arm_control`'s
`firmware_node`: `/joint_states` (the sample being played, and before the
first trajectory a slow sine of ±0.3 rad each, stamped on this machine's
time), `/estop_button`, `~/exec_status`, `~/firmware_info`, `/arm_fault`
(`FAULT_NONE` at session start, and no fault after it), the encoders, the
tool's ports and the console, and it takes the trajectory, the stops, the
drivers' mask, the zeros, the tool's configuration and outputs, and
`~/test_knob`, the test scenarios: 1 drop the next chunk, 2 run the ring dry
now, 3 press or release the physical stop, 4 publish no status for 3 s.

The host's emergency stop reaches it as `Estop`, from `arm_control`: it stops
the playback within one period, without the ramp, reports `stop` and
`drives` J2, J3 and J5 only, and drops every chunk until the release, and
scenario 3 does the same as the physical button. It has no drives to cut:
the drivers' masks follow the firmware's own rules (`main/drives.c`, the
same the `hw` variant will use) and are only reported. Its arming checklist
fails only on a latched stop. (A firmware with motors brakes every joint at
its maximum deceleration first and then cuts all but J2, J3 and J5:
`projects/barc/firmware/PLAN.md`.) Its session loop is the real firmware's:
it pings the agent until it answers, creates its entities, and destroys and
creates them again when the agent stops answering, so a relaunched agent or
a reset board brings the session back by itself; the ring and its playback
outlive the session.

It began as a project of its own outside the repository,
`~/pruebas/barc_link_mock`, with one build per transport and contract
version 1 (a bool `energised` for the drives); the measurements below and in
`arm_control`'s README were taken with that one. The central's `mock`
variant replaces it as the reference: same node name, same topics, plus
version 2.

With it the whole path can be exercised. USB and WiFi open (12 to 15 s from
Open to `CONNECTED`), `/joint_states` flows at 25 Hz and the model moves on
the screen, the watchdog stops simulating the button and its services
refuse, and an agent killed with SIGKILL is `LINK_LOST` within 0.2 s and
`CONNECTED` again 3 to 6 s later, through the ladder alone. And the arm
moves: goals, jog, routines, a pause in the middle of a move, stop, and the
failures of the ring, with `arm_control`'s README holding the measurements.

The value repeated at 2 Hz is the test firmware's shortcut: a real button is
reported on change, latched (see `system_watchdog`'s README).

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
| `worlds_folder` | `~/.local/share/barc/worlds` | via `barc_utils.paths.data_path` |
| `arm_network` | `ARM_NETWORK` in `projects/barc/config/link.env` (`ArmNet`) | the network the arm opens; WiFi can be opened only on it |
| `sim_stack_cmd`, `arm_stack_cmd`, `restart_clock_cmd` | `projects/barc/scripts/...` | the scripts it calls |

The rest of what USB and WiFi need is not a parameter: the serial chips, the
agent's UDP port and address are facts of the firmware, read from
`projects/barc/config/link.env` through `barc_utils.link_env`, the same file `arm_stack.sh`
sources. Without that file both ports are not available, and the reason
says it cannot be read.

Output of everything it launches goes to `/tmp/arm_link_manager.log`,
appended, each run under a header with its local time and command line
(`== link_manager <ISO time>: .../sim_stack.sh up arm_world.sdf`);
`launch_barc.sh` empties it at every launch, like `/tmp/arm_launch.log`. The
stack's nodes (Gazebo, `robot_state_publisher`, `move_group`, `arm_control`) and the clock
nodes log to `/tmp/arm_launch.log`, with every other node; the micro-ROS agent
logs to `/tmp/arm_agent.log`.

## Running it

`stop.sh` takes it down with the rest. On its own, against a system already
up (it adopts the simulator if it is there):

```
ros2 run barc_link_manager link_manager
ros2 topic echo /link_state --once
ros2 service call /link_manager/disconnect std_srvs/srv/Trigger
ros2 service call /link_manager/set_port barc_interfaces/srv/SetPort "{port: 1, option: ''}"
ros2 service call /link_manager/set_port barc_interfaces/srv/SetPort "{port: 2, option: ''}"   # USB, the default device
ros2 service call /link_manager/set_port barc_interfaces/srv/SetPort "{port: 3, option: ''}"   # WiFi
```
