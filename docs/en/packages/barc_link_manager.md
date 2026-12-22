> Spanish version: [../../es/packages/barc_link_manager.md](../../es/packages/barc_link_manager.md)
> Both files have the same structure; change them together.

# barc_link_manager

**Which port the arm is reached through, and in what phase that is.** The
program has three ports (the simulator, USB and WiFi) and this is the node that
knows which one is chosen and raises what stands behind it. It publishes that on
`/link_state`, latched, and every other part of the system learns about ports
from there and nowhere else.

It is the only node that starts and stops a port's stack: the simulator, and the
real arm's micro-ROS agent and trajectory server behind USB and WiFi. "Who
raised Gazebo" is answered with one name, the way "who moved the arm" is.

Why not the GUI: it is a peripheral and does not decide; a `--none` install
driven over ssh has to be able to connect too. Why not the watchdog: it judges
and does not execute, and a `ros2 launch` that hangs would stall its check loop.

## Files of the package

The package folder is `projects/barc/ros2_ws/src/barc_link_manager/`, and the
Python module is `barc_link_manager/` inside it. The node class is gathered from
partial classes (mixins), one per responsibility. They share the state of one
object, and each lists in its module docstring the node attributes it reads and
writes. Every function is described in the file it lives in.

| File | Responsibility |
|------|----------------|
| `link_manager_node.py` | The map of the node: header, imports, the class that gathers the mixins, its wiring (`__init__`: every parameter, publisher, subscription, service and client), the tick `_check` that hands each phase to its mixin, and `main`. |
| `readings.py` (`ReadingsMixin`) | What the node hears from the watchdog and `mode_manager`: `/link_ok` and its freshness, `/system_state`, `/node_heartbeat`. |
| `reporting.py` (`ReportingMixin`) | What the node says: `/link_state` (publish, change detection, the session count), its heartbeat state, and a refusal written once in `/ui/event_log`. |
| `rescan.py` (`RescanMixin`) | Which ports this machine offers: rescanning every stack, the periodic rescan in `NO_PORT`, `~/rescan`. |
| `clock_restart.py` (`ClockRestartMixin`) | The clock restart's protocol: the script's flags and exit codes, listening to `/clock`, asking an adopted stack's clock nodes for `use_sim_time`, telling the watchdog, the texts of the clock step. |
| `opening.py` (`OpeningMixin`) | Opening a port: the rules of `~/set_port`, the initial port, starting the stack, adopting a stack found up at birth. |
| `closing.py` (`ClosingMixin`) | Closing a port: `~/disconnect`, `DISCONNECTING` (drain, stack down, clock nodes back on the wall clock), entering `NO_PORT`. |
| `bringup.py` (`BringupMixin`) | `CONNECTING`: the steps down, up, ready, clock, beats; its `detail`; a start that fails (lower, wait, raise again); the exits to `CONNECTED` and `FAILED`. |
| `connected.py` (`ConnectedMixin`) | `CONNECTED`: watching for a loss, giving the planner the fitted tool (the `move_group` relaunch, the simulated arm spawned again), and `~/reset_world`. |
| `ladder.py` (`LadderMixin`) | `LINK_LOST` and `FAILED`: losing the link, the reconnection ladder by layers, the clock restart as a rung, giving up, a late arrival. |
| `processes.py` | The processes of a stack seen from outside ROS: launching detached with the log header, reading back a script's last useful line, process patterns, `move_action` visibility. |
| `stack_sim.py` | The SIM port: Gazebo's stack, the worlds list, `reset_world`, the spawn of the arm with its tool. States the interface every port module gives. |
| `stack_arm.py` | What USB and WiFi share: the micro-ROS agent and the wall-clock stack, judged through processes and fresh `/joint_states`. |
| `stack_usb.py` | The USB port: the serial devices and their chips. |
| `stack_wifi.py` | The WiFi port: the arm's network, read from NetworkManager. |
| `world_file.py` | Pure reading of a world file's objects: where each goes, whether it is static, how it is created again. No ROS, no Gazebo. |
| `launch/link_manager.launch.py` | The node alone, with `initial_port` and `initial_option`. |
| `launch/real_stack.launch.py` | The real stack beside the agent: `robot_state_publisher`, `move_group`, `arm_control`, each with a switch (`rsp`, `move_group`, `arm_control`). |
| `launch/sim_move_group.launch.py` | `move_group` alone, as the simulator's stack runs it. |
| `test/` | `test_world_objects.py` (the world file reader) and the flake8 check. |

## What it does, and only this

1. **Is the only one that knows which port is chosen and in what phase.** It
   publishes it on `/link_state`, latched, with the session number (see *One
   connection, one session*).
2. **Raises and lowers the port's stack**: `sim_stack.sh up|down` (Gazebo,
   `gz_ros2_control`, `robot_state_publisher`, the `/clock` bridge and
   `move_group`), and for USB and WiFi `arm_stack.sh up|down` (the micro-ROS
   agent, and `robot_state_publisher`, `move_group` and `arm_control`, the
   server of the trajectory action, on the wall clock).
3. **Restarts the two clock nodes** (`motion_controller`, `tool_manager`) on the
   port's clock after every connection, and on the wall clock after every
   disconnection (`restart_clock_nodes.sh sim|real`), telling the watchdog first
   with `expect_restart` (see *The clock restart*).
4. **Enforces the two rules**: a port is opened only from `NO_PORT`; a port is
   closed only with `motion_active` false, except in `LINK_LOST` and `FAILED`,
   where closing is always accepted.
5. **Watches what it raised**, at `check_rate`: the processes, the start-up
   progressing, `/link_ok`. From that come `CONNECTING`, `CONNECTED`,
   `LINK_LOST` and `FAILED`. In `LINK_LOST`, and when a start does not come up,
   it works its way back through the same port with the reconnection ladder,
   until it gets there, gives up, or somebody closes the port.
6. **Says which ports this machine can offer**, and why not the others.
7. **Starts by looking, not by assuming.** A stack found up at birth is adopted,
   never duplicated (see *Adopting a stack*). That is what lets a
   `link_manager` that dies and comes back leave the arm alone. The stacks are
   launched in their own session for the same reason.
8. **Gives the planner the fitted tool**: when `/execution_state` says
   `move_group` plans for another TCP, it relaunches `move_group` (see *Giving
   the planner the tool*).
9. **Puts the simulator's world back** on `~/reset_world`.

## What it does NOT do

It does not authorise or decide modes (`mode_manager`); does not judge faults or
raise alarms ([`system_watchdog`](barc_system_watchdog.md)); does not move the
arm and holds no client of `FollowJointTrajectory` or `MoveGroup`
(`motion_controller` is the only one); does not talk to the firmware; does not
know which peripheral asked (the door, `input_router`, hides that); and kills
nothing outside its stack (`stop.sh` is the only full stop). **It never resets
the P4**: `reset_p4.sh` is never called from an automatism.

## Who it reports to

| What | Through | Who reads it |
|---|---|---|
| Its STATE: port, phase, detail, what each port offers, the session, whether the planner is being reloaded | `/link_state`, latched | `mode_manager` (`NO_PORT` / `DISCONNECTED`, `TOOL_CHANGE`), `system_watchdog` (the phase, to forget the arm's session), `barc_gui` (the selector) |
| Its SYMPTOMS: `busy` while connecting, closing, waiting in `LINK_LOST` or relaunching `move_group` for the tool; `degraded` in `LINK_LOST` while it relaunches a piece of the open port that died | `/node_heartbeat`, via `barc_utils.heartbeat` | `system_watchdog`, which judges |
| What the operator should read | `/ui/event_log` | the interfaces |
| The answer to each request: accepted or refused, and why | `SetPort.message`, `Trigger.message` | `input_router`, which passes it on |

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/link_state` | `barc_interfaces/LinkState` | **Latched** (`TRANSIENT_LOCAL`, `RELIABLE`, `KEEP_LAST` 1), on every change. Carries `port`, `phase`, `attempt`, `max_attempts`, `detail`, `ports` (one `LinkPort` per port), `active_option`, `session` and `reloading`. `reloading` is true while `move_group` is relaunched for the fitted tool (and, in the simulator, the arm spawned again); the phase stays `CONNECTED`. |
| `/ui/event_log` | `barc_interfaces/EventLog` | What the operator should read, including every refusal. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | Its own. |

### Subscribes
| Topic | Type | Used for |
|-------|------|----------|
| `/link_ok` | `std_msgs/Bool` | The watchdog's verdict on the arm. A sample older than 2 s (`LINK_OK_MAX_AGE`) counts as false, and no fresh sample at all as "no watchdog". |
| `/system_state` | `barc_interfaces/SystemState` | **Latched.** `motion_active`. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | The clock restart waits for the clock nodes to beat again. |
| `/tool_state` | `barc_interfaces/ToolState` | **Latched.** The tool the clock restart puts back (`--tool=`). |
| `/execution_state` | `barc_interfaces/ExecutionState` | Only `model` and `model_detail`: whether `move_group` plans for the fitted tool (see *Giving the planner the tool*). |
| `/clock` | `rosgraph_msgs/Clock` | Best effort, only while the clock restart waits for it (`--clock-heard`). |
| `/joint_states` | `sensor_msgs/JointState` | Best effort, only while USB or WiFi is in use: whether the arm's samples arrive after the last start of the agent. |

### Services
| Service | Type | Purpose |
|---------|------|---------|
| `~/set_port` | `barc_interfaces/SetPort` | Open a port: `port` is `LinkState.SIM`, `USB` or `WIFI`; an empty `option` is the port's default. |
| `~/disconnect` | `std_srvs/Trigger` | Close the port. |
| `~/rescan` | `barc_interfaces/SetPort` | Look again at what `port` offers (`option` ignored). |
| `~/reset_world` | `std_srvs/Trigger` | Put the simulator's loose objects back as the world file says. Only with the simulator `CONNECTED`, nothing moving (`motion_active` false) and no tool change under way; otherwise refused with `only with the simulator connected`, `stop first` or `the tool is being changed: wait`. |

### Calls
| Service | Type | Purpose |
|---------|------|---------|
| `system_watchdog/expect_restart` | `std_srvs/Trigger` | Announces a deliberate restart. Called, never waited on. |
| `motion_controller/get_parameters`, `tool_manager/get_parameters` | `rcl_interfaces/GetParameters` | Only while adopting a stack: `use_sim_time` of the clock nodes that are up. |

Refusals, in `message`: `close the port first`, `wait: the port is closing`,
`unknown port: N`, the port's `unavailable_reason`, `world X does not exist`;
`stop first`, `no port is open` and `the port is already closing` for
`disconnect`; and `wait: adopting the stack` for both, during the first seconds
of an adoption. Every refusal is also written once to `/ui/event_log` by this
node ("connect refused: ...", "disconnect refused: ...", "rescan refused: ...",
"reset_world refused: ..."), and `input_router` does not repeat it.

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

**Opening SIM**: `sim_stack.sh up <world>` detached; `detail` at 1 Hz ("starting
Gazebo", "Gazebo up, waiting for move_action", "move_action up, waiting for the
controllers"). Once `move_action` is served, `/link_ok` is true and a `/clock`
message is heard: `expect_restart`, `restart_clock_nodes.sh sim`, `detail`
"setting the clock of the motion nodes"; once both clock nodes beat again:
`CONNECTED`. If the stack does not come up it is lowered and raised again, with
the ladder below; when the ladder is spent: `FAILED` with the reason of the last
attempt and the file that holds it (see *Why it failed, and where it is
written*), port still set, whatever came up left up.

**Opening USB or WiFi**: `arm_stack.sh up usb <device>` or `arm_stack.sh up wifi`
detached, which starts the micro-ROS agent on the serial device or on UDP, and
`robot_state_publisher`, `move_group` and `arm_control` on the wall clock.
`detail` follows the stack as it comes: "starting the micro-ROS agent", "agent
up, starting robot_state_publisher, move_group and arm_control", and then "agent
up, waiting for the arm's session". The agent is a server, and the session is
the firmware's to open. The stack is ready when its four pieces are up,
`move_action` is served and at least three `/joint_states` samples have arrived
after this start, the latest younger than 1 s (see "Why ready listens to
/joint_states itself" in `stack_arm.py`). With `/link_ok` true it runs
`expect_restart` and `restart_clock_nodes.sh real`: the port's clock is the wall
clock, and the clock nodes are restarted all the same, because opening is one
path for the three ports. `CONNECTED` comes once both beat again. An agent
waiting with no session is not a failure until `stack_timeout` is spent; then
the stack goes down and up again as one more attempt, and the last reason asks
what fits the port ("no session from the arm: is the arm on, and does it run the
firmware for the serial line?").

**A start that does not come up climbs the ladder too**, on every port. A stack
fails to come up for the same kind of reasons a link is lost (a controller
spawner that died while Gazebo was loading, an agent that fell while the arm
opened its session) and one more start is what brings it back. So a failure of
the stack itself (its script exited with an error, `stack_timeout` spent, a
piece of it found dead once its script is done, or the stack ready and
`/link_ok` still false after `link_up_timeout`, which is `move_action` served
and no `/joint_states`) is not `FAILED` at once:

1. the reason goes to `/ui/event_log` as a warning, and then "attempt N of M:
   relaunching the SIM stack" (or the USB or WiFi stack);
2. the stack is lowered (`sim_stack.sh down`, or `arm_stack.sh down`),
   `link_grace_<port>` x N is waited, and it is raised again from `up`, with
   `detail` "attempt N of M: <the step>" all the way;
3. at `max_attempts`, or `give_up_after` s after the first failure of this
   start, `FAILED` with the reason of the last attempt.

The watchdog missing, `motion_controller` not appearing and a failed clock
restart are not failures of the stack: relaunching it would not bring them, and
they go straight to `FAILED`.

With `initial_port` the stack starts at birth and the clock restart waits until
`motion_controller` exists (`detail` "waiting for motion_controller"), for it
alone: `tool_manager` is optional, the launcher starts it before
`motion_controller` when there is one, and the script restarts it only if it was
up. The wait has its own `stack_timeout`, counted from the moment the stack is
ready: "motion_controller did not appear in 120 s; its output is in
/tmp/arm_launch.log". A `motion_controller` that turns up later still counts
from `FAILED`.

**`/link_ok` comes from the watchdog, and `detail` says so.** While the stack is
ready and there is no fresh `/link_ok` at all, `detail` is "waiting for the
watchdog (/link_ok)"; "waiting for /joint_states" is for a watchdog that is
there and says false. The launcher starts the watchdog before this node, so on a
normal start the first one is not seen. A `stack_timeout` spent with the stack
ready and no watchdog fails as "the watchdog (system_watchdog) is not publishing
/link_ok; it writes to the launcher's terminal" (the watchdog is the one node
that does not log to `/tmp/arm_launch.log`), not as "the simulator did not come
up", and a late `/link_ok` is still listened for from `FAILED`.

### The clock restart

It is on the path of every connection: the desktop icon goes through it exactly
like Open in the selector, and the clock nodes are never started on simulated
time to skip it. Run alone, the script would spend most of its time on `ros2`
CLI calls that discover the graph from scratch. This node has a warm
participant, so it hands the script what it knows:

- `--warned`: it has just called `expect_restart` itself (if the service was
  there), so the script does not call it again: one "restart announced" in
  `/ui/event_log` per restart, not two. Closing does the same for
  `restart_clock_nodes.sh real`.
- `--tool=NAME`: the tool on `/tool_state`, read by subscription (empty means
  none), instead of the script reading it.
- `--clock-heard`: once everything else is ready, it listens to `/clock` for up
  to `CLOCK_LISTEN` (3 s; `detail` "waiting for /clock") and passes this on the
  first message, which cannot be a stale publisher or an unfinished discovery.
  Not heard in that time, the script runs without it and waits for `/clock`
  itself, exit 3 and the retries below included. The subscription exists only
  for that wait: `/clock` runs at the simulator's rate.

Whatever it does not know the script finds out by itself: the flags save time,
they never change the outcome.

**The clock restart is retried when nobody is heard on `/clock`.** A fresh
Gazebo can take longer than one wait to publish its first `/clock`.
`restart_clock_nodes.sh sim` waits for a `/clock` message before touching
anything (up to 3 tries of 10 s each) and exits 3, having touched nothing, if
none arrives. The node then runs it up to `CLOCK_TRIES` (3) times, telling the
watchdog again each time, and `detail` says why and which run it is ("clock:
nobody publishes /clock, try 2 of 3"). Only when they are spent does it fail,
with the reason after the fixed prefix: "could not set the clock of the motion
nodes: nobody publishes /clock (3 tries)". The other failures of the clock
restart are not retried: the nodes were killed and did not come back
("... motion_controller or tool_manager did not start: <the script's last
line>"), or came back and do not beat (30 s, `BEATS_TIMEOUT`: "... no heartbeat
from motion_controller after the restart"). None of them is listened for from
`FAILED`: the stack is fine, so "arriving late" would be true at once.

### Closing

`DISCONNECTING` with `port` = NONE and "closing the SIM port" in `detail`;
`expect_restart`; `sim_stack.sh down` (`arm_stack.sh down` for USB and WiFi,
which lets go of the serial device); `restart_clock_nodes.sh real --warned`,
ALWAYS, because closing mirrors opening; `NO_PORT`. While it lasts `set_port` is
refused. A failed `real` is a warning on `/ui/event_log` with the script's own
last line ("the motion nodes did not come back on the wall clock: ..."), and the
port closes anyway.

### Why it failed, and where it is written

What the scripts this node runs say goes to `/tmp/arm_link_manager.log`, and only
the NODES they start (Gazebo, `move_group`, the clock nodes) write to
`/tmp/arm_launch.log`. Every failure carries its reason and names the right file:

| Where it stopped | `detail` |
|---|---|
| `sim_stack.sh up` exited 2 | "the simulator did not come up: sim_stack.sh exited with 2: world X does not exist; its output is in /tmp/arm_link_manager.log" |
| `sim_stack.sh up` exited with anything else | "the simulator did not come up: sim_stack.sh exited with N: <its last useful line>; its output is in /tmp/arm_link_manager.log" |
| `stack_timeout` spent waiting (script still running, or up and not ready), a piece found dead once the script is done, or `link_up_timeout` spent with the stack ready and `/link_ok` false | "the simulator did not come up in 120 s: <the missing piece>; Gazebo's and move_group's output is in /tmp/arm_launch.log"; the piece is "Gazebo is not up", "move_group is not up", "no move_action" or "move_action up and no /joint_states" |
| `restart_clock_nodes.sh` exited 1 | as in the clock restart above: its last line, and this file |
| `arm_stack.sh up` exited with an error | "the arm's stack did not come up: arm_stack.sh exited with N: <its last useful line>; its output is in /tmp/arm_link_manager.log": 2 no such device, 3 the agent is not built, 4 a chip not in `link.env`, 5 the device, the UDP port or the place is taken by something else (the script's header) |
| `stack_timeout` spent on USB or WiFi | "the arm's stack did not come up in 120 s: <the missing piece>", which is the agent ("its output is in /tmp/arm_agent.log"), `robot_state_publisher`, `move_group` or `arm_control` ("their output is in /tmp/arm_launch.log"), `move_action`, "the arm's session is open and /joint_states is not arriving", or "no session from the arm: <the question for that port>; the agent's output is in /tmp/arm_agent.log" |

For USB and WiFi the three files are `/tmp/arm_link_manager.log` for what
`arm_stack.sh` says, `/tmp/arm_agent.log` for the agent (whether the arm opened a
session is read there), and `/tmp/arm_launch.log` for `robot_state_publisher`,
`move_group` and `arm_control`.

"Its last useful line" is read back from the log by `processes.reason()`: the
`Popen` remembers where its own output starts, reading stops at the next
launch's header, and a log the script quotes after its own words (a line ending
in "log:") is left out.

### The reconnection ladder in `LINK_LOST`

By layers:

1. **Wait** `link_grace_<port>` (5 s SIM, 3 s USB, 10 s WiFi). If `/link_ok`
   comes back: `CONNECTED`, nothing touched ("link recovered").
2. **Diagnose and repair the layer.** Processes alive and no data: "simulator
   paused?" (SIM) or "agent up, waiting for the arm's session" (USB, WiFi), keep
   waiting, relaunch nothing. A paused simulator and a hung one look the same,
   and closing the port is what clears a hang; the firmware pings the agent and
   opens its session again by itself. `move_group` dead: relaunch `move_group`
   alone (`sim_move_group.launch.py`), and say `degraded` in the heartbeat. Gazebo
   dead: `expect_restart` in the same tick it is seen, then `sim_stack.sh down` +
   `up <world>` + `restart_clock_nodes.sh sim`, because a fresh `/clock` is born.
   A dead process is repaired at once: waiting does not bring it back. On USB and
   WiFi a dead agent, `robot_state_publisher`, `move_group` or `arm_control` is
   relaunched alone (`arm_stack.sh up` again, which starts only what is missing),
   with `degraded` in the heartbeat. The arm has no `/clock`, so nothing there is
   ever the clock source dying. A relaunched agent counts as back only when
   `/joint_states` samples arrive that came after the relaunch: the graph keeps
   the dead agent's publisher for a while, and the watchdog's `/link_ok` stays
   true for a moment after the last sample.
3. **Count the attempt** ("attempt N of M: ..."), waiting grace x attempt between
   attempts. A relaunched Gazebo whose clock restart failed is back with a
   `/clock` the clock nodes never moved to: when `/link_ok` returns that is NOT
   "link recovered" but one more attempt, which runs the clock restart again.
   Only a clock restart that ends well goes to `CONNECTED`.
4. **Give up** at `max_attempts` or `give_up_after`: `FAILED` "no answer over
   <port>; close the port and try another", stack left up; or, if what is missing
   is the clock restart, the clock failure with its reason. A late `/link_ok`
   still counts and goes to `CONNECTED`; there are no retries from `FAILED`. A
   late arrival on a clock nobody moved to yet goes back to `CONNECTING` for the
   clock restart, with a fresh count of `CLOCK_TRIES`.

### Giving the planner the tool

`move_group`'s model ends at a `tcp` link built, when it starts, from the tool
`tool_manager` last wrote down (`barc_utils.fitted`; `sim_move_group.launch.py`
and `real_stack.launch.py` read it). A tool changed with the port open therefore
reaches the planner only through another `move_group`. While `CONNECTED`, when
`/execution_state` has said `MODEL_STALE` for 1.5 s (`RELOAD_AFTER`) and nothing
is moving, this node stops `move_group` (killed after `RELOAD_KILL_AFTER`, 10 s,
if it does not go) and starts it again through the stack's `repair_part()`, the
same relaunch as rung 2 above, done on purpose. In the simulator, if the arm
Gazebo holds carries another tool than the fitted one, the arm is spawned again
too (`sim_respawn.launch.py`), where it was. It is not a loss of the link: the
phase stays `CONNECTED`, the session does not change, `reloading` in
`/link_state` is true while it lasts, and what tells everybody is
`mode_manager`'s `TOOL_CHANGE`. Up to `RELOAD_TRIES` (2) tries per tool; a
relaunch that fails or does not finish in `stack_timeout` is a `LINK_LOST` of
kind part.

"Gazebo dead" means its **server** (`gz sim -s`, or `gz sim server` from a launch
that brings both), never its window (`gz sim -g`, opened by `gazebo_gui.sh`).
Plain `gz sim` would also match the window, and with the window open and the
server dead the ladder would take the dead source of `/clock` for a paused
simulator and relaunch nothing until it gave up. `processes.PATTERN_GZ_SERVER` is
a copy of the one in `projects/barc/scripts/nodes_common.sh`, which `is_sim_up`
uses for the same question.

The ladder never moves the arm: an emergency stop latched when the link was lost
stays latched underneath and shows again on reconnecting.

## Adopting a stack

A stack found up at birth has two stories behind it that look the same from
here: this node died and came back, with the clock nodes on the stack's clock
since the connection that raised it; or the stack was raised by hand
(`sim_stack.sh up`) or survived a partial stop, and then the launcher starts the
clock nodes on the wall clock, always. Going straight into `CONNECTED` is right
for the first and, for the second, would leave `motion_controller` on wall time
next to a simulated `move_group`, where every plan fails. So:

1. `/link_state` says `CONNECTING`, "adopting the SIM stack found up", at once,
   and for up to 3 s (`ADOPT_WINDOW`), until the first `/link_ok` sample,
   `set_port` and `disconnect` are refused with "wait: adopting the stack". A
   disconnect accepted in that window would be overwritten by the adoption (port
   NONE with the stack up).
2. With `/link_ok`: "ready", which waits for `motion_controller` as above and
   then asks the clock nodes that are up for `use_sim_time`, asynchronously (up
   to 5 s, `ASK_TIMEOUT`). All of them already on the port's clock:
   `CONNECTED`, nobody restarted, because a clock restart there would take
   `motion_controller` down in the middle of whatever it was doing. Anything
   else, or no answer: the clock restart, as on any connection.
3. With a `/link_ok` that says false: `LINK_LOST`, with the clock still pending,
   so the ladder asks and restarts the same way when the link comes back. No
   sample at all in the 3 s is a watchdog not publishing yet, which is what
   happens on an adoption at the launcher's start, and goes on to "ready" too,
   which waits for it ("waiting for the watchdog (/link_ok)"), rather than
   logging "link lost" and "link recovered" with nothing lost.

The real arm's stack is adopted the same way: the agent on one transport, with
`robot_state_publisher` and `move_group` carrying the real stack's mark
(`barc_stack:=real`, from `real_stack.launch.py`) and `arm_control` up, is that
port's stack. For USB the device is the one the running agent has open, so a
relaunch of the agent opens it again.

## One connection, one session

**A connection is a session; what depends on time is emptied with it, what is a
decision survives it.**

The nodes that are not restarted with the port (`barc_gui`, `mode_manager`,
`system_watchdog`) keep state derived from time across connections: a tf buffer,
RViz's clock, the last joints and the last arm fault seen. Another port is
another clock under them. Two pieces keep them coherent:

- **`session` in `/link_state`**: 0 until the first connection, and +1 every
  time the phase reaches `CONNECTED` (from `CONNECTING`, `LINK_LOST`, `FAILED`
  or on adopting a stack), which is always after the clock nodes were restarted
  on the port's clock, when there was a restart to do. It is counted in `_set`,
  the one place where a phase becomes what `/link_state` says, so no road to
  `CONNECTED` can forget it. A node that sees it **change** empties its
  time-derived state; the stop latch, the base mode, the work zeros, the tool and
  the routine library are decisions and are never emptied: they live in nodes
  that are not restarted precisely for that. Compare for a change, not for
  growth: a `link_manager` that restarts counts from 0 again.
- **The port's clock starts from the wall clock**: `sim_stack.sh up` starts
  Gazebo with `initial_sim_time:=$(date +%s)`, so each session stamps later than
  the one before and the buffers accept the data instead of discarding it as
  old. The real arm has no `/clock`; its ports run on the wall clock.

## The ports

Three ports, one program: the simulator, and the real arm over a serial line
(USB) or over its own WiFi network. What stands behind each:

| Port | Its stack | Its option | Its clock |
|---|---|---|---|
| SIM | `sim_stack.sh`: Gazebo with `gz_ros2_control`, `robot_state_publisher`, the `/clock` bridge, `move_group` | the world | simulated, from Gazebo |
| USB | `arm_stack.sh up usb <device>`: the micro-ROS agent on the serial device, `robot_state_publisher` with the plain URDF, `move_group`, `arm_control` | the serial device | the wall clock |
| WiFi | `arm_stack.sh up wifi`: the same, with the agent on UDP | the network this machine is on | the wall clock |

**The module contract.** One module per port, with the same interface towards the
common part: `stack_sim.py` for the simulator, `stack_usb.py` and `stack_wifi.py`
for the real arm, both on `stack_arm.py`, which raises and watches
`arm_stack.sh`'s stack. The node never asks which port it is dealing with, it
asks the stack. The interface is listed in full in `stack_sim.py`'s header; in
short, a port module gives:

- `port`, `key`, `name`, `clock`: its `LinkState` constant, the suffix of its
  parameters (`link_grace_<key>`), its name for the operator, and the argument
  for `restart_clock_nodes.sh` (`sim` or `real`);
- `grace`: rung 1 of the ladder;
- `entry()`, `rescan()`, `summary()`: what it offers, as a `LinkPort` for
  `/link_state`; looking again, saying whether it changed; and one line of what
  was found, for `/ui/event_log`;
- `option_error(option)`, `label(option)`: why an option cannot be opened (empty
  if it can), and what an empty option resolves to;
- `up(option)`, `down()`, `repair_part()`: the stack's own script, detached;
- `alive()`, `check()`, `ready(node)`: the whole stack up (to adopt it); what died
  (`ok`, `part` for a piece that can be relaunched alone, `clock` for the source
  of `/clock`); and whether it serves what motion needs;
- `progress(node)`, `silent_detail`, `why_failed(...)`: what `detail` says while
  connecting, while alive and silent, and when the stack never came up, with the
  file that holds the reason.

**USB's option is the serial device**, by its `/dev/serial/by-id` link, which
survives replugging, with its chip looked up by USB ids in the `SERIAL_CHIPS`
table of `projects/barc/config/link.env`: the baud rate and the line flags go
with the chip and are never chosen. The default is the first device of a known
chip; a device whose chip is not in the table is listed in grey (its rate is
unknown), and with none of a known chip the port is not available, with what was
found as the reason.

**WiFi has one entry, and the network is the system's.** The arm's controller is
the access point of its own network (`arm_network`, by default `ARM_NETWORK` in
`link.env`), and joining it is the operating system's business, done in its own
network settings: this node reads which network this machine is on from
NetworkManager (`nmcli`) and never joins, leaves or scans. The entry shows that
one network with the signal of this machine's own link to the access point, in
dBm; the list is republished only when the signal moves by 6 dB or more or
anything else changes. The help line says which network this machine is on. The
entry is available when it is the arm's network and this machine holds the
agent's address there; otherwise it is in grey with the reason ("this PC is on
'Home', not on 'ArmNet'"), and `set_port` is refused with the same words. A
rescan reads NetworkManager again.

**The firmware carries the agent's address.** The session is opened by the
firmware, towards a fixed address and UDP port written in its own build
configuration: the address the access point hands to the first machine that
joins, and the port the agent listens on. `link.env` holds the same two values
(`AGENT_ADDRESS`, `AGENT_UDP_PORT`) so the two ends cannot disagree unnoticed:
`arm_stack.sh` starts the agent on that port, and this node checks the address
before opening. Nothing searches for the arm: the agent waits for it, and a
machine that holds another address would wait for a session that goes somewhere
else.

**SIM's option is the world**: every `*.sdf` in the worlds folder (created if
missing and published in `folder`), and always `arm_world.sdf`, copied back from
`barc_gazebo`'s share if somebody deleted it. A world with an include whose file
is not found is listed in grey with the include named, and opening it is
refused. The list is re-read on `~/rescan`, on entering `NO_PORT` and every
`rescan_period` s while there; `/link_state` is republished only if it changed. A
`~/rescan` asked for leaves one INFO line in `/ui/event_log` whether the list
changed or not, "worlds: 2 in the folder; SIM list unchanged" (the stack's
`summary()`: "serial devices: 1, 1 of a known chip" for USB, "WiFi network:
ArmNet" for WiFi); the periodic one does not.

`active_option` in `/link_state` is the option already resolved: opened with the
default, it says `arm_world.sdf`, not an empty string. `max_attempts` travels in
`/link_state` too, so the screen shows the real M of "attempt N of M".

**`~/reset_world`** puts the simulator's loose objects back. Gazebo is asked which
models it has; every one but the arm and the file's static ones is removed (the
file's loose objects and whatever was added by hand or from Gazebo's window), and
the file's objects are created again where the file puts them (`world_file.py`
reads it), in one call. Removing and creating, not moving, so a cube put back
while sliding starts at rest. The static ones of the file are only moved back in
place. The simulator keeps running and the arm is untouched.

## Trying USB and WiFi without the arm

A test firmware for the arm's controller board (an ESP32-P4) speaks the
controller's side of both ports with no motors and no encoders. It opens the
micro-ROS session and executes trajectories the way the real controller does:
`arm_control` feeds its ring, it plays the samples and reports the sample it
plays as its joint states, so the model on the screen follows the planned path.
It is the **`mock` variant of the central's firmware**, in
`projects/barc/firmware/central`, whose
[README](../../../projects/barc/firmware/central/README.md) has what it speaks
and how to build and flash it.

**One build for both ports**, chosen at boot: the board pings the agent on USB
for 10 s, and with no answer raises its access point and goes over WiFi; the
choice holds until the board resets.

| Port | Transport | Network |
|---|---|---|
| USB | micro-ROS serial on the board's USB-UART bridge (a CH343, `1a86:55d3`), 921600 baud | none |
| WiFi | micro-ROS UDP to `192.168.4.2:8888` | the board is the access point `ArmNet`; it also restarts on a UDP packet to port 9999, the one `reset_p4.sh wifi` sends |

A board already married to one port does not answer on the other: reset it
(`reset_p4.sh usb` or `wifi`, or its button) with BARC's port of choice open (the
firmware README's *The connection protocol*).

It speaks as node `barc_link_mock`, the default of `arm_control`'s
`firmware_node`: `/joint_states` (25 Hz), `/estop_button`, `~/exec_status`,
`~/firmware_info`, `/arm_fault` (`FAULT_NONE` at session start), the encoders,
the tool's ports and the console, and it takes the trajectory, the stops, the
drivers' mask, the zeros, the tool's configuration and outputs, and
`~/test_knob`, the test scenarios: 1 drop the next chunk, 2 run the ring dry now,
3 press or release the physical stop, 4 publish no status for 3 s. Its
`/estop_button` is repeated at 2 Hz and on a change; a real button is reported on
change, latched (see [`barc_system_watchdog`](barc_system_watchdog.md)).

With it the whole path can be exercised: USB and WiFi open, the watchdog stops
simulating the button and its services refuse, an agent killed with SIGKILL is
`LINK_LOST` and then `CONNECTED` again through the ladder alone, and the arm
moves (goals, jog, routines, pause, stop, the failures of the ring). How
`arm_control` carries the orders is in [`barc_arm_control`](barc_arm_control.md).

## Parameters

| Name | Default | Unit and notes |
|---|---|---|
| `initial_port` | `''` | `sim`, `usb` or `wifi` opens it at birth; a port that is not available is refused with its reason |
| `initial_option` | `''` | its option; empty is the default |
| `link_grace_sim` / `link_grace_usb` / `link_grace_wifi` | 5.0 / 3.0 / 10.0 | s, rung 1 of the ladder |
| `max_attempts` | 3 | count, relaunches of the ladder, in `LINK_LOST` and in a start that does not come up |
| `give_up_after` | 120.0 | s since the link was lost, or since the first failure of a start |
| `stack_timeout` | 120.0 | s for a stack to come up, and for `motion_controller` to appear |
| `link_up_timeout` | 30.0 | s for `/link_ok` to turn true once the stack is ready and the watchdog is heard; past it the attempt failed |
| `check_rate` | 5.0 | Hz, the tick |
| `rescan_period` | 5.0 | s, while in `NO_PORT` |
| `worlds_folder` | `worlds` inside BARC's data folder | path; the data folder is `$BARC_DATA_DIR`, else `$XDG_DATA_HOME/barc`, else `~/.local/share/barc` (`barc_utils.paths.data_path`) |
| `arm_network` | `ARM_NETWORK` in `projects/barc/config/link.env` (`ArmNet`) | the network the arm opens; WiFi can be opened only on it |
| `restart_clock_cmd`, `sim_stack_cmd`, `arm_stack_cmd` | `restart_clock_nodes.sh`, `sim_stack.sh`, `arm_stack.sh` in `projects/barc/scripts/` | the scripts it calls |

The rest of what USB and WiFi need is not a parameter: the serial chips, the
agent's UDP port and address are facts of the firmware, read from
`projects/barc/config/link.env` through `barc_utils.link_env`, the same file
`arm_stack.sh` sources. Without that file both ports are not available, and the
reason says it cannot be read.

Output of everything it launches goes to `/tmp/arm_link_manager.log`, appended,
each run under a header with its local time and command line
(`== link_manager <ISO time>: .../sim_stack.sh up arm_world.sdf`);
`launch_barc.sh` empties it at every launch, like `/tmp/arm_launch.log`. The
stack's nodes (Gazebo, `robot_state_publisher`, `move_group`, `arm_control`) and
the clock nodes log to `/tmp/arm_launch.log`, with every other node; the
micro-ROS agent logs to `/tmp/arm_agent.log`.

## Running it

`launch_barc.sh` starts it with `ros2 run barc_link_manager link_manager`, passing
`initial_port` when a port is asked for, and `stop.sh` takes it down with the
rest. On its own, against a system already up (it adopts the stack if it is
there):

```
ros2 launch barc_link_manager link_manager.launch.py
ros2 launch barc_link_manager link_manager.launch.py initial_port:=sim initial_option:=arm_world.sdf
ros2 topic echo /link_state --once
ros2 service call /link_manager/disconnect std_srvs/srv/Trigger
ros2 service call /link_manager/set_port barc_interfaces/srv/SetPort "{port: 1, option: ''}"
ros2 service call /link_manager/set_port barc_interfaces/srv/SetPort "{port: 2, option: ''}"   # USB, the default device
ros2 service call /link_manager/set_port barc_interfaces/srv/SetPort "{port: 3, option: ''}"   # WiFi
ros2 service call /link_manager/reset_world std_srvs/srv/Trigger
```

Tests: `colcon test --packages-select barc_link_manager`.
