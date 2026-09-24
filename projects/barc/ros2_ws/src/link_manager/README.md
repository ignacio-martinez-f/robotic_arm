# link_manager

**Which port the arm is reached through, and in what phase that is.** The
program has three modes of operation, one per port — the simulator, USB and
WiFi — and this is the node that knows which one is chosen and raises what
stands behind it. It publishes that on `/link_state`, latched, and every other
part of the system learns about ports from there and nowhere else.

It is the only node that starts and stops an executor: the simulator today,
the micro-ROS agent in phase 5. "Who raised Gazebo" is answered with one name,
the way "who moved the arm" is.

Why not the GUI: it is a peripheral and does not decide; a `--ninguno` install
driven over ssh has to be able to connect too. Why not the watchdog: it judges
and does not execute, and a `ros2 launch` that hangs would stall its check
loop.

## What it does, and only this

1. **Is the only one that knows which port is chosen and in what phase.** It
   publishes it on `/link_state`, latched, with the session number (see
   "One connection, one session" below).
2. **Raises and lowers the port's stack**: `sim_stack.sh up|down` (later
   `agent.sh`), and with it Gazebo, gz_ros2_control, robot_state_publisher,
   the `/clock` bridge and move_group, or the agent.
3. **Restarts the two clock nodes** (`motion_controller`, `tool_manager`) on
   the port's clock after every connection, and on the wall clock after every
   disconnection (`restart_clock_nodes.sh sim|real`), telling the watchdog
   first with `expect_restart` — once, and handing the script what it
   already knows so it asks for nothing over the CLI (see "The clock
   restart, short" below).
4. **Enforces the two rules**: a port is opened only from `NO_PORT`; a port is
   closed only with `motion_active` false — except in `LINK_LOST` and
   `FAILED`, where closing is always accepted (nothing ROS can see is moving).
5. **Watches what it raised**, at `check_rate` (5 Hz): the processes, the
   start-up progressing, `/link_ok`. From that come `CONNECTING`, `CONNECTED`,
   `LINK_LOST` and `FAILED`; in `LINK_LOST` it works its way back through the
   same port with the ladder below, until it gets there, gives up or somebody
   closes the port.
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
(the gate, `input_router`, hides that); and kills nothing outside its stack
(`stop.sh` is still the only full stop). **It never resets the P4**:
`reset_p4.sh` is never called from an automatism.

## Who it reports to

| What | Through | Who reads it |
|---|---|---|
| Its STATE: port, phase, detail, what each port offers, the session | `/link_state`, latched | `mode_manager` (NO PORT / DISCONNECTED), `barc_gui` (the selector) |
| Its SYMPTOMS: `busy` while connecting or closing, `degraded` when a piece of its stack died while `CONNECTED` | `/node_heartbeat`, via `barc.heartbeat` | `system_watchdog`, which judges |
| What the operator should read | `/ui/event_log` | the interfaces |
| The answer to each request: accepted or refused, and why | `SetPort.message`, `Trigger.message` | `input_router`, which passes it on |

## Interfaces

| | Type | |
|---|---|---|
| `/link_state` | `barc_interfaces/LinkState` | published, TRANSIENT_LOCAL + RELIABLE + KEEP_LAST 1, on every change |
| `/ui/event_log` | `barc_interfaces/EventLog` | published |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | published (and read: C4 waits for the clock nodes to beat again) |
| `/link_ok` | `std_msgs/Bool` | read; a sample older than 2 s counts as false, and no fresh sample at all as "no watchdog" |
| `/system_state` | `barc_interfaces/SystemState` | read, latched QoS, for `motion_active` |
| `/tool_state` | `barc_interfaces/ToolState` | read, latched QoS: the tool C3 puts back (`--herramienta=`) |
| `/clock` | `rosgraph_msgs/Clock` | read, best effort, only while C3 waits for it (`--clock-oido`) |
| `~/set_port` | `barc_interfaces/SetPort` | open a port: `port` = `LinkState.SIM/USB/WIFI`, `option` empty = the default |
| `~/disconnect` | `std_srvs/Trigger` | close the port |
| `~/rescan` | `barc_interfaces/SetPort` | look again at what `port` offers (`option` ignored) |
| `/system_watchdog/expect_restart` | `std_srvs/Trigger` | called, never waited on |

Refusals, in `message`: `cierra el puerto primero`, `espera: se está cerrando
el puerto`, `puerto desconocido: N`, the port's `unavailable_reason`, `no
existe el mundo X`; `para primero` and `no hay puerto abierto` for
`disconnect`; and `espera: adoptando la pila` for both, during the first
seconds of an adoption. Every refusal is also written once to `/ui/event_log` by
this node, "connect rechazado: ...", "disconnect rechazado: ...", "rescan
rechazado: ...", and `input_router` does not repeat it.

## Phases

```
NO_PORT --set_port--> CONNECTING --stack up, /link_ok, clock nodes back--> CONNECTED
                          |                                                  |
                          +--stack never came up,--> FAILED    /link_ok lost or a piece died
                             or C3 spent its tries    ^                      v
                                                      +--- ladder spent -- LINK_LOST
any phase but NO_PORT --disconnect--> DISCONNECTING (port already NONE) --> NO_PORT
```

**Opening SIM** (C0-C4): `sim_stack.sh up <world>` detached; `detail` at 1 Hz
("Gazebo en pie, esperando move_action"...); once `move_action` is served and
`/link_ok` is true, and a `/clock` message is heard: `expect_restart`,
`restart_clock_nodes.sh sim`, `detail` "ajustando el reloj de los nodos de
movimiento"; once both clock nodes beat again: `CONNECTED`. If the stack does
not come up: `FAILED` with the reason and the file that holds it (E-11, see
"Why it failed, and where it is written" below), port still set, whatever came
up left up. With
`initial_port` the stack starts at birth and the clock restart waits until
`motion_controller` exists (`detail` "esperando a motion_controller") — for
it alone: `tool_manager` is optional, the launcher starts it before
`motion_controller` when there is one, and the script restarts it only if it
was up. Waiting for both left `--sin-herramienta` in `CONNECTING` forever (E-08
of the selector audit). The wait has its own `stack_timeout`, counted from the
moment the stack is ready: "motion_controller no apareció en 120 s; su salida,
en /tmp/arm_launch.log", and a `motion_controller` that turns up later still
counts from `FAILED`.

**`/link_ok` comes from the watchdog, and `detail` says so** (E-09). While
the stack is ready and there is no fresh `/link_ok` at all, `detail` is
"esperando al vigilante (/link_ok)"; "esperando /joint_states" is kept for a
watchdog that is there and says false. It used to say "esperando
/joint_states" for 9-15 s on every start from the icon, with `/joint_states`
already flowing, because the launcher started the watchdog last; it now
starts it before this node. A `stack_timeout` spent with the stack ready and
no watchdog fails as "el vigilante (system_watchdog) no publica /link_ok;
escribe en la terminal del lanzador" (the watchdog is the one node that does
not log to `/tmp/arm_launch.log`), not as "el simulador no levantó", and a late `/link_ok` is still listened
for from `FAILED`.

**The clock restart, short** (E-10). C3 is on the path of every connection:
the icon goes through it exactly like Abrir in the selector (D6), and the
clock nodes are never started on simulated time to skip it. It cost about
20 s, mostly waiting on `ros2` CLI calls that discover the graph from
scratch (`sim_stack.sh` stops the daemon) and on fixed sleeps. This node has
a warm participant, so it hands the script what it knows:

- `--avisado`: it has just called `expect_restart` itself (if the service
  was there), so the script does not call it again — one "reinicio
  anunciado" in `/ui/event_log` per restart, not two. Closing does the same
  for `restart_clock_nodes.sh real`.
- `--herramienta=NAME`: the tool on `/tool_state`, read by subscription
  (empty = none), instead of the script's `echo --once`.
- `--clock-oido`: once everything else is ready, it listens to `/clock` for up
  to `CLOCK_LISTEN` (3 s; `detail` "esperando /clock") and passes this on the
  first message, which cannot be a stale publisher or an unfinished discovery.
  Not heard in that time, the script runs without it and waits for `/clock`
  itself, exit 3 and the retries below included. The subscription exists only
  for that wait: `/clock` runs at the simulator's rate.

Whatever it does not know the script finds out as before. The script also
polls every 0.2 s for the two nodes to be gone instead of sleeping 5 s.

**The clock restart (C3) is retried when nobody is heard on `/clock`.**
`restart_clock_nodes.sh sim` waits for a `/clock` MESSAGE before touching
anything (up to 3 x 10 s) and exits 3, having touched nothing, if none
arrives. It used to count publishers with `ros2 topic info --spin-time 3`,
which said 0 in 2 of 12 checks with `/clock` published, and that was a
`FAILED` with a healthy stack and no way back but Cerrar and Abrir (E-01 of
the selector audit). Exit 3 is now retryable: C3 runs up to 3 times
(`CLOCK_TRIES`), telling the watchdog again each time, and `detail` says why
and which run it is ("reloj: nadie publica /clock, intento 2 de 3"). Only
when they are spent does it fail, with the reason after the fixed prefix:
"no se pudo ajustar el reloj de los nodos de movimiento: nadie publica
/clock (3 intentos)". The other failures of C3 are not retried — the nodes
were killed and did not come back ("... no arrancaron:
restart_clock_nodes.sh salió con 1: NO arrancaron: tool_manager (mira
/tmp/arm_launch.log); su salida, en /tmp/arm_link_manager.log"), or came back and do not beat ("... sin latido de
motion_controller tras el reinicio") — and none of them is listened for
from `FAILED`: the stack is fine, so "arriving late" would be true at once.

**Closing** (P1-P4): `DISCONNECTING` with `port` = NONE and "cerrando el
puerto SIM" in `detail`; `expect_restart`; `sim_stack.sh down`;
`restart_clock_nodes.sh real --avisado`, ALWAYS; `NO_PORT`. While it lasts `set_port`
is refused. A failed `real` is a warning on `/ui/event_log` with the script's
own last line ("los nodos de movimiento no volvieron en reloj de pared:
restart_clock_nodes.sh salió con 1: ...; su salida, en
/tmp/arm_link_manager.log"), and the port closes anyway.

**Why it failed, and where it is written** (E-11 of the selector audit).
`detail` used to say "el simulador no levantó; mira /tmp/arm_launch.log", and
the script's account was not there: what the scripts this node runs say goes
to `/tmp/arm_link_manager.log`, and only the NODES they start (Gazebo,
`move_group`, the clock nodes) write to `/tmp/arm_launch.log`. Now every
failure carries its reason and names the right file:

| Where it stopped | `detail` |
|---|---|
| `sim_stack.sh up` exited 2 | "el simulador no levantó: sim_stack.sh salió con 2: el mundo X no existe; su salida, en /tmp/arm_link_manager.log" |
| `sim_stack.sh up` exited with anything else | "el simulador no levantó: sim_stack.sh salió con N: <its last useful line>; su salida, en /tmp/arm_link_manager.log" |
| `stack_timeout` spent waiting (script still running, or up and not ready) | "el simulador no levantó en 120 s: <the missing piece>; la salida de Gazebo y move_group, en /tmp/arm_launch.log"; the piece is "Gazebo no está en pie", "move_group no está en pie", "sin move_action" or "move_action en pie y sin /joint_states" |
| `restart_clock_nodes.sh` exited 1 | as in C3 above: its last line, and this file |

"Its last useful line" is read back from the log by `procesos.motivo()`: the
Popen remembers where its own output starts, reading stops at the next launch's
header, and a log the script quotes after its own words (`sim_stack.sh`'s
timeout ends with "... El log:" and twenty lines of Gazebo) is left out.

**The ladder in `LINK_LOST`** (D12, by layers):

1. **Wait** `link_grace_<port>` (5 s SIM, 3 s USB, 10 s WiFi). If `/link_ok`
   comes back: `CONNECTED`, nothing touched ("enlace recuperado").
2. **Diagnose and repair the layer**. Processes alive and no data: "¿simulador
   en pausa?", keep waiting, relaunch nothing (a paused simulator and a hung
   one look the same; closing the port is what clears a hang). move_group
   dead: relaunch move_group alone (`sim_move_group.launch.py`), and say
   `degraded` in the heartbeat. Gazebo dead: `expect_restart` in the same tick
   it is seen, then `sim_stack.sh down` + `up <world>` +
   `restart_clock_nodes.sh sim` — a new `/clock` is born. A dead process is
   repaired at once: waiting does not bring it back.
3. **Count the attempt** ("intento N de M: ..."), waiting grace x attempt
   between attempts. A relaunched Gazebo whose clock restart failed is back
   with a `/clock` the clock nodes never moved to: when `/link_ok` returns
   that is NOT "enlace recuperado" but one more attempt, which runs C3 again
   (E-20). Only a C3 that ends well goes to `CONNECTED`.
4. **Give up** at `max_attempts` or `give_up_after`: `FAILED` "sin respuesta
   por SIM; cierra el puerto y prueba otro", stack left up — or, if what is
   missing is the clock restart, the clock failure with its reason. A late
   `/link_ok` still counts and goes to `CONNECTED`; there are no retries from
   `FAILED`. A late arrival on a clock nobody moved to yet goes back to
   `CONNECTING` for C3, with a fresh count of `CLOCK_TRIES`: the runs spent
   before the failure do not eat into it.

"Gazebo dead" means its **server** (`gz sim -s`, or `gz sim server` from a
launch that brings both), never its window (`gz sim -g`, opened by
`gazebo_gui.sh`). The pattern used to be plain `gz sim`, which matched the
window too: with the window open and the server dead the stack looked alive
and silent, the ladder said "¿simulador en pausa?" and relaunched nothing
until it gave up (E-14). `procesos.PATRON_GZ_SERVIDOR` is a copy of the one in
`scripts/barc/nodos_comun.sh`, which `esta_activo_sim` uses for the same
question.

The ladder never moves the arm: an emergency stop latched when the link was
lost stays latched underneath and shows again on reconnecting.

## Adopting a stack

A stack found up at birth has two stories behind it that look the same from
here (E-13 of the selector audit): this node died and came back, with the
clock nodes on the stack's clock since the connection that raised it; or the
stack was raised by hand (`sim_stack.sh up`) or survived a partial stop, and
then the launcher starts the clock nodes on the wall clock, always. Adopting
straight into `CONNECTED` was right for the first and, for the second, left
`motion_controller` on wall time next to a simulated `move_group`, where every
plan fails. Now:

1. `/link_state` says `CONNECTING`, "adoptando la pila de SIM en pie", at once,
   and for up to 3 s — until the first `/link_ok` sample — `set_port` and
   `disconnect` are refused with "espera: adoptando la pila". A disconnect in
   that window used to be overwritten by the adoption (port NONE with the
   stack up, E-21), and a `~/rescan` published a message with no phase and
   took the node down (E-22).
2. With `/link_ok`: "ready", which waits for `motion_controller` as above and
   then asks the clock nodes that are up for `use_sim_time`, asynchronously
   (up to 5 s). All of them already on the port's clock: `CONNECTED`, nobody
   restarted — a clock restart there would take `motion_controller` down in
   the middle of whatever it was doing. Anything else, or no answer: C3, as
   on any connection.
3. With a `/link_ok` that says false: `LINK_LOST`, as before, with the clock
   still pending, so the ladder asks and restarts the same way when the link
   comes back. No sample at all in the 3 s is a watchdog not publishing yet —
   what happens on an adoption at the launcher's start, which used to read
   "enlace perdido" and "enlace recuperado" with nothing lost — and goes on
   to "ready" too, which waits for it ("esperando al vigilante (/link_ok)").

## One connection, one session

**A connection is a session; what depends on time is emptied with it, what is
a decision survives it** (D16 of the protocol note).

The nodes that are not restarted with the port — `barc_gui`, `mode_manager`
— keep state derived from time across connections: a tf buffer, RViz's
clock, the last joints and the last arm fault seen. A new port is a new clock
under them. Two pieces keep them coherent:

- **`session` in `/link_state`**: 0 until the first connection, and +1 every
  time the phase reaches `CONNECTED` — from `CONNECTING`, `LINK_LOST`,
  `FAILED` or on adopting a stack — which is always after the clock nodes
  were restarted on the port's clock, when there was a restart to do. It is
  counted in `_set`, the one place where a phase becomes what `/link_state`
  says, so no road to `CONNECTED` can forget it. A node that sees it
  **change** empties its time-derived state; the stop latch, the base mode,
  the work zeros, the tool and the route library are decisions and are never
  emptied — they live in nodes that are not restarted precisely for that
  (D6). Compare for a change, not for growth: a `link_manager` that restarts
  counts from 0 again.
- **The port's clock starts from the wall clock**: `sim_stack.sh up` starts
  Gazebo with `initial_sim_time:=$(date +%s)`, so each session stamps later
  than the one before and the buffers accept the new data instead of
  discarding it as old (`TF_OLD_DATA`). USB and WiFi already do: the host
  bridge stamps with the wall clock.

## The ports

One module per port, with the same interface towards the common part:
`stack_sim.py` for the simulator; `stack_pendiente.py` for USB and WiFi until
phase 5, published as not available with "pendiente: agente y puente de host,
fase 5". The node never asks which port it is dealing with, it asks the
stack.

**SIM's option is the world**: every `*.sdf` in
`robotic_arm_external/barc/worlds/` (the folder is created if missing and
published in `folder`), and always `arm_world.sdf`, copied back from
`sim_gazebo`'s share if somebody deleted it. The list is re-read on
`~/rescan`, on entering `NO_PORT` and every `rescan_period` s while there;
`/link_state` is republished only if it changed. A `~/rescan` asked for leaves one
INFO line in `/ui/event_log` whether the list changed or not, "mundos: 2 en
la carpeta; lista de SIM sin cambios" (`summary()` of the stack: "puertos
serie: N", "brazos en la red: N" for the others); the periodic one does not.

`active_option` in `/link_state` is the option already resolved: opened with
the default, it says `arm_world.sdf`, not an empty string. `max_attempts`
travels in `/link_state` too, so the screen shows the real M of "intento N
de M".

## Parameters

| Name | Default | |
|---|---|---|
| `initial_port` | `''` | `sim` opens it at birth (usb/wifi are refused with their reason) |
| `initial_option` | `''` | its option; empty = the default |
| `link_grace_sim` / `_usb` / `_wifi` | 5.0 / 3.0 / 10.0 | rung 1 of the ladder, s |
| `max_attempts` | 3 | |
| `give_up_after` | 120.0 | s since the link was lost |
| `stack_timeout` | 120.0 | s for a stack to come up |
| `check_rate` | 5.0 | Hz |
| `rescan_period` | 5.0 | s, while in `NO_PORT` |
| `worlds_folder` | `robotic_arm_external/barc/worlds` | via `barc.rutas.external_path` |
| `sim_stack_cmd`, `restart_clock_cmd` | `scripts/barc/...` | the scripts it calls |

Output of everything it launches goes to `/tmp/arm_link_manager.log`,
appended, each run under a header with its local time and command line
(`== link_manager 2026-09-23T20:49:05-03:00: .../sim_stack.sh up
arm_world.sdf`); `launch_barc.sh` empties it at every launch, like
`/tmp/arm_launch.log`. The stack's nodes (Gazebo, `move_group`) and the clock
nodes log to `/tmp/arm_launch.log`, with every other node.

## Running it

`stop.sh` takes it down with the rest. On its own, against a system already
up (it adopts the simulator if it is there):

```
ros2 run link_manager link_manager
ros2 topic echo /link_state --once
ros2 service call /link_manager/disconnect std_srvs/srv/Trigger
ros2 service call /link_manager/set_port barc_interfaces/srv/SetPort "{port: 1, option: ''}"
```
