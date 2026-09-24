# barc_interfaces

Message, service and action definitions shared by the simulator's application
nodes. **Definitions only** — no nodes, no logic. Every application node depends
on this package so they all speak the same vocabulary and can be written and
tested independently of one another.

## The channels

Motion reaches the arm through two deliberately separate channels, because a
destination and an increment are not the same kind of request.

| Channel | Carrier | Used for |
|---------|---------|----------|
| **Goals** | `MoveToPosition` action | one destination: joints, pose, or a stored waypoint |
| **Jog** | `JogStep` topic | small increments while an operator holds a direction |
| **Routes** | `ExecuteRoute` action + `SetPlayback` | play back a stored route, with transport controls |
| **Commands** | services | mode, reference frame, work space, teaching, routes, tools |
| **State** | `SystemState`, `ExecutionState`, `PlaybackState`, `ToolState`, `EventLog` | what is allowed, what is happening |
| **Health** | `Heartbeat`, `ArmFault`, `Alarm`, `ActiveAlarms` | who is alive, and what the arm says is wrong |
| **Input** | `ControllerBindings` | what each control on a peripheral does right now |

A goal is planned, executed and reported on. A jog is throwaway: no plan, no
result, and losing one is invisible. Folding them together would give both a
cancellation policy and a latency budget that suits neither.

## The state is reported, not granted

`SystemState.mode` is what the arm is **doing**, not a permission handed out in
advance — `Idle` / `Run` / `Jog` on a CNC, not a mode an operator selects.
`ExecutionState` is how it gets there: `motion_controller` publishes what it is
executing, because it is the only node that can know, and the reported state
follows.

`base_mode` is what the system returns to when that ends. **Read that, not
`mode`, to decide what to show**: jogging inside a teaching session honestly
reports `JOG` for as long as the arm moves, and an interface keyed on `mode`
would tear its teach panel down on every nudge of the stick.

## Health travels two ways, and they are not the same

`Heartbeat` is about the SOFTWARE: it is the only way to tell an idle node from
a wedged one, since both are alive in `ps`. It doubles as the channel by which
nodes report symptoms — they report, `system_watchdog` judges, `mode_manager` is
told.

`ArmFault` is about the MACHINE, and it carries the name of a fault rather than
the measurement behind it. The thresholds are firmware policy: the firmware
holds the sensor and has to act whether or not ROS is listening, so a tilt limit
in a ROS parameter would be a second opinion that is wrong exactly when it
matters.

## Why jog is a topic of increments

A velocity command has to be kept alive. If the link drops, the arm keeps moving
until a watchdog notices. An increment carries no state to keep alive: if the
next message never arrives, the arm simply stops where it is. Sent fast enough,
a run of small steps reads as continuous motion.

`motion_controller` **discards** steps that arrive while one is still running.
Queueing them would keep the arm moving after the stick is released, which is
the exact failure this design avoids.

## Absolute and relative are the same field

`JogStep.header.frame_id` and `MoveToPosition.pose.header.frame_id` select the
reference frame:

- `base_link` — absolute, aligned with the world
- `end_efector` — relative, along the tool axis
- a tool frame — follows whatever tool is fitted

TF does the conversion, so fitting a different tool changes how the sticks
behave without touching a node. `SetReferenceFrame` is how an operator picks it.

## Modes, and the two ways to stop

```
IDLE         the base state: holding position, all three kinds on offer
JOG          incremental steps, bounded by the operator's gesture
MOVE         single destinations, the arm travels on its own
AUTO         a stored route is running
TEACH        the one session state: asked for, and left, deliberately

ARRIVED      the last goal got there       a short hold, then IDLE
UNREACHABLE  the last goal did not         a short hold, then IDLE

ESTOP        a stop somebody ASKED for     -> rearm
ALARM        a fault the system DETECTED   -> clear_alarm
```

IDLE authorises **everything**; it is the state work starts from, not a state
where nothing may happen. What refuses work is an estop, a blocking alarm, a
dead link, or one of the two holds.

JOG and MOVE are separate because their risk differs, not just their name. In
jog the arm moves only while the gesture is held, so travel is bounded by the
operator's hand; in move it is given a destination and goes there on its own.

`ARRIVED` and `UNREACHABLE` are the end of a goal, held for a moment so that it
can be read. **They authorise nothing while they last**, which is what makes the
sign true rather than decorative: an interface saying "it arrived" while the
system still accepts orders would be lying about the only thing worth knowing
before pressing a button. `UNREACHABLE` is a warning and not a fault —
`alarm_cause` stays `ALARM_NONE` — and `ExecutionState.last_end` is what tells
them apart, which is why that field exists.

`ESTOP` and `ALARM` differ in who called it. A stop was requested, so rearming
is the operator's decision. An alarm means something is wrong, and clearing it
without fixing the cause would paper over the fault — so whatever detected it
raises it again on the next check. An alarm outranks a stop: while one is
active, mode changes are refused and `rearm` redirects to `clear_alarm`.

`SetPlayback`'s **STOP is not an estop**. It is an operating decision: end this
route, decelerate normally, go back to idle. Routing the everyday stop through
the emergency path would have the operator rearming several times a day, and a
rearm that happens routinely stops meaning anything.

## `estop_latched` is a state, not `estop_hw || estop_sw`

`SystemState` carries three booleans about the stop, and the trap is assuming
the first is derived from the other two. It is not, in `mode_manager` or
anywhere else.

| field | what it is | what clears it |
|---|---|---|
| `estop_latched` | **the stop itself** | only `rearm`, and only once `estop_hw` is false |
| `estop_hw` | the physical button, mirrored from the arm | releasing the button. ROS never writes it |
| `estop_sw` | asked for from a screen or the pendant | `rearm`, including a `rearm` that then refuses |

Either source raises the latch; neither lowers it. So the ordinary state of a
stop somebody has already untwisted is **`hw` false, `sw` false, `latched`
true**, mode ESTOP, `status_message` *"boton liberado; rearma para continuar"*.
Anybody recomputing `hw || sw` from these reads "safe" in exactly the state that
demands a rearm.

**`rearm` while the button is still down refuses, and clears `estop_sw` on the
way out** — the software half is not left standing when it is not what is
holding the arm — then says *"el paro fisico sigue activo: libera el boton de
emergencia en el brazo"*. A screen that could clear a physical latch would
report a ready machine with the mushroom pressed. `rearm` also refuses while a
**blocking** alarm stands, redirecting to `clear_alarm`; a `NOTICE` does not
count, because a severity that restricts nothing must not restrict this either.

**Read `estop_latched`.** It is the one that answers "may the arm move".

## `authorised_source` says less than its name suggests

It carries the kind of source the current **state** implies, looked up in
`SOURCE_FOR_MODE` in `mode_manager`. JOG, MOVE and TEACH all map to
`SOURCE_GUI`, so a jog done with the pendant travels as `SOURCE_GUI`, ARRIVED
and UNREACHABLE fall through to `SOURCE_NONE`, and **`SOURCE_JOY` is emitted by
nobody in this workspace**.

The arbitration between the pendant and the screen is real and it works, but it
lives in `input_router._owner` — last active source wins, and holds the arm for
`owner_hold` after the last step — and it never leaves that node, which is also
the only one that can see which peripheral is being touched. Nor could this
field carry it as things stand: `TriggerAction` has no origin field, so every
action arriving through `~/ui_action` is one and the same claimant, pendant
buttons included.

Nothing reads the field today. Treat it as reserved: making it true means giving
requests an origin and having `input_router` publish who holds the arm, and the
constants are kept as they are so the numbers are still free when that happens.

## Constants that are defined and deliberately not used

A frozen constant is not dead code. It stays numbered so nothing recycles the
value, and the definition keeps the units and the meaning that were worked out
once and would have to be worked out again.

| Frozen | Where | Since |
|---|---|---|
| `JogStep.SPACE_CYLINDRICAL`, `SPACE_SPHERICAL` | `motion_controller` refuses a step written in either | 2026-08-30 |
| `Waypoint.COORD_CYLINDRICAL`, `COORD_SPHERICAL` | a route holding one is rejected when it loads | 2026-08-30 |
| `MoveToPosition.COORD_CYLINDRICAL`, `COORD_SPHERICAL` | `motion_controller` refuses the goal as an unknown coordinate system | 2026-08-30 |
| `MoveToPosition.PATH_CIRC` | the button is greyed out in `barc_gui`, `input_router` refuses `circ:`, `motion_controller` returns `ERROR_NO_PLAN` | 2026-08-31 |

The first three rows are the **six curvilinear constants**, frozen together on
one date and for one reason: three coordinate systems in every layer multiply
the cost of every change to the one layer anybody uses, and the system does not
have a beta yet. All three definitions carry the note in the file itself; the
long version is in `motion_controller`'s `CONGELADO` block — conversions, goals
and route points, and the bench measurement that says why none of it was
deleted: `move cyl:320,30,400` landed at (0.277, 0.161, 0.399) against
(0.277, 0.160, 0.400) worked out by hand. The jog half is in `input_router`'s.

**The net is `motion_controller`, not the vocabulary**, and the difference
matters to anybody deciding whether a frozen space can still arrive. What was
taken away is text: `input_router` dropped the `rho`, `phi`, `r` and `theta`
axes from the jog it parses, and the `cyl`/`sph` prefixes from `move`. Steps
from a peripheral are a different path — `_on_peripheral_jog` republishes the
`JogStep` it received on `/jog_step` without reading `msg.space` — and
`gamepad_driver` still cycles all four spaces on its B button, so a pad left in
cylindrical does emit frozen steps. They die at `motion_controller` with *"las
coordenadas curvilineas estan congeladas"*, which is the refusal that has to
stay: read as cartesian, a `d_rho` becomes a `dx` and the arm goes somewhere
else.

`PATH_CIRC` is a different case and worth knowing before planning work around
it: the arc is **implemented and measured** — 20.5 mm of sagitta where 20.7 were
due — and it is refused anyway, because from the rest posture J5 sits at zero,
the wrist loses an axis, and no arc comes out of there. A path that fails
exactly where the arm starts is not offered. The three refusals are marked
alike, so unfreezing is lifting all three.

## The two work-space numbers that have to agree

`SystemState.WORK_SPACES` is 3 and the array at the end of the same file is
`bool[3] work_space_set`. **That 3 is written twice**, because a `.msg` array
size cannot take a constant, and nothing checks it at build time or at run time.

Raising one alone gives a space that can be selected and whose "is it marked"
does not fit in the array, and a screen reading it goes off the end. They move
together or not at all.

## The link

The program has three modes of operation, one per **port**: the simulator, USB
and WiFi. Which one is in force is decided at run time, from the port selector,
not by which repository or launcher was used. `link_manager` is the only node
that starts and stops an executor -- Gazebo, or the micro-ROS agent -- so "who
brought the simulator up" is answered with one name, the same way "who moved
the arm" is.

| Definition | What it is |
|---|---|
| `LinkState` | the port in force, how far the connection has got, and which session (connection) this is. Published by `link_manager` on `/link_state`, **latched** (TRANSIENT_LOCAL, RELIABLE, KEEP_LAST 1, in the publisher and every subscriber) |
| `LinkPort` | what one port offers on this machine: whether it can open at all, its list of options, the default, a help line and, for the simulator, the worlds folder |
| `LinkOption` | one entry of that list: `value` to send back, `text` to show, whether it is available and why not, and `signal_dbm` (0 = not known) |
| `SetPort` | `~/set_port` (open `port` with `option`; empty = the default) and `~/rescan` (the same shape, `option` empty). Answers `success` / `message` like every other service here |

Closing is not `SetPort` with `PORT_NONE`: it is `~/disconnect`, a separate
Trigger, for the same reason estop and rearm are two services and not a toggle
-- a network retry must never close the port it meant to open.

The selector has **two levels**: by where (the port) and to what (the option:
a world file, a serial device, an arm on the network). The second level is
filled with what `link_manager` found on this machine and travels as data, so
the screen draws the list it is given and sends back `value`, never `text`.
Nothing is typed: no path, no IP, no baud rate.

| `port` | Value | Index in `ports` |
|---|---|---|
| `PORT_NONE` | 0 | -- |
| `SIM` | 1 | 0 |
| `USB` | 2 | 1 |
| `WIFI` | 3 | 2 |

| `phase` | Value | Meaning |
|---|---|---|
| `PHASE_NO_PORT` | 0 | nobody chose a port. Not a failure |
| `PHASE_CONNECTING` | 1 | the port's stack is coming up, or waiting for the arm |
| `PHASE_CONNECTED` | 2 | stack up **and** `/link_ok` true |
| `PHASE_LINK_LOST` | 3 | was connected, lost it, retrying through the same port (`attempt`) |
| `PHASE_DISCONNECTING` | 4 | closing; `port` is already `PORT_NONE` and `detail` names the port |
| `PHASE_FAILED` | 5 | the active attempt gave up; the stack is left up, so a late session still counts |

What the screen needs is published, not guessed. `max_attempts` is
`link_manager`'s parameter of the same name, so "attempt N of M" in
`LINK_LOST` carries the real M. `active_option` is the option already
resolved: a port opened with the default says which one (`arm_world.sdf`),
not an empty string the screen would paint as "nothing chosen". It is empty
only with no port, and for a stack adopted at birth, whose option nobody told
`link_manager`.

`port` is `PORT_NONE` during `DISCONNECTING` on purpose: the decision to leave
the port is taken when Close is pressed, so closing reads as "no port, closing
X", not as disconnected.

**One connection is one session** (D16). `session` is 0 until the first
connection and `link_manager` adds 1 every time the phase reaches
`CONNECTED`, after the clock nodes were restarted on the port's clock. The
nodes that are not restarted with the port keep state derived from time
across connections — a tf buffer, RViz's clock, the last joints seen — and a
new port is a new clock under them. So a node that sees `session` **change**
empties what depends on time, and keeps what is a decision: the stop latch,
the base mode, the work zeros, the tool, the route library. Compare for a
change, not for growth: a `link_manager` that restarts counts from 0 again.

### Why `SystemState` gains two modes

```
NO_PORT       nobody chose a port             -> choose one and open it
DISCONNECTED  the chosen port does not answer -> wait, fix the cable, or
                                                 close it and try another
```

There are two situations with no arm, and they are two modes rather than one
with two texts for the same reason `ESTOP` and `ALARM` are two: what sets them
apart is **who caused it and what the way out is**. "You have not chosen" and
"what you chose does not answer" in the same colour would be wrong exactly
where the banner is read first.

`mode_manager` derives them from `/link_state`, and nobody selects them: no
`/link_state` received yet, or `port` NONE, is `NO_PORT`; a port set with any
phase other than `CONNECTED` is `DISCONNECTED`. They **outrank everything**,
`ALARM` and `ESTOP` included -- with no link nothing is known about the arm, and
showing a stop or an alarm would claim something nobody can see. The latch and
the alarm survive underneath and reappear on reconnection; `status_message` says
so meanwhile. All three `allow_*` are false in both, and `/link_ok` stays the
safety net underneath, independent of `link_manager`.

## Authority

`SystemState` is published by `mode_manager` and is the single source of truth
for what the system accepts right now. `mode_manager` **authorises but never
commands**: `motion_controller` is the only node that turns an allowed request
into movement, and `route_manager` only ever stores and serves. That keeps "who
moved the arm" answerable with one node.

## Files

Every one of them is listed in `CMakeLists.txt`; a definition that is not
generated is a definition that does not exist, and the failure is a missing
import at run time rather than a build error.

```
msg/   SystemState    what is allowed and what is happening
       ExecutionState what motion_controller is doing, and how the last
                      activity ended (ENDED_OK / UNREACHABLE / FAILED /
                      CANCELLED)
       PlaybackState  where the running route is, for observers that did not
                      start it (action feedback only reaches the client)
       JogStep        one incremental move
       EventLog       one line for the operator's log pane
       Waypoint       one stored point: taught joints, or a programmed pose
       RouteStep      one step of a route: a move, or a tool action
       RouteSummary   route metadata, without its points
       RouteCatalogue what routes exist. Published, latched, not asked for
       ToolState      what tool is fitted and what it can do
       Heartbeat      a node saying it is alive, and reporting its symptoms
       ArmFault       what the arm says is wrong with ITSELF
       Alarm          one detected condition. Its codes are SystemState's
       ActiveAlarms   every condition standing right now, latched
       ControllerBinding   one control on the pendant, and what it does now
       ControllerBindings  the whole pendant map, latched, for the GUI
       LinkState      the port in force, the phase of the connection and
                      the session, latched (link_manager)
       LinkPort       what one port offers on this machine
       LinkOption     one entry of a port's list: a world, a device, an arm

srv/   SetMode              request an operating mode
       SetReferenceFrame    choose the jog/goal frame
       SetWorkSpace         choose which work space is in force
       SetZero              mark the active space's zero, whole or per axis
       RaiseAlarm           report a detected fault
       SetPlayback          play, pause or stop the running route
       SaveWaypoint         teach the current position
       LoadRoute            fetch a route's points, checked against the limits
       ListRoutes           catalogue, summaries only
       EditRoute            eight point- and route-level edits, one op code
       SetLibraryPath       point route_manager at another route library
       ToolCommand          ask the fitted tool to do something
       SetTool              fit a tool, or remove the one fitted
       TriggerAction        run a pendant action from somewhere else
       SimulateFault        make the arm report a fault. Simulator only
       Translate            translate finished operator text for an interface
       SetPort              open a port (~/set_port), or rescan it (~/rescan)

action/ MoveToPosition   one destination, and how to travel to it
        ExecuteRoute     play back a stored route, with lookahead
```

## Localisation

Every `message` field travels **already localised**. The emitting node resolves
the language, since it is the one that knows the context of the event; the GUI
appends what it receives. Numeric `error_code` fields stay machine-readable so
a caller can branch on the failure without parsing text.
