# barc_interfaces

Message, service and action definitions shared by BARC's application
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
| **Routines** | `ExecuteRoutine` action + `SetPlayback` | play back a stored routine, with transport controls |
| **Commands** | services | mode, reference frame, work space, teaching, routines, tools |
| **State** | `SystemState`, `ExecutionState`, `PlaybackState`, `ToolState`, `EventLog` | what is allowed, what is happening |
| **Health** | `Heartbeat`, `Alarm`, `ActiveAlarms`; the arm's `ArmFault` is `arm_interfaces`' | who is alive, and what the arm says is wrong |
| **The real arm** | `ArmReadiness`, `SetDrives`, `SetDriver`, `ZeroJoint`, `SetControlMode` | whether it may be armed, its drivers, one encoder's zero, each joint's control mode |
| **Input** | `ControllerBindings` | what each control on a peripheral does right now |
| **External tools** | `ToolAction` action + `ExternalToolState` | BARC asking a tool's own node for an action, and the node saying how it is (see `config/tools/README.md`, "External tools") |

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
matters. It is no longer in this package: since contract version 2 it is
`arm_interfaces/ArmFault`, with fixed sizes (a fault number and a joint
number, no header and no strings), because the firmware compiles
`arm_interfaces` and nothing else; `system_watchdog` writes the words.

## The real arm's side, outside the contract

The firmware speaks only `arm_interfaces`. What BARC's own nodes say to each
other about it is here, so that a new service for the GUI never means a
reflash:

| Definition | Between | What it carries |
|---|---|---|
| `msg/ArmReadiness` | `arm_control` → `mode_manager`, the GUI; `/arm_readiness`, latched | whether the real arm may be armed and why not: who the firmware is, its contract version against this BARC's, the arming checklist's failing checks by name, the drivers energised |
| `srv/SetDrives` | `system_watchdog` → `arm_control` `~/set_drives` | which drivers are on, a mask (63 all, 0 none); replaces the `std_srvs/SetBool` of contract version 1 |
| `srv/SetDriver` | `input_router` (the door's `set_driver`, which the GUI's Status tab → Advanced sends) → `mode_manager` `~/set_driver` | one driver on or off by hand, armed or disarmed; `joint` 0 is every driver (the door's `set_driver all:on|off`); all six on by hand leave the arm DISABLED: energised is not armed |
| `srv/ZeroJoint` | `input_router` (the door's `zero_joint`, which the GUI sends) → `arm_control` `~/zero_joint` | one encoder's zero, after "are you sure?", whenever the arm is disarmed; answered with the firmware's result |
| `srv/SetControlMode` | `input_router` (the door's `control_mode`, which the GUI's Status tab → Advanced sends) → `arm_control` `~/set_control_mode` | each joint open or closed loop, a mask (bit j = joint j+1 closed; contract version 3), saved in the board's flash; refused while the arm is armed or moving, or before the firmware said who it is and reported its encoders; answered with the firmware's result |

`SystemState` carries the drivers too: `drives`, the mask ordered on (63
armed, 0 disarmed, another after one changed by hand); `drivers_by_hand`,
true from a `SetDriver` until the next arming: the arm is DISABLED with that
mask and every motion is refused; and `rearm_due`, true when a stop was
released on an arm that was armed: released, the arm stays DISABLED (the
owner, 2026-11-30), and its next arming, the same protocol as the first, is
called the rearm on screen. Arming clears both.
`SimulateFault.joint` is a number (1..6, 0 for none), as `ArmFault` carries it.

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
- `tcp` — relative, along the axes of whatever tool is fitted (the flange's,
  `end_efector`, when there is none)

TF does the conversion, so fitting a different tool changes how the sticks
behave without touching a node. `SetReferenceFrame` is how an operator picks it.

## Modes, and the two ways to stop

```
IDLE         the base state: holding position, all three kinds on offer
JOG          incremental steps, bounded by the operator's gesture
MOVE         single destinations, the arm travels on its own
AUTO         a stored routine is running
TEACH        the one session state: asked for, and left, deliberately

ARRIVED      the last goal got there       a short hold, then IDLE
UNREACHABLE  the last goal did not         a short hold, then IDLE

ESTOP        a stop somebody ASKED for     -> rearm
ALARM        a fault the system DETECTED   -> clear_alarm

TOOL_CHANGE  the planner does not have the fitted tool's TCP yet  -> wait
```

IDLE authorises **everything**; it is the state work starts from, not a state
where nothing may happen. What refuses work is an estop, a blocking alarm, a
dead link, a tool change, or one of the two holds.

`TOOL_CHANGE` lasts from the moment the fitted tool's TCP differs from the one
the planner plans for until `ExecutionState.model` comes back `MODEL_OK` with
`model_tcp` equal to the new one, a few seconds while `move_group` is
relaunched. It authorises nothing, because a goal planned meanwhile would put
the old tool's working point where the new one was asked for.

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
routine, decelerate normally, go back to idle. Routing the everyday stop through
the emergency path would have the operator rearming several times a day, and a
rearm that happens routinely stops meaning anything.

## `estop_latched` is a state, not `estop_hw || estop_sw`

`SystemState` carries three booleans about the stop, and the trap is assuming
the first is derived from the other two. It is not, in `mode_manager` or
anywhere else.

| field | what it is | what clears it |
|---|---|---|
| `estop_latched` | **the stop itself** | the button's release, when the button holds it; `rearm` for a virtual stop, refused while `estop_hw` is true |
| `estop_hw` | the physical button, mirrored from the arm | releasing the button, which releases the stop too. ROS never writes it |
| `estop_sw` | asked for from a screen or the pendant; ignored while the button is down | `rearm`, including a `rearm` that then refuses; the button pressed (it takes command) |

The owner's rule (2026-11-30): each stop is released by its own means: the button by releasing it, the virtual stop by its release (`rearm`, the strip's *Liberar paro*); the virtual stop follows the button -- pressed while a virtual stop holds, the button takes command, and a virtual stop asked for while the button is down is ignored. Released, the arm stays DISABLED (J2, J3 and J5 holding it): nothing restarts, and arming it again (the rearm: the check, every driver on, the first HOME) is the operator's deliberate act, which is what ISO 13850 asks of the reset.

**`rearm` while the button is still down refuses, and clears `estop_sw` on the
way out** — the software half is not left standing when it is not what is
holding the arm — then says *"the physical stop is still engaged: release the
emergency button on the arm"*. A screen that could clear a physical latch would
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
lives in `input_router._claim` — last active source wins, and holds the arm for
`owner_hold` after the last step — and it never leaves that node, which is also
the only one that can see which peripheral is being touched. Nor could this
field carry it as things stand: `TriggerAction` has no origin field, so every
action arriving through `~/ui_action` is one and the same claimant, pendant
buttons included.

Nothing reads the field. Treat it as reserved: making it true means giving
requests an origin and having `input_router` publish who holds the arm, and the
constants are kept as they are so the numbers are still free when that happens.

## Constants that are defined and deliberately not used

A frozen constant keeps its number, so nothing recycles the value.

| Frozen | What happens to it |
|---|---|
| `JogStep.SPACE_CYLINDRICAL`, `SPACE_SPHERICAL` | `motion_controller` refuses the step, which read as cartesian would turn a `d_rho` into a `dx`; `gamepad_driver` still cycles into both on its B button |
| `Waypoint.COORD_CYLINDRICAL`, `COORD_SPHERICAL` | a routine holding one is refused when it loads |
| `MoveToPosition.COORD_CYLINDRICAL`, `COORD_SPHERICAL` | `motion_controller` refuses the goal as an unknown coordinate system |
| `MoveToPosition.PATH_CIRC` | greyed out in `barc_gui`, refused by `input_router` and `motion_controller` on single goals; routine arcs still fly |

The curvilinear systems are frozen because three coordinate systems in every
layer triple the cost of each change; the single-goal arc because from the rest
posture the wrist is singular and no arc leaves it.

## The two work-space numbers that have to agree

`SystemState.WORK_SPACES` is 3 and the array at the end of the same file is
`bool[3] work_space_set`. **That 3 is written twice**, because a `.msg` array
size cannot take a constant, and nothing checks it at build time or at run time.

Raising one alone gives a space that can be selected and whose "is it marked"
does not fit in the array, and a screen reading it goes off the end. They move
together or not at all.

## The link

The program reaches the arm through one of three **ports**: the simulator, USB
and WiFi. Which one is in force is decided at run time, from the port selector,
not by which repository or launcher was used. `link_manager` is the only node
that starts and stops a port's stack -- Gazebo, or the micro-ROS agent -- so
"who brought the simulator up" is answered with one name, the same way "who
moved the arm" is.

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
a world file, a serial device, the network this PC is on). The second level is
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
| `PHASE_CONNECTING` | 1 | the port's stack is coming up, or waiting for the arm; after a start that did not come up, raising it again (`attempt`) |
| `PHASE_CONNECTED` | 2 | stack up **and** `/link_ok` true |
| `PHASE_LINK_LOST` | 3 | was connected, lost it, retrying through the same port (`attempt`) |
| `PHASE_DISCONNECTING` | 4 | closing; `port` is already `PORT_NONE` and `detail` names the port |
| `PHASE_FAILED` | 5 | the active attempt gave up; the stack is left up, so a late session still counts |

What the screen needs is published, not guessed. `max_attempts` is
`link_manager`'s parameter of the same name, so "attempt N of M" in
`LINK_LOST`, and in a start raised again, carries the real M. `active_option` is the option already
resolved: a port opened with the default says which one (`arm_world.sdf`),
not an empty string the screen would paint as "nothing chosen". It is empty
only with no port, and for a stack adopted at birth, whose option nobody told
`link_manager`.

`port` is `PORT_NONE` during `DISCONNECTING` on purpose: the decision to leave
the port is taken when Close is pressed, so closing reads as "no port, closing
X", not as disconnected.

**One connection is one session.** `session` is 0 until the first
connection and `link_manager` adds 1 every time the phase reaches
`CONNECTED`, after the clock nodes were restarted on the port's clock. The
nodes that are not restarted with the port keep state derived from time
across connections — a tf buffer, RViz's clock, the last joints seen — and a
new port is a new clock under them. So a node that sees `session` **change**
empties what depends on time, and keeps what is a decision: the stop latch,
the base mode, the work zeros, the tool, the routine library. Compare for a
change, not for growth: a `link_manager` that restarts counts from 0 again.

### Why `SystemState` has two link modes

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
into movement, and `routine_manager` only ever stores and serves. That keeps "who
moved the arm" answerable with one node.

## Files

Every one of them is listed in `CMakeLists.txt`; a definition that is not
generated is a definition that does not exist, and the failure is a missing
import at run time rather than a build error.

```
msg/   SystemState    what is allowed and what is happening
       ExecutionState what motion_controller is doing, and how the last
                      activity ended (ENDED_OK / UNREACHABLE / FAILED /
                      CANCELLED), and whether the planner's TCP is the
                      fitted tool's (model: UNKNOWN / OK / STALE)
       PlaybackState  where the running routine is, for observers that did not
                      start it (action feedback only reaches the client)
       JogStep        one incremental move
       EventLog       one line for the operator's log pane
       Waypoint       one stored point: taught joints, or a programmed pose
       RoutineStep      one step of a routine: a move, a tool action, or a
                        logic step (wait, wait_until, set, publish, jump...)
       SignalDecl       a topic a routine reads or writes (its signals: header)
       VariableDecl     a variable of a routine, and its starting value
       WatchDecl        a reaction of a routine (its watch: header)
       RoutineCapture   where a guarded move ended (/routine_capture)
       RoutineValue     one signal or variable of the running routine,
                        as text, and whether it is known
       RoutineValues    all of them, latched (/routine_values); empty
                        when no routine with logic runs
       RoutineSummary   routine metadata, without its points; why a file does not read
       RoutineCatalogue what routines exist. Published, latched, not asked for
       ToolState      what tool is fitted and what it can do
       Heartbeat      a node saying it is alive, and reporting its symptoms
       ArmReadiness   whether the real arm may be armed, and why not
                      (arm_control, /arm_readiness, latched)
       Alarm          one detected condition. Its codes are SystemState's
       ActiveAlarms   every condition standing right now, latched
       ControllerBinding   one control on the pendant, and what it does now
       ControllerBindings  the whole pendant map, latched, for the GUI
       LinkState      the port in force, the phase of the connection and
                      the session, latched (link_manager)
       LinkPort       what one port offers on this machine
       LinkOption     one entry of a port's list: a world, a device, an arm
       NamedValue     one named value a tool reports: `torque: 1.21 N·m`
       ExternalToolState  what an external tool's node says about itself,
                      on <node>/state, latched, at least every 0.5 s

srv/   SetMode              request an operating mode
       SetReferenceFrame    choose the jog/goal frame
       SetWorkSpace         choose which work space is in force
       SetZero              mark the active space's zero, whole or per axis
       RaiseAlarm           report a detected fault
       SetPlayback          play, pause or stop the running routine
       SaveWaypoint         teach the current position
       LoadRoutine            fetch a routine's points, checked against the limits
       ListRoutines           catalogue, summaries only
       EditRoutine            eight point- and routine-level edits, one op code
       SetLibraryPath       point routine_manager at another routine library
       ToolCommand          ask the fitted tool to do something
       SetTool              fit a tool, or remove the one fitted
       TriggerAction        run a pendant action from somewhere else
       SimulateFault        make the arm report a fault. SIM or no port only
       SetDrives            the real arm's drivers, a mask (arm_control)
       SetDriver            one driver by hand (mode_manager)
       ZeroJoint            one encoder's zero (arm_control)
       SetControlMode       each joint open or closed loop (arm_control)
       Translate            translate finished operator text for an interface
       SetPort              open a port (~/set_port), or rescan it (~/rescan)

action/ MoveToPosition   one destination, and how to travel to it
        ExecuteRoutine     play back a stored routine
        ToolAction         one action of an external tool, on <node>/execute
```

## Localisation

Every text field (`message`, `detail`, `status_message`, `alarm_detail`,
`alarm_action`, `EventLog.text`) travels **in English**, exactly as the
emitting node wrote it. An interface that shows another language asks
`barc_translator` (`Translate`), which matches that text; no node knows it
exists. Numeric `error_code` fields stay machine-readable so a caller can
branch on the failure without parsing text.
