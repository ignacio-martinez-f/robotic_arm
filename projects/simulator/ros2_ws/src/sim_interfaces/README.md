# sim_interfaces

Message, service and action definitions shared by the simulator's application
nodes. **Definitions only** — no nodes, no logic. Every application node depends
on this package so they all speak the same vocabulary and can be written and
tested independently of one another.

## The four channels

Motion reaches the arm through two deliberately separate channels, because a
destination and an increment are not the same kind of request.

| Channel | Carrier | Used for |
|---------|---------|----------|
| **Goals** | `MoveToPosition` action | one destination: joints, pose, or a stored waypoint |
| **Jog** | `JogStep` topic | small increments while an operator holds a direction |
| **Routes** | `ExecuteRoute` action + `SetPlayback` | play back a stored route, with transport controls |
| **Commands** | services | mode, reference frame, teaching, route management |
| **State** | `SystemState`, `PlaybackState`, `EventLog` | what is allowed, what is happening |
| **Health** | `Heartbeat`, `ArmFault` | who is alive, and what the arm says is wrong |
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
IDLE   nothing authorised
JOG    incremental steps, bounded by the operator's gesture
MOVE   single destinations, the arm travels on its own
AUTO   a stored route is running

ESTOP  a stop somebody ASKED for      -> rearm
ALARM  a fault the system DETECTED    -> clear_alarm
```

JOG and MOVE are separate because their risk differs, not just their name. In
jog the arm moves only while the gesture is held, so travel is bounded by the
operator's hand; in move it is given a destination and goes there on its own.

`ESTOP` and `ALARM` differ in who called it. A stop was requested, so rearming
is the operator's decision. An alarm means something is wrong, and clearing it
without fixing the cause would paper over the fault — so whatever detected it
raises it again on the next check. An alarm outranks a stop: while one is
active, mode changes are refused and `rearm` redirects to `clear_alarm`.

`SetPlayback`'s **STOP is not an estop**. It is an operating decision: end this
route, decelerate normally, go back to idle. Routing the everyday stop through
the emergency path would have the operator rearming several times a day, and a
rearm that happens routinely stops meaning anything.

## Authority

`SystemState` is published by `mode_manager` and is the single source of truth
for what the system accepts right now. `mode_manager` **authorises but never
commands**: `motion_controller` is the only node that turns an allowed request
into movement, and `route_manager` only ever stores and serves. That keeps "who
moved the arm" answerable with one node.

## Files

```
msg/   SystemState    what is allowed and what is happening
       PlaybackState  where the running route is, for observers that did not
                      start it (action feedback only reaches the client)
       JogStep        one incremental move
       EventLog       one line for the operator's log pane
       Waypoint       one stored position, in joint space
       RouteSummary   route metadata, without its points

srv/   SetMode              request an operating mode
       SetReferenceFrame    choose the jog/goal frame
       RaiseAlarm           report a detected fault
       SetPlayback          play, pause or stop the running route
       SaveWaypoint         teach the current position
       LoadRoute            fetch a route's points
       ListRoutes           catalogue, summaries only

action/ MoveToPosition   one destination
        ExecuteRoute     play back a stored route, with lookahead
```

## Localisation

Every `message` field travels **already localised**. The emitting node resolves
the language, since it is the one that knows the context of the event; the GUI
appends what it receives. Numeric `error_code` fields stay machine-readable so
a caller can branch on the failure without parsing text.
