# input_router

**Where human input becomes a system request.** Every operator gesture enters
here — the pendant's sticks and buttons, the GUI's jog and actions — and leaves
as something the system already understands: a jog step, a service call, an
emergency stop.

Nothing downstream ever learns whether a thumb or a mouse caused it. That is the
point: the whole input layer is replaceable without touching anything that moves.

## The pendant follows, it does not decide

The GUI is the interface that **drives** the system. The pendant is for comfort —
positioning the arm by hand, teaching a point, showing what the machine can do.

So the pendant never asks for a state change of its own accord. It watches
`/system_state` and switches to whichever profile is useful there. The operator
changes state from the GUI; the pendant's buttons change meaning underneath
them, and two interfaces never fight over one arm.

```
mode        JOG  MOVE            folded back into base_mode
            IDLE                 -> idle
            TEACH                -> teach
            AUTO                 -> auto
            ESTOP  ALARM         -> estop / alarm
```

**JOG and MOVE deliberately do not get profiles.** They are transient
consequences of work the operator is already in the middle of, so nudging a
stick must not swap the buttons out from under their thumb. AUTO and the fault
states are real contexts and do get their own.

## Armed or inert

The pendant does nothing until it is **armed**, and it disarms itself after
`disarm_timeout` of quiet.

```
DISARMED  --PLAY-->  ARMED  --PLAY, or 30 s idle-->  DISARMED
```

A pendant left on a bench cannot move the arm because something fell on it or
because somebody picked it up not knowing what it was. This was chosen over a
held enabling device for two reasons: there is no comfortable way to hold a
button on a game pad while moving both sticks, and **a held device can be
defeated with tape** while one that expires cannot.

**Arming does not change what the arm is doing.** It only lets the pendant ask.
Arming while a route runs adopts the AUTO profile and leaves the route alone.

**The emergency stop works armed or not.** An emergency stop that first requires
arming is not an emergency stop.

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/jog_step` | `sim_interfaces/JogStep` | Increments, from either source. |
| `/controller_bindings` | `sim_interfaces/ControllerBindings` | **Latched.** What the pendant does right now. |
| `/ui/event_log` | `sim_interfaces/EventLog` | |

### Subscribes
| Topic | Type | Notes |
|-------|------|-------|
| `/joy` | `sensor_msgs/Joy` | From `joy_node`. |
| `/system_state` | `sim_interfaces/SystemState` | Chooses the profile; gates the jog. |
| `~/ui_jog` | `sim_interfaces/JogStep` | The GUI asking for an increment. |

### Services
| Service | Type | Purpose |
|---------|------|---------|
| `~/ui_action` | `sim_interfaces/TriggerAction` | The GUI running one of the actions by name. |

### Calls
`mode_manager`: `estop`, `rearm`, `clear_alarm`, `set_mode`,
`set_reference_frame` · `motion_controller`: `set_playback` ·
`route_manager`: `save_waypoint`, `list_routes`

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `profiles_file` | external tree | Falls back to `$ARM_CONTROLLER_PROFILES`, then `~/tesis_robotic_arm/robotic_arm_external/simulator/controller_profiles.yaml`. |
| `joy_topic` | `/joy` | |
| `publish_rate` | 25.0 | Hz the jog is emitted at. |
| `deadzone` | 0.15 | Rescaled, so usable travel still spans 0..1. |
| `arm_button` | `PLAY` | The "menu" key on this pad. |
| `disarm_timeout` | 30.0 | Seconds of quiet before it disarms itself. |
| `linear_rate` | 0.05 | m/s at full deflection. |
| `angular_rate` | 0.30 | rad/s at full deflection. |
| `joint_rate` | 0.30 | rad/s at full deflection, joint space. |
| `owner_hold` | 0.5 | How long the last source to jog keeps the arm. |
| `button_debounce` | 0.25 | |
| `teach_route` | `ensenada` | Route the **pendant** teaches into; it has no keyboard. |

## The stick mapping

Fixed for a given pad, and not part of the profiles: an operator learns one
layout and it holds across every state.

| control | cartesian | joint |
|---------|-----------|-------|
| left stick | X / Y | J1 / J2 |
| L2 / R2 | Z up / down | J3 |
| right stick | roll / pitch | J4 / J5 |
| L1 / R1 | yaw − / + | J6 |

**A stick is a speed control, not a position one**: the increment is
`rate × deflection × dt`, so the feel does not change if `publish_rate` does.

## Two kinds of jog, because there are two kinds of gesture

```
stick    continuous    hold to move; the distance comes from how far you push
button   incremental   press to move exactly the distance you asked for
```

A screen has arrow buttons, and a button is a **distance**, not a speed: ask for
a millimetre and the arm moves a millimetre. A stick has no such number in it.
Neither replaces the other, and a GUI built on the continuous model would make
an operator hold a button and guess.

**Both travel as the same `JogStep`**, and `motion_controller` cannot tell them
apart -- it gets a delta and resolves it. All that differs is who decides the
distance. That is why the incremental half needed no new plumbing, only a
command to emit it.

**An incremental jog is a short move, and *short* is load-bearing.** It goes the
unplanned way: one point straight to the controller, no collision checking, and
interpolated in JOINT space. At a millimetre that is indistinguishable from a
straight line; at a hundred it visibly is not. Past `jog_step_warn_mm` it says
so and still does it -- the operator is watching, and refusing would be deciding
for them. If the tool has to travel in a straight line, that is a route with a
`LIN` segment, not a jog.

**The duration follows the distance.** `jog_step_duration` alone is a fixed
time, which is fine while every increment is the same size and wrong the moment
they are not: measured, a 60 mm step turns the wrist through 0.457 rad, and
commanding that in the 0.12 s a 1 mm step gets would demand 3.8 rad/s -- nearly
eight times `jog_max_joint_speed`. It now takes 912 ms, which is 0.457 / 0.5 to
the millisecond.

**Yaw is the odd one out** because `L1`/`R1` are buttons on this pad — there is
no third stick — so it moves at half of a full deflection: fast enough to be
useful, slow enough not to feel like a different kind of control.

**A trigger counts for nothing until it has moved once.** The pad reports `+1`
at rest and `-1` fully pressed, but one that has not been touched since
connecting reports a flat `0`, which reads as *half pressed*. Without that
guard, a freshly connected pendant commands Z the moment it is armed.

`joy`, never `joy_linux`: the latter does not reconnect over Bluetooth, so the
pendant dies silently the first time it sleeps.

## Profiles are data

One YAML, one block per profile, a **starter file written on first run** so the
pendant works immediately and the file that appears documents its own format.

```yaml
profiles:
  teach:
    A:    {action: save_point,   label: Guardar punto}
    X:    {action: teach_toggle, label: Salir de ensenar}
    HOME: {action: estop,        label: PARO de emergencia}
```

The bindings are data because the point is that they can be **rearranged**:
adding a button to a profile is an edit, not a release. They also travel on
`/controller_bindings` so the GUI can show what each button does right now —
the pendant changes meaning with the state, and a printed card on the wall would
be wrong half the time.

The vocabulary:

| action | argument | |
|--------|----------|---|
| `home` | | a posture clear of every joint limit |
| `goto` | `route/point` | a taught point. The route half is required |
| `run_route` | `route[:cyclic[:from[:speed]]]` | **start** one; `play` only resumes |
| `play` · `pause` · `stop` | | transport for whatever is running |
| `teach_toggle` | route name | enter or leave a teaching session |
| `save_point` | `[route[:point]]` | append, or **re-teach** a named point |
| `route_edit` | `op:route[:point[:extra]]` | delete, move, rename, clear, drop |
| `tool` | action name | work the fitted tool by hand |
| `set_tool` | tool name, or empty | fit or remove |
| `set_library` | path | point at another route library |
| `estop` | | engage, or rearm if latched |
| `estop_button` | `0`/`1` | the physical button, simulated |
| `clear_alarm` | | |
| `jog` | `+x`, `-z:5`, `+rz:2` | ONE increment of a stated size |
| `set_jog_step` | mm, or `deg:<n>` | what one press is worth |
| `set_frame` · `set_space` · `set_speed` | value | by name, for a dropdown |
| `frame_next` · `space_next` · `speed_up` · `speed_down` | | by cycling, for a thumb |

**This list is the specification for any interface built on top.** A full
operating session -- home, teach, run, go to a point, stop, estop, recover --
goes through `~/ui_action` and `~/ui_jog` and nothing else, which is what makes
the GUI a peripheral rather than a participant. Anything missing here is
something a GUI would have to reach around this node to do, putting a second
hand on the arm with nothing arbitrating between them.

Most of this list exists because a test that drove a whole operating session
through this door could not otherwise finish, or because an inventory of what
the nodes below actually offer found it missing. Before that audit an operator
could not **work the gripper by hand** (so teaching a pick was impossible),
could not **edit a route** (so one bad point cost the whole thing), could not
**re-teach a point** (only append), and could not run a route **cyclically** --
all of which the nodes below had supported all along.

The lesson worth keeping: this table is the specification, and it is only
complete when something has tried to use it end to end.

**Settings come in two shapes on purpose.** `frame_next` suits a thumb;
`set_frame` suits a dropdown. Neither replaced the other, because the pendant
and the GUI are different shapes of the same control.

**`home` earned its place by not existing.** An arm parked against a joint stop
-- by a route that ends there, or by jogging into it -- cannot be jogged in
cartesian space at all: the IK has no neighbouring solution when a joint cannot
move further, so every increment is refused and the arm looks frozen for no
visible reason. Recovering needs a move in JOINT space, which nothing else here
offers, since `goto` needs a taught point and a route may not exist yet. Without
it the way out was a terminal.

## Arbitration: last active source wins

Whoever jogged most recently keeps the arm for `owner_hold` after they stop.

**It applies to jogging only.** Actions are never arbitrated: a stop pressed on
the pendant while somebody is jogging from the GUI has to work, and who "owns"
the arm is not a question an emergency stop should be asking.

## The estop button is a toggle; the service is not

One button, two meanings, decided by the state: engage when nothing is latched,
rearm when something is. But the *service* stays `estop` and `rearm` separately,
because **a toggling service would release the stop on a repeated or retried
call**, which is ordinary on a network.

With the physical button down, the pendant refuses and says so rather than
calling `rearm` to be refused there — the operator gets the answer at the button
they pressed. See `mode_manager`'s README for the ISO 13850 protocol behind that.

## Teaching from the pendant

`save_point` appends `p1`, `p2`… to `teach_route`. The counter is **seeded from
the route on entering TEACH**, because `route_manager` matches points by name:
starting at `p1` again in a second session would silently replace the first
session's points instead of continuing the route.

The GUI passes a route name through `TriggerAction.argument`. The pendant cannot
— it has no keyboard — which is exactly why that field exists.

## What it does not do

**It never moves the arm and never decides whether a request is allowed.** It
reads `/system_state` like everyone else and asks. `motion_controller` executes,
`mode_manager` authorises.

**Service calls are not awaited.** They run inside a joy callback at pad rate,
and blocking one on a round trip would stall the next frame of input. The answer
that matters reaches the operator through `/system_state` anyway; failures show
up in the event log rather than as a pendant that has stopped responding.

## If you are extending this

**To add an action**: add a `_act_<name>` method and bind it in the YAML.
Dispatch is by method name, so the vocabulary and the code cannot drift apart
and an unknown action fails by name instead of doing nothing.

**To support a different pad**: change `BUTTONS` and the `AXIS_*` constants.
Everything above them is written in terms of names, not indices.

**To add a profile**: add a block to the YAML and a row to `PROFILE_FOR_MODE`.
Think about whether the new state is a *context* or a *consequence* — if the arm
enters it by doing work rather than by an operator's decision, it probably wants
folding back into `base_mode` like JOG and MOVE.

**Do not** publish `/jog_step` from the GUI directly. Going through `~/ui_jog`
is what gives the arbitration somewhere to live; a second publisher is a second
hand on the same arm with nothing deciding between them.

**Do not proxy reads through here.** Commands come through one door because two
of them could put two hands on the arm; reading cannot, and proxying every read
would make this a bottleneck coupled to every data shape. Data travels as
topics: `/system_state`, `/route_catalogue`, `/tool_state`, `/playback_state`,
`/controller_bindings`, `/ui/event_log`. An interface subscribes and stays
current instead of polling and being a little behind.

## Not built yet

**A mapping wizard.** Rebinding is editing YAML today. A Qt wizard that watches
`/joy` and writes the file is the intended finish, and it needs no changes here:
reload the profiles and republish.

**Routes bound to buttons, and a step-by-step mode.** Both are additions to the
vocabulary rather than to the structure, which is why the vocabulary is a
dispatch table and not a chain of conditionals.

**Reading the GUI's open menu to pre-select a profile.** Discussed and
deliberately deferred: the pendant would follow the *screen* rather than the
*machine*, and until the GUI exists that is a guess about a workflow nobody has
used yet.
