# input_router

**The door every operator command comes through.** One place where a request
becomes a system action, whoever is asking. A GUI, a gamepad, a touch panel, a
script: all of them ask here, and nothing downstream learns which it was.

## Why one door

Two interfaces that could each move the arm are **two hands on it**, and the
arbitration between them has to live somewhere. Here it can be decided; spread
across the peripherals it cannot.

It is also what keeps the input layer replaceable. This node knows how to ask
`mode_manager`, `motion_controller`, `route_manager` and `tool_manager` for
things; **no peripheral does**. Adding one is writing something that calls
`~/ui_action`.

The gamepad used to live inside this node, which made the pad a resident and a
screen a visitor — and the next peripheral would have had to pick which of the
two to imitate. It is now `gamepad_driver`, a peer with no privilege a GUI does
not also have. That split is what makes this a door rather than a house with a
side entrance.

## Commands through the door, data through topics

**Only commands come through here.** Reading cannot put two hands on the arm,
and proxying every read would make this a bottleneck coupled to every data shape
in the system.

```
COMMANDS   ~/ui_action  and the jog topics
DATA       /system_state · /route_catalogue · /tool_state
           /playback_state · /controller_bindings · /ui/event_log
```

An interface subscribes to those directly and stays current, instead of polling
and being a little behind.

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/jog_step` | `sim_interfaces/JogStep` | Increments, from either source. |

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
| `teach_route` | `ensenada` | Route a keyboardless peripheral teaches into. |

## Two kinds of jog, because there are two kinds of gesture

```
stick    continuous    hold to move; the distance comes from how far you push
button   incremental   press to move exactly the distance you asked for
```

**Only the incremental one lives here.** The continuous kind belongs to whatever
has a stick: `gamepad_driver` builds its own increments and publishes them on
its own jog topic. This node offers the other model to anything with buttons,
and a joint by name (`+j3:2`) for the pose where the cartesian one has no
solution at all.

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

**The limits decide how long it takes, not a duration.** Nothing prescribes a
time: it comes out of the distance and the speed and acceleration bounds, so a
small step is quick because it is small. A fixed duration would force every
increment into the same time and therefore command whatever speed that implied
-- measured, a 60 mm step turns the wrist 0.457 rad, and in the 0.12 s a 1 mm
step used to get that is 3.8 rad/s, nearly eight times the bound. It now takes
912 ms, which is 0.457 / 0.5 to the millisecond.

## Arbitration: last active source wins

Whoever jogged most recently keeps the arm for `owner_hold` after they stop.

**It applies to jogging only.** Actions are never arbitrated: a stop pressed on
one peripheral while somebody is jogging from another has to work, and who "owns"
the arm is not a question an emergency stop should be asking.

## One jog topic per peripheral

Arbitration is last-active-source-wins, and **that is not decidable if two
peripherals arrive on the same channel**: the source is the topic a message came
in on. So each gets its own name in `jog_sources`, and adding a peripheral is
adding a name to that list.

## The estop button is a toggle; the service is not

One button, two meanings, decided by the state: engage when nothing is latched,
rearm when something is. But the *service* stays `estop` and `rearm` separately,
because **a toggling service would release the stop on a repeated or retried
call**, which is ordinary on a network.

With the physical button down, this refuses and says so rather than
calling `rearm` to be refused there — the operator gets the answer at the button
they pressed. See `mode_manager`'s README for the ISO 13850 protocol behind that.

## Teaching through the door

`save_point` appends `p1`, `p2`… to `teach_route`. The counter is **seeded from
the route on entering TEACH**, because `route_manager` matches points by name:
starting at `p1` again in a second session would silently replace the first
session's points instead of continuing the route.

A screen passes a route name through `TriggerAction.argument`. A pad cannot
— it has no keyboard — which is exactly why that field exists.

## What it does not do

**It never moves the arm and never decides whether a request is allowed.** It
reads `/system_state` like everyone else and asks. `motion_controller` executes,
`mode_manager` authorises.

**Service calls are not awaited.** They run inside a joy callback at pad rate,
and blocking one on a round trip would stall the next frame of input. The answer
that matters reaches the operator through `/system_state` anyway; failures show
up in the event log rather than as an interface that has stopped responding.

## If you are extending this

**To add an action**: add a `_act_<name>` method and bind it in the YAML.
Dispatch is by method name, so the vocabulary and the code cannot drift apart
and an unknown action fails by name instead of doing nothing.

**To add a peripheral**: give it a jog topic, add that topic to `jog_sources`,
and have it call `~/ui_action`. That is the entire contract — see
`gamepad_driver`, which is the first one and holds no privilege beyond it.

**Do not** publish `/jog_step` from a peripheral directly. Going through `~/ui_jog`
is what gives the arbitration somewhere to live; a second publisher is a second
hand on the same arm with nothing deciding between them.

**Do not proxy reads through here.** Commands come through one door because two
of them could put two hands on the arm; reading cannot, and proxying every read
would make this a bottleneck coupled to every data shape. Data travels as
topics: `/system_state`, `/route_catalogue`, `/tool_state`, `/playback_state`,
`/controller_bindings`, `/ui/event_log`. An interface subscribes and stays
current instead of polling and being a little behind.

## Not built yet

**Routes bound to a button, and a step-by-step mode.** Both are additions to the
vocabulary rather than to the structure, which is why the vocabulary is a
dispatch table and not a chain of conditionals.

Anything about a particular device — rebinding, profiles, a mapping wizard —
belongs to that device's node, not here. See `gamepad_driver`.
