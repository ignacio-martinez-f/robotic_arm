# gamepad_driver

**The gamepad, and nothing else.** Which axis is which, what each button does in
each state, when it is armed, and how far a thumb has to push before the arm
moves. Nothing else in the system knows any of it.

## Why it is its own node

This used to live inside `input_router`, which made the pad a **resident** and
the GUI a **visitor** — and the next peripheral would have had to pick which of
the two to imitate.

There is no reason a pad should sit closer to the system than a screen does.
Both are peripherals; both ask through the same door. So this is the **first
peripheral rather than a special case**, and it is the proof that the door
works: everything it does, it does through `input_router`'s `~/ui_action` and a
jog topic. If something here could not be expressed that way, that would be a
hole in the vocabulary, not a reason to reach around it.

## What it owns, and what it does not

It owns **the device**: indices, deadzones, the arming timer, the profiles, and
the jog space and speed the sticks are working in. Those last two are properties
of how this pad is being used, not of the arm — a GUI jogging at the same time
has its own, and asking the system to hold one shared value would make two
interfaces fight over a setting neither owns.

It owns **no authority**. It reads `/system_state` like everyone else and asks.
It cannot move the arm, and it calls no node except `input_router`.

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/gamepad_driver/jog` | `sim_interfaces/JogStep` | Its own channel. See below. |
| `/controller_bindings` | `sim_interfaces/ControllerBindings` | **Latched.** What each button does now. |
| `/ui/event_log` · `/node_heartbeat` | | |

### Subscribes
| Topic | Type | Used for |
|-------|------|----------|
| `/joy` | `sensor_msgs/Joy` | From `joy_node`. |
| `/system_state` | `sim_interfaces/SystemState` | Picks the profile; gates the jog. |

### Calls
`input_router/ui_action` — **and nothing else.**

**Its own jog topic, not a shared one.** Arbitration is last-active-source-wins,
and that is not decidable if two peripherals arrive on the same channel.
`input_router` takes the source from the topic the message came in on, which is
why each peripheral gets its own name in `jog_sources`.

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `profiles_file` | external tree | `$ARM_CONTROLLER_PROFILES`, then the external tree. |
| `joy_topic` | `/joy` | |
| `publish_rate` | 25.0 | Hz the jog is emitted at. |
| `deadzone` | 0.15 | Rescaled, so usable travel still spans 0..1. |
| `arm_button` | `PLAY` | The "menu" key on this pad. |
| `disarm_timeout` | 30.0 | Seconds of quiet before it disarms itself. |
| `linear_rate` · `angular_rate` · `joint_rate` | 0.05 · 0.30 · 0.30 | At full deflection. |
| `button_debounce` | 0.25 | |
| `jog_topic` | `/gamepad_driver/jog` | Must match an entry in `input_router`'s `jog_sources`. |
| `action_service` | `/input_router/ui_action` | The door. |

## The pad follows, it does not decide

```
mode        JOG  MOVE            folded back into base_mode
            IDLE                 -> idle
            TEACH                -> teach
            AUTO                 -> auto
            ESTOP  ALARM         -> estop / alarm
```

**JOG and MOVE deliberately get no profile.** They are transient consequences of
work the operator is already in the middle of, so nudging a stick must not swap
the buttons out from under their thumb. AUTO and the fault states are real
contexts and do get their own.

## Armed or inert

```
DISARMED  --PLAY-->  ARMED  --PLAY, or 30 s idle-->  DISARMED
```

A pad left on a bench cannot move the arm because something fell on it. Chosen
over a held enabling device for two reasons: there is no comfortable way to hold
a button on a game pad while moving both sticks, and **a held device can be
defeated with tape** while one that expires cannot.

**Arming does not change what the arm is doing.** It only lets the pad ask.
Arming while a route runs adopts the AUTO profile and leaves the route alone.

**The emergency stop works armed or not.** One that needs arming first is not an
emergency stop.

## The stick mapping

Fixed for this pad, and not part of the profiles: an operator learns one layout
and it holds across every state.

| control | cartesian | joint |
|---------|-----------|-------|
| left stick | X / Y | J1 / J2 |
| L2 / R2 | Z up / down | J3 |
| right stick | roll / pitch | J4 / J5 |
| L1 / R1 | yaw − / + | J6 |

**A stick is a speed control, not a position one**: the increment is
`rate × deflection × dt`. The GUI's buttons are the other model — a distance per
press — and ask `input_router` for it by name. Neither replaces the other,
because they are different gestures.

**Yaw is the odd one out** because `L1`/`R1` are buttons on this pad — there is
no third stick — so it moves at half a full deflection.

**A trigger counts for nothing until it has moved once.** The pad reports `+1` at
rest and `-1` fully pressed, but one untouched since connecting reports a flat
`0`, which reads as *half pressed*. Without that guard, a freshly connected pad
commands Z the moment it is armed.

`joy`, never `joy_linux`: the latter does not reconnect over Bluetooth, so the
pad dies silently the first time it sleeps.

## Profiles are data

One YAML, one block per profile, a **starter file written on first run**. The
bindings can be rearranged: adding a button to a profile is an edit, not a
release. They also travel on `/controller_bindings` so a GUI can show what each
button does right now — the pad changes meaning with the state, and a printed
card on the wall would be wrong half the time.

Actions in a profile are `input_router`'s vocabulary, with **three exceptions
handled here**: `space_next`, `speed_up` and `speed_down` never leave this node,
because the jog space and scale belong to this pad.

## If you are extending this

**To support a different pad**: change `BUTTONS` and the `AXIS_*` constants.
Everything above them is written in terms of names, not indices.

**To add a button**: bind it in the YAML to an action `input_router` already
offers. If the action does not exist, add it *there* — reaching past the door
from here would put a second hand on the arm.

**To write another peripheral**: copy the shape, not the code. It needs a jog
topic listed in `input_router`'s `jog_sources` and a client of `~/ui_action`.
That is the whole contract.

## Not built yet

**A mapping wizard.** Rebinding is editing YAML today; a Qt wizard that watches
`/joy` and writes the file needs no changes here.

**Routes bound to buttons, and a step-by-step mode.** Both are additions to
`input_router`'s vocabulary rather than to this node.

**Reading the GUI's open menu to pre-select a profile.** Deliberately deferred:
the pad would follow the *screen* rather than the *machine*.
