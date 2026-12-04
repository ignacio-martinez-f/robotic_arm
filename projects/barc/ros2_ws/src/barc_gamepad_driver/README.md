# barc_gamepad_driver

**The gamepad, and nothing else.** Which axis is which, what each button does in
each state, when it is armed, and how far a thumb has to push before the arm
moves. Nothing else in the system knows any of it.

## Why it is its own node

A separate node, not part of `input_router`, so the pad is a peer with no
privilege a GUI lacks. Inside `input_router` the pad would be a **resident**
and the GUI a **visitor** — and the next peripheral would have to pick which of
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
| `/gamepad_driver/jog` | `barc_interfaces/JogStep` | Its own channel. See below. |
| `/controller_bindings` | `barc_interfaces/ControllerBindings` | **Latched.** What each button does now, and which pad and layout (`pad`, `layout`). |
| `/gamepad_driver/joy` | `sensor_msgs/Joy` | The pad in the canonical order, whatever the pad: what the GUI's pad map lights up. |
| each `signal_buttons` topic | `std_msgs/Bool` | True while the button is held, with every `/joy` message. |
| `/ui/event_log` | `barc_interfaces/EventLog` | Including the refusal `input_router` sent back. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | From `barc_utils.heartbeat`. |

### Subscribes
| Topic | Type | Used for |
|-------|------|----------|
| `/joy` | `sensor_msgs/Joy` | From `joy_node`, in the pad's own indices; read through its layout. |

And `/proc/bus/input/devices`, to know which pad is plugged in.
| `/system_state` | `barc_interfaces/SystemState` | Picks the profile; gates the jog. |

### Calls
`input_router/ui_action` — **and nothing else.** Not `mode_manager`, not
`motion_controller`, not `routine_manager`: this node does not know they exist.
The one call is fired and not awaited, because it runs in the `/joy` callback at
pad rate and a round trip would stall the next frame of input; the refusal comes
back on a callback and goes to the event log, so a button that did nothing says
why.

**Its own jog topic, not a shared one.** Arbitration is last-active-source-wins,
and that is not decidable if two peripherals arrive on the same channel.
`input_router` takes the source from the topic the message came in on, which is
why each peripheral gets its own name in `jog_sources`.

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `profiles_file` | empty → the data folder | See the next section for the whole order. |
| `state_file` | empty → nothing kept | Where the speed and the jog space are kept between starts of the driver. See "The settings outlive the driver, not the session". |
| `joy_topic` | `/joy` | |
| `publish_rate` | 25.0 | Hz the jog is emitted at. |
| `deadzone` | 0.15 | Rescaled, so usable travel still spans 0..1. |
| `arm_button` | `PLAY` | The "+" key; Menu on an Xbox pad. |
| `pad_layout` | `auto` | Which layout `/joy` is read with: `auto` picks it from the device, a name (`glap`, `xbox_bt`) forces one. See "Any pad, one order". |
| `input_devices_file` | `/proc/bus/input/devices` | Where the device is looked up. |
| `disarm_timeout` | 30.0 | Seconds of quiet before it disarms itself. |
| `linear_step` · `angular_step` · `joint_step` | 0.001 m · 1.0° · 1.0° | One step at full deflection and x1. |
| `button_debounce` | 0.25 | |
| `jog_topic` | `/gamepad_driver/jog` | Must match an entry in `input_router`'s `jog_sources`. |
| `action_service` | `input_router/ui_action` | The door. Relative, so it resolves in this node's namespace. |
| `signal_buttons` | `[""]` → none | Buttons published as signals for routines: `["L1=/pad/deadman"]`. See "Buttons as signals". |

## How it is started

```
ros2 launch barc_gamepad_driver gamepad_driver.launch.py joy:=true
```

which is exactly what `launch_barc.sh` runs when a pad is asked for
(`--pad` or `--both`), and what `gamepad.sh start` and `restart_app.sh` run
(one command line for all three, `PAD_COMMAND` in `nodes_common.sh`). Two
arguments: `joy` (default `true`) also starts the
`joy_node` that feeds this one, and `profiles_file` names a bindings file,
empty meaning the data folder.

**The `joy_node` belongs to this launch file and to no other.** They come up
together because one without the other is useless, and because the package to
use is not obvious. `input_router`'s own launch file deliberately starts
neither: two files each starting a `joy_node` leaves two of them publishing on
`/joy`, which fails without an error — just duplicated messages and a pad that
looks like it is sticking.

Nothing depends on this launching. The system runs without a pad, and it is
switched on and off while the rest runs: from the interface's Utilities menu
("Pad"), or `barc_cmd.sh pad on|off`, both through `projects/barc/scripts/gamepad.sh`.
So `system_watchdog` keeps `gamepad_driver` in its `on_demand_nodes` list:
never appearing is not missing, a stop announced through
`/system_watchdog/expect_stop/gamepad_driver` (which `gamepad.sh stop` does
before killing) raises nothing, and a pad that goes quiet without that notice
died on its own and is reported as a `NOTICE`, which blocks nothing.

It runs on the **wall clock**: no `use_sim_time` here or in the launch file. This
node never touches Gazebo — it reads a joystick and asks `input_router` — and a
node that carries the simulator's clock pays for `/clock` at the rate Gazebo
publishes it.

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

Before any `/system_state` has arrived — and for any mode not in that table —
the profile is `idle`. The sticks stay inert either way: jogging needs a state
that says `allow_jog`, and no state is not one.

## Armed or inert

```
DISARMED  --PLAY-->  ARMED  --PLAY, or 30 s idle-->  DISARMED
```

A pad left on a bench cannot move the arm because something fell on it. Chosen
over a held enabling device for two reasons: there is no comfortable way to hold
a button on a game pad while moving both sticks, and **a held device can be
defeated with tape** while one that expires cannot.

**Arming does not change what the arm is doing.** It only lets the pad ask
for motion. Arming while a routine runs adopts the AUTO profile and leaves the
routine alone.

**Arming guards motion, and only motion.** The sticks and the keys that move
the arm or the tool need it; what moves nothing works disarmed too
(`ALLOWED_DISARMED`, an allow list, so an action added to a profile later
needs arming until it is put there on purpose):

| works disarmed | needs arming |
|----------------|--------------|
| `estop` | the sticks, triggers and bumpers (jog) |
| `point_save`, `point_prev`, `point_next` | `point_go`, `teach_goto` |
| `teach_save`, `teach_cursor_prev`, `teach_cursor_next` | `home` |
| `work_space_prev`, `work_space_next`, `set_zero` | `tool`, `teach_tool` |
| `space_next`, `speed_up`, `speed_down` | `play` (resumes a routine) |
| `pause`, `stop`, `clear_alarm` | anything not in the left column |

A key that needs arming, pressed disarmed, says so instead of doing nothing in
silence, naming the key as the pad in hand prints it: `'Home' moves the arm: arm the pad
first (Menu)` on an Xbox, `(+)` on the glap.

**The emergency stop works armed or not.** One that needs arming first is not an
emergency stop.

## The stick mapping

Fixed for this pad, and not part of the profiles: an operator learns one layout
and it holds across every state.

| control | cartesian | joint |
|---------|-----------|-------|
| left stick | Y (left +) / X (up +) | J1 / J2 |
| L2 / R2 | Z up / down | J3 |
| right stick | roll / pitch | J4 / J5 |
| L1 / R1 | yaw − / + | J6 |

**The left stick is laid out as the interface's pad**: up and down is X,
left and right is Y, with +Y to the left, as it is seen from behind the arm
looking along +X. The pad and the screen point the same way.

**Turns combine, and so do translations, but not one with the other.** The
three translations go together: a diagonal of the left stick with a trigger is
one straight move. The three turns go together too: both axes of the right
stick, and L1/R1 on top. A translation held during a turn is left out, and the
log says so once (`a turn and a translation at once: only the turn is made`).

**The right stick snaps.** A turn about one axis alone, with no translation, is
made by turning the joint whose axis passes through the tip, which keeps
working with the wrist straight; anything else goes to the general inverse
kinematics, which refuses a yaw with the wrist straight. A thumb seldom pushes
along one axis only, so a minor component under `SNAP` (35 %) of the major one
is dropped as drift. Pushed clearly diagonal, the stick turns about both.

**Two controls pulling one axis both ways leave it out.** Both triggers (`+Z`
and `-Z`) or both bumpers (`+RZ` and `-RZ`; `J3` and `J6` jogging joints) are a
hand that does not know which way it wants, and netting them would move the arm
by the difference of two pressures nobody is judging. The axis stays still and
the log says it once per gesture: `L1 and R1 at once ask for +RZ and -RZ: that
axis is left out`. The sticks cannot clash: one stick, one axis, one sign.

**A deflection asks for a step, not a speed**: full deflection at x1 is 1 mm, or
1 degree, and the d-pad scales it. `motion_controller` makes one step at a time
and drops whatever arrives while it is busy, so the arm's speed is the size of
each step over the time the arm takes on it, not the publish rate. A step
twice as long takes about √2 times longer, since short moves are ruled by the
acceleration: x4 is roughly two to three times faster than x1, not four,
and x10 about three to four. The GUI's
buttons are the other model — one distance per press — and ask `input_router`
for it by name.

**Letting go of the stick stops the arm at once.** A step is a whole motion,
from rest to rest, and the arm finishes the one in flight: at x10, letting go a
quarter of the way into a step left it moving about half a second longer, and
up to 10 mm or 10 degrees further. So when every control goes back to rest
after a gesture that sent steps, the pad asks input_router for `stop` — the
stop button's action, a hold where the arm is that preempts the step — and only
if the system says JOG, so a stick let go never stops a routine or a goal. The
interface's jog buttons keep whole steps: a press is a distance.
In the simulator the hold is reached in 50 ms. On the arm, `arm_control` sends
the firmware a STOP: it brakes along the path as hard as each joint's braking
acceleration allows (a jog step stops in about 0.1 to 0.3 s) and holds, and
the next press waits for that to end.

**Yaw is all or nothing**, because `L1`/`R1` are buttons on this pad — there is
no third stick — so pressed, it is a full step.

**An analogue axis counts for nothing until it has been seen in mid travel.** A
pad that has just connected reports what it has not measured. A trigger rests at
`+1` and reads `-1` fully pressed, but one untouched since connecting reports a
flat `0`, which reads as *half pressed*. A stick is worse: in the messages that
carry a button it reports a flat `+1`, full deflection, until it is first moved
(measured on the `glap.play p/1`; the Xbox over Bluetooth reports real values
from the start, and the guard costs it nothing). Armed, the first button pressed on a
freshly connected pad would jog full speed along both sticks and Z. A real
movement always passes through values strictly between `0` and `1`, and those
two are exactly what the pad makes up, so each axis becomes live the first time
it is seen between them.

**And again after every reconnection**, which makes the same values up.
`joy` repeats its message at 20 Hz while the pad is there (the launch file's
`autorepeat_rate`), so more than a second without one is a pad that went away,
and every axis is dead again until it moves. A launch without the autorepeat
would reset the guard after every quiet second: keep the two together.

**The sticks are reported, not bound.** They travel on `/controller_bindings`
alongside the buttons — as `STICK_L`, `STICK_R`, `L2 / R2`, `L1 / R1` and the
arming button — with an empty `action`, because there is no action to run. The
jog space and the speed travel as fields of their own (`space`, `speed`), so
the GUI says them in its language and draws the sticks for the space. A pendant tab that showed only
the half an operator can rearrange would be showing half a pendant.

**The increments come from this node's own timer**, not from the arrival of a
`/joy` message: `_tick` runs at `publish_rate` and reads the last axes it was
given, so a stick held still off centre keeps producing increments even though
nothing new is arriving.

`joy`, never `joy_linux`: the latter does not reconnect over Bluetooth, so the
pad dies silently the first time it sleeps. The launch file gives it
`autorepeat_rate: 20.0` and a `deadzone: 0.05` of its own, well inside the 0.15
applied here, so the shaping is done in one place.

## Any pad, one order

Every model numbers its axes and buttons its own way. So `/joy` is read
through a **layout** -- a table from each control's name to the index this
model gives it, in `barc_gamepad_driver/layouts.py` -- into one fixed order,
the **canonical** one, and everything after that sees only that order: the
jog, the profiles, the GUI's pad map. The canonical order is the `glap.play
p/1`'s, BARC's first pad, so with it the translation changes nothing.

| layout | pad | matched by (bus:vendor:product) |
|--------|-----|------------|
| `glap` | glap.play p/1 | nothing: the default, for any pad no other layout matches |
| `xbox_bt` | Xbox Wireless Controller (Series X/S) over Bluetooth, kernel driver `hid-microsoft` | `0005:045e:0b13` |

**Which one** is decided from the device, on every connection: the first
joystick in `/proc/bus/input/devices` (the one `joy_node` opens) is matched
by bus, vendor and product. The bus is part of it because the same pad is
read by another kernel driver over USB, which numbers its controls
differently: the Xbox over USB (`xpad`) is not `xbox_bt`, and until it is
measured it is read with the default. An unknown pad is read with `glap` and
the log says so, with its ids: `unknown pad 'Some Pad' (0003:1234:abcd); read
with the glap layout`. A known one: `pad 'Xbox Wireless Controller', xbox_bt
layout`. `pad_layout` forces one.

**The canonical controls**, and where each pad has them:

| control | canonical | glap | xbox_bt |
|---------|-----------|------|---------|
| left stick X / Y | axes 0 / 1 | 0 / 1 | 0 / 1 |
| right stick X / Y | 2 / 3 | 2 / 3 | 2 / 3 |
| R2 / L2 (+1 at rest, -1 pressed) | 4 / 5 | 4 / 5 | RT 4 / LT 5 |
| d-pad X / Y (left, up +) | 6 / 7 | 6 / 7 | 6 / 7 |
| A B X Y | buttons 0 1 3 4 | 0 1 3 4 | 0 1 3 4 |
| L1 R1 | 6 7 | 6 7 | LB 6, RB 7 |
| L2D R2D (digital trigger) | 8 9 | 8 9 | none |
| SELECT PLAY | 10 11 | "-" 10, "+" 11 | View 10, Menu 11 |
| CAPTURE | 12 | none | Share 15 |
| L3 R3 | 13 14 | 13 14 | 13 14 |
| HOME | 15 | 15 | Xbox key 12 |

**The profiles name controls, never indices**, so one profiles file holds for
every pad: on the Xbox, the stop is View, arming is Menu and HOME is the Xbox
key. A control a pad does not have reads at rest.

**A new pad** is an entry in `LAYOUTS`: run `joy_node`, move each control
alone, write down the index, and add its `match` from
`/proc/bus/input/devices`. Nothing else changes, the GUI included: the driver
republishes the pad in the canonical order on `/gamepad_driver/joy`, which is
what the pad map reads, and names the pad and the layout on
`/controller_bindings`.

## A pad that goes quiet is gone

`joy` repeats its message at 20 Hz while a pad is there. If none arrives for
more than a second -- Bluetooth lost, a flat battery, the Xbox key held until
the pad switches off -- the last message is not what the pad is doing any
more: the driver drops it, so the sticks read at rest, brakes a jog in flight
(the same `stop` as letting go), and **disarms** the pad, saying so:
`the pad went quiet: jog stopped and pad disarmed`. Back, it has to be armed
again by hand. Before this, the last message stayed: a link lost with a stick
pushed kept the arm jogging, and a stick off centre counts as use, so the pad
did not even disarm itself.

## Where the profiles file lives

The bindings are data an operator edits, not code, so the file lives outside
the repo, in BARC's data folder:

```
~/.local/share/barc/controller_profiles.yaml
```

Three places are tried, in this order:

| # | Where | For |
|---|-------|-----|
| 1 | the `profiles_file` parameter | a launch file naming one explicitly |
| 2 | `$BARC_CONTROLLER_PROFILES` | trying a second pad against its own bindings without editing a launch file |
| 3 | `barc_utils.paths.data_path("controller_profiles.yaml")` | the file an operator actually edits |

The third one is asked of `barc_utils` rather than written out here, which
is what keeps this node, `routine_manager.launch.py` and `tool_manager.launch.py`
-- the three callers that name files in that folder -- landing on the same
directory. `data_path` follows the XDG rules (`$XDG_DATA_HOME/barc`, else
`~/.local/share/barc`), and `$BARC_DATA_DIR` overrides them entirely, for a
library kept somewhere else. There is no absolute path to anybody's home
anywhere in this package.

If the file is not there, **it is written**: the defaults compiled into
`DEFAULT_PROFILES` are dumped to that path on first run. Seeding rather than
starting empty means the pad works the first time it runs, and the file that
appears documents its own format. If the file is unreadable or its YAML is
broken, the compiled defaults are used and the log says so.

Next to the profiles file the driver writes **`NEW_PAD.md`**, the operator's guide (in
Spanish) to the profiles and to adding a pad: how to tell whether a pad needs
a layout, how to measure one with `joy_node`, how to write it in
`layouts.py`, and the profiles' format. Its source is `NEW_PAD.md` in this
package; it is rewritten on every start where it differs, so it always
matches the version that runs, and it says not to edit it there.

## Profiles are data

One YAML, one block per profile, and the bindings can be rearranged: adding a
button to a profile is an edit, not a release. They also travel on
`/controller_bindings` so a GUI can show what each button does right now — the
pad changes meaning with the state, and a printed card on the wall would be
wrong half the time.

This is what ships, and what the starter file contains:

| Control | `idle` | `teach` | `auto` | `estop` | `alarm` |
|---------|--------|---------|--------|---------|---------|
| `A` | | `save_point` | `pause` | | |
| `B` | *`space_next`* | *`space_next`* | `play` | | |
| `X` | `teach_toggle` | `teach_toggle` | `stop` | | |
| `Y` | | | | | `clear_alarm` |
| `HOME` | `home` | `home` | | | |
| `SELECT` (`-`) | `estop` | `estop` | `estop` | `estop` (rearm) | `estop` |
| `PAD_UP` | *`speed_up`* | *`speed_up`* | | | |
| `PAD_DOWN` | *`speed_down`* | *`speed_down`* | | | |

**HOME goes home**, the word on the key, and the **emergency stop is on
`SELECT`** in every profile: the same key whatever the state, and it works
armed or not. The **speed of the sticks is on the d-pad**, not on the stick
clicks, because pressing a stick while jogging moves it. There is no key for
the reference frame: the pad jogs in the frame the system has active.

### The three in italics never leave this node

`space_next`, `speed_up` and `speed_down` are **not** `input_router` actions, and
looking for them there is a waste of an afternoon: they are intercepted in
`_edge` before anything is sent. Everything else in that table is dispatched
verbatim as a `TriggerAction` and has to exist as an `_act_<name>` on the other
side.

They stay here because **the jog space and the step scale are properties of this
pad, not of the arm**. A GUI jogging at the same time has its own space and its
own step; asking the system to hold one shared value would make two interfaces
fight over a setting neither of them owns. `space_next` switches between the
two `SPACES`, cartesian and joints, the two the interface's jog has: joints
stay because the way out of a straight wrist, where a cartesian turn of the
tool is refused, is a jog of J5;
`speed_up`/`speed_down` walk `SPEEDS` — 0.25 · 0.5 · 1 · 2 · 3 · 4 · 5 · 6 · 8 · 10, starting
at 1 and clamped at both ends — which multiplies the three steps in the
parameter table; the log says the step it gives (`speed x4 (4 mm, 4 degrees
per step)`). Both publish a fresh `/controller_bindings`, so the screen
shows the change without being told.

### The settings outlive the driver, not the session

The speed and the jog space are the pad's own, and they live in the driver:
switched off and on again -- from Utilities, from the terminal, by the pad map
-- it used to come back at x1 and cartesian, in the middle of a job done at
another speed. With `state_file` it writes both on every change and reads
them when it starts, and says so in the log (`pad settings restored: speed
x4, jog joint`).

**The memory is the session's.** BARC's scripts name the file
(`PAD_STATE`, `/tmp/barc_pad_state.json`, in `nodes_common.sh`) and delete it
wherever a session begins or ends: `stop.sh`, `restart_app.sh` (Restart the
layer) and `launch_barc.sh` when it starts a system that was not up. So
restarting the whole network of nodes starts from the defaults, and only the
pad switched off and on by itself comes back as it was. A file that cannot
be read, or that names a speed or a space this driver does not have, is
ignored whole. Without the parameter -- a driver run by hand, a probe --
nothing is kept.

### The pad reaches what the menus have, and adds nothing

Every binding is a shortcut to something the interface already offers. In
`idle`, the profile for jogging: `A` is the tool (`tool` with no argument:
tool_manager decides what the fitted tool does), `Y` saves a point, the
d-pad's left and right walk the saved points and `X` goes to the chosen one,
`L3` and `R3` walk the work spaces (absolute, 1, 2, 3) back and forth, and
`L3+R3` sets the zero of the active one. TEACH is not entered from
the pad: it is entered on purpose, from its menu.

**`teach` uses the same gestures on the routine being taught**: `Y` saves a
point after the cursor, the d-pad's left and right walk the cursor, `X` goes
to the point under it and `A` works the tool and writes the step. Here they
go through the door (`teach_save`, `teach_cursor_prev`/`_next`, `teach_goto`,
`teach_tool`), because the session and its cursor live in the system: they
work with no interface open. Starting, finishing, discarding, re-teaching and
deleting are the menu's.

**The points are the interface's.** They live in the Goals box of the Motion
tab, for its session, so `point_save`, `point_prev`, `point_next` and
`point_go` (`GUI_ACTIONS`) do not go through the door: they travel on
`~/ui_request` and the interface does what its own button does -- Take and +,
choosing in the list, Go -- and what moves the arm goes through the door from
there. **With no interface open they do nothing and say so** in the log
(`'Save point' needs the interface, and it is not open`): there is no list to
act on.

**A control with a `+` is two pressed together**, `L3+R3`. Its press is the
moment the second one lands. The zero is a deliberate act, and one stick is
clicked by accident while jogging; two at once are not. **A control that is
also half of a pair acts when it is let go**, and only if the pair was not
made meanwhile: `L3` alone changes the work space on the way up, so pressing
`L3+R3` for the zero does not first change the space it is meant for.

### Binding something else

The control names a profile may use are the keys of `BUTTONS` — `A`, `B`, `X`,
`Y`, `L1`, `R1`, `L2D`, `R2D`, `SELECT`, `PLAY`, `L3`, `R3`, `HOME` — plus the four
the d-pad produces: `PAD_LEFT`, `PAD_RIGHT`, `PAD_UP`, `PAD_DOWN`. The d-pad
arrives as two axes and is turned into four buttons here, because pressing a
direction is one action and not a stream. **`L1`/`R1` as buttons, `L2D`,
`R2D`, `L3`, `R3`, `PAD_LEFT` and `PAD_RIGHT` are bindable and bound to
nothing** in the shipped profiles.

`PLAY` is the exception: it is the `arm_button`, handled before the profile is
consulted, so binding it does nothing while it holds that job.

A binding is `{action: <name>, label: <text>}`, and may carry `argument:` —
which is how a button reaches an action that needs one, `run_routine` for
instance. The `label` is what the GUI shows; it falls back to the action name.

## If you are extending this

**To support a different pad**: change `BUTTONS` and the `AXIS_*` constants.
They sit together at the top of `gamepad_driver_node.py`, above the class, and
nothing below them indexes `msg.axes` or `msg.buttons` by number — every use goes
through a name. Two facts about this pad are *not* indices and need looking at as
well: `_tick` asks for `AXIS_LX` with `invert=True` because this one reports the
left stick's X backwards, and `_trigger` assumes the `+1` at rest / `-1` pressed
convention described above.

**One of each table, and no more.** `BUTTONS`, `SPACES`, `SPEEDS`,
`PROFILE_FOR_MODE`, `ALWAYS_ALLOWED` and `DEFAULT_PROFILES` are each written
exactly once. Python keeps the *last* assignment to a module-level name, so a
second copy further down would not be an override — it would be a trap: the copy
you opened still looks live, editing it changes nothing, and there is no error
and no warning to say which one the node is running. Edit them where they are; a
second pad that wants a different layout gets its own profiles file.

**To add a button**: bind it in the YAML to an action `input_router` already
offers, with an `argument:` if that action needs one. If the action does not
exist, add it *there* — reaching past the door from here would put a second hand
on the arm. The only names that may be handled locally are settings of this pad,
the way the three in italics above are; anything that reaches the arm goes
through the door.

**To write another peripheral**: copy the shape, not the code. It needs a jog
topic listed in `input_router`'s `jog_sources` and a client of `~/ui_action`.
That is the whole contract.

## Not built yet

**A mapping wizard.** Rebinding is editing YAML today; a Qt wizard that watches
`/joy` and writes the file needs no changes here.

**Routines bound to buttons, and a step-by-step mode.** Both are additions to
`input_router`'s vocabulary rather than to this node.

**Reading the GUI's open menu to pre-select a profile.** Deliberately deferred:
the pad would follow the *screen* rather than the *machine*.

## Buttons as signals

`signal_buttons` turns buttons into `std_msgs/Bool` topics that a routine can
read under `signals:` (a dead-man held on L1, a "go on" on R1):

```yaml
signal_buttons: ["L1=/pad/deadman", "R1=/pad/go"]
```

| Rule | Why |
|---|---|
| `CONTROL=/topic`, a control of the canonical order (`L1`, `R1`, `A`, ...) | The same names as the profiles. A bad entry is logged and skipped; the rest work. |
| Published with every `/joy` message (true while held) | `joy_node` repeats `/joy`, so the topic has a heartbeat: give the signal `stale: 0.3` and a pad that drops reads unknown, and unknown reads false. |
| Never on BARC's own topics (`/arm_*`, `/ui/*`, `/barc/*`, `/gamepad_driver/*`, `/estop_button`, `/jog_step`, `/joint_states`, `/joy`) | A signal is the routine's input, not a way into BARC. |
| A signal button also bound in the active profile is warned about, and does both | Better unbind it there. |

A button read this way is a condition of the routine, **not a safety
function**: it arms nothing, releases no stop and changes no mode. See
`barc_signal_examples/routines/deadman_example.yaml`.
