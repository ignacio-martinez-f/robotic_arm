> Spanish version: [../../es/packages/barc_gamepad_driver.md](../../es/packages/barc_gamepad_driver.md)
> Both files have the same structure; change them together.

# barc_gamepad_driver

**The gamepad, and nothing else.** Which axis is which, what each button does in
each state, when the pad is armed, and how far a thumb has to push before the
arm moves. Nothing else in the system knows any of it.

It **owns no authority and cannot move the arm**. It reads `/system_state` like
every other node and asks: its buttons go to `input_router`'s `~/ui_action`
service, its sticks go out as jog steps on a topic of their own. `mode_manager`
authorises and `motion_controller` executes. The node calls no node other than
`input_router`. For the whole system see
[`architecture.md`](../barc/architecture.md).

## Why it is its own node

The pad is a peripheral, like the GUI, and has no privilege the GUI lacks. Both
ask through the same door: everything this node does, it does through
`input_router`'s `~/ui_action` and a jog topic. If something here could not be
expressed that way, that would be a hole in the action vocabulary, not a reason
to reach around it.

It owns **the device**: the indices, the deadzone, the arming timer, the
profiles, and the jog space and the speed the sticks are working in. The last
two are properties of how this pad is being used, not of the arm: a GUI jogging
at the same time has its own.

## Files of the package

The package folder is `projects/barc/ros2_ws/src/barc_gamepad_driver/` and the
Python module is `barc_gamepad_driver/` inside it. The node class
`GamepadDriver` is gathered from partial classes (mixins), one per
responsibility, which share the state of one object. Each lists in its module
docstring the node attributes it reads and writes.

| File | Responsibility |
|------|----------------|
| `gamepad_driver_node.py` | The map of the node: header, imports, the class that gathers the mixins, its wiring (`__init__`: every parameter, publisher, subscription, client and timer) and `main`. |
| `controls.py` | The axes and buttons by name (`AXIS_*`, `BUTTONS`), taken from the canonical order of `layouts.py`. Pure. |
| `layouts.py` | Which pad is plugged in and where each of its controls is in `/joy`: the canonical order, one table per pad (`LAYOUTS`), reading `/proc/bus/input/devices`. Pure. |
| `signals.py` | Buttons as signals: the topic rules and `parse_signal_buttons`. Pure. |
| `settings.py` (`SettingsMixin`) | The pad's own jog space and speed (`SPACES`, `SPEEDS`), kept in the state file. |
| `profiles.py` (`ProfilesMixin`) | The profiles: where the file is, loading it, the guide next to it, which profile serves the state (`PROFILE_FOR_MODE`, `DEFAULT_PROFILES`), `/controller_bindings`. |
| `pad.py` (`PadMixin`) | Reading the pad: which pad, `/joy` in the canonical order, live axes, signals out, a pad that goes quiet. |
| `buttons.py` (`ButtonsMixin`) | Presses: edges, pairs, debounce, the arming check (`ALLOWED_DISARMED`), and where each action goes (`GUI_ACTIONS` to the interface, the rest through the door). |
| `arming.py` (`ArmingMixin`) | Arming by hand and disarming after quiet. |
| `jog.py` (`JogMixin`) | Sticks, triggers and bumpers into jog steps; clashes; the brake. |
| `launch/gamepad_driver.launch.py` | Brings up the node and the `joy_node` that feeds it. |
| `NEW_PAD.md`, `NEW_PAD.es.md` | The operator's guide to adding a pad and to the profiles, in English and in Spanish. |
| `test/` | The tests (section "Tests"). |

## Topics

### Reads

| Topic | Type | Used for |
|-------|------|----------|
| `/joy` (`joy_topic`) | `sensor_msgs/Joy` | From `joy_node`, in the pad's own indices; read through its layout. |
| `/system_state` (latched) | `barc_interfaces/SystemState` | Picks the profile and says whether jogging is allowed (`allow_jog`). |

It also reads the file named by `input_devices_file` (`/proc/bus/input/devices`)
to know which pad is plugged in.

### Publishes

| Topic | Type | Notes |
|-------|------|-------|
| `jog_topic` (`/gamepad_driver/jog`) | `barc_interfaces/JogStep` | The jog steps. Its own channel (below). |
| `/controller_bindings` (latched) | `barc_interfaces/ControllerBindings` | What each control does now, and which pad and layout. |
| `/gamepad_driver/joy` (`~/joy`) | `sensor_msgs/Joy` | The pad in the canonical order, whatever the pad: what the GUI's pad map lights up. |
| `/gamepad_driver/ui_request` (`~/ui_request`) | `std_msgs/String` | The name of an action for the interface to carry out (`GUI_ACTIONS`). |
| each `signal_buttons` topic | `std_msgs/Bool` | True while the button is held, sent with every `/joy`. |
| `/ui/event_log` | `barc_interfaces/EventLog` | What the pad tells the operator, including the refusals `input_router` sends back. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | From `barc_utils.heartbeat`. |

**Its own jog topic, not a shared one.** Arbitration in `input_router` is
last-active-source-wins, and that is not decidable if two peripherals arrive on
the same channel. `input_router` takes the source from the topic the message
came in on, so `jog_topic` must be one of its `jog_sources` (whose default
includes `/gamepad_driver/jog`).

### Calls

`input_router/ui_action` (`action_service`), a `barc_interfaces/srv/TriggerAction`
with `action` and `argument`. It is relative, so it resolves in the node's
namespace. The request is fired and not awaited: it runs in the `/joy` callback
at pad rate, and a round trip would stall the next frame of input. The refusal
comes back on a callback and goes to the event log as `<action> refused:
<message>`, so a button that did nothing says why. If the service is not ready
the log says `input_router is not answering`.

### Timers

`_tick` at `publish_rate` turns the last axes into jog steps, so a stick held
still off centre keeps producing steps although nothing new arrives. A timer of
1 s (`_housekeeping`) disarms an idle pad and republishes
`/controller_bindings`. Everything runs in one reentrant callback group on a
multi-threaded executor.

## Parameters

| Name | Default | Unit | Meaning |
|------|---------|------|---------|
| `profiles_file` | `""` | path | The profiles file. Empty: `BARC_CONTROLLER_PROFILES`, then the data folder (section "Where the profiles file lives"). |
| `state_file` | `""` | path | Where the speed and the jog space are kept. Empty: nothing is kept and every start is x1 and cartesian. |
| `joy_topic` | `/joy` | | The topic `joy_node` publishes on. |
| `publish_rate` | 25.0 | Hz | How often the sticks are turned into jog steps. |
| `deadzone` | 0.15 | fraction of full deflection | Stick travel ignored around the centre; the rest is rescaled to span 0..1. |
| `arm_button` | `PLAY` | control name | The button that arms and disarms the pad (the "+" key; Menu on an Xbox). |
| `disarm_timeout` | 30.0 | s | Seconds without input before the pad disarms itself. |
| `linear_step` | 0.001 | m | One cartesian translation step at full deflection and x1. |
| `angular_step` | 1.0 | deg | One cartesian turn step at full deflection and x1. |
| `joint_step` | 1.0 | deg | One joint step at full deflection and x1. |
| `button_debounce` | 0.25 | s | A button is deaf this long after a press. |
| `jog_topic` | `/gamepad_driver/jog` | topic | Where the jog steps go. |
| `action_service` | `input_router/ui_action` | service | The door. |
| `pad_layout` | `auto` | layout name | Which layout `/joy` is read with: `auto` picks it from the device on every connection, a name from `layouts.LAYOUTS` forces one. |
| `input_devices_file` | `/proc/bus/input/devices` | path | Where the plugged-in pad is looked up. |
| `signal_buttons` | `[""]` (none) | list of `CONTROL=/topic` | Buttons published as signals (section "Buttons as signals"). |

A step is a size, not a rate (section "Jog"): `linear_step`, `angular_step` and
`joint_step` are multiplied by the speed factor.

## How it is started

```
ros2 launch barc_gamepad_driver gamepad_driver.launch.py joy:=true
```

The launch file starts `joy_node` (package `joy`, with `autorepeat_rate` 20.0
and `deadzone` 0.05) and `gamepad_driver`. It takes three arguments:

| Argument | Default | Effect |
|----------|---------|--------|
| `joy` | `true` | Also start `joy_node`. |
| `profiles_file` | `""` | Passed to the node's `profiles_file`. |
| `state_file` | `""` | Passed to the node's `state_file`. |

The two start together because one without the other is useless, and because
the package to use is not obvious: `joy`, never `joy_linux`, which does not
reconnect over Bluetooth, so the pad dies silently the first time it sleeps. The
`joy_node` belongs to this launch file only; `input_router`'s own launch file
starts none, since two of them would publish on `/joy` at once. `joy_node`'s
deadzone is much smaller than the node's own, so the shaping is done in one
place. The launch file sets no `use_sim_time`: the node reads a joystick and
asks `input_router`, and never needs the simulator's clock.

The scripts run this one command line (`PAD_COMMAND` in
`projects/barc/scripts/nodes_common.sh`, with `state_file` set to `PAD_STATE`,
`/tmp/barc_pad_state.json`) from `launch_barc.sh` (`--pad`, `--both`),
`gamepad.sh` and `restart_app.sh`.

Nothing depends on this launching: the system runs without a pad.
`system_watchdog` lists `gamepad_driver` in its `on_demand_nodes`, so it never
appearing is not a fault, a stop announced through
`/system_watchdog/expect_stop/gamepad_driver` raises nothing, and a pad that
goes quiet without that notice is reported as a `NOTICE`, which blocks nothing.

## The profile follows the state

`/system_state` picks the profile (`PROFILE_FOR_MODE`):

| Mode | Profile |
|------|---------|
| `MODE_IDLE` | `idle` |
| `MODE_TEACH` | `teach` |
| `MODE_AUTO` | `auto` |
| `MODE_ESTOP` | `estop` |
| `MODE_ALARM` | `alarm` |

`MODE_JOG` and `MODE_MOVE` are folded back into `base_mode` before the lookup:
they are consequences of work the operator is already doing, so nudging a stick
must not swap the buttons out from under the thumb. Any other mode, and the time
before the first `/system_state`, gives `idle`. A profile that is absent from
the file binds nothing. Arming does not affect which profile is in force.

## Arming and the disarmed pad

```
DISARMED  --arm_button-->  ARMED  --arm_button, a quiet pad, or disarm_timeout without input-->  DISARMED
```

The pad moves nothing until armed, and disarms itself after `disarm_timeout`
without input (checked once a second, `_housekeeping`). A pad left on a bench
cannot move the arm because something fell on it, and unlike a held enabling
device this cannot be defeated with tape. **Arming does not change what the arm
is doing**: it only lets the pad ask for motion.

What counts as input, which resets the timer: toggling the arm button, a
press that is carried out, and a jog step being sent (a stick off centre). A
press refused for being disarmed does not.

The messages: `pad armed; it disarms itself after <n> s unused`, `pad
disarmed`, `pad disarmed through inactivity`.

**Arming guards motion, and only motion.** The sticks, triggers and bumpers need
it, and so does every button action that is not in `ALLOWED_DISARMED`. That set
is an allow list, so an action added to a profile later needs arming until it is
put there on purpose:

```
estop
point_save  point_prev  point_next
teach_save  teach_cursor_prev  teach_cursor_next
work_space_prev  work_space_next  set_zero
space_next  speed_up  speed_down
pause  stop  clear_alarm
```

In the shipped profiles, `tool`, `teach_tool`, `home`, `point_go`, `teach_goto`
and `play` need arming. Pressed disarmed, such a key says so instead of doing
nothing in silence, naming the arm button as the pad in hand prints it:
`'Home' moves the arm: arm the pad first (Menu)` on an Xbox, `(+)` on the glap.

**The emergency stop works armed or not.** One that needs arming first is not an
emergency stop.

### A pad that goes quiet is gone

`joy` repeats its message at 20 Hz while the pad is there. When none arrives for
more than a second (`_reconnect_gap`), the pad is taken as gone, checked on
every tick: the last message is dropped (the sticks read at rest), a jog in
flight is braked, and the pad **disarms**, saying `the pad went quiet: jog
stopped and pad disarmed`. It has to be armed again by hand. A quiet pad that
was disarmed and not jogging says nothing.

## Profiles

### Where the profiles file lives

The bindings are data an operator edits, not code. The file is found in this
order (`barc_utils.paths.resolve`):

| # | Where | For |
|---|-------|-----|
| 1 | the `profiles_file` parameter | a launch file naming one |
| 2 | `$BARC_CONTROLLER_PROFILES` | trying a second pad against its own bindings without editing a launch file |
| 3 | `controller_profiles.yaml` in BARC's data folder | the file an operator edits |

The first two are expanded (`~`) and made absolute. The data folder is
`$BARC_DATA_DIR` when set, otherwise `$XDG_DATA_HOME/barc`, otherwise
`~/.local/share/barc`.

If the file is not there it is written from `DEFAULT_PROFILES` (the log says
`starter profiles written to <path>`). If it cannot be written, or cannot be
read, or has no `profiles` block, the built-in profiles are used, and the log
says why for the first two. Next to the profiles file the node writes
`NEW_PAD.md` (English) and `NEW_PAD.es.md` (Spanish) on every start where the
installed copy differs, so they match the version that runs; their first lines
say not to edit them there.

### The shipped profiles

`DEFAULT_PROFILES` is what the starter file holds. Each entry is `CONTROL:
{action, label}`:

| Control | `idle` | `teach` | `auto` | `estop` | `alarm` |
|---------|--------|---------|--------|---------|---------|
| `A` | `tool` | `teach_tool` | `pause` | | |
| `B` | `space_next` | `space_next` | `play` | | |
| `X` | `point_go` | `teach_goto` | `stop` | | |
| `Y` | `point_save` | `teach_save` | | | `clear_alarm` |
| `PAD_LEFT` | `point_prev` | `teach_cursor_prev` | | | |
| `PAD_RIGHT` | `point_next` | `teach_cursor_next` | | | |
| `PAD_UP` | `speed_up` | `speed_up` | | | |
| `PAD_DOWN` | `speed_down` | `speed_down` | | | |
| `L3` | `work_space_prev` | `work_space_prev` | | | |
| `R3` | `work_space_next` | `work_space_next` | | | |
| `L3+R3` | `set_zero` | `set_zero` | | | |
| `HOME` | `home` | `home` | | | |
| `SELECT` | `estop` | `estop` | `estop` | `estop` (label "Rearm") | `estop` |

The emergency stop is on `SELECT` in every profile, the same key whatever the
state; in `estop` it is the rearm. The pad reaches what the menus already have
and adds nothing of its own. `teach` repeats the gestures of `idle` on the
routine being taught: those actions go through the door (the session and its
cursor live in the system), so they work with no interface open. TEACH itself is
not entered from the pad.

### Three actions never leave the node

`space_next`, `speed_up` and `speed_down` are not sent to `input_router`:
`ButtonsMixin._press` handles them here, because the jog space and the step
scale are the pad's own. `space_next` cycles `SPACES`, cartesian then joint
(the two spaces the interface's jog has; joints stay because the way out of a
straight wrist, where a cartesian turn of the tool is refused, is a jog of J5).
`speed_up` and `speed_down` step through `SPEEDS`, clamped at both ends:

```
0.25  0.5  1.0  2.0  3.0  4.0  5.0  6.0  8.0  10.0     (starts at 1.0)
```

The log says `jog <space>` and `speed x<n> (<mm> mm, <deg> degrees per step)`.
Each change is saved (next section) and republishes `/controller_bindings`.

### Actions of the interface

`point_save`, `point_prev`, `point_next` and `point_go` (`GUI_ACTIONS`) are the
interface's own buttons: the points live in its Goals box, for its session. They
are published as the action's name on `~/ui_request`, the interface does what
its button does, and whatever moves the arm goes through the door from there.
The interface being subscribed is how the node knows it is open: with none the
key says `'<label>' needs the interface, and it is not open`.

### Any other action

Anything else is sent to `input_router` as a `TriggerAction` with the binding's
`argument` (empty if none). `input_router` dispatches by method name and
answers `unknown action '<name>'` for one it lacks, which reaches the log as a
refusal. To add a button, bind it to an action `input_router` already offers; if
the action does not exist, it is added there.

### Pairs

A control with a `+` is two pressed together (`L3+R3`). Its press is the moment
the last one lands. A control that is also half of a pair acts when it is
**let go**, and only if the pair was not made meanwhile (`_edge_shared`):
`L3` alone changes the work space on the way up, so pressing `L3+R3` for the
zero does not first change the space it is meant for.

### Bindable controls

The names a profile may use are the keys of `BUTTONS` (`A`, `B`, `X`, `Y`, `L1`,
`R1`, `L2D`, `R2D`, `SELECT`, `PLAY`, `CAPTURE`, `L3`, `R3`, `HOME`) and the four
the d-pad produces: `PAD_LEFT`, `PAD_RIGHT`, `PAD_UP`, `PAD_DOWN` (the d-pad
arrives as two axes and is read at a threshold of 0.5, so a direction is one
press). `arm_button` (`PLAY`) is handled before the profile is consulted, so
binding it does nothing while it holds that job. A binding may carry
`argument:`, and `label` falls back to the action name. The sticks, triggers and
bumpers are not bindable: they are the jog.

### `/controller_bindings`

Published (latched) on every change of state, profile, arming, speed, space or
pad, and by the 1 s timer. It carries `profile`, `for_mode`, `armed`,
`disarm_in` (seconds until the pad disarms, 0 when disarmed), `speed`, `space`,
`pad`, `layout` and one entry per binding. After the bindings come entries with
an empty `action` for what is fixed rather than bound: `STICK_L` ("Y / X"),
`STICK_R` ("roll / pitch"), `L2 / R2` ("Z up / down"), `L1 / R1` ("yaw - / +")
and the arm button ("arm / disarm the pad").

## The settings outlive the driver, not the session

With `state_file`, the speed and the jog space are written on every change as
JSON (`{"speed": 4.0, "space": "joint"}`) and read when the driver starts
(`pad settings restored: speed x4, jog joint`). A file that is not there is a
new session; one that cannot be read, or that names a speed or a space this
driver does not have, is ignored whole and said once (`pad settings not
restored (...); starting at x1, cartesian`). The file belongs to the session:
the scripts name it (`PAD_STATE`) and delete it where a session begins or ends
(`stop.sh`, `restart_app.sh`, and `launch_barc.sh` when it starts a system that
was not up), so only a pad switched off and on by itself comes back as it was.

## Jog

Sticks, triggers and bumpers are fixed for the pad and are not part of the
profiles: an operator learns one layout and it holds across every state.

| Control | Cartesian | Joint |
|---------|-----------|-------|
| left stick | up and down: X; left and right: Y (+Y to the left, as seen from behind the arm looking along +X) | J1 (left-right), J2 (up-down) |
| `L2` / `R2` | Z up / down (`L2` up) | J3 |
| right stick | `RX` roll, `RY` pitch | J4 (`RX`), J5 (`RY`) |
| `L1` / `R1` | yaw - / + (`R1` is +) | J6 |

Steps go out only when the pad is armed, a message has arrived, and the last
`/system_state` has `allow_jog`. No state is not a state that allows it. Each
`JogStep` carries the frame `active_frame` of that state and the space.

**A deflection asks for a step, not a speed.** Full deflection at x1 is
`linear_step`, `angular_step` or `joint_step`, scaled by the `SPEEDS` factor.
`motion_controller` makes one step at a time and drops whatever arrives while it
is busy, so the arm's speed comes from how big each step is and how long the arm
takes over it, never from how often the node publishes.

**Triggers** read +1 at rest and -1 fully pressed; the node uses
`(1 - axis) / 2` clamped to 0..1. **Bumpers** are buttons, so yaw is all or
nothing: a full step.

**Turns combine, and so do translations, but not one with the other**
(cartesian). A translation held during a turn is left out and the log says once
`a turn and a translation at once: only the turn is made`.

**The right stick snaps.** A minor component under `SNAP` (0.35) of the major
one is the thumb's drift and is dropped, so a turn pushed roughly along one axis
is that turn alone; pushed clearly diagonal, it turns about both. A turn about
one axis alone is made by `motion_controller` by turning the joint whose axis
passes through the tip, which keeps working with the wrist straight, whereas the
general inverse kinematics refuses a yaw there. Joint space has no snapping.

**Two controls pulling one axis both ways leave it out.** Both triggers, or both
bumpers, are a hand that does not know which way it wants, and netting them out
would move the arm by the difference of two pressures nobody is judging. The
axis is left still and the log says once per gesture `L2 and R2 at once ask for
+Z and -Z: that axis is left out` (`L1 and R1 ... +RZ and -RZ`; `J3` and `J6` in
joint space). The sticks cannot clash.

**An analogue axis counts for nothing until it has been seen in mid travel.** A
pad that has just connected reports what it has not measured: a trigger a flat 0
(half pressed) and a stick a flat +1 in messages that carry a button. Armed, the
first button pressed would jog at full speed. A real movement passes through
values strictly between 0 and 1 (in magnitude, 0.001 to 0.99), so an axis
becomes live the first time it is seen there, and every axis is dead again on
each reconnection (the quiet gap above).

### The brake on release

A step is a whole motion that starts and ends at rest, and the arm finishes the
one in flight. When every control returns to rest after a gesture that sent
steps, or when the pad is disarmed or goes quiet with a stick pushed, the pad
asks `input_router` for `stop`, the stop button's action, without logging a
refusal (it is not a press). It does so only if `/system_state` says `MODE_JOG`,
so a stick let go never stops a routine or a goal someone else started. When the state
stops allowing jog, the gesture is dropped without a `stop`.

## Any pad, one order

Every model numbers its axes and buttons its own way. `/joy` is read through a
**layout**, a table from each control's name to the index the model gives it
(`layouts.LAYOUTS`), into the **canonical** order, and everything after sees only
that order: the jog, the profiles, the GUI's pad map. A control the pad lacks
reads at rest (triggers +1, everything else 0).

| Layout | Pad | Matched by (bus:vendor:product) |
|--------|-----|---------------------------------|
| `glap` | glap.play p/1 | nothing: the default, for any pad no other layout matches |
| `xbox_bt` | Xbox Wireless Controller over Bluetooth | `0005:045e:0b13` |

The canonical order, and where each pad has its controls:

| Control | Canonical | `glap` | `xbox_bt` |
|---------|-----------|--------|-----------|
| `LX`, `LY` (left stick axes) | 0, 1 | 0, 1 | 0, 1 |
| `RX`, `RY` (right stick axes) | 2, 3 | 2, 3 | 2, 3 |
| `R2`, `L2` (triggers) | 4, 5 | 4, 5 | 4, 5 |
| `PADX`, `PADY` (d-pad axes) | 6, 7 | 6, 7 | 6, 7 |
| `A`, `B`, `X`, `Y` | 0, 1, 3, 4 | 0, 1, 3, 4 | 0, 1, 3, 4 |
| `L1`, `R1` | 6, 7 | 6, 7 | 6, 7 |
| `L2D`, `R2D` | 8, 9 | 8, 9 | none |
| `SELECT`, `PLAY` | 10, 11 | 10, 11 | 10, 11 |
| `CAPTURE` | 12 | none | 15 |
| `L3`, `R3` | 13, 14 | 13, 14 | 13, 14 |
| `HOME` | 15 | 15 | 12 |

(Axes are indices into `axes`, the rest into `buttons`.) The printed names of
the keys used in messages are `-` and `+` on the glap, and on the Xbox `View`,
`Menu`, `Xbox`, `Share`, `LB`, `RB`, `LT`, `RT`.

**Which layout** is decided from the device on every connection (the first
`/joy` message, and the first one after a silence longer than a second): the first joystick in
`input_devices_file`, the one `joy_node` opens, is matched by bus, vendor and
product. The bus is part of the match because the same pad is read by another
kernel driver over USB, which can number the controls differently. The log says
which case it is:

| Case | Log |
|------|-----|
| known, or forced | `pad '<name>', <layout> layout` |
| a joystick no layout matches | `unknown pad '<name>' (<bus:vendor:product>); read with the glap layout` |
| no joystick in the file | `no pad found in <file>; read with the glap layout` |
| `pad_layout` names a layout that does not exist | `unknown pad_layout '<name>'; using glap (known: glap, xbox_bt)` |

**Adding a pad** is an entry in `LAYOUTS` in `layouts.py` and, if the model's
controls do not follow the canonical conventions (sticks positive to the left and
up, triggers +1 at rest and -1 pressed, a d-pad of two axes), an extension of
`to_canonical`. The steps (how to measure the pad with `joy_node`, how to write
the entry, the test to add, how to check the pad map) are in
[`NEW_PAD.md`](../../../projects/barc/ros2_ws/src/barc_gamepad_driver/NEW_PAD.md),
which the node also copies next to the profiles file (`NEW_PAD.es.md` is its
Spanish version). The profiles name controls,
never indices, so one profiles file holds for every pad.

## Buttons as signals

`signal_buttons` turns buttons into `std_msgs/Bool` topics that a routine can
read as signals:

```yaml
signal_buttons: ["L1=/pad/deadman", "R1=/pad/go"]
```

| Rule | Why |
|------|-----|
| `CONTROL=/topic`, a control of `BUTTONS` | The same names as the profiles. A bad entry is logged as an error and skipped; the rest work. |
| Published with every `/joy` message, true while held, armed or not | `joy_node` repeats `/joy`, so the topic has a heartbeat a routine's `stale` can use; reading a button moves nothing. |
| An absolute topic that is not one of BARC's own: never `/arm_*`, `/ui/*`, `/barc/*`, `/gamepad_driver/*`, `/estop_button`, `/jog_step`, `/joint_states`, `/robot_description`, `/clock`, `/tf`, `/tf_static`, `/joy` | A signal is the routine's input, not a way into BARC. The list is a copy, kept by hand, of `FORBIDDEN_PUB_TOPICS` and `FORBIDDEN_PUB_PREFIXES` in `header.py` of `barc_routine_logic`, plus the pad's own namespace; `test_signal_forbidden.py` fails when the routine logic's lists are not contained in it. |
| A control given twice is refused | One topic per button. |
| A signal button that is also bound in a profile is warned about, and does both | `<control> is a signal (<topic>) and is also bound in profile(s) <names>`. |

A button read this way is a condition of a routine, **not a safety function**: it
arms nothing, releases no stop and changes no mode. See
`barc_signal_examples/routines/deadman_example.yaml`.

## Tests

```
colcon test --packages-select barc_gamepad_driver
```

| File | What it covers |
|------|----------------|
| `test_layouts.py` | The pure layout logic: parsing `/proc/bus/input/devices`, picking a layout (the bus is part of the match, the fallbacks), the glap as the identity, the Xbox home and share, missing controls reading at rest, every layout being whole, key names. |
| `test_driver_pad.py` | The real node in a domain of its own with `/joy` handed in by hand: an Xbox read with its layout and the copy on `~/joy`, a quiet pad that stops and disarms, what works disarmed, and the guide being written next to the profiles. |
| `test_signal_buttons.py` | `parse_signal_buttons` and a signal button going out with every `/joy`. |
| `test_flake8.py` | flake8 over the package. |

## Documentation

The package README is a map of the files and links here.
