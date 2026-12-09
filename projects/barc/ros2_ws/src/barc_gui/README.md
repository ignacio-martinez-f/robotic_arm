# barc_gui

**BARC** — Bench Arm Remote Control. The operator interface, in C++.

Against the simulator the program is called **BARC Sim**. That is not written in
the code or in a parameter: it comes from the port that `link_manager` publishes
on `/link_state` (BARC Sim with the simulator, BARC with USB or WiFi), because
this same program is the one taken to the bench and the port is chosen at run
time, from the link panel.

## What it is, and what it is not

It is **one more peripheral**. It asks through `input_router` like the gamepad,
and reads the system's state from topics. It decides nothing: it does not know
whether a mode allows motion, it does not judge whether a missing node is a
problem, and it does not compute where the tip is.

That gives the one rule that governs the whole window:

> **Nothing is painted because a button was pressed.**

Every widget is filled from a topic. Pressing sends a request and changes
nothing on screen; the screen changes when the system says something changed.
It feels less responsive, and it is the difference between a screen and one
that can be trusted. One that painted itself would say `STOPPED` for having sent
a stop that never arrived.

## Why C++

The 3D view is embedded in the window. RViz has no Python bindings for
`RenderPanel`, so from Python the only way is a separate RViz whose window is
reparented through X: it costs a third of the frames (from 30 fps to 19-21) and
leaves an orphan window when something goes wrong. In C++ the embedding API is
the native one.

## The layout

bCNC's, which is the interface this project has in mind:

```
┌──────────────────────────────────────────────────┐
│ [ic] File Status Motion Routines Tool…   ⋯         │
├────────────────────┬─────────────────────────────┤
│ ╔════════════════╗ │                             │
│ ║ mode           ║ │                             │
│ ║ alarms         ║ │      3D view                │
│ ║ link           ║ │                             │
│ ║ position       ║ │                             │
│ ║ joints         ║ │                             │
│ ║ [ ] advanced   ║ │                             │
│ ╚════════════════╝ │                             │
│ ──────────────────  ← the rule                   │
│  HOME  SET ZERO    │                             │
│  ┌──────────────┐  │                             │
│  │     STOP     │  │                             │
│  └──────────────┘  │                             │
│  log (8 lines)                                   │
│  > _                                             │
├────────────────────┴─────────────────────────────┤
│ status    X Y Z ... mm   R P Y ...       28 fps  │
└──────────────────────────────────────────────────┘
```

Everything **below the rule** is permanent: it does not change with the tab and
it does not scroll. A stop that has to be looked for in a tab is not a stop, and
neither is one that can be scrolled out of view.

**The status bar's corner repeats where the tip is and how it is turned**:
the TCP's position as the Position box writes it (X Y Z, or the cylindrical
or spherical coordinates when those are chosen) and its R P Y, so both are in
sight with any tab open, not only with the Status one. The position is
computed once and painted in both places, so the two cannot disagree. The
angles are in the window's unit (degrees or radians, the unit button's) and
each is seven characters wide in either unit, so the line keeps its length
when the unit or a sign changes and the numbers do not jump sideways under
the eye. A bar stands in front of every value, and in front of the fps
beside them (`| X 0.0 | Y -0.0 | ... | 31 fps`): with twelve figures on one
line, spaces alone let a value run into the next label. With no TCP to read
it says so, as the Position box does.

## The two threads

Qt and `rclcpp` each have their own, and neither may reach into the other.
Everything that crosses that line goes one of two ways and no other:

| Direction | How |
|---|---|
| ROS → Qt | a Qt signal, emitted from the ROS callback |
| Qt → ROS | a request in a queue, drained by a timer |

Signals are thread-safe by construction: Qt queues them on the GUI thread. The
queue in the other direction exists for the same reason the other way round:
**every** call to `rclcpp` happens on the executor's thread. Calling `rclcpp`
from Qt seems to work, and then stalls the node under load.

Signals that cross threads need their type registered with `qRegisterMetaType`,
or Qt drops the call with a warning and the panel stays still without anything
blowing up. They are registered in the bridge's constructor.

## The two languages

They are two different mechanisms, and the difference matters:

| What | Who | How |
|---|---|---|
| This window's own text | `texts.cpp` | compiled ES/EN table |
| What the other nodes say | `barc_translator` | `Translate` service |

A node has no reason to know which language someone is looking at, so it writes
in English and the translation is requested by whoever is going to show it. It
is requested in batches, in the background, with a cache keyed on
`(text, language)`; until it arrives the original is shown. Waiting would freeze
the window every time the system said something new.

Without `barc_translator` running, foreign text comes out in its original
language and nothing else happens.

The log keeps **the original**, not what was shown: keeping what was shown
would leave half the panel in the previous language after a switch.

The language is switched live from **File > Language**; the `language`
parameter only picks the one it opens with.

### Bilingual comments in texts.* and translator.cpp

Everything in this package is written in English except in three files:
`include/barc_gui/texts.hpp`, `src/texts.cpp` and `src/translator.cpp`. Their
comments are **bilingual**, each English block followed by the same text in
Spanish. The reason is that these files are where the Spanish of the interface
lives: the table holds every Spanish label the operator reads, and whoever
checks or extends it has to judge wording in both languages side by side. The
code in them (identifiers, keys) is English like the rest.

## What it reads and what it asks for

| Topic | What for |
|---|---|
| `/system_state` (latched) | mode, permissions, link, raised alarm |
| `/link_state` (latched) | the port, its phase, the session and what each one offers (link panel, title, view label, per-session clearing) |
| `/ui/event_log` | the log |
| `/active_alarms` (latched) | which conditions are visible now |
| `/arm_fault` | what the arm says about a joint's encoder. `arm_interfaces/ArmFault` (the firmware contract, version 2): the joint comes as a number, 1..6 (0: none), matched to `joint_names` in order; there is no detail text |
| `/arm_encoders` (RELIABLE) | the real arm's encoders, `arm_interfaces/EncoderState`, relayed by `arm_control` at 5 Hz: each one's own angle beside its joint, its control mode (contract version 3: `closed_loop`, `closed_active`) and its *Fijar cero* (Status > Joints); the configured modes also fill the *Modo de control* box (Status > Advanced). Older than `encoder_timeout`, outside CONNECTED or off USB/WiFi: not shown |
| `/arm_readiness` (latched) | whether the real arm may be armed, `barc_interfaces/ArmReadiness`, published by `arm_control` on USB and WiFi only: the firmware line and why it cannot be armed (link panel), and which drivers are energised (Drivers, behind Advanced). Not cleared on a new session: it is published once per change, and one that arrived just before the session changed would be lost |
| `/node_heartbeat` | who is alive (advanced panel, in four groups: the running nodes; the ones **starting**, in yellow, already in the ROS graph with no heartbeat yet; the core nodes that went quiet, **down** in red; and the rest of `known_nodes`, inactive in grey. A node that starts climbs, one that stops goes down. The nodes of a port's own stack, such as `arm_control`, are forgotten when another port opens), and whether the pad is on (its mark in Utilities) |
| `/joint_states` | where each joint is |
| TF | where the tip is, from `base_frame` to `tcp_frame` |
| `/routine_catalogue` (latched) | the routine library, broken files included (Routines tab) |
| `/playback_state` (latched) | the routine in progress, whoever started it (Routines tab) |
| `/routine_values` (latched) | the signals and variables of a routine with logic while it runs (Routines tab, under the transport bar) |

| Service | What for |
|---|---|
| `input_router/ui_action` | everything that is requested: stop, home, zero, clear alarm, the port's `connect`/`disconnect`/`rescan` |
| `barc_translator/translate` | the other nodes' text |
| `routine_manager/load_routine` | a routine's steps and the ones that cannot be flown (Routines tab). Read directly: reading cannot move the arm, so it does not need the door |

The names are relative, like every client in the layer, so they follow the
node's namespace.

`ui_action` answers "dispatched", not "done": the calls behind it are not
awaited. A success means the request went out.

## The link panel

In the Status tab, between Alarms and Position: which way the arm is reached,
to what, and whether it answers. It is bCNC's connection panel on **two
levels**:

| Row | What | Filled with |
|---|---|---|
| **Connect via:** | Simulator, USB or WiFi, and the Open/Close button | what `link_manager` says can be opened on this machine |
| **To what** | the world (Simulator), the serial port (USB) or the network this PC is on (WiFi), with ↻ to look again | the list `link_manager` found: worlds; serial devices with their chip; for WiFi one entry, the network, with the signal of this PC's link to it |

**The drives strip**, at the bottom of the panel, as wide as it: the
power-on protocol (ARCHITECTURE.md, "Enabling the arm"). Its words are short
on purpose (the user's):

| It says | When | Pressed |
|---|---|---|
| *Desarmado*, grey | no port, or no arm answering | cannot be pressed |
| *Desarmado*, red | connected, the drives off (every connection starts so) | the door's `enable`: drives on, the first HOME (unplanned, without the soft limits), the tool's `initial` |
| *Armado*, amber | armed, the first HOME not done yet | in IDLE, as green |
| *Armado*, green | armed and HOMEd | in IDLE only: a confirmation, then `disable` (to the rest posture, drives off) |
| *En paro*, dark red | the stop latched with the physical button down, or a blocking alarm | cannot be pressed |
| *Liberar paro*, orange | the stop latched and releasable | the door's `estop`, which releases the stop: the arm stays disarmed (J2, J3 and J5 still holding it) |
| *Rearmar*, orange | disarmed after the release of a stop of an armed arm (`rearm_due`), or with drivers set by hand (`drivers_by_hand`) | the door's `enable`: the arming itself -- the check, every driver on, the first HOME without the soft limits |

What it shows comes from `/system_state` (`drives_enabled`, `homed`,
`estop_latched`, `estop_hw`, `rearm_due`, `drivers_by_hand`,
`motion_active`) only: a press paints nothing. The decision is
`drivesLook()` (status_panels.hpp), a plain function `test_status_logic`
pins. The stop's sequence (the owner, 2026-11-30): *Liberar paro* only
releases it, the arm stays disarmed, and *Rearmar* is the arming again.

**The firmware and the arming checklist**, right above the strip, only on USB
and WiFi and only CONNECTED (`/arm_readiness`):

| Line | When | Says |
|---|---|---|
| *Firmware: ...* | always, there | the firmware as arm_control words it (`PCB-Central 0.1.0 mock, USB, contract 3`), or *sin identificar todavía* before it said who it is |
| *No se puede armar. Falla: ...*, red | not ready, with failing checks | the checks in this window's words: *bus CAN caído*, *nodo de encoders con otro protocolo*, *un encoder sin lectura*, *drivers fuera del estado ordenado*, *brazo inclinado*, *configuración de la placa no válida*, *paro enclavado*; a check this window does not know yet comes as its name (`check 128`) |
| *No se puede armar: ...*, red | not ready, no failing check (no firmware identity, another contract version, no status) | arm_control's reason, through barc_translator |
| *(nothing)* | ready | |

The reason, translated, is on hover in both red cases. mode_manager refuses the
arming with the same reason (`the arm cannot be armed: ...`), which reaches the
log through the door.

The big **emergency stop** button under the panels follows the same colours
(`Window::paintEstop`): red while it stops, **orange** with *REARMAR* when a
rearm can be done now -- an action, like the strip's *Rearmar*, and the same
one -- and dark red while the stop is latched with the physical button down
or an alarm blocks, when pressing it would only be refused.

It is chosen, not typed: no paths, no IPs, no baud rates. What is not available
shows greyed out with its reason on hover, in both rows, because seeing what is
missing tells which cable to check. The first entry of each list is
"-- select --": in the first row it does not allow opening; in the second it is
always valid, and the help line says what is used then (the default option is
resolved by `link_manager`, not by this screen). When every entry of the list
is greyed out -- WiFi with this PC off the arm's network -- there is nothing an
empty choice could open: Open goes dim and its tooltip gives the reason of
the first entry, instead of letting it be pressed to read a rejection. With
WiFi the help line says which network this PC is on and, beside it, the signal
in bars and dBm, readable before opening the list. Joining the arm's network is
done in the operating system's own network settings, not here.

The two drop-downs are the **only** thing the screen composes locally, like
coordinates before a move. With a port up they show the published one
(`active_option`, which `link_manager` sends already resolved: opened with the
default it says "arm_world.sdf", not "-- select --") and are disabled. Open
sends `connect <port> [option]`, Close `disconnect` and ↻ `rescan <port>`, all
three through `ui_action`; the panel does not change because they are pressed,
but when `/link_state` says so. The only local effect of the click is to
**disable Open/Close** until the phase changes, or 3 s if it does not change
because the door rejected it, and never less than the double-click interval: a
double click would send two requests, and the second would come back as a red
rejection or land on the freshly enabled Close and cancel the connection. The
button's tooltip follows each case (no system, no port chosen, request sent,
closing, cancel while connecting) and, if Close is disabled by a motion in
progress, it says "stop the motion first": `link_manager` refuses to close with
the arm moving, because closing is not stopping. Below, the phase in its colour
("Connecting over Simulator..." in amber with the current step and a busy bar,
"NO LINK TO THE ARM (over X)" with "attempt N of M", where M is `LinkState`'s
`max_attempts`, the `link_manager` parameter, and "No answer over X") and the
rest of the panel: the physical button, the frame, the state's age and how to
fix it.

If `/system_state` drops (the layer restarts, a DDS hiccup) the panel says
"NO SYSTEM" but **does not forget the port**: `/link_state` belongs to
`link_manager`, is still valid, and is not republished during a stable
CONNECTED. When the state returns the panel is repainted with the last one,
buttons and tooltips included.

**Folder...**, only with the simulator, opens the folder of custom worlds
(`~/.local/share/barc/worlds/`) in the file manager, to copy an `.sdf`
there and press ↻. It is the only thing in the panel that **does not go through
the door**: opening a folder is a desktop matter, not an arm one, and the screen
does it by itself with `QDesktopServices`, on the path `link_manager` publishes
in the simulator entry. It leaves no line in `/ui/event_log`.

What is specific to each port on screen (its name, its word at the door, the
second row's label, what ↻ searches, what to do if the link drops, whether it
has Folder...) is in **one table**, at the start of the link panel section in
`status_panels.cpp`. The application is one program with three ports; the rest
of the panel does not ask which one it is. Rearranging the screen per port, if
it is ever needed, starts at that table.

Outside CONNECTED the 3D view hides the model and carries a label saying why,
one per phase: "no model: no port is open", "connecting: the model arrives with
the link", "no link to the arm: the view may be behind", "closing the port"
and "no answer over the port". Without it, a viewer with the grid and nothing
else looks broken; a single text over the model would say something false in
every phase but one.

**While a phase is under way the label carries a spinning wheel on its left**:
connecting, closing, and a lost link, which `link_manager` is retrying on its
own. With no port, or after "no answer over the port", it stands still,
because nothing is in progress and a wheel would say there is. The wheel is
drawn by hand (`Spinner` in `view.cpp`, an arc turned by a `QTimer` at about
30 Hz), so there is no image file to ship, and it is a **child of the label**:
RViz's render is a native window hung from the main window above the whole
widget tree, so the label is itself a native child of the main window, raised
over the render, and anything inside the label stays on top with it, where a
widget of the view would be drawn under the render. Its timer runs only while
it is shown.

## The real arm's encoders and drivers

Both only on USB and WiFi; in the simulator they are not there.

**Encoders**, in the Joints box, three more columns per joint:

| Column | Shows |
|---|---|
| *enc* | that encoder's own angle (minus its zero) in the window's unit, from `/arm_encoders`; grey dashes when its `valid` bit is clear, nothing recent arrived, or the port is not CONNECTED. The SENSOR, not the joint: on J4 and J6 it sits on the motor |
| mode | that joint's control mode as the board reports it (`EncoderState`, contract version 3), whether or not the encoder reads: *lazo abierto* (grey: the steps alone), *lazo cerrado* (green: a PID on its encoder corrects the steps), or *cerrado (en abierto)* (amber: configured closed loop, `closed_loop` set, but running open loop, `closed_active` clear, because its encoder is not reading or has no zero saved; the tooltip says so). Empty when nothing recent arrived. The decision is `controlModeKey()` |
| *Fijar cero* | asks *¿Seguro? La posición actual de J<n> pasará a ser su cero...* (No is the default, and closing it is a No) and only on Yes asks the door for `zero_joint jN` (input_router calls `arm_control/zero_joint`) |

*Fijar cero* is dim, with the reason on hover, when: not the real arm
connected; the arm armed (BARC's rule: disarm first; all six drivers on by hand is
not armed); that
encoder not reading; or another zero still waiting for its answer (one at a
time; given up after 6 s if none comes). The decision is `zeroBlocked()`.

**Drivers**, behind the same **Advanced** switch as the nodes (hidden by
default): one box per driver J1..J6, ticked when that driver is ENERGISED as
the firmware reports it (`ArmReadiness.drives`), armed or not: after a stop
J2, J3 and J5 keep holding the disarmed arm, and their boxes say so.

| Box | Enabled when | Clicked |
|---|---|---|
| J1..J6 | the real arm connected, no stop latched, nothing moving, armed or disarmed (`driversBlocked()`: what set_driver asks too) | the box stays as it was; a warning says the arm stays still and, disarmed, accepts no motion until it is armed again with every driver on (*Rearmar*); only on Yes, the door's `set_driver jN:on` or `jN:off` (input_router calls `mode_manager/set_driver`) |
| *Energizar todos* / *Desenergizar todos* | the same as the boxes (`driversBlocked()`) | one button that rotates (2026-12-01; `allDriversToggle()`): *Desenergizar todos* when the firmware reports all six on, *Energizar todos* otherwise (some off, none on, or nothing known). On: a warning that this does NOT arm the arm -- it stays DISARMED, holds its pose and accepts no motion until *Rearmar*, and zeros and the control mode may be changed; off: that every driver goes off, J2, J3 and J5 too, so the arm may drop under its own weight. Only on Yes, the door's `set_driver all:on` or `all:off` (`mode_manager/set_driver` with joint 0): DISABLED by hand with the mask 63 or 0 |

**Energised is not armed** (the owner, 2026-12-01). Armed is mode_manager's
state (`SystemState.drives_enabled`: the arming or the rearm done); drivers
by hand, all six on included, leave the arm DISABLED: it holds the pose and
accepts no motion. Only BARC makes the distinction, and BARC decides (the
board obeys and reports, master-slave): with all six on by hand
(`SystemState.drives` 63, disarmed) *Fijar cero* and the *Modo de control*
box can be used; armed, they are dim.

While `drivers_by_hand` holds, the panel says so in amber and the drives strip
reads *Rearmar*.

**Modo de control** (*Control mode*), its own box behind the same
**Advanced** switch, under the drivers: one box per joint J1..J6, ticked for
closed loop (a PID on its encoder corrects the steps), clear for open loop
(the steps alone), and *Aplicar*. Its note says the change is saved on the
board and only accepted with the arm disarmed and still.

| Part | Shows / does |
|---|---|
| J1..J6 | the mode configured on the board (`EncoderState.closed_loop`) until one is clicked; a click is only the operator's choice, nothing is sent |
| *Aplicar* | enabled when the choice differs from the board; asks *Se guardará en la placa: lazo cerrado: ..., lazo abierto: ... Solo se acepta con el brazo desarmado y quieto...* (No is the default, closing it is a No) and only on Yes asks the door for `control_mode closed:j1,j2,...` (`closed:all`, `closed:none`; `controlModeArgument()`), which calls `arm_control/set_control_mode` with the whole mask |
| *Pasar todo a lazo abierto* / *Pasar todo a lazo cerrado* | one button that turns everything over (2026-12-01), its label following the board: *Pasar todo a lazo abierto* when every joint is configured closed loop, *Pasar todo a lazo cerrado* otherwise (`controlModeToggle()`). Pressed, the same question as *Aplicar* with the resulting lists, and the door's `control_mode closed:none` or `closed:all`. Dim exactly when the boxes are |
| *En la placa: ...* | the configured modes (*todas en lazo abierto*, *todas en lazo cerrado*, or *lazo cerrado J1, J2; lazo abierto J3...*), *sin datos todavía* without encoders; in amber, a second line with the joints configured closed and running open (*sin encoder o sin cero*) |

Everything is dim, with the reason under the boxes and on hover, when
(`controlModeBlocked()`, in this order): not the real arm connected
(*Solo con el brazo real...*: in the simulator there is no firmware, nor a
control mode); a firmware of another contract (`/arm_readiness`: a version 2
firmware has no control mode); no `/arm_encoders` yet; a change still
waiting for its answer (until the board reports the mask sent, the door
refuses it, or 6 s pass); the arm armed (`SystemState.drives_enabled`; drivers by
hand, all six included, are not armed); or the arm moving. While
dim, the boxes show the board and a choice not applied is dropped. After a
change the boxes follow the board again once it reports the new modes; if
the firmware refuses it, arm_control's line in the event log says why and
the boxes go back to the board after 6 s. The mock firmware reports every
joint configured closed as running closed.

## A connection is a session

The interface does not restart with the port, and it keeps things that depend
on its clock: the Position TF buffer, RViz's, the last joints and the last arm
fault. A new port is a new clock underneath, and without clearing them the TCP
Position and the model would stay in the previous session's pose until the new
clock caught up with the old one. The rule:

**What depends on time is cleared with the session; what is a decision
survives it.**

- When `session` in `/link_state` changes (`link_manager` increments it each
  time it reaches CONNECTED, with the clock nodes already restarted), `Bridge`
  clears its TF buffer (`clear()`), forgets the joints and the arm fault, and
  emits `sessionStarted`; the view, through the Qt queue, calls RViz's
  `resetTime()` and then turns the model back on. Static transforms survive
  `clear()`: tf2 keeps them apart and does not erase them.
- Outside CONNECTED the Joints and TCP Position boxes show dashes, and leaving
  CONNECTED clears them too. Expiring the joints after a second without
  `/joint_states` would not do: TF does not expire by itself (a lookup at time
  0 gives the latest it has), and on Close Gazebo keeps publishing until the
  stack goes down, so expiry would give a few seconds of live-looking numbers
  from a port that is closing.
- None of this touches the stop, the mode, the zeros, the tool or the library:
  they live in nodes that are not restarted either, so that they survive.

## Parameters

| Parameter | Default | What it is |
|---|---|---|
| `action_service` | `input_router/ui_action` | Where requests go. |
| `translate_service` | `barc_translator/translate` | Who translates the other nodes' text. |
| `language` | `es` | The one it opens with. Switched live from the menu. |
| `arm_network` | `ArmNet` | The arm's network, to say how to connect. |
| `base_frame` | `base_link` | Where the tip is measured from. |
| `tcp_frame` | `tcp` | And to where: the fitted tool's working point, which `tool_manager` hangs off the flange. With no tool it sits on the flange. |
| `state_timeout` | `3.0` | Without state for this long, the window stops claiming to know anything. |
| `heartbeat_timeout` | `5.0` | Without a heartbeat for this long, a node shows as inactive. |
| `known_nodes` | every node that beats | The nodes the advanced list shows even when they are not running: one that never started has no heartbeat to be listed by. |
| `core_nodes` | the launcher's core list | The nodes shown DOWN in red, not merely inactive, when they go quiet: the system cannot work without them. |
| `load_routine_service` | `routine_manager/load_routine` | Where a routine's steps are read. |
| `load_timeout` | `3.0` | s. A routine's steps not back by then: the tab says routine_manager is not answering. |
| `readout_rate` | `10.0` | Hz of the continuous readouts. Faster is not noticeable. |
| `jog_steps_mm` | `[0.5, 1, 5, 10, 50, 100]` | The linear steps on offer. |
| `jog_steps_deg` | `[0.25, 0.5, 1, 5, 10, 45, 90]` | The angular steps on offer. |
| `stop_command` | *(empty)* | How this installation is shut down. |
| `restart_command` | *(empty)* | How the application layer is restarted. |
| `gazebo_gui_command` | *(empty)* | How the simulator window is opened (Utilities menu). |
| `gamepad_command` | *(empty)* | How the pad is switched on and off, as `<command> start` and `<command> stop` (Utilities menu). |
| `docs_url` | `https://github.com/ignacio-martinez-f/robotic_arm/blob/main` | Where the documentation is published: Help opens the guide and terminal use there, in the browser. Empty: those entries are not shown. |
| `log_folder` | *(empty)* | Where the launcher writes its logs (File > Open logs folder). |
| `version` | *(empty)* | Branch and version (`git describe`: the release tag, or how far past it), shown in About. The launcher reads them from the tree it runs. |
| `fk_service` | `/compute_fk` | move_group's kinematics, asked where the tip is at the draft's taught points. |
| `joint_names` | `joint_1` .. `joint_6` | The joints a taught point stores, in its order. |
| `joy_topic` | `/gamepad_driver/joy` | The pad in the canonical order, as `gamepad_driver` republishes it, for the pad map's live view. |
| `pad_input_period` | 0.03 | s. How often the pad's controls reach the pad map, at most. |
| `encoder_timeout` | `1.0` | s. An `/arm_encoders` older than this shows dashes (the firmware sends it at 5 Hz). |

The last four empty mean **not offered**: an installation that has not said
how it shuts down must not be guessed.

## Decisions that look like details

**The banner is smaller than the stop.** Both are colour bands in the same
column; if they compete for the eye, the one that matters in a hurry loses.

**In ALARM the banner names the cause, not its number.** "ALARM: encoder not
reading", not "ALARM:7": a number sends the operator to look up the
`SystemState.msg` table exactly when there is a hurry. The name is short on
purpose (a separate table in `texts.cpp`, keys `cause_*`), because the band is
narrow and in the Motion tab it stands alone; the long name and the detail stay
in the alarm bubble, and the joint and the reason in the line below the banner.
The number is not lost: it goes in the banner's tooltip, for whoever needs it
when reading a log or talking to someone with the table at hand. A cause the
GUI does not know yet (a new value of the message) falls back to the numbered
text, which beats an invented name.

**The alarm bubble is not modal.** A modal dialog, or one with `Qt::Popup`,
which grabs the mouse, eats the first click it gets: the operator would press
the stop and only manage to close that window. A stop two clicks away is not a
stop.

**The alarm box always takes the same place.** One that appears and disappears
grows the window off the screen exactly when something is going wrong, which is
when chasing edges is least welcome.

**Conditions and the raised alarm are shown together.** They are different
things: `/active_alarms` says what is visible *now*, `SystemState` says which
one is *raised*. When the condition goes away the alarm stays up waiting for a
`clear_alarm`, because this system does not consider a fault seen just because
it stopped happening.

**The log has no filter.** Eight lines fit easily in anyone's memory, and a
selector left on "errors only" hides exactly the line that explained the error.
It is cleared with `/clear`.

**The command line takes the system's orders and the window's own.** A line
without a slash goes to `input_router`, the same vocabulary as
`barc_cmd.sh <action>` from a terminal. A line with one belongs to this
window and never reaches the arm: `/help` is the help (below); `/clear`
empties the log (this window's only), `/status` writes
the mode, the port and its phase, the routine in progress and the pad as lines
of the log, `/gui_off` closes this window alone and leaves the system up
(closing it from its X stops everything), and `/pad on|off` switches the pad
as Utilities does (`/pad` alone says whether it is on).

**The help comes by topic, as lists read downwards.** The log shows eight
lines, so the help never pours the whole catalogue into it: every answer is
only what was asked, one item per line.

| Typed | What the log shows |
|-------|--------------------|
| `/help` | how to ask, then the topics, one per line with its title and how many commands it has (`· /help motion — Moving (6)`), and `/help console` |
| `/help <topic>` | that topic's commands, one per line: how it is written and what it does. Topics: `safety`, `spaces`, `motion`, `routines`, `teaching`, `editing`, `cursor`, `tools`, `port`, `window` (this window's `/` commands) |
| `/help <command>` | one command: how it is written and its topic, what it does, an example. With or without its slash (`/help tool`, `/help /pad`), and the numbered form too (`/help clear_point_3`) |
| `/help <word>...` | a search: every command whose name, keywords or summary hold every word, in either language and without accents (`/help pinza`, `/help ensenar punto`), names that start with it first |
| `/help console` | how the command box works: slash or not, the list, the arrows, Tab, Esc |

**As one types, the commands drop down.** Under the command box a list opens
with the commands the text finds, the same search as `/help <word>`, one per
row with its summary: `zero` offers `set_zero` and `clear_zero`, `pinza` the
tool's. Up and down walk it (and the history when it is closed); Enter or a
click takes the highlighted row, and Enter with none highlighted sends what is
written as always; Tab takes the highlighted row or the first; Esc closes it.
A command that takes an argument comes with a space after it, and once the
first word is a command the list stays closed, so it never wipes an argument.
`/help ` (with its space) offers the topics.

**`/help` reads the command catalogue, not this window's code.** The names,
arguments and one-line summaries in both languages are in
`barc_input_router/config/commands.yaml`, the one source every console's help
reads (`barc_cmd.sh help` too); the window takes its `door` and `gui` sections,
not the `terminal` one, because each console answers its own commands. It is
read from `barc_input_router`'s share/ on first use, so `/help` answers with the
system down; if the file cannot be read, the log says so in red. A help line
keeps the command's id, not its text, so a language switch repaints it.
texts.cpp has only the frame around them (`cmd_help_*`). `test_commands`
checks that the `gui` section and `Window::localCommand` name the same
commands.

**Drop-downs ignore the mouse wheel.** Inside a scrolling area, the wheel over a
drop-down changes *its* value instead of moving the panel, which can change the
reference frame by accident and with it the meaning of every number next to it.

**"ok" in grey, not green.** In the joints panel, with no fault reported the
encoder shows grey: grey is "no news", and green would claim a check that does
not exist.

**Without a link the window says how to fix it; it does not block.**
`mode_manager` already does the blocking. The text follows the port in use: in
the simulator, sending the operator to look for a WiFi would send them after
something that does not exist.

**SET ZERO is not reversible.** Always set, never unset. Marking it again
redefines it, which is what is actually done.

## How it is launched

Through the launcher:

```
projects/barc/scripts/launch_barc.sh
```

or, on a system already running without it, `projects/barc/scripts/barc_cmd.sh gui`,
which starts it with the same parameters.

The launcher allows only one of each node, so pressing it again with everything
up does not raise a second system.

By hand:

```
ros2 run barc_gui barc_gui --ros-args -p language:=es
```

**Its log is its own: `/tmp/barc_gui.log`.** The launcher sends it there and not
to the nodes' common log, `/tmp/arm_launch.log`, and empties it at start like
the other two. The interface is the only one that writes hundreds of lines from
its toolkit, and in the common log they would bury what the others say.

RViz's output goes through the ROS log. `main.cpp` installs `rviz_common`'s
handlers (`set_logging_handlers`, and with `install_rviz_rendering_log_handlers`
also those of `rviz_rendering`) towards rcutils, under the logger
`barc_gui.rviz`. Without that, `rviz_common` writes everything to standard
output, debug included (53 `[rviz_common:debug] Load pixmap ...` lines on every
start). With it, debug is filtered by the ROS level, INFO by default, and the
rest comes out as one more ROS line, with level and time. To see it:

```
ros2 run barc_gui barc_gui --ros-args --log-level barc_gui.rviz:=debug
```

## How it is built and tested

```
colcon build --packages-select barc_gui --symlink-install
colcon test --packages-select barc_gui
```

The tests in `test/` cover two different things.

`test_texts` checks that the table is **consistent with itself**: both
languages for every key, and the same placeholders in each. Placeholders go by
position (`%1`, `%2`), and a wrong one does not break at compile time; it breaks
when substituted, in one language, in front of whoever chose it. It also pins
the exact number of keys, so that a lost key shows.

`test_keys` **reads the sources** and checks that the table and the code say
the same, in both directions: that everything requested exists, and that
nothing is left over without saying so. A missing key raises no error at build
or run time; it paints `<key?>` and is only seen by looking.

What is left over can be kept, but it has to be **said**: `kept()` lists the
keys kept on purpose, with the reason. If one stops being used and is not
there, the test fails and a decision is needed.

`test_status_logic` pins what the Status tab lets be pressed, from what is
published: the drives strip (`drivesLook`), the driver boxes
(`driversBlocked`) and the all-six button (`allDriversToggle`),
*Fijar cero* (`zeroBlocked`), the Control mode box (`controlModeBlocked`)
and its one button (`controlModeToggle`), each joint's mode label (`controlModeKey`), the
door's argument for a mask (`controlModeArgument`) and the names of the
arming checklist (`checkKey`). They are plain functions, so no display is needed.

## The 3D view

An `rviz_common::RenderPanel` inside the process, not a separate RViz. The
layers (grid, model and TF tree) are created in code; there is no `.rviz` file
to read, because one nobody reads invites editing it and not understanding why
nothing happens.

**It looks, it does not touch.** The only tool mounted is `MoveCamera`: no
`Interact`, no goals, no interactive markers. A view from which the arm could be
dragged would be a second hand on the machine, bypassing the mode, the
permissions and the stop.

Two switches on the strip. **TCP axes** draws the tool triad (an `Axes` display
anchored to its frame) and answers "where does the arm go if I press +X?"
without turning on the whole tree: with six joints there are seven triads and
the one that matters is one.

The TF tree **starts off** and is turned on with the other switch: with six
joints it covers the model, and what one wants to see right after opening is
the arm. It helps to understand why the arm is where it is, which is a question
asked later. Off, the view also costs less than half the CPU.

The camera starts **isometric** (45° yaw, 35° pitch, focus at 0.4 m) and not
head-on: the arm seen horizontally looks flat, the links overlap and it is not
clear which one is in front.

Frames per second show in the bottom right corner, from RViz's frame counter
and not from an estimate. They tell when the view stalls, which is exactly when
one wonders whether the arm stopped or only the drawing.

Three things that must be respected and do not show from reading the code:

- `View::start()` goes **after** `show()`. The renderer needs a real native
  window, and there is none before showing it: calling it in the constructor
  leaves a black panel that does not recover.
- `release()` stops the paint loop **before** destroying the manager, and hangs
  from `aboutToQuit`, not from the destructor. The other way round, when Qt
  starts destroying widgets there is still a half-drawn frame and the process
  dies on close.
- **`QT_XCB_GL_INTEGRATION` is not touched.** Setting it to `none` makes the
  view render in software.

The view's node is its own (`/barc_gui_view`): RViz wants it wrapped in its
`RosNodeAbstraction`, which builds its own and spins it on its own thread. It
sends nothing, it only subscribes.

## The tabs live in the top bar

Not in a row of their own. They are navigation just like File or Help, and
having them at two heights splits the bar into two things that do the same.
They form an exclusive, checkable group, so the bar also says which one is
shown: a selector that does not show the selection forces reading the content
to know where one is.

The current one is drawn as a **folder tab**. A black one-pixel line runs along
the whole strip (it is the page's edge) and **breaks under the active tab**,
which also has a line on top and at the sides. The result is that the tab and
the panel are one continuous surface, and the other tabs sit behind the line:
one sees which one is being looked at and that the others are underneath.

That line is **drawn by hand**, and not by taste. It cannot be done with a
style sheet: `border-bottom` on the `QToolBar` plus a negative `margin-bottom`
on the button does not work (the bar ignores the negative margin), and a
`border-bottom` per button leaves the line in pieces, cut at the gaps and short
of the right edge. Painting it is four lines and does not depend on the desktop
theme.

The whole strip is a **`QToolBar`**, not the menu bar. What does **not** work,
in case someone tries again:

1. A checkable `QAction` in `QMenuBar`. Qt's style sheets do not support
   `:checked` on `QMenuBar::item` (only `:selected` and `:pressed`), so the
   check shows while the mouse is over it and goes away on release.
2. A `QToolButton` inside a `QWidgetAction` added to `QMenuBar`. It takes its
   place and **is not painted**: it leaves a blank gap in the bar.

A `QToolBar` is made to carry `QToolButton`s, honours `:checked`, and the
drop-downs are still `QMenu`s hanging from a button.

The order is the order of work: how the arm is, moving it, what it is told to
do by itself, and with what. Each one had its place before it was written: the
place of each thing is decided once, and a tab that appears halfway moves all
the others once the operator has learned where they were.

## Motion

From top to bottom: **the mode, where the tip is, and what moves it**. That
order answers the three questions in the order they are asked: can I move?,
where am I?, move.

**The first two are pinned**, outside the scrolling area. They are what must be
visible *while* the arm moves, and both would scroll away exactly when going
down to the buttons, which is when they are needed. The mode is compact, only
the colour band: the question here is "can I move", not "what is going on", and
the detail is in the Status tab.

**The coordinates are drawn, not written**, and untitled: the block explains
itself and a title would collide with its neighbour. Six numbers with their axis
in front, in two blocks (position and orientation) and each letter in the colour
that axis has in the 3D view. It is not decoration: the operator looks at the
arm and then at the number, and if X is red in one place and black in the other
it has to be translated in the head every time. A line of running text fits in
less space and reads worse: one has to count commas to find Y.

**The joint angles go on one line**, below the coordinates. It is the third way
of saying where the arm is (position, orientation and configuration) and the
only one that says *which* of the infinite ways of reaching the same point it is
using. One line because only the number is needed here; the per-joint detail,
with its encoder, is in Status.

**The workspace is chosen there**, because that is where its numbers show.
Choosing it elsewhere would mean going back and forth to check the change did
what was expected.

**There is no frame selector.** Choosing between `base_link` and `tcp`
as if they were two places to work from makes no sense when the only thing
that moves is the tip and the base never moves. It would leave the operator with
two things called "reference" (the frame and the workspace) meaning different
things, and a modal selector that silently changes what *every* other button
does is exactly what this window avoids. What is chosen is the zero the
coordinates are read from, and that is in its panel.

The active frame is still **shown** in the Status tab: it can be changed from
the command line (`frame_next`, `set_frame`), and something that can change
without this window must be visible.

**The pad is laid out as the arm is seen from behind**, looking along +X: up and
down is X, left and right is Y, with **+Y to the left**, so each arrow points
where the tip goes. The corners combine both. The gamepad's left stick is laid
out the same way, and the two point alike.

**The step is a list, not a free box.** As in bCNC, and not to copy it: a
continuous step lets anyone type 0.01 mm and **this arm cannot give it**. One
microstep of J1 (the one with the lowest reduction, 1.5:1 by belt, and the
longest lever, 344 mm) moves the tip 0.90 mm assuming 1/8 microstepping. Inverse
kinematics would solve that 0.01 without complaint and the arm would not move,
or something else would. The values and their derivation are in the
`barc_description` README.

The values are **parameters**, not constants: the 1/8 is an assumption nobody
has fixed yet, and the day it is fixed the list changes without touching code.

**Controls are grouped by what they affect**: first the linear step with its
multipliers, then the angular one with its unit, and a rule in between. With the
four buttons in a row at the end there would be no telling that ×10 touches the
millimetres and °/rad the degrees. And ×10 touches **only** the linear step:
multiplying an angle by ten does not mean the same (from 5 to 50 degrees is half
a wrist turn) and the angular list ends at 90, so it would overshoot almost
always.

**The step lives inside Jog, below the buttons.** It is set once and then many
presses follow: on top it would take the first glance every time one comes back
to the tab, when what is sought are the arrows.

**What is offered is what `input_router` can do, and not one thing more.** Its
vocabulary is this window's specification: a button for something that is not
there would have to bypass the node, and then there would be two doors to send
the arm through. Hence three absences that are not oversights:

- **Cartesian only.** Cylindrical and spherical are **frozen** (see below).
- **No speed control.** There is no `set_speed`.
- **A diagonal is one request, never two.** The corners send both axes in a
  single jog step: as two requests, `motion_controller` would drop the second
  while the first ran and the arm would move along one axis with nothing
  saying so. In one step the diagonal is solved once and comes out straight.

**The step goes in two boxes**, mm and degrees, because `input_router` keeps
two. A single one would force choosing which one is being touched, and getting
that wrong moves the arm ten times what was wanted. The multipliers scale both
at once.

**The joint buttons sit next to their J**, with a vertical rule between triads.
The leftover width goes to a stretch at the end, where it does not get in the
way; a grid would spread it across its columns and separate exactly what belongs
together.

**Each joint has its angle box.** The buttons move one step; the box says
*where* to go, which is what is needed when the number is known (a posture from
a drawing, a manufacturer's zero) and counting it in increments would be doing
the subtraction by hand. It goes on Enter, with no button: one per joint would be
six buttons saying nothing the key does not already say.

**Limits are checked before sending, and stated**: `joint_3 reaches from -45.0
to 67.0 degrees; 200.0 is out`. `input_router` takes them from the
`/robot_description` the system publishes, the same source the planner uses;
limits copied by hand into a parameter go stale the day someone touches the
model. Sending it and letting it fail downstream would give a rejection without
numbers, when what the operator needs to know is how far they can ask.

**Per-joint jog is not a luxury.** Against a joint limit inverse kinematics has
no neighbouring solution, every Cartesian increment is rejected and the arm
*looks frozen* for no visible reason. Getting out needs a joint motion, and this
is the only way to ask for one from the screen.

**Three position readouts, not a selector.** `MPos` is relative to machine
zero, `WPos` to the work zero, and `BPos` the raw coordinates from the
`base_link` origin: they are no use for operating, but they are the ones in TF,
in the messages and in the logs, so when something does not add up they are the
ones that must be comparable. All three at once. A selector between them would
force remembering which one is set, and the number reads equally well in every
case, which is exactly the problem. Showing them together also makes **SET ZERO
visible**: the second line goes to zero in front of whoever pressed it. With no
zero set, that line does not show three zeros but says there is no zero: three
zeros are a position, and a false position is worse than a gap.

**The frame is not the work zero.** The frame decides how a *motion* is
interpreted (`base_link` absolute, `tcp` along the tool) and the zero
decides how a *position* is read. Setting the zero does not change the frame.

**The frame drop-down shows what the system says is active**, not what was
requested. If `mode_manager` rejects the change, it goes back to the previous
one by itself and the reason is in the log: the same rule that governs the rest
of the window.

The buttons repeat while held, but spaced out: repeating faster than one step
only throws requests away, because the controller drops those that arrive while
another one runs.

## Routines

The library, a routine's steps, and running one. Top to bottom in the order the
questions come: the mode, anchored like in Motion (can I run); the routine
drop-down (which routine); the steps (what it does); the run panel (how far it
has gone); and the run controls.

**Two sub-tabs under the mode: Library and Teach.** Library is everything
below. Teach is reserved, with its title and a pending line, for teaching
points and routines: it is in place before it has anything, so the bar does not
change when it arrives. The mode stays above both.

**The routine row is the world one of the link panel**: `Routine:`, a drop-down,
a small ↻ and **Folder...**. The drop-down lists the library; a routine that
cannot run carries ⚠ before its name and the reason in the item's tooltip,
with its number of steps and the date it was recorded. The routine's
description goes under the row, in grey. ↻ reads the chosen routine from its
file again. **Folder...** opens the library folder in the file manager: a
desktop matter, not an arm one, so it does not go through the door, and the
path is the one `/routine_catalogue` publishes (in the button's tooltip).

**It does not edit.** The steps table is read-only. Teaching and editing are
their own piece of work, and a table that looks editable and is not is worse
than one that plainly is not.

**Reading is direct, orders go through the door.** The list comes from
`/routine_catalogue`, the steps from `routine_manager/load_routine`, the run in
progress from `/playback_state`. Run, pause, resume, stop and go-to are
`input_router` actions (`run_routine`, `pause`, `play`, `stop`, `goto`): a button
enabled here can still be refused, and the reason reaches the log with the
request's name in front.

**Every routine in the library is read, not only the one on show.** That is how
the drop-down marks with ⚠ the routines that cannot run before they are chosen: a step
out of its joint limits, a point in frozen coordinates, or a file that does
not parse, which stays in the list with the reason (`routine_manager` lists it
instead of dropping it). The reads go one at a time through the bridge, and
none of them writes to the log. Choosing a routine reads it again, and so does
a run that starts or ends: the file is the truth, and the table must say what
the next run will do. **↻** is for a file edited by hand without changing its
number of steps, which the catalogue does not notice.

**The steps table**: number, name and type (`PTP`, `LIN`, `CIRC`, or `TOOL`
for a tool action), what can be read at a glance. The rest is in the row's
tooltip: what the target is (joints for a taught point, a pose, or the half
that is given with the other inherited) with its numbers, angles in the
window's unit, and the blend, dwell and the point's own speed when it sets
them. A step that cannot be flown is red, and the reasons are written under
the table as well: a red row alone makes the operator hover to learn why.
While a routine runs, the table scrolls by itself to keep the lit stretch in
view.

**A routine's description** shows under the drop-down in three lines at most,
the last one cut with an ellipsis, and the whole of it on hover: it is free
text written by hand, and a long one would push the table off the tab. It is
the description of the last read of the routine, the file as it is, so ↻ also
brings a description edited by hand.

**The run panel sits between the steps and the controls**, readable from a
step back and smaller than the emergency stop below it, which is the one
thing on screen that must be the largest. A band in the colour of the state
(green running, amber paused, grey with "No routine running") carries the
routine's name and lap; under it, in larger letters, **"Action N of M"**, what
the action is ("inicio → arco" for a run of moves, the tool action's name),
its kind, and how far along it is: a percentage and the time for a run of
moves, the time alone for a tool action, which reports only when it ends and
whose bar runs without a value. When the routine running is not the one on
show, the band names it and **Show** picks it. With nothing running it keeps
its shape, with the chosen routine's number of actions, so the table does not
jump when a run starts.

**Transport by icon**: play, pause and stop, the three symbols of any player,
one button each and with no text, what each does in its tooltip (one short
sentence, as in every tooltip of the tab). **Play**
runs the chosen routine from its first step, or resumes the one on hold: the
two never apply at once. **Pause** holds where it is and keeps its place;
**Stop** ends the routine (it is not an emergency stop). Beside them, with
their words: **From step N** starts at the step picked in the table
(`start_index`), whose first move is flown PTP whatever it says, since a line
or an arc starts at the point before it and the arm is not there; **⟳ Loop**,
a switch that repeats the next run until stopped ("Ciclico" in Spanish,
for what it does rather than a word-for-word "loop"); and **Go to point**.

**The routine in progress from the keyboard**, with any tab open: **P** or
**Space** pause it and resume it, like one button, and **M** stops it (beside
Space, under the thumb). No key starts a routine: one pressed by accident must
not move the arm. Typing in the command line or in a number box keeps its
letters and spaces, since those widgets take the keys before a shortcut
does.

**Speed and acceleration**, each a slider with a box beside it, from 5 to
100 %. Moving the slider changes the box and typing in the box moves the
slider; a value under 5 is raised to 5. Not from 0: at 0 the planner cannot
move the arm, and `input_router` reads a 0 as "not given". Speed starts at
50 % and acceleration at 20 %, `motion_controller`'s own default for it,
since blending adds deceleration on top of each move and more than that makes
the planner refuse ordinary routines. Both are **always sent** with the run
(`run_routine routine:loop:from:speed:acceleration`), so from this window the
scalings in the routine's file do not apply. A point's own speed still beats
them: that is `motion_controller`'s order (point, then goal, then routine, then
its default).

**Go to point** only for a taught point: `motion_controller` resolves `goto`
for those, and a programmed one is a pose it will not guess the frame of.

**Every disabled button says why on hover**: no routine picked, no step picked,
steps that cannot be flown, a routine already running or none to pause or stop,
TEACH, or the system not allowing routines or goals right now. The enabling
follows what the system publishes and nothing more; the decision is still
`input_router`'s.

**Progress is counted in actions.** `motion_controller` flies a routine as a
sequence of actions -- a run of consecutive moves, planned and executed as one
blended trajectory, or a tool action between two runs -- and
`/playback_state` says which one is in progress, which rows it spans and how
far along it is (by trajectory time). That is the unit the system can vouch
for: inside a run the planner reports nothing per point. So the rows of the
action in progress are lit, green while it plays and amber when paused, and
the panel counts actions, which also takes in tool actions and whatever kind
of action a routine may hold later.

**A routine with logic shows what it sees.** Under the transport bar, a
table of three columns (kind, name, value) lists `/routine_values`: the inputs
(*entrada*), the outputs (*salida*) and the variables, as `motion_controller`
writes them. A value it does not know (never received, stale, not yet
published) is a grey `?` with a tooltip saying why. The table is hidden when
the message is empty, that is, with no routine or one without logic. What the
routine waits for (`waiting_for`) is on the bar's line, as before. The
table only shows: nothing in it can be written (a signal is written by its
own node).

## Teaching

`teach.hpp`. A session is routine_manager's (`TeachState.msg`): a draft with no
name and a cursor in it. Everything here is a `teach_*` request through the
door and a painting of `/teach_state`, so what the pad does shows on screen
and the other way round.

- **Routines > Teach** has the whole of it. Two buttons start a session: a new
  routine, or an existing one picked in the routines folder -- or anywhere else
  -- and edited as a copy. The table is the draft and **the row picked is the cursor** (a
  click asks the system to put it there); Save point and Tool insert after
  it; Re-teach, Go to the point, Delete, Up and Down act on it. Re-teach and
  Delete ask first.
- **What a point is, under the table.** Teaching says where; the box under
  the table says how the arm gets to the point under the cursor and what it
  does there: PTP or LIN (CIRC is not offered: nothing teaches the arc's
  point yet), speed, dwell, name and description. The speed box holds
  a percentage and nothing else, from 5 % like the library's; "the routine's"
  is a tick beside it, which greys the box. Speed and dwell say what they do
  on hover, word and box alike.
  Nothing is sent while typing: Apply sends the box whole, and the box is
  filled again only when what it shows changed, so another message does not
  wipe a description half typed.
- **Blending is joining points.** Not a box of the point: several
  consecutive rows are picked in the table (Shift or Ctrl; the cursor is the
  last one clicked, and the picking survives the table being filled again
  while the cursor is one of them) and a box under the table offers to join
  them into one movement -- the two ends reached exactly, the ones in between
  passed without stopping -- by a percentage of the way to the nearer
  neighbouring point. Not by a radius in mm, on purpose: whether one fits
  depends on how far apart the points are, which is not on screen, and a
  figure that may not be flown as typed is a trap. The percentage stops at
  45, the safe
  maximum: a larger figure typed in is put back to 45 at once and a line in
  the log says why (the box's range is wider than the maximum on purpose, or
  Qt would swallow the keystroke and the box would look stuck). With rows that cannot be joined it says why
  instead: rows apart, a tool step among them, fewer than three, a point that
  waits in the middle. Split undoes it. A column brackets what is joined, with
  **the mm each joined point's blend comes to** beside the bracket, and the
  box under the table says what the percentage in it would come to at each
  point as it is typed. A percentage says how round; mm is what is checked
  against the part. The bridge asks move_group's `/compute_fk` where the tip
  is at each taught point of the draft (`teachLocated`), once per point --
  the answers are cached by joint values -- and the page does the same sum
  motion_controller does when the routine runs. Reading, like `load_routine`: it
  does not go through the door. A joined point's dwell is greyed, saying
  why.
- **Rehearsing.** The two skip arrows move the cursor one step and do it --
  go to the point, or forwards work the tool as the step says -- the pair a
  player has beside play, with Go to the point between them, the three one
  height and the desktop's own icons. **Round the ends**: after the last step
  comes the first, so a routine meant to run in a loop is walked across the
  join too. The library's run box has the same pair for the routine on show,
  picking rows of its table; there a point programmed by coordinates is
  picked and said, not gone to (`goto` takes taught points only).
- **The points read p1..pN by place**, numbered by routine_manager whenever the
  draft changes.
- **The name comes at the end.** Finish asks for the name and the folder,
  the library's by default; outside it, the dialog says the routine will not
  show in the list until that folder is made the library. Replacing a routine
  is asked, except the one the session started from. **Discard** asks and
  throws the draft away whole.
- **The recording mark.** With a session open every mode band (Status,
  Motion, Routines) is split: the mode -- which in TEACH at rest reads "IDLE ·
  TEACHING", in IDLE's colour, since the arm is idle and a session happens
  to be open -- and at its right end a red dot with the
  number of steps, so leaving the Teach page for the jog does not hide that
  it goes on. The dot is hollow while the session waits to be resumed. A
  click on it opens the Teach page.
- **The box over the view** (`TeachMini`). While a session is open and the
  Teach page is not the one in sight, a small box sits in the top left corner
  of the 3D view, under its toggles: the cursor with its two arrows, and Save
  point, Re-teach, Go to the point, Tool and Delete one under the other. A
  frameless tool window anchored to the view, like the pad map.
- **A stop holds the session.** The system leaves TEACH and nothing can be
  saved; once rearmed the window asks whether to go on with the draft or
  discard it.
- **Closing BARC** with a session open asks in the same dialog: the draft is
  kept unless "Discard the draft" is ticked. **A draft left behind** -- kept
  on closing, or the nodes stopped under a session -- is announced when the
  window next learns of it: go on, discard, or later (it waits in the Teach
  page).

## Goals: a reserved place

The Goals group is an empty box with what it has to offer written inside.
Reserving the gap keeps everything above from moving when it arrives, and saying
so keeps anyone from looking for it in another tab.

What goes there: going to a point written in coordinates (with or without
orientation, by free or straight path) and going to a taught point by its name.
**The vocabulary exists and is tested** (`move` and `goto` in `input_router`);
what is pending is how it is asked for, not what is asked for.

A detail worth keeping in its design: the orientation boxes follow the tip while
nobody is using them, and stop moving by themselves as soon as "orient" is
ticked. That way the box says how the tool is *now*, and asking for a turn is
correcting a number instead of finding it out.

## Restarting the layer is not instantaneous

It takes between twenty and thirty seconds. Measured: the five nodes down at
six, all of them back at thirty-six. Without company during that wait the
interface goes silent and there is no telling whether it is working or hung,
which is when people press the button again.

So a window opens that ticks off the nodes as they come back. **Who to wait for
is decided by looking at who is alive when pressed**, not with a list written in
the code: the restart script may change who it brings down, and a copied list
goes stale silently.

It closes by itself when all of them are back **and at least one was seen
going down**. Without that second condition it would close on the first
heartbeat, before the kill order arrives, and the operator would see a flicker
instead of a wait. It is the same guard `system_watchdog` keeps so as not to
raise an alarm for the restart it authorised itself.

It is not modal, for the same reason as the alarm bubble: the stop must stay a
single click while waiting.

## Cylindrical and spherical

Frozen: three coordinate systems in every layer triple the cost of each change,
so this window offers Cartesian only, and `input_router` and `motion_controller`
refuse the other two.

## Machine zero, and why it is not `base_link`

`base_link` is on the waist axis, **inside** the machine: it is not a place the
arm can go, so measuring from there gives numbers that match nothing that can be
reached or checked.

**Machine zero** is: it is where the flange falls with the six joints at their
zero, it is reached by pressing HOME, and that is why it is the origin of the
absolute space, as on a milling machine. On this arm it falls at
(344.1, 0.0, 426.2) mm, which comes from forward kinematics with the joints at
zero, not from a noisy reading. It is a `mode_manager` parameter, as
`home_position` is an `input_router` one: a property of the machine. With a
tool fitted, the TCP at HOME reads the tool's offset from it: the machine zero
belongs to the machine, not to the tool. **If the URDF or the home changes, it
has to be measured again.**

**`move` adds the origin of the active space**, so numbers are written where
they are read; if the chosen space has no zero set the request is rejected
instead of silently falling back to absolute.

## HOME goes to the origin you are measuring from

Which origin that is depends on the chosen space, and the two forms are really
different, not a variant of each other:

| space | destination | how |
|---|---|---|
| absolute | the joint zeros | it is a **posture**, in joint space |
| relative N | the zero marked in it | it is a **point**, as a Cartesian goal |

With a relative space set, the machine's rest posture is not the place the
numbers being read hang from, and going there would leave the workpiece.

**Mind what is given up.** The joint-space form is a way out of a joint limit:
against a limit Cartesian jog stops working (IK has no neighbouring solution,
every increment is rejected and the arm looks frozen for no visible reason) and
getting out needs a joint motion. With a relative space set, HOME is not that.
The way out still exists: `joint jN:0` moves one joint to an angle, in joint
space, and it is on the screen next to each joint.

## Several workspaces

Like a milling machine's G54..G59, plus the absolute one. A workpiece is clamped
where it fits, not where the machine has its zero, so the operator marks a zero
on the workpiece and works in numbers that can be measured on the drawing. With
**a single one** it would have to be marked again at every change of workpiece
or face, and whoever has to mark again ends up not marking.

**The zero can be marked per axis**: `X=0`, `Y=0`, `Z=0` below the whole-zero
button. That is how a real workpiece is set up (touch a face with the tip and
zero only that coordinate, then another face and another axis) instead of
forcing the tip onto an exact corner that often does not exist or cannot be
reached, which is where eyeballed zeros come from.

They do exactly what the big button does, each on its axis. With one exception
worth knowing: **the first mark on a blank space fills all three** from the
current position. If only the requested axis were set, the other two would be
zero, which is not "unmarked" but "marked at the base", and the base is a place
the arm cannot go. From then on each button touches only its own.

**Choosing is not marking**, and that is why they are two actions. Choosing is
cheap and frequent; marking moves the origin of everything read afterwards, so
it cannot happen by accident when switching space just to look. A space's zero
is set with SET ZERO, and it lands where the tip is.

**The absolute space is neither marked nor cleared**: it is the machine's zero
and it is where it is. Asking for it is rejected with a reason, instead of doing
nothing; doing nothing silently leaves the operator believing something was
marked.

`mode_manager` keeps the three and publishes **the chosen origin**, so that
whoever does arithmetic does not have to index anything; with the absolute space
active it is three zeros, which is exactly what has to be subtracted.

## The mode lasts as long as the motion

`motion_controller` waits for the trajectory's **result**, not for the
controller to accept it (`send_goal_async` completes almost at once), so JOG
lasts as long as the arm is moving. The wait has a limit of the computed
duration plus a margin: a jog that got stuck would block every following one,
and that is worse than a banner that turns off early.

Measured: **1.97 s in JOG** for a 100 mm step.

Jog does not carry the hold that goals carry. It is a short motion, one at a
time: a two-second banner after every increment would clash with small steps,
which is how it is used 90 % of the time.

## Arriving is a state, not a banner

When a goal ends the system goes through `MODE_ARRIVED` for a second and a half
before returning to IDLE, and **during that time it authorises nothing**: no
jog, no goals, no routines. That is why it is a `mode_manager` state and not
something the window paints: if the screen said "arrived" while the system kept
accepting orders, it would be lying about the one thing that must be known
before touching a button.

It separates the end of a motion from rest: without it the arm would go from
MOVE to IDLE in one frame and there would be no way to see that the goal was
reached rather than cancelled. It also prevents chaining one motion on top of
another without having seen the first one end.

Only at the end of **a goal**. A jog ends constantly (each increment is an
activity that starts and ends) and holding on each one would leave it flickering
and block the next step.

The banner colours go with that: **ochre** while moving (caution) and **blue**
on arrival; **teal** for TOOL CHANGE, which also authorises nothing. All dark on purpose, so that the text is always white: one that
forced switching to black would change the banner's weight when the state
changes.

## Degrees or radians

A button next to the steps, and it changes how angles are read **and** typed in
the whole window. It is there because that is where an angle is typed for the
first time, which is when one wonders which unit it is in.

The labels say **grad** and **rad**, not "°" and "rad": two things to be
compared at a glance compare better if they are of the same kind.

**Underneath it is always degrees.** `input_router` speaks degrees
(`jog +rx:5`, `set_jog_step deg:5`, `joint j3:45`) and the unit only changes
the screen. Converting at the edge means the log, the rejections and what one
would type by hand on the command line say the same whatever happens. And the
angular step is kept in degrees, not converted back from the box: the round trip
would accumulate rounding.

## The menus

One role each. **File** acts on files and folders: open the routines, worlds
and logs folders (the tabs keep their own folder buttons; this is the one
place that has them all), the language, and leaving, which closes BARC as the
window's X does. **Utilities** does something in the system without driving
the arm: the Gazebo window and the pad. Not "Tools", which in Spanish would
sit beside the Tool tab of the gripper. **Help** explains and never acts: the
repository's published documentation on GitHub (the BARC guide,
`projects/barc/README.md`, and terminal use, `projects/barc/scripts/TERMINAL.md`, in the
branch `main`: the one kept up to date and the one anybody can be sent to),
opened in the browser), the pad map (below; the one entry that shows something in the window instead of explaining in another), the shortcuts and the window's `/` commands, and About, which gives
the branch and commit and says it is a beta: what whoever reports a problem
has to say first.

### Utilities

The **Pad** entry is checkable and switches the pad on and off while the rest
runs, through `projects/barc/scripts/gamepad.sh start|stop`. Its mark says what the
system says, not what was clicked: it is on while `gamepad_driver`'s heartbeat
arrives, so a pad asked for that did not start, or that died, reads as off.
Switching it off raises no alarm (the script announces the stop to the
watchdog first); with no pad plugged in, the driver starts all the same and
takes the pad when it appears, and the script writes so in the nodes' log,
`/tmp/arm_launch.log`. **Restart the layer** brings the pad back if it was on,
and leaves it off if it was off. Without `gamepad_command` the entry is not
shown: there is nothing to explain, so it is not offered disabled either.

The **Gazebo window** is there because the simulator starts without it: the interface runs
maximised and leaves no room to look at both, and the server alone costs
noticeably less machine.

Closing it **does not stop the simulation**. It is a client; the server keeps
publishing `/joint_states`, which is the only thing the watchdog judges the arm
by, so opening and closing it with the system running raises no alarm. It can
be opened and closed as many times as needed, and only one opens: two identical
windows on top of each other do not make clear which one is being looked at.

### The pad presses the Goals box's buttons

The saved points of the Goals box belong to this window's session, so the
pad's keys for them do not go through the door: `gamepad_driver` publishes on
`/gamepad_driver/ui_request` and `MotionTab::padRequest` does what the box's
own buttons do. `point_save` is Take and +; `point_prev` and `point_next`
choose in the list, loading the point into the fields as choosing it by hand
does; `point_go` is Go for the chosen point, reloaded first so it is the point
as saved and not what the fields were left holding. Each answers in the log,
and the motion itself goes through the door from here like any Go. Being
subscribed is also how the driver knows there is an interface to ask.

### Help > Pad map

The pad drawn, with what each control does **now**, in a box in the top right
corner of the 3D view: the entry is checkable, and the box has its own close
button. It is not a window to place by hand: it opens there, follows the view
when the main window moves or is resized (six tenths of the view's width,
between 560 and 860 px), and takes no focus, so P, Space and M keep working
with it open. It is a frameless tool window and not a widget laid over the
view, which is a native OpenGL window where an overlay is not reliably
painted. It is built with the window and hidden, connected from the start:
`/controller_bindings` is latched and arrives once, and a map built on the
first click would wait for the next change to show anything.

The box's background is 60 % opaque (`kBoxOpacity`), so the arm behind it
can still be made out; the words and the drawing are fully opaque.

**Opening it switches the pad on**, if it is off, as Utilities > Pad does: a
map of a pad that is not running has nothing to show. **Closing it does not
switch it off**: the map is a help, and the pad is switched off where it is
switched on, in Utilities.

A line of state on top, centred, and the drawing; no other text. The pad is
drawn small and the words large: the box is read while watching the arm, and
what matters in it is what each control does. **Only what does something now
has a label**; a control with no function in the profile is drawn grey and
says nothing. The leaders are drawn under the controls, so a line to a
control in the middle of the pad does not strike through the ones it passes.

- **What it shows comes from the pad.** `gamepad_driver` publishes on
  `/controller_bindings` the active profile, whether it is armed and for how
  long, the speed and the jog space, and what each control does. The profile
  follows the system's state, so the map changes by itself on entering TEACH,
  a routine, the stop. A profile rearranged in its YAML file shows as it is.
- **One thing per label: what the press does now.** A control that toggles
  says the side it leads to and not the pair -- "Switch to joints" in
  cartesian, "Arm the pad" while disarmed, "Leave teach" in TEACH, "Rearm"
  with the stop latched -- so every label changes with the state, and reading
  it tells what state that is.
- **What it says is said here**, by action (`pad_act_*` in `texts.cpp`), so it
  follows the interface's language; the label in the message is the fallback
  for an action the map does not know. One literal `T("...")` per key, never
  a key built at run time, so `test_keys` sees them in use. The sticks,
  triggers and bumpers are drawn for the jog space (X/Y/Z/RX/RY/RZ or J1..J6),
  and grey outside the profiles where the sticks jog (idle and teach).
- **It only watches.** It reads two topics and asks for nothing: it sends no
  action, publishes nothing and takes no focus, so the pad works the same
  with the map open or closed. `/gamepad_driver/joy` is read best effort, so the map can
  never hold back the topic `gamepad_driver` moves the arm from.
- **The sticks' clicks and the pairs** (`L3`, `R3`, `L3+R3`) are written under
  the pad, one line each: a click has no place of its own on the drawing --
  the stick's label says what the stick jogs -- and a pair has none at all.
- **Live.** `/gamepad_driver/joy` lights up what is pressed: buttons fill, the sticks' knobs
  move, the triggers fill as far as they go. At most every
  `pad_input_period`. An analogue axis counts for nothing until it has been
  seen in mid travel, as in `gamepad_driver`: a freshly connected pad reports
  sticks at full deflection and triggers half pressed that nobody touched.
- **Without a pad the names and the leaders stay dark**, and only the fills
  and the words go grey: all grey on a translucent box cannot be read, and
  this way the pad is legible without looking connected.
- **Without a pad** it says so: the driver off (and how to switch it on), or
  the driver running with no `/gamepad_driver/joy` for a second and a half
  (plug the pad in).
- **One drawing for every pad.** It is an Xbox pad's, which is how both of
  BARC's pads are laid out (the `glap.play p/1` and the Xbox Wireless
  Controller): the left stick above the d-pad, the right stick below the four
  buttons, Y on top and A at the bottom (`kSpots` in `pad_map.cpp`). The
  indices are the canonical ones `gamepad_driver` republishes every pad in,
  so a new pad is a layout in `barc_gamepad_driver/layouts.py` and nothing
  here. The header names the pad (`Pad: Xbox Wireless Controller`), and the
  keys carry the marks of the layout `/controller_bindings` names, on the
  drawing and in the labels alike: "-", "+", the house and L1/R1/L2/R2 on
  the glap; View, Menu, the Xbox key and LB/RB/LT/RT on an Xbox. Share, the
  small square under the centre, lights up when pressed but does nothing.
- **The leaders are black, 3 px, and routed by hand** (`kRoutes` in
  `pad_map.cpp`): horizontal, vertical and 45-degree stretches, each in a
  lane of its own, so a word can be followed to its key. `test_pad_map`
  checks that no two touch and none passes over another control. That is
  why HOME is labelled on the left and the right column reads Y, B, A, X.

## Tool

The tool on the arm and the library it comes from (`tool_tab.cpp`). Nothing on
the page is written for a particular tool: it is built from the fitted tool's
SHEET (`/tool_state`), so a new tool brings its menu with it. How a sheet is
written is in [`projects/barc/config/tools/README.md`](../../../config/tools/README.md).

From the top, in the order of daily use (the user's choice, 2026-11-26:
changing tools is rare in manual work, working the fitted one is not): how
the fitted tool is now, its actions, its outputs and inputs, what it is, and
last the library, where a tool is changed.

- **How it is now** (a frame with no title): the fitted tool's name; the last
  action and, if it failed, why, or that it is busy; whether the driver is
  simulated; for an external tool, its node, its readings and the running
  action's progress. With no tool, "no tool".
- **Actions**: one button per action of the sheet, what the pad's tool key
  would do now, and **Save as action…**, which names the outputs as they are
  and adds them to the sheet: positions are made by moving the controls.
- **Outputs**: each one a control in its PHYSICAL unit. A servo or a PWM is a
  number, **Go** to send it, and a **min/max** button that takes it to one end
  of its range or the other — it says which end it is at, and each click goes
  to the other: with two servos each one goes on its own. Nothing moves until
  Go or the button. The reading at the right is the TARGET: where the output
  was sent. A digital output is a switch.
- **Where a servo is** is a reading, so it is with the inputs: one line per
  servo, marked *estimated*, worked out by `tool_manager`'s linear model from
  where it was toward the target at the sheet's `speed` — a plain servo does
  not report it. While it travels it says where it is going
  (`12.3 → 40.0 mm`). The number of the output follows it, except while a
  value of the operator's waits for Go.
- **Inputs**: each one its reading and what it means ("pieza tomada"). Only
  with the simulator's port open, each can be FORCED by hand, to try an
  action's `until`; on the real arm an input is read, and the control is not
  there.
- **Fitted tool**: what it is, from its sheet: description, TCP, centre of
  mass, supply, mass and the payload left. With no tool, how to fit one.
- **Library**: the Routines tab's row — *Tool:*, a drop-down of the sheets (the
  fitted one marked, the wrong ones in red) and **Folder…**, which opens the
  folder of the sheets. Writing, copying and deleting a tool is done there, on
  its file, with the README beside them; `tool_manager` reads the folder again
  by itself and the drop-down follows. Under it, the chosen sheet's
  description and mass, or its errors. **Mount** asks first, saying how the
  TCP and the payload change — every taught cartesian point is the TCP's —,
  and **Remove** too: the TCP goes back to the flange. Either one puts the
  system in TOOL CHANGE (a teal banner, "CAMBIO DE HERRAMIENTA" in Spanish)
  until the planner has the new TCP, a few seconds, and nothing moves meanwhile.
  The tool fitted is remembered: BARC starts with it, on every port
  (`fitted_tool.yaml`), and does its sheet's `initial` action, if any, when
  the port connects (config/tools/README.md, `actions`).

Working the tool by hand is refused while a routine runs, and changing it
unless the arm is IDLE or DISABLED (whatever drivers are on by hand: none,
some, all six; the owner, 2026-12-01) or with the stop still latched: the controls are greyed then, and
the door says no anyway. With the stop latched the tool CAN be worked by hand
(the owner, 2026-12-01): the stop stops it -- each output did its `on_estop`,
an action running ended -- but does not lock it, so the gripper can be opened
from here; without BARC or the CAN bus only E1+E6 (the node's safe mode) is
left.

## What is missing

In the Tool tab, the tool's model in the 3D view and how its steps are taught
and shown in the Routines tab. And in motion, free orientation for
jog beyond the free yaw at the wrist singularity (see `motion_controller`'s
README): a full pose is requested from `/compute_ik`, and that rejects poses
that would be reachable by position.
