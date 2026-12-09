# barc_input_router

**The door every operator command comes through.** One place where a request
becomes a system action, whoever is asking. A GUI, a gamepad, a touch panel, a
script: all of them ask here, and nothing downstream learns which it was.

## Why one door

Two interfaces that could each move the arm are **two hands on it**, and the
arbitration between them has to live somewhere. Here it can be decided; spread
across the peripherals it cannot.

It is also what keeps the input layer replaceable. This node knows how to ask
`mode_manager`, `motion_controller`, `routine_manager` and `tool_manager` for
things; **no peripheral does**. Adding one is writing something that calls
`~/ui_action`.

The gamepad is a separate node, `gamepad_driver`, not part of this one, so the
pad is a peer with no privilege a GUI does not also have. Inside, it would be a
resident and a screen a visitor, and the next peripheral would have to pick
which of the two to imitate. That split is what makes this a door rather than
a house with a side entrance.

## Commands through the door, data through topics

**Only commands come through here.** Reading cannot put two hands on the arm,
and proxying every read would make this a bottleneck coupled to every data shape
in the system.

```
COMMANDS   ~/ui_action  and the jog topics
DATA       /system_state · /routine_catalogue · /tool_state
           /playback_state · /controller_bindings · /ui/event_log
```

An interface subscribes to those directly and stays current, instead of polling
and being a little behind.

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/jog_step` | `barc_interfaces/JogStep` | Increments, whichever source they came from. |
| `/ui/event_log` | `barc_interfaces/EventLog` | Where a refused action says why. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | From `barc_utils.heartbeat`. |

### Subscribes
| Topic | Type | Notes |
|-------|------|-------|
| `/system_state` | `barc_interfaces/SystemState` | **Latched.** Gates what may be asked for. |
| `/link_state` | `barc_interfaces/LinkState` | **Latched.** Whether there is a port, and an arm answering through it, before anything that moves is sent. |
| every topic in `jog_sources` | `barc_interfaces/JogStep` | One per peripheral asking for an increment. |
| `/joint_states` | `sensor_msgs/JointState` | Where the joints are, so `joint` moves one and leaves five alone. |
| `/robot_description` | `std_msgs/String` | **Latched.** Joint limits, read from the same model the planner uses. |

Reading is not a hole in the one-door rule. Two commands could put two hands on
the arm; two subscriptions cannot, and the limits that **validate** a request
before sending it have to come from somewhere. They come from the URDF rather
than from a parameter because a copy goes stale the day somebody edits the
model, and the symptom would be a move accepted here and refused below.

### Serves
| Service | Type | Purpose |
|---------|------|---------|
| `~/ui_action` | `barc_interfaces/TriggerAction` | Any peripheral running one of the actions by name. |

### Calls
| Target | Names asked for |
|--------|-----------------|
| `mode_manager` | `estop`, `rearm`, `clear_alarm`, `set_mode`, `set_reference_frame`, `set_work_space`, `set_zero`, `clear_zero` |
| `motion_controller` | `set_playback`, and the two actions below |
| `routine_manager` | `save_waypoint`, `list_routines`, `edit_routine`, `set_library_path` |
| `tool_manager` | `command`, `set_tool` |
| `system_watchdog` | `simulate_estop_button` |
| `link_manager` | `set_port`, `disconnect`, `rescan` |

### Every client is asked for by RELATIVE name

`move_to_position` and `execute_routine` are the two long-running things the arm
does, so they are actions and not services. Both clients are created **without a
leading slash**, because `motion_controller` creates both servers with relative
names too: a relative name resolves against the node's own namespace, so the two
sides travel together the day the application layer is launched inside one to
hold two arms. Absolute, the servers would move under the namespace and these
clients would stay pointing at the root — nothing raises, and the symptom is
actions that never answer. In the default namespace they are `/move_to_position`
and `/execute_routine`, which `ros2 action list` confirms.

**The nineteen service clients in `self._cli` are relative too** —
`mode_manager/estop`, not `/mode_manager/estop` — so the whole layer moves
together under a namespace. The other side matches: `mode_manager`,
`motion_controller`, `routine_manager`, `tool_manager`, `system_watchdog` and
`link_manager` declare every one of these with a **private** name, `~/estop`
and the rest, which under a namespace `/arm1` becomes
`/arm1/mode_manager/estop` on its own.

**`set_zero` marks where the TCP IS**, as a rule: the zero lands on the same
transform chain the planner uses. Its argument carries *which axes* — `x`, `y`,
`z` or any combination, empty for all three — so a real part can be zeroed one
face at a time; `rot` to take the TCP's orientation as the zero's axes (a
tilted face, or one whose angle is not known), and `space:N` to mark a space
other than the active one. The one way to give a zero as numbers is `at:`,
in BPos (mm in `base_link`, `rpy:` in degrees): for a zero that comes from a
drawing, as a routine's `work_zeros:` does. Who reads the tip, and who
publishes the result for everyone, is `mode_manager`.

**Goals and the jog go in the active space's TF frame** (`machine_zero` or
`work_N`, from `SystemState.work_frame`), not as sums done here: a `move` is
sent with that frame in its header and `motion_controller` resolves it, axes
included. With the tool frame chosen, goals and jogs are relative to the TCP
and no work space is involved.

## The vocabulary is the specification

Dispatch is by method name: `_run` looks `goto` up as `_act_goto`. So the table
below **is** the code — the two cannot drift apart, and an unknown action fails
by name instead of doing nothing at all. What is not in it is something a
peripheral cannot do, and would therefore have to reach around this node to do,
which is the one thing that must not happen. When something is missing, the fix
is a new action here, not a client somewhere else.

How each one is written and a one-line summary, in English and Spanish, are
also in `config/commands.yaml`, the **command catalogue** every console's help
reads (`barc_cmd.sh help`, the interface's `/help`); `commands.py` loads, checks
and formats it for a terminal. It describes the vocabulary, it does not define
it: dispatch stays by method name. `test_commands.py` fails if a method has no
entry or an entry has no method, and if `scripts/TERMINAL.md` has no row for
one.

Fifty-two of them today; the catalogue and TERMINAL.md list every one, and the
tables below go by area (the teaching session's are under "Teaching through
the door"). The argument is always one string, because that is what
`TriggerAction` carries and what a YAML binding in a pad profile can hold —
hence the `:`-separated forms below rather than typed fields.

### Stopping and faults
| Action | Argument | Asks for |
|--------|----------|----------|
| `estop` | — | Engage, or release the stop if something is already latched (`mode_manager/rearm`): released, the arm stays disarmed (the owner, 2026-11-30); `enable` arms it again. See below. |
| `estop_button` | `0`/`1`, or empty to toggle | Press or release the **simulated** physical mushroom, through `system_watchdog`. |
| `clear_alarm` | — | `mode_manager/clear_alarm`. |
| `enable` | — | The arming, and the rearm after a stop or drivers set by hand (one protocol): `mode_manager/enable`, then, as soon as `/system_state` says the drives are on, the first HOME: `home_position` unplanned (`MoveToPosition.unplanned`), whose end calls `mode_manager/homed`. `home` itself does the same while `homed` is false. |
| `disable` | — | From IDLE: a planned joint goal to `rest_position`, and at its end `mode_manager/disable`. Before the first HOME, the drives go off where the arm is. The interface confirms first. |
| `set_driver` | `jN:on` or `jN:off` (N 1..6), or `all:on` / `all:off` | One driver by hand, or all six (`all`, joint 0 in `SetDriver`; all on by hand is NOT the arming: the arm stays DISABLED, energised is not armed, 2026-12-01): `mode_manager/set_driver`, which allows it only on the real arm, armed or disarmed, with no stop and the arm still; then the arm is disarmed with that mask and every motion is refused until `enable` (the rearm). The interface warns first. |
| `zero_joint` | `jN` (N 1..6) | Joint N's position now becomes its encoder's zero: `arm_control/zero_joint`; allowed whenever the arm is disarmed (J2, J3 and J5 holding after a stop, or drivers on by hand, included), the firmware refuses it while the arm is armed, and arm_control logs its answer. The interface asks "are you sure?" first. |
| `control_mode` | `closed:jN[,jN...]`, `closed:all` or `closed:none` (N 1..6) | Each joint's control mode, the whole set at once: the joints named closed loop, the rest open loop (`closed:none`: every joint open loop). `arm_control/set_control_mode` with the mask (bit j = joint j+1 closed), which refuses it while the arm is armed or moving, or before the firmware said who it is (contract 3) and reported its encoders; the board saves it in its flash, and arm_control logs its answer. The interface's Status tab → Advanced → *Modo de control* asks first. A joint out of 1..6, an empty list or another word: refused here, "control_mode takes closed:jN[,jN...], closed:all or closed:none, N from 1 to 6". |

### Where the numbers are measured from
| Action | Argument | Asks for |
|--------|----------|----------|
| `set_work_space` | `abs`, or `1`..`3` | Which work space is active. Choosing is not marking. |
| `set_zero` | `x`, `y`, `z` (any, empty = all), `;rot`, `;space:N`; or `at:x,y,z;rpy:r,p,y;space:N` | Mark a space's zero **where the TCP is** (with its orientation if `rot`), or from BPos numbers. |
| `clear_zero` | — | Drop it. |
| `set_frame` | frame name | The reference frame, said by name — what a dropdown wants. |
| `frame_next` | — | Toggle `base_link` ↔ `tcp`. The same control shaped for a thumb. |

### Moving
| Action | Argument | Asks for |
|--------|----------|----------|
| `jog` | `+x`, `-z:5`, `+rx`, `+j3`, `+x+y` | One increment. mm for `x y z`, degrees for `rx ry rz` and `j1`..`j6`; `:n` overrides the step for this press. |
| `set_jog_step` | mm, or `deg:<degrees>` | What one press is worth from now on. |
| `joint` | `j3:45` | One joint **to** an angle in degrees, as a joint goal. The other five stay where `/joint_states` says they are. |
| `move` | `cart:100,200,300`, `;rpy:0,90,0`, `;lin`, `;ptp` | A destination written as numbers, in mm and degrees. |
| `goto` | `routine/point` | A destination somebody taught and named. |
| `home` | — | Back to the origin being worked from. |

`+x+y` travels as **one** `JogStep` — the message carries a `Vector3` — because
in two requests `motion_controller` drops the second while the first is running,
and the arm would move on one axis with nothing saying so. It combines cartesian
linear axes only: a joint and an axis do not share a space or a unit, and there
is nowhere in one message to put both.

An **empty slot in `move` is not an error**: `cart:150,,` says where X has to end
up and says nothing about the other two. The more slots are filled the more
constrained the move is, and `motion_controller` fills the rest with where the
arm already is. Without `rpy:` the tool is left as it is.

`home` means *back to the origin I am measuring from*, and the two cases are
genuinely different moves: with a fixed space active (TCP origin, MPos, BPos)
it is a **posture** (`home_position`, sent as a joint goal, no IK and no
ambiguity); with WPos1..3 active it is a **point** (that space's zero, sent as
a cartesian goal, orientation untouched).

### Teaching and routines
| Action | Argument | Asks for |
|--------|----------|----------|
| `teach_toggle` | optional routine name | Enter or leave TEACH. The name is how a screen picks the routine a pad cannot name. |
| `save_point` | `[routine][:point]`, or empty | Append the next `pN`, or re-teach a point by name. TEACH only. |
| `routine_edit` | `op:routine[:point[:extra]]` | Six operations: `delete`, `move`, `rename`, `clear`, `delete_routine`, `rename_routine`. |
| `set_library` | a directory | Point `routine_manager` at another routine library; it is created if missing. |
| `run_routine` | `routine[:cyclic[:from[:velocity]]]` | **Start** a stored routine. |
| `play` · `pause` · `stop` | — | Act on whatever is running, a goal or a routine. |

`run_routine` and `play` are not the same button: one starts a routine, the other
resumes one already loaded. Without `run_routine` there would be no way to start
one through this node at all, and a GUI would have to reach past it to the
action server.

`routine_edit` exposes six of `EditRoutine`'s eight operations. The two left out —
`OP_UPDATE_POINT` and `OP_INSERT_TOOL` — carry a `RoutineStep`, and a `RoutineStep`
does not fit in a string argument.

### The fitted tool
| Action | Argument | Asks for |
|--------|----------|----------|
| `tool` | an action the tool declares | Work the tool by hand, waiting for it to finish. Allowed with the stop latched (the owner, 2026-12-01: the stop stops the tool, each output's `on_estop`, but does not lock it: the gripper can be opened from BARC; without BARC or the CAN bus only E1+E6, the node's safe mode); refused while a routine runs and during TOOL_CHANGE. Changing the tool (`set_tool`) is allowed with the arm IDLE or DISABLED, whatever drivers are on by hand (none, some, all six: the owner, 2026-12-01), and refused while it moves, in AUTO, in TOOL_CHANGE and with the stop still latched ("the stop is latched: release it first, then change the tool"). |
| `set_tool` | a tool name, empty to remove | Fit or remove a tool. |

The tool's vocabulary belongs to the **tool**: `open` and `close` are strings the
library declares, and a probe that only reads declares none at all. This node
passes the string through and lets `tool_manager` answer with the list of what
the fitted tool does have.

During TOOL_CHANGE both are refused here with `the tool is being changed: wait
until the planner has the new one`: like a movement, a change of tool takes no
order but the stop until the planner has the new TCP.

Working the tool by hand is what makes teaching possible: an operator has to be
able to open the jaws, place the part and close them before saving the point.

### The port
| Action | Argument | Asks for |
|--------|----------|----------|
| `connect` | `sim`, `usb` or `wifi`, then optionally the option: `sim arm_world_cubo.sdf` | `link_manager/set_port`. Empty option = the port's default, which `link_manager` announces in `LinkPort.help`. |
| `disconnect` | — | `link_manager/disconnect`: close whichever port is open. |
| `rescan` | `sim` (the default), `usb` or `wifi` | `link_manager/rescan`: look again at what that port offers — the worlds folder, the serial devices, the network this PC is on. |

**None of the three looks at a permission**, like the stop: opening or closing a
port moves nothing, and the one who refuses is `link_manager` — a port already
open ("close the port first"), a port not available on this machine (its
`unavailable_reason`), a world that does not exist, a disconnect while the arm
is moving ("stop first"). `link_manager` writes that refusal to
`/ui/event_log` itself, once — `connect refused: ...`, `disconnect
refused: ...`, `rescan refused: ...` — so this node does not repeat it
(`SELF_LOGGING_CLIENTS`), and every refusal reads once. The answer still goes
back to whoever asked, and a call with no answer at all is still logged here.
A word that is not a port is refused here, before asking anyone:
`unknown port: lpt1`.

This node turns the word into a number through one table, `PORT_BY_WORD`, and
knows nothing else about ports. What each port needs is `link_manager`'s
business, one module per port there.

## Frozen

| Wrote | Answer |
|-------|--------|
| `jog +rho`, `+phi`, `+r`, `+theta` | not an axis: the curvilinear systems are frozen, because three coordinate systems in every layer triple the cost of each change. `motion_controller` refuses a curvilinear `JogStep` too. |
| `move cyl:...`, `sph:...` | `'cyl' is not a coordinate system; only cart is supported`, for the same reason. |
| `move cart:...;circ:90,0` | `the arc is frozen; use ptp or lin`: from the rest posture the wrist is singular and no arc leaves it. |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `jog_sources` | `~/ui_jog`, `/gamepad_driver/jog` | One topic per peripheral. See below. |
| `owner_hold` | 0.5 | How long the last source to jog keeps the arm. |
| `teach_routine` | `taught` | Routine a keyboardless peripheral teaches into. |
| `home_position` | the joint zeros, `joint_3` at -8° and `joint_5` at +8° | Where `home` goes with a fixed space active, and where the first HOME after enabling always goes. A parameter, not a taught point. |
| `rest_position` | J1 0, J2 +21.9°, J3 -44.9°, J4 0, J5 -67°, J6 0 (in radians) | Where `disable` takes the arm before its drives go off: leaning back on its shoulder, the elbow down, the tool hanging plumb (J5 = -90 - (J2 + J3)), so it falls little. 0.1° inside the limits. |
| `jog_step_mm` | 1.0 | What one `jog` press is worth. |
| `jog_step_deg` | 1.0 | The same, for rotations and joints. |
| `jog_step_warn_mm` | 20.0 | Past this a discrete jog is warned about, not refused. |
| `base_frame` | `base_link` | Where `home` sends a work-space zero. Not guessed from the state: `active_frame` says which frame is *fitted*, not which one is the machine's base. |

`home_position` is the joint **zeros with the forearm 8° down and the wrist
bent 8° back up** (`joint_3` at -8°, `joint_5` at +8°: both turn about -y,
so they cancel and the tool stays level, orientation 0 0 0, the easiest to
write programs against). With every joint at
zero `joint_4` and `joint_6` share an axis — a wrist singularity where the IK
can come out with the wrist turned half a turn and the jog stops.
`motion_controller` counts the wrist as straight under `jog_axis_tol_deg` (2°);
just past it a sideways (Y) jog step makes `joint_4` turn far more than the
step allows. Measured with the tool level, sweeping the TCP's height in 5 mm
steps: a 15 mm Y step is refused up to 25 mm from the TCP origin's Z
(`joint_5` 6.7°) and goes through from 30 mm (7.7°). The bend is 8°, which
puts the TCP 30 mm under the TCP origin. **Only the posture changes**: the origins of the
coordinate systems (machine zero, TCP origin) stay at the joint zeros, so at
HOME MPos and the TCP origin read a few mm, not 0. It is a parameter and not
a taught point because a taught point belongs to a routine and can be deleted,
while this has to exist on a machine that has never been taught anything.

Nothing here describes a device. Axis indices, button layouts, arming and
profiles belong to the peripheral — see `gamepad_driver`.

## How it is started

`projects/barc/scripts/launch_barc.sh` runs it with a plain
`ros2 run barc_input_router input_router`: every parameter at its default, and **no
`use_sim_time`**. This node never touches Gazebo — it validates, arbitrates and
forwards — so it has no reason to carry the simulator's clock, and a node that
carries it pays for `/clock` at the rate Gazebo publishes it.

`launch/input_router.launch.py` is for the router **alone**: trying a change
against a system that is already up, or putting it back after `stop.sh` took it
down, without having to remember the parameters by hand. It takes one argument,
`teach_routine`.

**That file does not start `joy_node`, and does not start the pad.** Both belong
to `gamepad_driver.launch.py`. Two launch files each starting a `joy_node` would
leave two of them publishing on `/joy`, which fails without an error: just
duplicated messages and a pad that looks like it is sticking.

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
for them. If the tool has to travel in a straight line, that is a routine with a
`LIN` segment, not a jog.

**The limits decide how long it takes, not a duration.** Nothing prescribes a
time: it comes out of the distance and the speed and acceleration bounds, so a
small step is quick because it is small. A fixed duration would force every
increment into the same time and therefore command whatever speed that implied
-- measured, a 60 mm step turns the wrist 0.457 rad, and in the 0.12 s a 1 mm
step takes that would be 3.8 rad/s, nearly eight times the bound. It takes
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
release when something is (`rearm`, which leaves the arm disarmed: arming it
again is `enable`). But the *service* stays `estop` and `rearm` separately,
because **a toggling service would release the stop on a repeated or retried
call**, which is ordinary on a network.

With the physical button down, this refuses and says so rather than
calling `rearm` to be refused there — the operator gets the answer at the button
they pressed. See `mode_manager`'s README for the ISO 13850 protocol behind that.

## Teaching through the door

**A session, a draft and a cursor**, all kept by `routine_manager`
(`TeachState.msg`); this node decides *whether* and passes it on.

| Action | Argument | Asks for |
|--------|----------|----------|
| `teach_start` | optional routine, or a path to a `.yaml` | Open a session on a new routine, or on a copy of that routine of the library or of that file; then TEACH. |
| `teach_resume` | — | Go on with the session: after a stop, or over a draft left on disk; then TEACH. |
| `teach_finish` | `name[\|folder[\|overwrite[\|description]]]` | The draft becomes that routine, in the library unless a folder is given; then IDLE. |
| `teach_discard` | — | Delete the draft; then IDLE. |
| `teach_save` | optional point name | Where the arm is, as a new point after the cursor. TEACH only. |
| `teach_reteach` | — | Where the arm is, into the point under the cursor. TEACH only. |
| `teach_tool` | optional action | Work the tool and, if it did, write the step after the cursor. TEACH only. |
| `teach_delete` · `teach_move` | — · `up`/`down` | The step under the cursor. |
| `teach_cursor` · `_next` · `_prev` | step number from 1 · — · — | Move the cursor. |
| `teach_goto` | — | Send the arm to the point under the cursor. |
| `teach_update` | `motion=PTP\|LIN;speed=0..1;dwell=s;blend=mm;name=x;desc=text` | What the point under the cursor is. Every part optional; `desc` last, it takes the rest of the line. |
| `teach_blend` | `first:last:percent` | Join the points from step `first` to step `last` (from 1) into one movement: the two ends reached exactly, the corners in between rounded with a radius of that percentage of the way to the nearer point, 45 at most. `0` splits them. Not millimetres, on purpose: whether a radius fits depends on how far apart the points are. |
| `teach_step_next` · `teach_step_prev` | — | Rehearse: move the cursor one step and do it. Forwards goes to the point or works the tool as the step says; backwards goes to the point and only walks past a tool step. |

The mode follows the session, in that order: the session is opened and THEN
TEACH is asked for, so a start refused (a draft was left) changes no mode. A
stop takes the system out of TEACH with the session still open; saving is
refused until `teach_resume` puts it back.

`teach_tool` writes the step only if the tool did the action, and with the
action that **ran**: with none named, `tool_manager` chooses (a gripper
alternates), and `ToolCommand` answers which.

The names are asked at the end, by a screen: a pad has no keyboard, which is
why starting, finishing and discarding are the menu's and the pad's teach
profile only saves, walks the cursor, goes and works the tool.

### The old way, by name

`teach_toggle` and `save_point` still work: they enter TEACH and write
straight into a named routine, with no draft. Nothing binds them any more.

`save_point` appends `p1`, `p2`… to `teach_routine`. The counter is **seeded from
the routine on entering TEACH**, because `routine_manager` matches points by name:
starting at `p1` again in a second session would silently replace the first
session's points instead of continuing the routine.

That same name-matching is what makes **re-teaching one point** work:
`save_point pick:p3` overwrites `p3` of `pick` and leaves the rest of the routine
alone. Correcting where a point is is half of teaching.

A screen passes a routine name through `TriggerAction.argument`. A pad cannot
— it has no keyboard — which is exactly why that field exists.

## What it does not do

**It never moves the arm and never decides whether a request is allowed.** It
reads `/system_state` like everyone else and asks. `motion_controller` executes,
`mode_manager` authorises.

**But it answers no when what it already holds says no.** A motion request —
`jog`, `joint`, `home`, `goto`, `move`, `run_routine` — is refused at the door,
`success` false and the reason in `message`, when there is no port open, when
the port is open and the arm is not answering through it, or when the
`allow_jog` / `allow_goal` / `allow_routine` flag of its kind is down. The flags
are the policy, and they are `mode_manager`'s; the mode only picks the words:

| Situation | Answer |
|---|---|
| no `/link_state`, or no port | `no port is open: choose one and open it first` |
| port chosen, still connecting | `the arm is not connected yet: wait for CONNECTED` |
| link lost | `the link to the arm is lost: wait for it to come back, or close the port` |
| connection given up | `the connection gave up: close the port and open it again` |
| ARRIVED / UNREACHABLE hold | `the arm has just arrived: wait until it is IDLE again` / `the last goal could not be reached: ...` |
| ESTOP | `the stop is latched: rearm first` |
| ALARM | `alarm active: <detail>` |
| TOOL_CHANGE | `the tool is being changed: wait until the planner has the new one` |
| busy with a jog, a goal or a routine | `the arm is busy jogging` / `with a goal` / `with a routine` |
| a routine in TEACH | `routines do not run in TEACH: leave TEACH first` |

The port and the link are looked at before the flag although the flag already
says no without them: the reason to act on is "not connected", not the mode
that follows from it, and `/link_state` can arrive before the `/system_state`
derived from it. What only `motion_controller` knows — whether the IK has an
answer, how far a joint would jump — is not waited for: that would couple the
two nodes and put a round trip inside every press. `motion_controller` writes
each of those refusals to `/ui/event_log` itself.

A refusal given at the door goes back to whoever asked, and the caller writes
it in the operator's log: `barc_gui` in its pane, `gamepad_driver` on
`/ui/event_log` as `<action> refused: <reason>`. Writing it here as well would
put every refusal on the screen twice. A jog from a peripheral's topic that
the door refuses is dropped without a word: the stick emits continuously, and
the screen already says why nothing moves.

**Service calls are dispatched, not awaited.** `~/ui_action` answering
`success` means the request passed what the door checks and **left**, not that
it worked: the calls behind it
run inside that same callback, and awaiting one on a round trip would hold the
callback while the next press waits behind it. What actually happened arrives
where the operator is already watching — `/system_state` for the outcome,
`/ui/event_log` for the refusal, quoting the request that was refused and the
reason the far side gave. The label is the key in `self._cli`, not the node
name, so a refusal from `system_watchdog` reads `sim_button: ...` and one from
`routine_manager` reads `library: ...` or `edit: ...`. Not awaited is not the same
as not read: without that callback, an action that was refused would be
indistinguishable from one that reached a dead node.

## If you are extending this

**To add an action**: add a `_act_<name>` method. Dispatch is by method name, so
the vocabulary and the code cannot drift apart and an unknown action fails by
name instead of doing nothing. Then give it its entry in `config/commands.yaml`
(`name`, `group`, `usage`, `summary` in `en` and `es`, optionally `keywords`
and `example`) and
its row in `scripts/TERMINAL.md`; `test_commands.py` fails until both exist. A screen then calls it by name; a pad binds it in
its profile YAML, which is `gamepad_driver`'s file and not this node's.

**To add a peripheral**: give it a jog topic, add that topic to `jog_sources`,
and have it call `~/ui_action`. That is the entire contract — see
`gamepad_driver`, which is the first one and holds no privilege beyond it.

**Do not** publish `/jog_step` from a peripheral directly. Going through `~/ui_jog`
is what gives the arbitration somewhere to live; a second publisher is a second
hand on the same arm with nothing deciding between them.

**Do not proxy reads through here.** Commands come through one door because two
of them could put two hands on the arm; reading cannot, and proxying every read
would make this a bottleneck coupled to every data shape. Data travels as
topics: `/system_state`, `/routine_catalogue`, `/tool_state`, `/playback_state`,
`/controller_bindings`, `/ui/event_log`. An interface subscribes and stays
current instead of polling and being a little behind.

## Not built yet

**Routines bound to a button, and a step-by-step mode.** Both are additions to the
vocabulary rather than to the structure, which is why the vocabulary is a
dispatch table and not a chain of conditionals.

Anything about a particular device — rebinding, profiles, a mapping wizard —
belongs to that device's node, not here. See `gamepad_driver`.
