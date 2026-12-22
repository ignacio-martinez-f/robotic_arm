> Spanish version: [../../es/packages/barc_mode_manager.md](../../es/packages/barc_mode_manager.md)
> Both files have the same structure; change them together.

# barc_mode_manager

**Reports what the system is doing and decides what it will accept.** It is the
only place where that policy lives, so no other node has to work it out: they
read the flags on `/system_state` and obey.

It **authorises, it never commands motion**. Nothing here publishes a
trajectory, a jog or a goal, and the node holds no client of any kind.
`motion_controller` is the only node that turns an authorised request into
movement, and keeping those two jobs apart is what makes "who moved the arm"
answerable with a single name. For the whole system see
[`architecture.md`](../barc/architecture.md).

## Files of the package

The package folder is `projects/barc/ros2_ws/src/barc_mode_manager/`, and the
Python module is `barc_mode_manager/` inside it. The node class `ModeManager` is
gathered from partial classes (mixins), one per responsibility. They share the
state of one object, and each lists in its module docstring the node attributes
it reads and writes. The tests reach into that state (`node._enabled`,
`node._base`), which is why it is one object and not several.

| File | Responsibility |
|------|----------------|
| `mode_manager_node.py` | The map of the node: header, imports, the class that gathers the mixins, its wiring (`__init__`: every parameter, publisher, subscription, service and timer) and `main`. |
| `names.py` | How modes and alarm causes are named in logs and status texts: `MODE_NAMES`, `ALARM_NAMES`. Shared by several mixins. |
| `mode.py` (`ModeMixin`) | The reported mode and its precedence, the hold after a goal, what may be started (`_permissions`), `~/set_mode` and the `REQUESTABLE` / `HOW_TO_ENTER` tables. |
| `system_state.py` (`SystemStateMixin`) | Building and publishing `/system_state` (`SOURCE_FOR_MODE`), and logging the mode changes nobody announced. |
| `link.py` (`LinkMixin`) | The port and the link: NO_PORT and DISCONNECTED, `/link_ok` and its expiry, `/link_state` and sessions, the banner text. |
| `tool_change.py` (`ToolChangeMixin`) | TOOL_CHANGE: entering it from `/tool_state` or from the planner, leaving it, its timeout alarm. |
| `alarms.py` (`AlarmsMixin`) | The standing alarm: `~/raise_alarm`, `~/clear_alarm`, withdrawing a notice, dropping the port's alarms on a Close. Holds the severity and action tables. |
| `estop.py` (`EstopMixin`) | The stop latch and its two sources: the button, `~/estop`, silent stops, `~/rearm`. |
| `drives.py` (`DrivesMixin`) | The drives: `~/enable`, `~/disable`, `~/homed`, `~/set_driver`, and the readiness of the real arm. |
| `work_spaces.py` (`WorkSpacesMixin`) | The reference frame, the work spaces and their zeros, and their frames on `/tf_static`. |
| `position.py` (`PositionMixin`) | `/arm_position`: BPos, MPos and WPos. |
| `launch/mode_manager.launch.py` | Brings the node up on its own (`require_link` argument). |
| `test/` | The tests (section "Tests"). |

## The state is reported, not granted

Modelled on a CNC controller, which shows Idle / Run / Jog rather than asking an
operator to declare a mode before sending a `G1`. **IDLE is the base state**;
asking for the work is what selects the others, and they end on their own.

```
IDLE  --a jog step-->  JOG    --increment done------>  IDLE
IDLE  --a goal------>  MOVE   --it got there-------->  ARRIVED ------> IDLE
                              --out of reach------->  UNREACHABLE --> IDLE
IDLE  --a routine----->  AUTO   --routine finished------>  IDLE
IDLE  <--set_mode-->   TEACH   the one state you ask for
IDLE  --another tool-->  TOOL_CHANGE  --planner has it-->  IDLE
```

The node does not hand out MOVE and then wait for somebody to use it. It
subscribes to `/execution_state`, which `motion_controller` publishes because it
is the only node that can know, and reports the state that follows.

What it still decides is whether the work may **start at all**: an estop, a
blocking alarm, a dead link, a tool change or the drives being off refuse every
request, and that refusal is the authority.

All modes of `SystemState`:

| Mode | Value | Entered by |
|------|-------|-----------|
| `MODE_IDLE` | 0 | Base state. |
| `MODE_JOG` | 1 | `ACTIVITY_JOG` on `/execution_state`. |
| `MODE_MOVE` | 2 | `ACTIVITY_GOAL`. |
| `MODE_AUTO` | 3 | `ACTIVITY_ROUTINE`. |
| `MODE_ESTOP` | 4 | The stop latch (section "The estop"). |
| `MODE_ALARM` | 5 | A standing alarm that is not a `NOTICE`. |
| `MODE_TEACH` | 6 | `~/set_mode`. |
| `MODE_ARRIVED` | 7 | A goal that ended well, held for `arrival_hold`. |
| `MODE_UNREACHABLE` | 8 | A goal that could not be reached, held for `unreachable_hold`. |
| `MODE_NO_PORT` | 9 | No port chosen. |
| `MODE_DISCONNECTED` | 10 | A port chosen that does not answer. |
| `MODE_TOOL_CHANGE` | 11 | The planner does not have the fitted tool. |
| `MODE_DISABLED` | 12 | The drives are off. |

**`~/set_mode` accepts IDLE and TEACH** (`REQUESTABLE`), plus `MODE_ESTOP`, which
is answered before any check as a courtesy to callers that only know `set_mode`;
a stop button should use `~/estop`. Asking for any other state is refused with
the way to actually enter it, for example `"MOVE is not requested, it is
reported: send a goal to move_to_position"`, so a caller that asks for a state is
told which work enters it instead of getting a bare rejection. A mode with no
entry in `HOW_TO_ENTER` is refused with `"<name> cannot be requested"`.

A request for IDLE or TEACH is checked in this order, and the first failure is
the answer:

1. TEACH with no port open: `no port open` (IDLE is still accepted).
2. A blocking alarm: `alarm active (<cause>); clear it first`.
3. A latched stop: `estop is latched; call rearm first`.
4. TEACH with the drives off, or before the first HOME: `the arm is disabled:
   enable it first` or `the first HOME is not done yet`.
5. TEACH with a link that forbids motion: the link's reason.
6. A request other than IDLE while the arm moves, without `force`: `motion in
   progress; stop it first or use force`. `force` skips only this last check.

### `mode` and `base_mode` are different questions

`mode` is what the arm is doing **now**. `base_mode` is what it returns to when
that ends: IDLE or TEACH.

**An interface should key on `base_mode`, not `mode`.** Jogging inside a
teaching session honestly reports `mode` JOG for as long as the arm moves, and
an interface keyed on `mode` would tear its teach panel down and rebuild it on
every nudge of the stick. `mode` belongs in the header; `base_mode` decides what
is on screen.

`base_mode` drops to IDLE on a stop (and on its release), on losing the arm
(CONNECTED to anything else), on `~/disable` and on `~/clear_alarm`: a teaching
session does not survive any of them, and entering TEACH is a decision again.

### Precedence

The mode that is reported is the first that applies in

```
NO_PORT or DISCONNECTED > ALARM > ESTOP > TOOL_CHANGE > DISABLED > activity > arrival hold > base
```

A fault outranks the activity: the arm may still be decelerating from a routine
when the estop lands, and reporting AUTO because the activity has not cleared
yet would say the opposite of the truth. DISABLED comes after ALARM, ESTOP and
TOOL_CHANGE, which say more about what to do.

### The permission flags say what is authorised, not what may start

`allow_jog` / `allow_goal` / `allow_routine` answer "is this **kind** of motion
authorised", not "may one start this instant". They are all false with no port,
with a link that forbids motion, with a latched stop, with a blocking alarm,
during a tool change, with the drives off, with a driver set by hand, and during
the hold after a goal. Otherwise:

| Situation | jog | goal | routine |
|-----------|-----|------|---------|
| Drives on, first HOME not done | no | yes | no |
| A jog running | yes | no | no |
| A goal running | no | yes | no |
| A routine running | no | no | yes |
| Base TEACH, idle | yes | yes | no |
| Base IDLE, idle | yes | yes | yes |

`motion_controller` rereads its own flag **while it runs** (between the
segments of a routine, before every jog increment), so the flag belonging to
whatever holds the arm stays true. Clearing it because the arm is busy would
make a running routine withdraw its own authority at the first segment boundary
and abort itself.

The other two go false, so the flags still say what is on offer. **Whether a
second request of the same kind may start is settled inside
`motion_controller`**, which claims the arm under a lock: mutual exclusion needs
an instant, and a topic is always at least one message behind. To grey out a
control, read `motion_active`.

**`authorised_source` is derived from the mode, not from who is holding the
arm.** It is a lookup in `SOURCE_FOR_MODE`: JOG, MOVE and TEACH publish
`SOURCE_GUI`, AUTO publishes `SOURCE_ROUTINE`, and every other mode (IDLE,
ESTOP, ALARM, ARRIVED, UNREACHABLE, TOOL_CHANGE, DISABLED, NO_PORT,
DISCONNECTED) falls through to `SOURCE_NONE`. `SOURCE_JOY` is emitted by nobody.
The arbitration between the pendant and the screen lives in
`input_router._claim`, the only node that can see which one is being touched.
Treat the field as reserved: nothing else in the workspace reads it.

## The end of a goal is a state, and it takes itself down

A goal that finishes and a goal that was never reachable both leave the arm
standing still, and for one frame each would look exactly like IDLE. So the end
of a goal is **held** for a moment and reported: `ARRIVED` when `ExecutionState`
comes back with `ENDED_OK` or `ENDED_NONE`, `UNREACHABLE` when it comes back
with `ENDED_UNREACHABLE`. Cancelled and failed goals get no sign: the log has
already explained them.

**Nothing is authorised while the hold lasts.** That is what makes the sign
true: three clicks on a destination out of reach do not stack three goals before
anybody has seen that the first one did not work. `UNREACHABLE` is a warning,
not an alarm: `alarm_cause` stays `ALARM_NONE`, `base_mode` is untouched, and the
permissions come straight back when the hold expires.

Only a **goal** raises it, not a jog and not a routine. The test in
`_on_execution` is on the activity that just ended being `ACTIVITY_GOAL`, and a
jog is the reason it has to be: a jog is an activity that starts and ends on
every increment, so a sign on each one would flash at the rate of the stick and
block the step behind it.

**The hold ends with nobody calling anything**, which is why the change of mode
is detected in `_publish_state()` against `_last_mode` and not in the callbacks.
`_holding()` simply goes false on some tick and no callback runs to notice. If it
were detected in `_on_execution`, the published state would go back to IDLE with
the permissions open while `status_message` still said UNREACHABLE and the log
never recorded the return; the GUI prints that text on its detail line.

Whoever changes the mode on purpose calls `_transition_explained()` first, which
takes credit for the transition it is about to cause. Without it the same change
appears twice in `/ui/event_log`: the line the caller wrote, and the generic
`IDLE -> ESTOP` behind it.

The two holds are `arrival_hold` and `unreachable_hold`, both 1.5 s by default.
They are separate parameters on purpose: one covers an arm that has just stopped
and the other a goal that never moved it, so one can last longer without the
other changing.

The hold uses `time.monotonic()` (`_now()`) and not the ROS clock, because it
measures how long a sign has been on a screen, not how much simulated time has
passed. Under `use_sim_time` those are two different quantities, and a paused
simulator would freeze the sign.

## No port, and disconnected: the two modes of the link

The program works through one **port** at a time (the simulator, USB or WiFi),
and `link_manager` is the node that opens, closes and retries it. This node does
not decide any of that. It reads `/link_state` (latched) and derives two modes
from it:

| Mode | When | What it means | Way out |
|------|------|---------------|---------|
| `MODE_NO_PORT` (9) | no `/link_state` received yet, or `port` is `PORT_NONE` | nobody has chosen a port. Nothing is missing and nothing failed | choose one: `connect` through the door |
| `MODE_DISCONNECTED` (10) | a port is set and `phase` is not `PHASE_CONNECTED` | it was asked for and the arm does not answer through it: still coming (`CONNECTING`), lost (`LINK_LOST`) or given up (`FAILED`) | wait for the reconnection, fix the cable, or close the port and try another |

**Why two and not one.** For the same reason ESTOP and ALARM are two with the
same permissions: what tells them apart is who caused it and what the way out
is. One mode with two texts would paint "you have not chosen" and "what you
chose does not answer" in the same colour, and the colour of the banner is the
first thing anybody reads. `DISCONNECTING` counts as no port: `link_manager`
publishes it with `port` already `PORT_NONE`, because the decision to leave the
port is taken when Close is pressed.

**They sit above everything.** Without a link nothing is known about the arm, and
reporting ESTOP or ALARM would claim something that cannot be seen. The latch and
the alarm are **kept underneath** and show again the moment the link comes back:
a stop pressed in NO_PORT reconnects as ESTOP. Meanwhile `status_message` says
so, and the alarm box of the GUI reads `alarm_cause` apart from the mode. A Close
the operator asked for is the one exception, and only for the alarms whose
source was the port (next section).

**Permissions are all false**, and `_permissions()` says so itself rather than
leaving it to `/link_ok`: with no watchdog running, or with
`require_link_for_motion` off, `link_ok` reads true, and a jog asked for in
NO_PORT would otherwise go through as authorised.

**What is refused.** `~/set_mode` TEACH answers `no port open` (IDLE is still
accepted). `~/rearm` answers `no link to the arm: cannot rearm`, even with
nothing latched: rearming asserts the arm is fit to move, and it cannot be seen.
`~/enable` answers `no arm connected: open a port first`. `~/estop` is **never**
refused: stopping needs no link.

**`status_message` follows the phase**, rebuilt from `/link_state` on every
publication, because the phase moves on without calling anything here:

| Phase | `status_message` |
|-------|------------------|
| none received, `PHASE_NO_PORT` | `no port: choose one and press Open` |
| `DISCONNECTING` | the `detail` as it comes, or `closing the port` when it is empty |
| `CONNECTING` | `connecting over X: <detail>`, or `connecting over X` without detail |
| `LINK_LOST` | `link lost over X; retrying` |
| `FAILED` | `no answer over X: <detail>`, the reason `link_manager` gave; with `detail` empty, or equal to the generic text, `no answer over X; close the port and try another` |

with `X` the port (`SIM`, `USB`, `WIFI`) and, when the estop is latched
underneath, the suffix `; stop latched, rearm on reconnecting`.

### What survives closing the port

**An alarm lives as long as its source; the stop lives as long as the operator
decides.** Closing the port is not a verdict on the arm, so when `/link_state`
arrives at `PHASE_NO_PORT` **from `DISCONNECTING` or `FAILED`** (a Close the
operator asked for) the node sorts the standing alarm by where it came from:

| Standing | On a requested Close | Why |
|----------|----------------------|-----|
| `estop_sw`, `estop_latched`, `estop_hw` | **kept** | A stop is a decision, not a report; it is lowered by `~/rearm`, with the arm in sight. The physical button is read again from the arm on reconnecting. |
| The arm's causes: `ALARM_ENCODER_MISMATCH`, `ALARM_ENCODER_LOST`, `ALARM_ENCODER_BUS`, `ALARM_JOINT_LIMIT`, `ALARM_HOMING_FAILED`, `ALARM_TILT`, `ALARM_DRIVER_FAULT`, at any severity, `DEENERGISE` included | dropped | Their source is disconnected. If the fault is still there, the arm reports it again on the next port and the watchdog mirrors it. In the simulator it does not come back: the virtual arm is restarted whole. |
| The port stack's: an `ALARM_OTHER` whose detail is made only of parts that start with `link_manager: ` | dropped | It goes with the stack. |
| The system's: `ALARM_ROUTINE_INVALID`, and any other `ALARM_OTHER` (a node not running, a node that stopped responding, no `/system_state`, an unnamed arm fault, which cannot be told apart by its number) | **kept** | Its cause does not depend on the port. Also kept when a milder alarm has since overwritten cause and detail on top of a latched one (below). |

Any cause these tables do not know is kept: staying is the prudent side.
`ALARM_ROUTINE_FAILED` is in that case.

**The system mark.** One alarm slot holds whatever came last, and a milder alarm
overwrites cause and detail even when it does not lower the severity: a "not
running" covered by an arm notice would read as a `TILT`, and the Close would
take it. So `~/raise_alarm` remembers, until the next `~/clear_alarm`, whether a
latching (not `NOTICE`) system alarm has been raised. While it is set, a Close
drops nothing and a notice going away does not withdraw it. A system `NOTICE`
(an optional node that went quiet) is not latched: it is kept on a Close, and
withdrawn like any notice.

A `LINK_LOST` is not a Close: the port is still set, nothing is dropped, and
everything shows again when the link comes back. An arm alarm kept across a
Close would reconnect as `DISCONNECTED -> ALARM` with `/active_alarms` empty,
which is why a requested Close takes the arm's alarms with it. The watchdog does
its half by forgetting the arm's last fault and its joints when the phase leaves
CONNECTED, so `/active_alarms` does not carry them either.

**Losing the arm drops the base to IDLE.** When `/link_state` goes from
CONNECTED to anything else, `base_mode` becomes IDLE and the drives are
disarmed (next section).

**A new session empties the tf buffer, and nothing else that is a decision.** One
connection is one session. `link_manager` changes `session` in `/link_state`
every time it reaches CONNECTED; when this node sees it change (compared on
change, not on increase, because a restarted `link_manager` counts from 0 again)
it calls `clear()` on the tf buffer that `~/set_zero` looks the tip up in, and
disarms the drives. That buffer is the only state here derived from time, and it
outlives the port: without emptying it, a lookup right after reconnecting would
answer with the last transform of the previous session, and the zero would be
marked where the arm is not. The static transforms survive the `clear()` (tf2
keeps them in a cache that `clear()` does not empty), which matters because
`/tf_static` is latched and not republished on a timer. The stop latch, the base
mode and the work zeros are decisions and are never emptied: they live here, in
a node that is not restarted with the port, precisely so that they survive it.

## A change of tool is a state too

`move_group` plans for the TCP of the tool fitted when it started, so after a
change of tool it plans, for a few seconds, for a tool that is no longer on the
arm. `MODE_TOOL_CHANGE` (11) covers that gap:

| Mode | When | What it means | Way out |
|------|------|---------------|---------|
| `MODE_TOOL_CHANGE` | `/tool_state` carries another TCP (or another name) than the one the planner last answered with (`ExecutionState.model_tcp`), or `model` is `MODEL_STALE` | the planner does not have the fitted tool yet; `link_manager` is relaunching `move_group` with it | wait: it leaves on its own when a `MODEL_OK` arrives whose `model_tcp` is the fitted tool's TCP |

It is entered **at once**, from `/tool_state`, rather than on `motion_controller`'s
next look at the planner, because a goal sent in that second would already be
planned for the old tool. The TCPs are compared with a tolerance
(`TCP_POS_TOL` 0.5 mm, `TCP_ANGLE_TOL` 0.002 rad). While it lasts every `allow_*`
is false and only the estop is accepted; ESTOP and ALARM outrank it, and without a
port it is not reported at all (a change in progress is dropped when the port
goes). It is not left while `link_manager` still reports `reloading` on
`/link_state`: in the simulator the arm is spawned again and its controllers come
back after the planner does.

One that lasts `tool_change_timeout` raises `ALARM_OTHER` at `SEVERITY_BLOCK`,
because a planner that does not come back with the new tool will not do it by
waiting longer.

## The drives are a state: DISABLED, and the first HOME

| Mode / flag | When | What is authorised | Way out |
|------|------|---------------|---------|
| `MODE_DISABLED`, `drives_enabled` false | every new session, a stop (released, it stays DISABLED: `rearm_due` if it was armed), a `SEVERITY_DEENERGISE` alarm, a lost or closed port, `~/disable` | no motion (what needs none stays allowed: a zero, `~/set_driver`) | `~/enable`: the arming, also called the rearm |
| enabled, `homed` false | from `~/enable` until `~/homed` | a goal only: the first HOME, which `input_router` sends unplanned | the HOME ends: `input_router` calls `~/homed` |
| enabled, `homed` true | after the first HOME | everything the other rules allow | `~/disable`, or any of the causes above |
| `MODE_DISABLED`, `drivers_by_hand` true | `~/set_driver`: drivers changed by hand, armed or disarmed; also a lost or closed port on a real arm that had J2, J3 or J5 on | no motion | `~/enable`, which turns every driver on again with `homed` false; or `~/disable`, or any of the causes above |

DISABLED is outranked by ALARM, ESTOP and TOOL_CHANGE, and a tool may be changed
in it. TEACH cannot be entered with the drives off or before the first HOME. This
node only keeps the state: the order to the arm is `system_watchdog`'s, from
`SystemState.drives`, the way the stop is. The whole protocol, and why the first
HOME goes without the soft limits, is in
[`architecture.md`](../barc/architecture.md), "Enabling the arm:
the power-on protocol". Tests: `test/test_drives.py`,
`test/test_drivers_by_hand.py`.

**`SystemState.drives`** is the mask of the drivers ordered on, one bit per joint
(bit j is `joint_(j+1)`): 63 when armed, 0 when disarmed (DISABLED, a stop
included), and the by-hand mask after `~/set_driver`. `drives_enabled` stays the
bool "the arm is armed". What the firmware made of the order is not here: it is
in `/arm_readiness` (`ArmReadiness.drives`), for example J2, J3 and J5 still
holding after a stop.

**Releasing a stop leaves the arm DISABLED.** `~/rearm` lowers the latch and
energises nothing; the real arm keeps J2, J3 and J5 holding it. If it was armed
when the stop came, **`rearm_due`** is set, and the interface calls its next
arming *Rearm*. That arming is `~/enable`, exactly the first one: the readiness
check below, every driver on, the first HOME; it clears `rearm_due`. The status
reads `stop released, DISABLED: rearm to work`, or `stop released, DISABLED` for
an arm that was disarmed.

**A lost link on a real arm keeps what holds it.** When the link to a real arm
(USB or WiFi) is lost, or a new session begins, the arming is lost (DISABLED, the
next HOME is the first), but the drivers among J2, J3 and J5 that were on stay on,
and `drivers_by_hand` is set with that mask. The firmware's silent stop cuts
nothing and ends when it hears the host again, so ordering the drives off then
would drop the arm for a link that comes back within a second. On the simulator
the drives simply go off.

**The real arm is armed only when it is ready.** On USB and WiFi, `~/enable` is
refused while `/arm_readiness` (`arm_control`'s, latched) is not `ready`, with its
reason: `the arm cannot be armed: <reason>`. The reason is the firmware's own
(a firmware that has not said who it is, one of another contract version, no
status, or a failing check of its arming checklist). Before `arm_control` has
said anything at all the reason is `arm_control has not said whether the arm is
ready`. With the simulator nobody publishes it and nothing waits for it. The
firmware refuses the order on its own for the same reasons; the check here is so
that the refusal comes with words.

**A silent stop is a stop.** `/arm_readiness` also carries the firmware's stop
bits. When one of `STOP_HOST_SILENT` (the firmware lost the host for 3 s),
`STOP_CAN_SILENT` (it lost the CAN bus to the encoders' node for 3 s) or
`STOP_FOLLOWING` (a joint does not follow its order) newly appears on a real arm,
the stop is latched here with the matching reason, and it is released like any
stop; the rearm's check is what makes sure every subsystem is back.

**Drivers by hand** (`~/set_driver`, the door's `set_driver jN:on|off` or
`all:on|off`, the Status tab's Advanced section after a warning) turn one driver,
or all of them (`joint` 0), on or off, **armed or disarmed**. Refused, each with
its reason, unless: the joint is 0 to 6 (`no joint N: 1 to 6`); the port is USB or
WiFi and connected (`only on the real arm, over USB or WiFi`); no stop is latched
(`the stop is latched: release it first`); nothing moves (`the arm is moving:
stop it first`). It starts from the drivers as they are (every one when armed,
the mask set by hand, or what the firmware reports in `ArmReadiness.drives`) and
leaves the arm **DISABLED** with the new mask: `drivers_by_hand` is true,
`drives` carries it, the status reads for example `J5 de-energised by hand,
DISABLED: arm to work`, and **every motion is refused** until the next
`~/enable`, which turns every driver on again and wants the first HOME again. A
disarm, a stop, a power cut or a lost port clear it with the rest of the drives'
state. With all drivers off, J2, J3 and J5 go too, so the arm may drop under its
own weight (the GUI warns before asking).

**Energised is not armed.** Armed is this node's state: `~/enable` done (the
check, every driver on, HOME first) and nothing since that disarmed it. Drivers
by hand, all six on included, leave the arm DISABLED: it holds its pose and
accepts no motion; `drives_enabled` stays false and `drives` is 63. Only BARC
makes the distinction (the board obeys and reports, master and slave): a
control-mode change is allowed then and refused while armed (`arm_control`,
told by `SetDrives.armed`). A zero is allowed with the arm at rest, armed or
not.

## Interfaces

### Publishes

| Topic | Type | Notes |
|-------|------|-------|
| `/system_state` | `barc_interfaces/SystemState` | **Latched** and republished at `publish_rate`. |
| `/arm_position` | `barc_interfaces/ArmPosition` | At `position_rate`. BPos, MPos, WPos0 and WPos (section "Three systems"). |
| `/tf_static` | `tf2_msgs/TFMessage` | The machine zero and the work spaces as frames. Latched (`TRANSIENT_LOCAL`, depth 1). |
| `/ui/event_log` | `barc_interfaces/EventLog` | State changes, estops, alarms, in English; `barc_translator` gives the Spanish. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | Through `barc_utils.heartbeat`. |

`/system_state` is latched so a node or GUI starting later gets the current state
at once instead of sitting blind until the next tick. It is *also* republished on
a timer: a latched topic alone would keep serving a stale state for ever if this
node died, and a watchdog needs to notice that.

### Subscribes

| Topic | Type | QoS | Meaning if absent |
|-------|------|-----|-------------------|
| `/execution_state` | `barc_interfaces/ExecutionState` | default (depth 10) | Assumed idle: the system reports its base state. Its `model` and `model_tcp` say whether the planner has the fitted tool. |
| `/tool_state` | `barc_interfaces/ToolState` | **latched** | Nothing entered from here; a `MODEL_STALE` still enters TOOL_CHANGE. Its TCP is what the planner's is compared with. |
| `/link_ok` | `std_msgs/Bool` | default (**volatile**) | See `require_link_for_motion`. |
| `/estop_button` | `std_msgs/Bool` | **latched** | Is the **physical** button engaged. Mirrored, never written. |
| `/link_state` | `barc_interfaces/LinkState` | **latched** | NO_PORT: nobody chose a port. Published by `link_manager` on change only, so it is latched for the same reason as `/estop_button`. |
| `/active_alarms` | `barc_interfaces/ActiveAlarms` | **latched** | A standing `NOTICE` stays until the list says otherwise. Read only to withdraw a `NOTICE` whose cause the list does not carry; it never raises anything. |
| `/arm_readiness` | `barc_interfaces/ArmReadiness` | **latched** | On USB and WiFi, `~/enable` is refused (`arm_control has not said whether the arm is ready`). With the simulator it is not read. |
| `/tf`, `/tf_static` | tf2 | tf2's own | Through the tf buffer; `~/set_zero` and `/arm_position` report that the tip cannot be read. |

### The subscriptions have opposite QoS, and both are right

The asymmetry does not show in either line on its own, and "fixing" it either way
breaks something. `test/test_estop_qos.py` pins it by inspecting the subscription
this node builds; no other node has to be running to check it.

| | who publishes it | how often | so the reader must be |
|---|---|---|---|
| `/estop_button` | `system_watchdog` with SIM or no port; the arm's firmware over USB and WiFi; latched | **on change only** | `TRANSIENT_LOCAL` |
| `/link_ok` | `system_watchdog`, volatile | every check tick | `VOLATILE` |
| `/link_state` | `link_manager`, latched | **on change only** | `TRANSIENT_LOCAL` |

`/estop_button` speaks only when the button moves, so the only news that the
mushroom is down is a **retained sample**, and a `VOLATILE` reader never receives
it. Restarting this layer with the button pressed would bring `mode_manager` back
believing `estop_hw` is false, reporting IDLE with `allow_jog`, `allow_goal` and
`allow_routine` true: motion authorised with the emergency stop engaged.

`/link_ok` is the opposite case. The watchdog republishes it on **every** cycle
and its publisher is `VOLATILE`, so asking for `TRANSIENT_LOCAL` here would make
the two profiles incompatible: the link would never connect, and the node would
end up with no news of the arm at all.

Note what this does and does not restore. A **physical** stop survives a restart
of this node, because the retained sample re-latches it. A purely virtual one
does not: `estop_sw` is state held here, and a `mode_manager` that comes back
with it false leads `system_watchdog` to command the release.

**`/link_ok` expires.** Without that, a `system_watchdog` that died while the link
was green would leave this node authorising motion for ever on the strength of
one old message, and the node that would have noticed the watchdog was gone is
the watchdog. Silence has to mean no. After `link_timeout` without a report the
link is considered down (`no news from the link`) and motion authorisation is
withdrawn. That is also what makes the watchdog safe to lose: the system stops
authorising work instead of collapsing, and the arm has already stopped by
itself, because the firmware halts when *it* stops hearing ROS. Each side fails
safe without depending on the other.

With `require_link_for_motion` on, a link that has never been reported refuses
with `no link report yet: system_watchdog is not publishing /link_ok. Start it,
or set require_link_for_motion:=false`, which is a missing node and not a
hardware fault, and the message says so. A link reported down refuses with
`link to the arm is down`. If a report of not ok arrives while the link was ok
and the arm is doing something, the stop is latched (`link to the arm lost`);
an idle arm only has its state republished. A report that expires latches
nothing: it only withdraws the authorisation.

### Services

| Service | Type | Purpose |
|---------|------|---------|
| `~/set_mode` | `barc_interfaces/SetMode` | Request IDLE or TEACH. `force` skips only the "motion in progress" check, for commissioning, not for a GUI. |
| `~/set_reference_frame` | `barc_interfaces/SetReferenceFrame` | Frame for jog and cartesian goals. Refused for a name not in `available_frames`, and while the arm moves. |
| `~/estop` | `std_srvs/Trigger` | Engage the stop. Never refused. |
| `~/rearm` | `std_srvs/Trigger` | Release the stop: clear the latch. The arm stays DISABLED: nothing is energised here. Sets `rearm_due` if it was armed when the stop came; arming it again is `~/enable`. |
| `~/enable` | `std_srvs/Trigger` | Drives on: DISABLED to IDLE, `homed` false. Refused with no arm, the stop, a blocking alarm or a tool change, and on USB and WiFi while `/arm_readiness` is not ready. Already on is a success. The rearm too (after a stop, or after a driver changed by hand): every driver on, `homed` false, `rearm_due` and `drivers_by_hand` cleared. |
| `~/set_driver` | `barc_interfaces/SetDriver` | One driver on or off by hand (`joint` 1..6, `on`), or every driver (`joint` 0). |
| `~/disable` | `std_srvs/Trigger` | Drives off: to DISABLED. Refused while the arm moves (`the arm is moving: stop it first`). |
| `~/homed` | `std_srvs/Trigger` | The first HOME since enabling is done: the soft limits hold. Refused with the drives off. |
| `~/raise_alarm` | `barc_interfaces/RaiseAlarm` | Report a detected fault. |
| `~/clear_alarm` | `std_srvs/Trigger` | Leave the alarm state; `base_mode` drops to IDLE. |
| `~/set_work_space` | `barc_interfaces/SetWorkSpace` | Choose which work space is in force. Choosing is not marking. |
| `~/set_zero` | `barc_interfaces/SetZero` | Mark a space's zero **where the TCP is now**, whole or per axis, with `base_link`'s axes or the TCP's; or from a pose in `base_link` (`from_pose`). |
| `~/clear_zero` | `std_srvs/Trigger` | Unmark the active space's zero. |

## Parameters

Declared in `__init__` of `mode_manager_node.py`. The launch file passes
`require_link_for_motion` (from its `require_link` argument, default `false`),
`default_frame` and `available_frames`; everything else keeps its default.

| Name | Default | Unit | What it is for |
|------|---------|------|----------------|
| `publish_rate` | 5.0 | Hz | How often `/system_state` is republished when nothing changes. The steady tick lets the watchdog see this node alive and makes a hold that runs out reach the screen. |
| `require_link_for_motion` | true | bool | Refuse motion until `/link_ok` is true. The launch file overrides it to false (argument `require_link`) so the node works alone; `launch_barc.sh` runs the node without overriding it, so in the real system it is true. |
| `link_timeout` | 3.0 | s | How long a `/link_ok` report stays believable. Longer than the watchdog's publishing period by enough to survive a hiccup, short enough that a dead watchdog stops authorising motion promptly. |
| `default_frame` | `base_link` | frame | The frame jog and cartesian goals start in, and what "absolute" is measured from (`_base_frame()` reads it rather than hard-coding a name). |
| `available_frames` | `[base_link, tcp]` | frames | What `~/set_reference_frame` accepts; anything else is refused rather than guessed. |
| `tcp_frame` | `tcp` | frame | The tip a work zero is measured to: the fitted tool's working point, which `tool_manager` hangs off the flange. |
| `flange_frame` | `end_efector` | frame | The flange (FCP), where the tool bolts on; what MPos measures. |
| `machine_frame` | `machine_zero` | frame | TF name of the machine zero. |
| `work_frame_prefix` | `work_` | text | TF names of the spaces: `work_0` (WPos0) to `work_3`. |
| `position_rate` | 10.0 | Hz | How often `/arm_position` goes out. Ten a second is smooth to the eye and costs two TF lookups each. |
| `arrival_hold` | 1.5 | s | How long ARRIVED holds before IDLE. Under a second it cannot be read; much longer and it gets in the way of an operator who already saw the arm arrive. |
| `unreachable_hold` | 1.5 | s | How long UNREACHABLE holds. Separate from `arrival_hold` (above). |
| `tool_change_timeout` | 60.0 | s | A TOOL_CHANGE that lasts longer raises `ALARM_OTHER` at `SEVERITY_BLOCK`: `move_group` comes back in under ten seconds, so a minute is a relaunch that is not going to happen by itself. |
| `machine_origin` | `[0.3441, 0.0, 0.426156]` | m | Where the flange (`end_efector`) is, in `base_link`, with all six joints at zero. See "Work spaces". **Measure it again if the URDF changes.** |

## Work spaces

Like a mill, the node keeps several spaces to work in. A part is clamped where it
fits, not where the machine keeps its zero, so the operator marks a zero on the
part and works in numbers they can measure off the drawing. With only one,
changing part or face would mean marking again, and whoever has to mark again
ends up not marking.

`active_work_space` and `~/set_work_space` take these values:

| Value | Space | What it is | Can it be marked |
|-------|-------|------------|------------------|
| 0 (`WORK_SPACE_ABSOLUTE`) | WPos0, the TCP origin | The fitted tool's TCP with every joint at zero, with `base_link`'s axes; TF `work_0`. It follows the tool: fitting another moves it by the change of TCP. With no tool it is the machine zero. | no |
| 1 to 3 (`WORK_SPACES` is 3) | WPos1 to WPos3 | Marked with `~/set_zero`; TF `work_1` to `work_3`. Until marked (and again once cleared) they follow WPos0. | yes, and re-marking redefines it |
| 4 (`WORK_SPACE_MACHINE`) | MPos | The flange from the machine zero. Goals written in it place the flange, not the TCP. | no |
| 5 (`WORK_SPACE_BASE`) | BPos | The TCP from `base_link`. | no |

`WORK_SPACES` (3) and the `bool[3] work_space_set` at the end of `SystemState.msg`
are the same number written twice: a `.msg` array size cannot take a constant.
They move together or not at all. `work_space_set` says which spaces have a zero
of their own, so a screen can show it without selecting each one to find out.

The **machine zero** (`machine_origin`, TF `machine_zero`) is where the flange is
with every joint at zero: the origin of MPos. It is the flange and not the TCP, so
it is the same place with any tool fitted or none, and MPos reads 0 0 0 with the
joints at zero whatever is on the arm. It is **not the HOME posture**: HOME bends
the wrist a few degrees to stay out of the wrist singularity, so at HOME MPos
reads a few millimetres. It is not the origin of `base_link` either: `base_link`
sits on the waist axis, inside the machine, and is not a place the arm can go.
It is a parameter and not something computed at runtime, and it is an output of
the forward kinematics with the six joints at zero, so **changing the URDF
invalidates it**. It can be read with `ros2 run tf2_ros tf2_echo base_link
end_efector`. Fitting a tool does not invalidate it: the TCP reads the tool's
offset from it, the way a mill's machine zero does not move when the cutter does.

### Marking a zero

**Choosing a space is not marking it**, and they are two services for that
reason: choosing is cheap and happens often, while marking moves the origin of
everything read afterwards. One call that did both would set the zero every time
somebody switched space to *look*. Selecting a space with no zero yet is fine,
that is how you get to marking it. `~/set_work_space` refuses a value above 5.

`~/set_zero` reads the tip **from TF**: that puts the zero on the same transform
chain the planner uses. `space` 0 means the active space; 1 to 3 names one.

- **Where the TCP is** (the usual way). Whole or per axis; with `orientation` the
  zero takes the TCP's orientation, so WPos, goals and the jog then follow the
  part's axes; without it the axes are `base_link`'s. Per-axis zeroing is
  measured along the axes chosen in the same call.
- **From numbers** (`from_pose`): a pose in the base frame (BPos), for a zero that
  comes from a drawing and where the arm does not have to be taken first (the
  terminal's `set_zero at:` and a routine's `work_zeros:`).
- **In a fixed space.** With `space` 0 and no `from_pose` while WPos0, MPos or BPos
  is active, the zero goes to WPos1, which becomes the active space; the log says
  so and whether it replaced a zero. Naming a fixed space, or using `from_pose`
  while one is active, is refused with `only WPos1 to WPos3 take a zero; the TCP
  origin, MPos and BPos are fixed`. A space above 5 is refused with `there is no
  space N`.

**Per axis, because that is how a part is clamped.** Touch a face, zero that one
coordinate; another face, another axis. All three at once is the normal case and
what the big button does: with `x`, `y` and `z` all false the service reads it as
all three, so a call that asks for nothing cannot silently do nothing. Marking
one axis on a space with no zero starts from WPos0's origin, so zeroing only Z
moves Z onto the TCP and leaves X and Y where WPos0 has them.

**The zero stays on the part when the tool changes**: it is a place in
`base_link`, and the new tool's TCP goes to the same place. What it was marked
with (the flange's MPos and the tool's TCP) is written in a log line, for
checking it or working it out again if the tool is recalibrated.

`~/clear_zero` unmarks the active space's zero (only WPos1 to WPos3 can be
cleared) and its frame goes back to following WPos0.

**It is published because it must be shared.** A zero that only one interface
knew about would have the pendant and the screen measuring from different
places. `work_origin` carries the origin of the space **already selected**, so
nothing downstream has to index anything; `work_orientation` its axes,
`work_frame` its TF name, and `work_origin_set` is true for every space, since
the unmarked ones follow WPos0. With the absolute space active `work_origin` is
the TCP origin; `machine_origin` is published separately.

### Each space is a TF frame

`machine_zero` and `work_0` to `work_3` are published on `/tf_static` from the
base frame, all in one message because the latch keeps only the last one. Goals,
the jog in the work space and routine points written with `work_frame: work_N`
are resolved by `motion_controller` through TF; `input_router` sends a goal
written in the active space with that frame in its header, so there is no second
path where an offset could be forgotten.

The node publishes `/tf_static` with a publisher of its own: rclpy's
`StaticTransformBroadcaster` (Jazzy) appends a child frame the first time and
ignores it afterwards, so a re-marked zero would stay where it was first marked.

The zero of a relative space is **translation plus the axes it was marked with**,
and the arithmetic of every motion is done by TF, not by sums repeated in each
node.

## Three systems, computed here (`/arm_position`)

| | point measured | from | reads 0, 0, 0 |
|---|---|---|---|
| **BPos** | the TCP | `base_link` | no zero of its own |
| **MPos** | the flange (FCP, `end_efector`) | the machine zero | with every joint at zero, with any tool |
| **WPos0** | the TCP | the TCP origin | with every joint at zero, with any tool |
| **WPos** | the TCP (the flange in MPos) | the active space's zero, along its axes | at the active space's zero |

The TCP is the fitted tool's working point; with no tool it is the flange. They
are computed **here**, once, and published at `position_rate`, so the GUI, a
pendant or the terminal show the same numbers without sums of their own. With the
tip not readable from TF the message has `valid` false. `wpos` is what is read in
the active space and is exactly what can be typed back as a goal.

## The estop follows ISO 13850

Two sources, one latch, and the standard decides how they compose.

```
estop_latched   the stop itself. The button's release clears a stop the button
                holds; ~/rearm clears a virtual one.
estop_hw        the physical button, mirrored from the arm. ROS never writes it.
estop_sw        asked for by a peripheral: a screen, a pad, anything.
```

**Estop is the one transition that is never refused**, from any state, with no
conditions. It cuts the drives (DISABLED; which ones is the firmware's policy),
drops `base_mode` to IDLE, and a session does not survive it, for the same reason
rearming does not resume one. A stop pressed while the button is down adds
nothing: the button's stop is the button's, and a virtual one must not outlive its
release.

**The latch is separate from its sources, and releasing the actuator does not
restart the machine** (ISO 13850, 4.1.4). Each stop is released by its own means:
the button by releasing it, the virtual stop by `~/rearm` (the interface's
*Release stop* control). The virtual stop follows the button: pressed while a
virtual stop holds, the button takes command (`estop_sw` falls), and a virtual
stop asked for while the button is down is ignored. Released, the arm stays
DISABLED (J2, J3 and J5 holding it on the real arm): nothing restarts, and
arming it again (the rearm: the check, every driver on, the first HOME) is the
operator's deliberate act, which is what ISO 13850 asks of the reset. The
release drops `base_mode` to IDLE and never goes back into what was running.

**`~/rearm` lowers a virtual stop's latch**, and there is exactly one latch, not
one per source. It answers, in this order:

1. A blocking alarm: `alarm active (<cause>); use clear_alarm`. A `NOTICE` does
   not count, because a severity that restricts nothing must not restrict this
   either. The one exception is `ALARM_ENCODER_MISMATCH`: that alarm comes from
   the stop itself (the firmware's silent stop for a joint that did not follow,
   `STOP_FOLLOWING`), the firmware forgets the joint when the stop is released,
   and so the release clears it (with a log line). Refusing the release until the
   alarm is cleared would be a loop: the firmware raises it again every few
   seconds while the stop stays latched.
2. No port, or the link down: `no link to the arm: cannot rearm`.
3. Nothing latched: success, `nothing to rearm`.
4. The button still down: it clears `estop_sw` on the way out, so the software half
   is not left standing when it is not what holds the arm, and refuses with `the
   physical stop is still engaged: release the emergency button on the arm`. A
   screen that could clear a physical latch would report a ready machine with the
   mushroom pressed, which is the one failure this arrangement exists to prevent.
5. A link that forbids motion: `cannot rearm: <reason>`. With
   `require_link_for_motion` on and no `system_watchdog` publishing, the reason
   is `no link report yet...`.
6. Otherwise the stop is released: `stop released; DISABLED`.

**The task at the arm is identical either way**, de-energise and stop, and only
the propagation differs:

```
physical  button --> firmware                   (no ROS)
                     firmware --> /estop_button --> mode_manager: latches
                     (with SIM or no port the watchdog simulates it)

virtual   intent --> mode_manager: latches
                     --> watchdog --> firmware
                     firmware --> watchdog --> mode_manager: confirms
```

So **the fast path never passes through ROS, and the ROS path never has to be
fast**: the button is resolved in hardware, and a virtual stop is pressed by a
human whose reaction time dwarfs a topic hop. By the time `/estop_button` arrives
here the arm has already stopped; this node is doing bookkeeping. That
bookkeeping still has to survive this node restarting, which is why
`/estop_button` is subscribed with a latched profile. The latch itself is not
persisted anywhere; a physical stop is rebuilt from the retained sample when the
subscription connects.

**Peripherals are deliberately not distinguished.** Nothing downstream cares which
screen or which thumb a stop came from. The only distinction that matters is
whether clearing it needs somebody to walk to the machine.

**A stop button must work whether or not its peripheral is armed**, and it must
be two services rather than one toggle: a toggle service would release the stop on
a repeated or retried call, which is normal on a network. The *button* toggles,
in `input_router` and the GUI; the service does not.

### For whoever writes `system_watchdog`

A virtual estop is commanded by **watching `estop_sw`** on `/system_state`, not by
a service call, so the hardware and the reported state cannot disagree. What the
arm reports is the truth about the drivers: do not assume the order arrived; if
the confirmation does not come back, that is an alarm. Which joints de-energise is
firmware policy, and the wire carries *stop*, not a list of joints: J2, J3 and J5
hold the arm against gravity, and a stale config that dropped them would turn a
safety stop into a fall.

**Permissions ship already combined with link health.** A node reads `allow_jog`
and obeys; it never has to cross "authorised" with "is the arm reachable". The
policy lives in one place.

## Alarms say what they do

An alarm carries a **severity** as well as a cause, and it is the severity that
decides what happens. The categories are IEC 60204-1's.

| Severity | Value | Effect |
|----------|-------|--------|
| `SEVERITY_NOTICE` | 1 | Shown and logged; nothing blocked, and the mode is **not** ALARM. |
| `SEVERITY_BLOCK` | 2 | Start nothing new; what is running may finish. |
| `SEVERITY_HALT` | 0 | Controlled stop now, power kept (category 2). |
| `SEVERITY_DEENERGISE` | 3 | Power removed, rearm required (category 0). The drives go off here and the next HOME is the first again. |

**`SEVERITY_HALT` is numbered zero**, which looks like a mistake and is not: a
`uint8` defaults to 0, and a caller who forgets the field must end up stopping the
arm rather than silencing a fault. A severity that is not one of the four is
treated as HALT. Compare through `SEVERITY_RANK` (NOTICE 0, BLOCK 1, HALT 2,
DEENERGISE 3), never with `<` and `>`.

**The one that is missing matters most.** De-energising a gravity-loaded joint to
protect somebody can create the hazard it meant to prevent: the arm falls. A lost
encoder is serious for the machine and dangerous to nobody, so it stops the arm
and leaves it holding. Only the base going past its tipping point cuts power,
and only because holding position there is a fiction: the assembly is going over
on gravity and the motors are being back-driven.

The causes, with the label used in the log and the remedy filled in when the
detector does not give one (`ALARM_ACTIONS`):

| Cause | Value | Label | Default action |
|-------|-------|-------|----------------|
| `ALARM_NONE` | 0 | none | |
| `ALARM_TILT` | 1 | base tilt | right the base and check its footing, then clear the alarm |
| `ALARM_JOINT_LIMIT` | 2 | joint outside its travel | move the joint back inside its travel and clear the alarm |
| `ALARM_ENCODER_MISMATCH` | 3 | encoder mismatch | check the motor coupling and redo the homing |
| `ALARM_HOMING_FAILED` | 4 | homing failed | check the reference sensor and repeat the homing |
| `ALARM_ROUTINE_INVALID` | 5 | routine holds unreachable points | fix the points outside the limits or teach the routine again |
| `ALARM_OTHER` | 6 | fault | check the detail and clear the alarm |
| `ALARM_ENCODER_LOST` | 7 | encoder not reading | check that joint's encoder connector |
| `ALARM_ENCODER_BUS` | 8 | encoder bus down | check the encoder bus and the node that reads it |
| `ALARM_DRIVER_FAULT` | 9 | driver de-energised for no reason | check that driver's power supply and enable line |
| `ALARM_ROUTINE_FAILED` | 10 | routine failed | read why in the detail, fix the routine or what it waits for, and clear the alarm |

Every alarm carries the way out: `RaiseAlarm` may set `action`, and when it does
not, the default for that cause is used. A cause that is not in the table is
raised as `ALARM_OTHER`. An alarm that reaches the operator without a remedy is a
machine that has stopped for reasons of its own.

**The worst standing alarm wins.** While more than one is up, a new alarm takes
the severity only if it is at least as severe as the standing one (a repeat of
the same cause takes its new severity), so a lost encoder arriving after a
routine-invalid notice is not softened by it. Cause, detail and action are those
of the latest.

**A `NOTICE` does not put the system in `MODE_ALARM`.** Reporting an alarm state
for something that blocks nothing would make the header lie, and teach an
operator that the alarm state means nothing in particular.

**A `NOTICE` is not latched either.** It is shown for as long as `/active_alarms`
carries its cause, and withdrawn on its own when the watchdog stops listing it,
with a line `notice withdrawn, its cause is gone (...)` in the log and
`base_mode` untouched. There is nothing to acknowledge in something that blocked
nothing, and a latched one would leave `alarm_cause` standing with severity
`NOTICE` until somebody called `~/clear_alarm`, for example after every planner
relaunch. Nothing is decided while the watchdog is silent: no list, no
withdrawal. `HALT`, `BLOCK` and `DEENERGISE` stay latched until `~/clear_alarm`:
the condition going away is not the operator having seen it. A tilt raised as
`NOTICE` is withdrawn like any other notice. What a notice cannot withdraw is a
latched system alarm it has covered: when it repeats the cause (`link_manager`'s
`ALARM_OTHER` on top of a node that stopped responding) the severity reads
`NOTICE`, and the system mark keeps the dead node's alarm standing.

**An alarm outranks an estop.** While one blocks, requests are refused and
`~/rearm` redirects to `~/clear_alarm`. An estop is something somebody asked for;
an alarm is something the system detected, and clearing it without fixing the
cause would paper over the fault.

**`~/clear_alarm` does not check that the cause is gone.** This node is not the one
watching for it and cannot know. It lets the arm out (`base_mode` drops to IDLE),
and whatever raised the alarm raises it again on its next check if the condition
still holds. An operator cannot talk their way past a real fault, and this node
never has to learn how to measure one.

**Do not** call `~/raise_alarm` from a node that merely suspects something. The
intended flow is that nodes report symptoms to `system_watchdog`, which validates,
debounces and correlates them, and only then raises the alarm here.

## Which clock this node runs on

The node runs on the **wall clock**, and it needs less of the simulator's time
than anything else in the layer: besides not taking `/clock`, it never subscribes
to `/joint_states`. Where the tip is comes off the TF chain (`~/set_zero`, with
`lookup_transform`), on purpose: that is the same chain the planner uses, so the
two cannot disagree, and its lookups ask for `Time()`, the latest available,
which needs no shared clock to answer. Subscribing to neither topic is why it sits
at the bottom of the cost table in [`architecture.md`](../barc/architecture.md),
"The two clocks".

## Tests

All tests are run with `colcon test --packages-select barc_mode_manager`. The tests
that build a `ModeManager` do so without spinning it, and in a ROS domain of their
own: `rclpy` is initialised in the test process with `domain_id` 101, so a
test run with the simulator up does not put a second `/mode_manager` in the live
graph, which would publish a second latched `/system_state` and serve the same
services.

`setup.py` carries `extras_require={"test": ["pytest"]}`, and **that line is
load-bearing**: without it colcon falls back to the `setup.py test` runner, which
never looks in `test/` and reports zero tests without failing, so a test can go
unexecuted with nothing saying so.

| File | What it pins |
|------|--------------|
| `test_estop_qos.py` | The QoS of the subscriptions as built: `/estop_button` and `/link_state` latched (`TRANSIENT_LOCAL`, reliable, depth 1), `/link_ok` volatile; and that the node is in the isolated domain. No other node has to run. |
| `test_session_alarms.py` | What a Close does to the alarm and that a `NOTICE` is not latched, by calling the callbacks by hand with the `/link_state` and `/active_alarms` messages a real session sends. A Close drops every arm alarm (`ENCODER_*`, `HOMING_FAILED`, a `TILT`, a `DRIVER_FAULT`, a `DEENERGISE`) and keeps a stop, which reconnects as ESTOP; a Close keeps the system's (`not running`, `stopped responding`, `ROUTINE_INVALID`), also when an arm notice has covered one, and `clear_alarm` lowers that mark; a `LINK_LOST` drops nothing; a `NOTICE` goes when the list stops carrying it (a tilt raised as a notice too) and a `HALT` does not, nor does a notice covering a latched system alarm. |
| `test_tool_change.py` | TOOL_CHANGE: entered at once from a `/tool_state` whose TCP is not the planner's, or from a `MODEL_STALE`; the same tool again is no change; the same TCP under another name waits for the planner; held while `move_group` is down and while an OK still carries the old TCP; left only on an OK with the fitted tool's TCP, once `reloading` is over; the stop outranks it; no port drops it; one that lasts `tool_change_timeout` is an alarm. |
| `test_drives.py` | DISABLED at every connection, `~/enable` and the first HOME, `~/disable`: a connection starts DISABLED and enabling wants the HOME first; enabling is refused with no arm, with the stop and with an alarm; a stop, a new session and a lost port disarm; `~/disable` waits for the arm to stop; TEACH wants the drives on and the first HOME; a released stop leaves the arm disarmed and names the rearm; a joint that did not follow does not block the release. |
| `test_drivers_by_hand.py` | The stop's sequence, the arming's gate on the real arm and the drivers one by one: the real arm is armed only when ready and the simulator does not wait for readiness; releasing the stop and the rearm; one or every driver on or off by hand, armed or disarmed, needing a still real arm, and energised not being armed; the button stops and its release releases, takes command of a virtual stop, and a virtual stop is ignored while the button holds; a silent stop latches like any stop (and means nothing on the simulator); a lost link keeps J2, J3 and J5 holding, only those that were on, and on the simulator turns them off. |
| `test_flake8.py` | A lint of the whole package asking only for defects (flake8 codes `F` and `E9`: undefined name, unused import or variable, broken f-string, syntax error), not for style. The suite the ROS 2 package template brings raises hundreds of style warnings on this code and would be switched off, taking the useful part with it. The selection grows by specific codes that caught something real, never by whole families. |

## Extending the node

**To add a session state** (something like TEACH, entered deliberately): add the
constant to `SystemState.msg`, a branch in `_permissions` (`mode.py`), an entry in
`MODE_NAMES` (`names.py`) and `SOURCE_FOR_MODE` (`system_state.py`), and add it to
`REQUESTABLE` (`mode.py`).

**To add an execution state** (something the arm *does*): add the constant and an
`ACTIVITY_*` to `ExecutionState.msg`, a row in `ACTIVITY_MODE` (`mode.py`), and
publish it from `motion_controller`. Do **not** add it to `REQUESTABLE`: that is
the distinction this node is built around.

**To add a state that ends by itself** (something like ARRIVED): add the constant
and a `MODE_NAMES` entry, decide its place in the precedence chain of `_mode()`,
and give it a branch in `_permissions()`. Do not add logging for it anywhere but
`_publish_state()`: a state whose end nobody calls is only visible by comparing
against `_last_mode` on the tick, and putting the detection in a callback misses
the moment the hold runs out.

**To add an alarm cause**: add the constant to `SystemState.msg`, a label to
`ALARM_NAMES` (`names.py`) and a remedy to `ALARM_ACTIONS` (`alarms.py`). Decide
whether it belongs to the arm (`ARM_CAUSES`) or to the system (`SYSTEM_CAUSES`)
for the Close. Detection belongs in `system_watchdog`, not here: this node takes
reports, it does not look for faults.

**To change the QoS of a subscription**: read `test/test_estop_qos.py` first. The
profiles are opposite for reasons that are invisible in the line being edited, and
the test exists to say so before the change is made rather than after the arm
moves with the stop engaged.

**To read the state from a new node**: subscribe to `/system_state` with
`TRANSIENT_LOCAL` durability, or you will miss the latched message and wait for the
next tick. Check `allow_*` rather than inferring anything from `mode`.

See also the page of the node that carries out the stop,
[`barc_system_watchdog`](barc_system_watchdog.md).
