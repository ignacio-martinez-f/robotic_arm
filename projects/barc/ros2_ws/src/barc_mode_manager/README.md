# barc_mode_manager

Reports **what the system is doing** and decides **what it will accept**. It is
the only place where that policy lives, so no other node has to work it out:
they read the flags and obey.

It **authorises, it never commands motion**. Nothing here publishes a
trajectory, a jog or a goal. `motion_controller` is the only node that turns an
authorised request into movement, and keeping those two jobs apart is what makes
"who moved the arm" answerable with a single name.

## The state is reported, not granted

Modelled on a CNC controller, which shows `Idle` / `Run` / `Jog` rather than
asking an operator to declare a mode before sending a `G1`. **IDLE is the base
state**; asking for the work is what selects the others, and they end on their
own.

```
IDLE  --a jog step-->  JOG    --increment done------>  IDLE
IDLE  --a goal------>  MOVE   --it got there-------->  ARRIVED ------> IDLE
                              --out of reach------->  UNREACHABLE --> IDLE
IDLE  --a routine----->  AUTO   --routine finished------>  IDLE
IDLE  <--set_mode-->   TEACH   the one state you ask for
IDLE  --another tool-->  TOOL_CHANGE  --planner has it-->  IDLE
```

So this node does not hand out MOVE and then wait for somebody to use it. It
subscribes to `/execution_state`, which `motion_controller` publishes because it
is the only node that can know, and reports the state that follows.

What it still decides is whether the work may **start at all**: an estop, an
alarm, a dead link or a tool change refuse every request, and that refusal is
the authority.

**`set_mode` accepts IDLE and TEACH** (`REQUESTABLE`), plus `MODE_ESTOP`, which
is answered before the check as a courtesy to callers that only know `set_mode`
— a stop button should use `~/estop`. Asking for JOG, MOVE or AUTO is refused
with the way to actually enter it — `"MOVE is not requested, it is reported:
send a goal to move_to_position"` — so a caller that asks for a state is told
which work enters it instead of getting a bare rejection. ARRIVED and
UNREACHABLE have no entry in `HOW_TO_ENTER` and simply cannot be asked for.

## No port, and disconnected: the two modes of the link

The program works through one **port** at a time — the simulator, USB or WiFi
— and `link_manager` is the node that opens, closes and retries it. This node
does not decide any of that. It reads `/link_state` (latched) and derives two
modes from it:

| Mode | When | What it means | Way out |
|------|------|---------------|---------|
| `MODE_NO_PORT` (9) | no `/link_state` received yet, or `port = PORT_NONE` | nobody has chosen a port. Nothing is missing and nothing failed | choose one: `connect` through the door |
| `MODE_DISCONNECTED` (10) | a port is set and `phase != PHASE_CONNECTED` | it was asked for and the arm does not answer through it: still coming (`CONNECTING`), lost (`LINK_LOST`) or given up (`FAILED`) | wait for the reconnection, fix the cable, or close the port and try another |

**Why two and not one.** For the same reason ESTOP and ALARM are two with the
same permissions: what tells them apart is who caused it and what the way out
is. One mode with two texts would paint "you have not chosen" and "what you
chose does not answer" in the same colour, and the colour of the banner is the
first thing anybody reads. `DISCONNECTING` counts as no port: `link_manager`
publishes it with `port` already `NONE`, because the decision to leave the
port is taken when Close is pressed.

**They sit above everything.** The precedence in `_mode()` is

```
NO_PORT or DISCONNECTED  >  ALARM  >  ESTOP  >  TOOL_CHANGE  >  activity  >  arrival  >  base
```

Without a link nothing is known about the arm, and reporting ESTOP or ALARM
would be claiming something that cannot be seen. The latch and the alarm are
**kept underneath** and show again the moment the link comes back: a stop
pressed in NO_PORT reconnects as ESTOP. Meanwhile `status_message` says so,
and the alarm box of the GUI reads `alarm_cause` apart from the mode. A
**Close the operator asked for** is the one exception, and only for the
alarms whose source was the port — next section.

### What survives closing the port

**An alarm lives as long as its source; the stop lives as long as the
operator decides.** Closing the port is not a verdict on the arm, so
when `/link_state` arrives at `NO_PORT` **from `DISCONNECTING` or `FAILED`**
this node sorts the standing alarm by where it came from:

| Standing | On a requested Close | Why |
|----------|----------------------|-----|
| `estop_sw`, `estop_latched`, `estop_hw` | **kept** | a stop is a decision, not a report; it is lowered by `rearm`, with the arm in sight. The physical button is read again from the arm on reconnecting |
| the arm's: `ENCODER_MISMATCH`, `ENCODER_LOST`, `ENCODER_BUS`, `JOINT_LIMIT`, `HOMING_FAILED`, `TILT`, `DRIVER_FAULT`, at any severity, `DEENERGISE` included | dropped | their source is disconnected. If the fault is still there, the arm reports it again on the next port and the watchdog mirrors it. In Gazebo it does not come back: the virtual arm is restarted whole |
| the port stack's: `ALARM_OTHER` from `link_manager` (every part of the detail `link_manager: ...`) | dropped | it goes with the stack |
| the system's: `ROUTINE_INVALID`, any other `ALARM_OTHER` (`not running: ...`, `stopped responding: ...`, `no /system_state: nobody is authorising`, an unnamed arm fault, which cannot be told apart by its number) | **kept** | its cause does not depend on the port. Also kept when a milder alarm has since overwritten cause and detail on top of a latched one (below) |

**The system mark.** One alarm slot holds whatever came last, and a milder
alarm overwrites cause and detail even when it does not lower the severity:
a `not running` covered by an arm notice would read as a `TILT`, and
the Close would take it. So `raise_alarm` remembers, until the next
`clear_alarm`, whether a latching (not `NOTICE`) system alarm has been raised;
while it is set, a Close drops nothing and a notice going away does not
withdraw it. A system `NOTICE` (an optional node that went quiet) is not
latched: it is kept on a Close, and withdrawn like any notice.

A `LINK_LOST` is not a Close: the port is still set, nothing is dropped, and
everything shows again when the link comes back. A requested Close takes the
arm's alarms with it: their source is gone, and a real arm that still has the
fault reports it again when it comes back. An arm alarm kept across a Close
would reconnect as `DISCONNECTED -> ALARM` with `/active_alarms` empty. The
watchdog does its half by forgetting the arm's last `/arm_fault` and its
joints when the phase leaves CONNECTED, so `/active_alarms` does not carry
them either.

**`status_message` follows the phase**, rebuilt from `/link_state` on every
publication, because the phase moves on without calling anything here:

| Phase | `status_message` |
|-------|------------------|
| none received, `NO_PORT` | `no port: choose one and press Open` |
| `DISCONNECTING` | `detail` as it comes (`closing the SIM port`) |
| `CONNECTING` | `connecting over X: <detail>` |
| `LINK_LOST` | `link lost over X; retrying` |
| `FAILED` | `no answer over X: <detail>`, the reason `link_manager` gave; with `detail` empty, or when it is the ladder giving up, `no answer over X; close the port and try another` |

with `X` the port (SIM, USB, WIFI) and, when the estop is latched underneath,
the suffix `; stop latched, rearm on reconnecting`.

**Permissions are all false**, and it is said in `_permissions()` itself rather
than left to `/link_ok`: with no watchdog running, or with
`require_link_for_motion` off, `link_ok` reads true, and a jog asked for in
NO_PORT would go through the door as authorised.

**What is refused.** `set_mode TEACH` answers `no port open` (IDLE is still
accepted). `rearm` answers `no link to the arm: cannot rearm`, even
with nothing latched: rearming asserts the arm is fit to move, and it cannot be
seen. `estop` is **never** refused — stopping needs no link.

**Losing the arm drops the base to IDLE.** When `/link_state` goes from
CONNECTED to anything else, `base_mode` becomes IDLE: a teaching session does
not survive losing the arm, just as it does not survive a stop. Coming back is
IDLE, and entering TEACH is a decision again.

**A new session empties the tf buffer, and nothing else**: one
connection is one session. `link_manager` adds 1 to `session` in
`/link_state` every time it reaches CONNECTED; when this node sees it change
it calls `clear()` on the tf buffer that `set_zero` looks the tip up in.
That buffer is the only state here derived from time, and it outlives the
port: without emptying it, a lookup right after reconnecting would answer
with the last transform of the previous session, and the zero would be
marked where the arm is not. The static transforms survive the
`clear()` (tf2 keeps them in a cache that `clear()` does not empty). The stop
latch, the base mode and the work zeros are decisions and are never emptied:
they live here, in a node that is not restarted with the port, precisely so
that they survive it. The alarms follow their source: the arm's and the
port stack's go, only on a requested Close, and the system's stay (above).

## The end of a goal is a state, and it takes itself down

A goal that finishes and a goal that was never reachable both leave the arm
standing still, and for one frame each looked exactly like IDLE. So the end of a
goal is **held** for a moment and reported: `ARRIVED` when `ExecutionState`
comes back with `ENDED_OK` (or `ENDED_NONE`), `UNREACHABLE` when it comes back
with `ENDED_UNREACHABLE`. Cancelled and failed get no sign — the log already
explained those, and a second notice adds nothing.

**Nothing is authorised while the hold lasts.** That is what makes the sign
true: three clicks on a destination out of reach do not stack three goals before
anybody has seen that the first one did not work. `UNREACHABLE` is still only a
warning — `alarm_cause` stays `ALARM_NONE`, `base_mode` is untouched, and the
permissions come straight back when the hold expires.

Only a **goal** raises it — not a jog, not a routine. The test in `_on_execution`
is on the activity that just ended being `ACTIVITY_GOAL`, and jog is the reason
it has to be: a jog is an activity that starts and ends on every increment, so a
sign on each one would flash at the rate of the stick and block the step behind
it.

**The hold ends with nobody calling anything**, and that is why the change of
mode is detected in `_publish_state()` against `_last_mode` rather than in the
callbacks. `_holding()` simply goes false on some tick, and no callback runs
to notice: detected in `_on_execution`, the published state would go back to
IDLE with the permissions open while `status_message` still said UNREACHABLE
and the log never recorded the return. `barc_gui` prints that text on its
detail line, so the window would describe an arm waiting for something long
finished.

Whoever changes the mode on purpose calls `_transition_explained()` first, which
takes credit for the transition it is about to cause. Without it the same change
appears twice in `/ui/event_log`: the good line the caller wrote, and the
generic `IDLE -> ESTOP` behind it.

The two holds are `arrival_hold` and `unreachable_hold`, both 1.5 s, and they
are separate parameters on purpose: one covers an arm that has just stopped and
the other a goal that never moved it, so the day one has to last longer the
other does not have to change.

## A change of tool is a state too

`move_group` plans for the TCP of the tool fitted when it started, so after a
change of tool it plans, for a few seconds, for a tool that is no longer on the
arm. `MODE_TOOL_CHANGE` (11) covers that gap:

| Mode | When | What it means | Way out |
|------|------|---------------|---------|
| `MODE_TOOL_CHANGE` (11) | `/tool_state`'s TCP differs from the planner's last answer (`ExecutionState.model_tcp`), or `model` is `MODEL_STALE` | the planner does not have the fitted tool yet; `link_manager` is relaunching `move_group` with it | wait: it leaves on its own when a `MODEL_OK` arrives whose `model_tcp` is the fitted tool's TCP |

It is entered **at once**, from `/tool_state`, rather than on motion_controller's
next look, because a goal sent in that second would already be planned for the
old tool. While it lasts every `allow_*` is false and only the estop is
accepted; ESTOP and ALARM outrank it, and without a port it is not reported at
all. Measured in simulation it lasts about 7 s. One that lasts
`tool_change_timeout` raises `ALARM_OTHER` at BLOCK, because a planner that does
not come back with the new tool will not do it by waiting longer.

## The drives are a state: DISABLED, and the first HOME

| Mode / flag | When | What is authorised | Way out |
|------|------|---------------|---------|
| `MODE_DISABLED` (12), `drives_enabled` false | every new session, a stop (released, it stays DISABLED: `rearm_due` if it was armed), a `SEVERITY_DEENERGISE` alarm, a lost or closed port, `~/disable` | no motion (what needs none stays allowed: a zero, `~/set_driver`) | `~/enable`: the arming, also called the rearm |
| enabled, `homed` false | from `~/enable` until `~/homed` | a goal only: the first HOME, which `input_router` sends unplanned | the HOME ends: `input_router` calls `~/homed` |
| enabled, `homed` true | after the first HOME | as before this existed | `~/disable`, or any of the causes above |
| `MODE_DISABLED`, `drivers_by_hand` true | `~/set_driver`: one driver changed by hand, armed or disarmed | no motion | `~/enable`, which turns every driver on again, `homed` false; or `~/disable`, or any of the causes above |

DISABLED is outranked by ALARM, ESTOP and TOOL_CHANGE, which say more about
what to do, and a tool may be changed in it. TEACH cannot be entered with the
drives off or before the first HOME. This node only keeps the state: the
order to the arm is `system_watchdog`'s, from `SystemState.drives`, the way
the stop is. The whole protocol, and why the first HOME goes without the soft
limits: ARCHITECTURE.md, "Enabling the arm". Tests: `test/test_drives.py`,
`test/test_drivers_by_hand.py`.

**`SystemState.drives`** is the mask of the drivers ordered on, one bit per
joint (bit j = `joint_(j+1)`): 63 when armed, 0 when disarmed (DISABLED, a
stop included: J2, J3 and J5 still holding after one is the firmware's, reported
in `/arm_readiness`), and the by-hand mask after `~/set_driver`. `drives_enabled`
stays the bool "the arm is armed". What the firmware made of the order is not
here: it is in `/arm_readiness` (`ArmReadiness.drives`).

**Releasing a stop leaves the arm DISABLED** (the owner, 2026-11-30): `~/rearm`
lowers the latch and energises nothing; the real arm keeps J2, J3 and J5 holding
it. If it was armed when the stop came, **`rearm_due`** is set, and the
interface calls its next arming *Rearmar*. That arming is `~/enable`, exactly
the first one: the check below, every driver on, the first HOME; it clears
`rearm_due`. The status reads "stop released, DISABLED: rearm to work" (or
"stop released, DISABLED" for an arm that was disarmed).

**The real arm is armed only when it is ready.** On USB and WiFi, `~/enable`
is refused while `/arm_readiness` (`arm_control`'s, latched) is not `ready`,
with its reason: "the arm cannot be armed: <reason>" -- a firmware that has
not said who it is, one of another contract version, no status, or a failing
check of the firmware's arming checklist. Before `arm_control` has said
anything at all, the reason is "arm_control has not said whether the arm is
ready". With the simulator nobody publishes it and nothing waits for it. The
firmware refuses the order on its own for the same reasons; the check here
is so that the refusal comes with words.

**Every driver on or off by hand** (`~/set_driver` with `joint` 0, the
door's `set_driver all:on|off`, the Advanced panel's *Energizar todos* /
*Desenergizar todos*, 2026-12-01) follows exactly the rules of one driver
below and leaves the arm DISABLED by hand with the mask 63 or 0 ("every
driver energised by hand, DISABLED: arm to work", "... de-energised ...").
Off, J2, J3 and J5 go too, so the arm may drop under its own weight (the GUI says
so before asking).

**Energised is not armed** (the owner, 2026-12-01). Armed is this node's
state: `~/enable` (the arming, or the rearm) done -- the check, every driver
on, HOME first -- and nothing since that disarmed it. Drivers by hand, all
six on included (at once or one by one), leave the arm DISABLED: it holds
its pose and accepts no motion nor action; `drives_enabled` stays false and
`drives` is 63. Only BARC makes the distinction (the board obeys and
reports, master-slave): zeros and control-mode changes are allowed then,
refused while armed (`arm_control`, told by `SetDrives.armed`).

**One driver by hand** (`~/set_driver`, the door's `set_driver jN:on|off`,
from the GUI's Status tab -> Advanced, after a warning) turns one driver on or
off, **armed or disarmed** (the owner, 2026-11-30). Refused, each with its
reason, unless: the joint is 1..6; the port is USB or WiFi and connected
("only on the real arm, over USB or WiFi"); no stop is latched ("the stop is
latched: release it first"); nothing moves ("the arm is moving: stop it
first"). It starts from the drivers as they are -- every one when armed, the
mask set by hand, or what the firmware reports (`ArmReadiness.drives`: J2 and
J3 after a stop) -- and leaves the arm **DISABLED** with the new mask:
`drivers_by_hand` is true, `drives` carries it, the status reads "J5
de-energised by hand, DISABLED: arm to work", and **every motion is refused**
until the next `~/enable` (the strip's *Rearmar*), which turns every driver on
again and wants the first HOME again. A disarm, a stop, a power cut or a lost
port clear it with the rest of the drives' state.

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/system_state` | `barc_interfaces/SystemState` | **Latched** (`TRANSIENT_LOCAL`) and republished at `publish_rate`. |
| `/ui/event_log` | `barc_interfaces/EventLog` | State changes, estops, alarms, in English; `barc_translator` gives the Spanish. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | Through `barc_utils.heartbeat`, like every Python node in this layer. `barc_gui` is the one that only listens. |

`/system_state` is latched so a node or GUI starting later gets the current
state at once instead of sitting blind until the next tick. It is *also*
republished on a timer: a latched topic alone would keep serving a stale state
for ever if this node died, and a watchdog needs to notice that.

### Subscribes
| Topic | Type | QoS | Meaning if absent |
|-------|------|-----|-------------------|
| `/execution_state` | `barc_interfaces/ExecutionState` | default | Assumed idle: the system reports its base state. Its `model` and `model_tcp` say whether the planner has the fitted tool. |
| `/tool_state` | `barc_interfaces/ToolState` | **latched** | Nothing entered from here; a `MODEL_STALE` still enters TOOL_CHANGE. Its TCP is what the planner's is compared with. |
| `/link_ok` | `std_msgs/Bool` | default (**volatile**) | See `require_link_for_motion` below. |
| `/estop_button` | `std_msgs/Bool` | **latched** | Is the **physical** button engaged. Mirrored, never written. |
| `/link_state` | `barc_interfaces/LinkState` | **latched** | NO_PORT: nobody chose a port. Published by `link_manager` on change only, so it is latched for the same reason as `/estop_button`. A change of `session` empties the tf buffer `set_zero` reads. Arriving at `NO_PORT` from `DISCONNECTING` or `FAILED` drops the session's alarm (see *What survives closing the port*). |
| `/active_alarms` | `barc_interfaces/ActiveAlarms` | **latched** | A standing `NOTICE` stays until the list says otherwise. Read only to withdraw a `NOTICE` whose cause the list does not carry; it never raises anything. |
| `/arm_readiness` | `barc_interfaces/ArmReadiness` | **latched** | On USB and WiFi, `~/enable` is refused: "arm_control has not said whether the arm is ready". With the simulator it is not read. |

### The two subscriptions have opposite QoS, and both are right

The asymmetry does not show in either line on its own, and "fixing" it either
way breaks something. `test/test_estop_qos.py` pins both by inspecting the
subscription this node builds — no other node has to be running to check it.

| | who publishes it | how often | so the reader must be |
|---|---|---|---|
| `/estop_button` | `system_watchdog` with SIM or no port; the arm's firmware over USB and WiFi; latched | **on change only** | `TRANSIENT_LOCAL` |
| `/link_ok` | `system_watchdog`, volatile | every check tick | `VOLATILE` |
| `/link_state` | `link_manager`, latched | **on change only** | `TRANSIENT_LOCAL` (pinned by the same test) |

`/estop_button` speaks only when the button moves, so the only news that the
mushroom is down is a **retained sample**, and a `VOLATILE` reader never
receives it. Restarting this layer with the button pressed is the short road to
the symptom: `restart_app.sh` brings `mode_manager` back believing
`estop_hw:false`, it reports IDLE and publishes `allow_jog`, `allow_goal` and
`allow_routine` true — authorising motion with the emergency stop engaged.

`/link_ok` is the opposite case. The watchdog republishes it on **every** cycle
and its publisher is `VOLATILE`, so asking for `TRANSIENT_LOCAL` here would make
the two profiles incompatible: the link would never connect, and the node would
end up with no news of the arm at all rather than better news.

Note what this does and does not restore. A **physical** stop survives a restart
of this node, because the retained sample re-latches it. A purely virtual one
does not: `estop_sw` is state held here, and a `mode_manager` that comes back
with it false leads `system_watchdog` to command the release.

`/link_ok` **expires**. Without that, a `system_watchdog` that died while the
link was green would leave this node authorising motion for ever on the strength
of one old message — and the node that would have noticed the watchdog was gone
is the watchdog. Silence has to mean no.

That is also what makes the watchdog safe to lose: the system stops authorising
work instead of collapsing, and the arm has already stopped by itself, because
the firmware halts when *it* stops hearing ROS. Each side fails safe without
depending on the other. Measured: motion refused 3.0 s after the watchdog dies,
authorised again 2.5 s after it comes back.

### Services
| Service | Type | Purpose |
|---------|------|---------|
| `~/set_mode` | `barc_interfaces/SetMode` | Request IDLE or TEACH. `force` skips the "is it safe to switch now" check; for commissioning, not for a GUI. |
| `~/set_reference_frame` | `barc_interfaces/SetReferenceFrame` | Frame for jog and cartesian goals. |
| `~/estop` | `std_srvs/Trigger` | Engage the stop. Never refused. |
| `~/rearm` | `std_srvs/Trigger` | Release the stop: clear the estop latch. The arm stays DISABLED (the owner, 2026-11-30): nothing is energised here, J2, J3 and J5 keep holding the real arm. Sets `rearm_due` if it was armed when the stop came; arming it again is `~/enable`. |
| `~/enable` | `std_srvs/Trigger` | Drives on: DISABLED -> IDLE, `homed` false. Refused with no arm, the stop, a blocking alarm or a tool change, and on USB and WiFi while `/arm_readiness` is not ready ("the arm cannot be armed: <reason>"); already on is a success. The rearm too (after a stop, or after a driver changed by hand): every driver on, `homed` false, `rearm_due` and `drivers_by_hand` cleared. |
| `~/set_driver` | `barc_interfaces/SetDriver` | One driver on or off by hand (`joint` 1..6, `on`), or every driver on or off (`joint` 0). Only on the real arm, armed or disarmed, no stop, still; then DISABLED with that mask (`drivers_by_hand`; all six on included: energised is not armed) and no motion until the next `~/enable`. |
| `~/disable` | `std_srvs/Trigger` | Drives off: -> DISABLED. Refused while the arm moves. |
| `~/homed` | `std_srvs/Trigger` | The first HOME since enabling is done: the soft limits hold. Refused with the drives off. |
| `~/raise_alarm` | `barc_interfaces/RaiseAlarm` | Report a detected fault. |
| `~/clear_alarm` | `std_srvs/Trigger` | Leave the alarm state. |
| `~/set_work_space` | `barc_interfaces/SetWorkSpace` | Choose which work space is in force. Choosing is not marking. |
| `~/set_zero` | `barc_interfaces/SetZero` | Mark a space's zero **where the TCP is now**, whole or per axis, with base_link's axes or the TCP's; or from a pose in `base_link` (`from_pose`). |
| `~/clear_zero` | `std_srvs/Trigger` | Unmark the active space's zero. |

## Parameters

| Name | Default | Notes |
|------|---------|-------|
| `publish_rate` | 5.0 | Hz for the state heartbeat. |
| `require_link_for_motion` | true | Refuse motion until `/link_ok` is true. The bundled launch file overrides it to false; `launch_barc.sh` runs the node bare, so in the real system it is true. |
| `link_timeout` | 3.0 | How long a `/link_ok` report stays believable. See below. |
| `default_frame` | `base_link` | Also what "absolute" means: `_base_frame()` reads this rather than hard-coding a name. |
| `available_frames` | `[base_link, tcp]` | What `set_reference_frame` accepts. |
| `tcp_frame` | `tcp` | The tip, for `set_zero`: the fitted tool's working point, which `tool_manager` publishes off the flange. |
| `flange_frame` | `end_efector` | The flange (FCP), what MPos measures. |
| `machine_frame` | `machine_zero` | TF name of the machine zero: the flange at HOME. |
| `work_frame_prefix` | `work_` | TF names of the spaces: `work_0` (WPos0) .. `work_3`. |
| `position_rate` | 10.0 | Hz of `/arm_position`. |
| `arrival_hold` | 1.5 | s the ARRIVED sign stays up. |
| `unreachable_hold` | 1.5 | s the UNREACHABLE sign stays up. |
| `tool_change_timeout` | 60.0 | s. A TOOL_CHANGE that lasts longer raises `ALARM_OTHER` at BLOCK: the planner is not coming back with the new tool. |
| `machine_origin` | `[0.3441, 0.0, 0.426156]` | Where the flange (`end_efector`) lands with all six joints at zero, in `base_link` [m]. With a tool the TCP reads its offset there: the origin belongs to the machine, not to the tool. **Remeasure it if the URDF or `home_position` changes.** |

## Work spaces, not one work origin

There is **one absolute space and three relative ones**, the way a mill has its
machine zero and `G54..G59`. A part is clamped where it fits, not where the
machine keeps its zero, so the operator marks a zero on the part and works in
numbers they can measure off the drawing. With only one, changing part or face
meant marking again, and whoever has to mark again ends up not marking.

`WORK_SPACES` (3) and the `bool[3] work_space_set` at the end of
`SystemState.msg` **are the same number written twice**: a `.msg` array size
cannot take a constant. They move together or not at all.

| | what it is | can it be marked |
|---|---|---|
| WPos0 (space 0, the default) | the **TCP at HOME** with the tool fitted: `machine_origin` + the tool's TCP offset, base_link's axes; TF `work_0` | no — it follows the tool |
| WPos1..3 | marked with `set_zero`, TF `work_1` .. `work_3` | yes, and re-marking redefines it |

The **machine zero** itself (`machine_origin`, TF `machine_zero`) is the
flange at HOME: the origin of MPos, not a space goals are written in.

## Three systems, computed here (`/arm_position`)

| | point measured | from | at HOME with the AR4 gripper |
|---|---|---|---|
| **BPos** | the TCP | `base_link` | 400.3, 0, 426.2 |
| **MPos** | the flange (FCP, `end_efector`) | the machine zero (flange at HOME) | 0, 0, 0 — with any tool |
| **WPos0** | the TCP | the TCP at HOME | 0, 0, 0 — with any tool |
| **WPos** | the TCP | the active space's zero (WPos0..3), along its axes | 0, 0, 0 with WPos0 active |

The TCP is the fitted tool's working point; with no tool it is the flange.
They are computed **here**, once, and published at `position_rate`, so the GUI,
a pendant or the terminal show the same numbers without sums of their own.

**Each space is a TF frame**, published on `/tf_static` from the base frame:
`machine_zero` and `work_0` always, `work_N` while marked. Goals, the jog in the work
space and routine points written with `work_frame: work_N` are resolved by
`motion_controller` through TF. The node publishes `/tf_static` with a
publisher of its own: rclpy's `StaticTransformBroadcaster` (Jazzy) ignores a
second transform for a child it already sent, so a re-marked zero would stay
where it was first marked. A cleared zero stays in every TF buffer (static
frames are never forgotten), which is why `motion_controller` uses `work_N`
only while `work_space_set` says it is marked.

**A zero is a frame, not only a point.** Marked with `orientation` (the GUI's
"TCP axes" box, `set_zero rot`), it takes the TCP's orientation: WPos, goals
and the jog then follow the part's axes. Without it the axes are
`base_link`'s and the arm moves as always. Per-axis zeroing is measured along
the axes chosen in the same call.

**The zero stays on the part when the tool changes**: it is a place in
`base_link`, and the new tool's TCP goes to the same place. What it was
marked with — the flange's MPos and the tool's TCP — is written in the log
line, for checking it or working it out again if the tool is recalibrated.

**The machine zero is not the origin of `base_link`.** `base_link` sits on the
waist axis, inside the machine, and is not a place the arm can go. The machine
zero is — it is where HOME puts the flange — so that is what the absolute space
measures from, exactly as on a mill. It is a parameter and not something
computed at runtime, and it is an output of the forward kinematics with the six
joints at zero, so **changing `home_position` or the URDF invalidates it**.
Fitting a tool does not: at HOME the TCP reads the tool's offset from it, the
way a mill's machine zero does not move when the cutter does.

**Choosing a space is not marking it**, and they are two services for that
reason: choosing is cheap and happens often, while marking moves the origin of
everything read afterwards. One call that did both would set the zero every time
somebody switched space to *look*. Selecting a space with no zero yet is fine —
that is how you get to marking it — and `work_space_set` says which are empty so
a screen can show it without selecting each one to find out.

`set_zero` reads the tip **from TF**: that puts the zero on the same transform
chain the planner uses. The exception is `from_pose`, a pose in `base_link`
(BPos) for a zero that comes from a drawing — the terminal's `set_zero at:` and
a routine's `work_zeros:`. It marks **the active space** unless `space` names
another, and the absolute one is refused rather than ignored, which is how the
operator learns a relative space has to be chosen first.

**Per axis, because that is how a part is clamped.** Touch a face, zero that one
coordinate; another face, another axis. All three at once is still the normal
case and what the big button does: with `x`, `y` and `z` all false the service
reads it as all three, so a call that asks for nothing cannot silently do
nothing. Marking one axis on a space with **no** zero fills the other two with
where the tip is now — otherwise they would read as zero, which does not mean
"unmarked" but "marked at the base".

**It is published because it must be shared.** A zero that only one interface
knew about would have the pendant and the screen measuring from different
places, and a `goto 0,0,0` would not go to the zero anybody marked. `work_origin`
carries the origin of the space **already selected**, so nothing downstream has
to index anything; with the absolute space active it is the machine zero and
`work_origin_set` is true, because the absolute space always has an origin.

**Translation only**, like GRBL's work offsets. Rotating the work frame changes
what a jog along +X means, so it belongs with the jog panel, not with a readout.

**Motion is measured from it**, and `input_router` is where that happens. The
numbers of a cartesian goal are written in the space that is active, and
`_act_move` adds `work_origin` to **the axes that were actually named** —
`[v + o if m else v for v, o, m in zip(values, st.work_origin, mask[:3])]`.
Adding it to the rest would turn an axis nobody mentioned into a request to
travel to that space's zero, which is the opposite of having said nothing about
it. `_act_home` does the same from the other end: with a relative space active,
HOME is a pose goal aimed straight at `work_origin` rather than the rest joints.
Every interface commands through `input_router`'s `~/ui_action`, so there is no
second path where the offset could be forgotten.

The absolute space is not a special case in that arithmetic. Its `work_origin`
**is** the machine zero, so absolute numbers are measured from where HOME puts
the flange and no branch is needed for it.

**A relative space with no zero refuses; it never falls back to absolute.**
`move` answers *"the selected work space has no zero set; set it with
set_zero or switch to abs"*, and HOME says the same naming the space. Falling
back would be the worst of the three available behaviours: the arm moves, it
goes somewhere nobody asked for, and the screen shows the numbers that were
typed.

The numbers come back in the same space. `motion_controller` subtracts
`work_origin` before it reports a goal it cannot reach, and names the space it
subtracted — *"out of reach: (...) in relative 2 is ... mm beyond what the arm
can stretch"* — so what the operator reads in the refusal is written in the
same numbers they would have to retype to fix it.

## `mode` and `base_mode` are different questions

`mode` is what the arm is doing **now**. `base_mode` is what it returns to when
that ends: IDLE or TEACH.

**An interface should key on `base_mode`, not `mode`.** Jogging inside a
teaching session honestly reports `mode` JOG for as long as the arm moves, and
an interface keyed on `mode` would tear its teach panel down and rebuild it on
every nudge of the stick. `mode` belongs in the header; `base_mode` decides what
is on screen.

## The permission flags say what is authorised, not what may start

`allow_jog` / `allow_goal` / `allow_routine` answer "is this **kind** of motion
authorised", not "may one start this instant".

`motion_controller` rereads its own flag **while it runs** — between the
segments of a routine, before every jog increment — so the flag belonging to
whatever holds the arm stays true. Clearing it because the arm is busy makes a
running routine withdraw its own authority at the first segment boundary and abort
itself.

The other two go false, so the flags still say what is on offer. **Whether a
second request of the same kind may start is settled inside
`motion_controller`**, which claims the arm under a lock: mutual exclusion needs
an instant, and a topic is always at least one message behind. To grey out a
control, read `motion_active`.

**`authorised_source` is derived from the mode, not from who is holding the
arm.** It is a lookup in `SOURCE_FOR_MODE`, so JOG, MOVE and TEACH all publish
`SOURCE_GUI` whatever peripheral caused them, ARRIVED and UNREACHABLE fall
through to `SOURCE_NONE`, and `SOURCE_JOY` is emitted by nobody. The real
arbitration between the pendant and the screen exists, but it lives in
`input_router._claim` — last active source wins and holds the arm for
`owner_hold` — because that is the only node that can see which one is being
touched. Nothing in the workspace reads this field yet; treat it as reserved.

## Which clock this node runs on

**Wall clock**, and this node needs less of the simulator's time than anything
else in the layer: besides not taking `/clock`, it never subscribes to
`/joint_states` either. Where the tip is comes off the TF chain
(`_srv_set_zero`, with `lookup_transform`), on purpose — that is the same chain the
planner uses, so the two cannot disagree — and its lookups ask for `Time()`,
latest available, which needs no shared clock to answer. Subscribing to neither
topic is why it sits at the bottom of the cost table in
[`ARCHITECTURE.md`](../../../ARCHITECTURE.md), where the rule and the
measurement live.

The arrival hold uses `time.monotonic()` and not the ROS clock even so
(`_now()`), because it measures **how long a sign has been on a screen**, not
how much simulated time has passed — under `use_sim_time` those are two
different quantities, and a paused simulator would freeze the sign.

## Tests

`test/test_estop_qos.py`, run with the workspace's usual
`colcon test --packages-select barc_mode_manager`. It constructs the node and looks
at the subscriptions it built, so nothing else has to be running.

`test/test_session_alarms.py` pins what a Close does to the alarm and that a
`NOTICE` is not latched, by calling the callbacks by hand with the
`/link_state` and `/active_alarms` messages a real session sends: a Close
drops every arm alarm (`ENCODER_*`, `HOMING_FAILED`, a `TILT`, a
`DRIVER_FAULT`, a `DEENERGISE`) and keeps a stop, which reconnects as ESTOP;
a Close keeps the system's (`not running`, `stopped responding`,
`ROUTINE_INVALID`), also when an arm notice has covered one, and
`clear_alarm` lowers that mark; a `LINK_LOST` drops nothing; a `NOTICE` goes
when the list stops carrying it -- a tilt raised as notice too -- and a
`HALT` does not, nor a notice covering a latched system alarm. Same isolated
domain as the QoS test.

`setup.py` carries `extras_require={"test": ["pytest"]}`, and **that line is
load-bearing**: without it colcon falls back to the `setup.py test` runner,
which never looks in `test/` and reports zero tests without failing, so a test
can go unexecuted with nothing saying so.

## The rules, and why

**It starts in IDLE.** Coming up in a session state would mean an operator found
the system already teaching without having asked.

**Estop is the one transition that is never refused**, from any state, with no
conditions. It also drops `base_mode` to IDLE: a session does not survive a
stop, for the same reason rearming does not resume one.

**Releasing the stop drops the base to IDLE** and leaves the arm DISABLED,
never back into what was running. Arming it again and resuming motion are
separate, deliberate acts.

## The estop follows ISO 13850

Two sources, one latch, and the standard decides how they compose.

```
estop_latched   the stop itself. The button's release clears a stop the button
                holds; rearm clears a virtual one.
estop_hw        the physical button, mirrored from the arm. ROS never writes it.
estop_sw        asked for by a peripheral: a screen, a pad, anything.
```

**The latch is separate from its sources, and releasing the actuator does
not restart the machine** (ISO 13850, 4.1.4). The owner's rule (2026-11-30):
each stop is released by its own means: the button by releasing it, the virtual stop by its release (`rearm`, the strip's *Liberar paro*); the virtual stop follows the button -- pressed while a virtual stop holds, the button takes command, and a virtual stop asked for while the button is down is ignored. Released, the arm stays DISABLED (J2, J3 and J5 holding it): nothing restarts, and arming it again (the rearm: the check, every driver on, the first HOME) is the operator's deliberate act, which is what ISO 13850 asks of the reset.

**`rearm` lowers a virtual stop's latch**, and there is exactly one latch, not
one per source. With the button still down it refuses — clearing
`estop_sw` on the way out, so the software half is not left standing when it is
not what is holding the arm — and says where to go: *"the physical stop is
still engaged: release the emergency button on the arm"*. A screen that could clear a
physical latch would report a ready machine with the mushroom pressed, which is
the one failure this whole arrangement exists to prevent.

It refuses on two more counts, both of them ordinary and both worth knowing
before an operator is standing there wondering. A **blocking** alarm sends the
caller to `clear_alarm` instead — a `NOTICE` does not, because a severity that
restricts nothing must not restrict this either. And a link that forbids motion
forbids rearming: with `require_link_for_motion` on and no `system_watchdog`
publishing, `rearm` answers *"cannot rearm: no link report yet..."*, which
is a missing node and not a hardware fault, and the message says so.

**The task at the arm is identical either way** — de-energise and stop — and
only the propagation differs:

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
human whose reaction time dwarfs a topic hop. By the time `/estop_button`
arrives here the arm has already stopped; this node is doing bookkeeping.

That bookkeeping still has to survive this node restarting, which is the whole
reason `/estop_button` is subscribed with a latched profile — see the QoS table
above. `_latched` is not persisted anywhere; a physical stop is rebuilt from the
retained sample when the subscription connects.

**Peripherals are deliberately not distinguished.** Nothing downstream cares
which screen or which thumb it came from. The only distinction
that matters is whether clearing it needs somebody to walk to the machine.

**A stop button must work whether or not its peripheral is armed**, and it must be
two services rather than one toggle: a toggle service would release the stop on
a repeated or retried call, which is normal on a network. The *button* toggles,
in `input_router` and the GUI; the service does not.

### For whoever writes `system_watchdog`

A virtual estop is commanded by **watching `estop_sw`** on `/system_state`, not
by a service call, so the hardware and the reported state cannot disagree.

**What the arm reports is the truth about the drivers.** Do not assume the order
arrived; if the confirmation does not come back, that is an alarm.

**Which joints de-energise is firmware policy and must never travel as a ROS
message.** J2, J3 and J5 hold the arm against gravity, and a stale config that
dropped them would turn a safety stop into a fall. The wire carries *stop*, not
a list of joints.

**Losing the link mid-motion latches the estop.** That is a fault, not a state
change, so recovery goes through an explicit rearm.

**Permissions ship already combined with link health.** A node reads
`allow_jog` and obeys; it never has to cross "authorised" with "is the arm
reachable". The policy lives in one place.

**An alarm outranks an estop.** While one is active, requests are refused and
`rearm` redirects to `clear_alarm`. An estop is something somebody asked for; an
alarm is something the system detected, and clearing it without fixing the cause
would paper over the fault.

**Every alarm carries the way out.** `RaiseAlarm` may set `action`; when it does
not, the default for that cause is filled in from `ALARM_ACTIONS`. An alarm that
reaches the operator without a remedy is a machine that has stopped for reasons
of its own, which is the thing GRBL's numbered alarms exist to avoid.

**`clear_alarm` does not check that the cause is gone.** This node is not the
one watching for it and cannot know. It lets the arm out, and whatever raised
the alarm raises it again on its next check if the condition still holds — the
same self-correcting pattern GRBL uses for `$X`. An operator cannot talk their
way past a real fault, and this node never has to learn how to measure one.

## Alarms say what they DO

An alarm carries a **severity** as well as a cause, and it is the severity that
decides what happens. The categories are IEC 60204-1's.

```
NOTICE       shown and logged; nothing blocked, and the mode is NOT ALARM
BLOCK        start nothing new; what is running may finish
HALT         controlled stop NOW, power kept            (cat. 2)
DEENERGISE   power removed, rearm required              (cat. 0)
```

**The one that is missing matters most.** De-energising a gravity-loaded joint
to protect somebody can create the hazard it meant to prevent: the arm falls. A
lost encoder is serious for the machine and dangerous to nobody, so it stops the
arm and leaves it holding. Only the base going past its tipping point cuts
power, and only because holding position there is a fiction — the assembly is
going over on gravity and the motors are being back-driven.

**`SEVERITY_HALT` is numbered zero**, which looks like a mistake and is not: a
`uint8` defaults to 0, and a caller who forgets the field must end up stopping
the arm rather than silencing a fault. Compare through `SEVERITY_RANK`, never
with `<` and `>`.

**The worst standing alarm wins.** A lost encoder arriving after a routine-invalid
notice must not be softened by it.

A `NOTICE` does not put the system in `MODE_ALARM`. Reporting an alarm state for
something that blocks nothing would make the header lie, and teach an operator
that the alarm state means nothing in particular.

**A `NOTICE` is not latched either.** It is shown for as long as
`/active_alarms` carries its cause, and withdrawn on its own when the watchdog
stops listing it, with a line `notice withdrawn, its cause is gone (...)` in
the log and `base_mode` untouched. There is nothing to acknowledge in
something that blocked nothing, and latched it would leave `alarm_cause`
standing with severity `NOTICE` until somebody called `clear_alarm` -- after
every `move_group` restart, `link_manager: move_group closed, relaunching`
for the rest of the session. `HALT`, `BLOCK` and `DEENERGISE` stay latched
until `clear_alarm`, as above: the condition going away is not the operator
having seen it. A tilt raised as `NOTICE` is withdrawn like any other notice.
What a notice cannot withdraw is a latched system alarm it has covered: when
it repeats the cause (`link_manager`'s `ALARM_OTHER` on top of a `stopped
responding`) the severity reads `NOTICE`, and the system mark keeps the dead
node's alarm standing.

## If you are extending this

**To add a session state** (something like TEACH, entered deliberately): add the
constant to `SystemState.msg`, a branch in `_permissions`, an entry in
`MODE_NAMES` and `SOURCE_FOR_MODE`, and add it to `REQUESTABLE`.

**To add an execution state** (something the arm *does*): add the constant, an
`ACTIVITY_*` to `ExecutionState.msg`, a row in `ACTIVITY_MODE`, and publish it
from `motion_controller`. Do **not** add it to `REQUESTABLE` — that is the
distinction this node is built around.

**To add a state that ends by itself** (something like ARRIVED): add the
constant and a `MODE_NAMES` entry, decide its place in the precedence chain of
`_mode()`, and give it a branch in `_permissions()`. Do not add logging for it
anywhere but `_publish_state()`: a state whose end nobody calls is only visible
by comparing against `_last_mode` on the tick, and putting the detection in a
callback misses the moment the hold runs out.

**To add an alarm cause**: add the constant to `SystemState.msg`, a label to
`ALARM_NAMES` and a remedy to `ALARM_ACTIONS`. Detection belongs in
`system_watchdog`, not here — this node takes reports, it does not look for
faults.

**To change the QoS of a subscription**: read `test/test_estop_qos.py` first.
The two profiles are opposite for reasons that are invisible in the line being
edited, and the test exists to say so before the change is made rather than
after the arm moves with the stop engaged.

**To read the state from a new node**: subscribe to `/system_state` with
`TRANSIENT_LOCAL` durability, or you will miss the latched message and wait for
the next tick. Check `allow_*` rather than inferring anything from `mode`.

**Do not** call `~/raise_alarm` from a node that merely suspects something. The
intended flow is that nodes report symptoms to `system_watchdog`, which
validates, debounces and correlates them, and only then raises the alarm here.
