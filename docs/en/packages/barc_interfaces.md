> Spanish version: [../../es/packages/barc_interfaces.md](../../es/packages/barc_interfaces.md)

# barc_interfaces

The message, service and action definitions that BARC's application nodes speak
to one another. The package holds definitions only: no node, no logic. Every
application node depends on it, so they share one vocabulary and can be written
and tested apart. The firmware does not speak it; the firmware speaks
`arm_interfaces` (see [arm_interfaces](arm_interfaces.md)).

This page is the reader's index of that vocabulary: who publishes and who reads
each topic, who serves and who calls each service and action, and which message
sits inside which. Paths are relative to `projects/barc/ros2_ws/src/`, with
`file:line` of the call that creates the publisher, subscription, server or
client. Only topics, services and actions that carry a `barc_interfaces` type are
listed; the standard ones (`/joint_states`, `/tf_static`, `/robot_description`,
`/link_ok`, `/estop_button`, `std_srvs/Trigger` services and the like) are not.
Topic and service names with no leading slash resolve against the node's
namespace; in the default namespace `mode_manager/estop` is `/mode_manager/estop`.

Contents: [Topics](#topics), [Services](#services), [Actions](#actions),
[Messages that live inside other definitions](#messages-that-live-inside-other-definitions),
[Interfaces with no user](#interfaces-with-no-user), then the rules of the
vocabulary: [channels](#the-channels), [state](#the-state-is-reported-not-granted),
[health](#health-travels-two-ways), [the real arm's side](#the-real-arms-side),
[jog](#why-jog-is-a-topic-of-increments), [frames](#absolute-and-relative-are-the-same-field),
[modes](#modes-and-the-two-ways-to-stop), [the stop](#estop_latched-is-a-state),
[authorised_source](#authorised_source-says-less-than-its-name-suggests),
[frozen constants](#constants-that-are-defined-and-not-used),
[work spaces](#the-two-work-space-numbers-that-have-to-agree),
[the link](#the-link), [authority](#authority), [localisation](#localisation).

## Topics

QoS: "latched" is `KEEP_LAST 1`, `RELIABLE`, `TRANSIENT_LOCAL` on both ends
(`barc_utils/barc_utils/qos.py:39`; `barc_arm_control` builds the same profile
by hand at `arm_control_node.py:342`; `barc_gui` at `barc_gui/src/bridge.cpp:22`).
"depth N" is the default volatile profile of that depth. A late reader gets the
last sample of a latched topic and nothing of a volatile one. Files named only by
their last component are in the package of the node they describe, for example
`mode_manager_node.py` is `barc_mode_manager/barc_mode_manager/mode_manager_node.py`.

| Topic | Message | QoS | Publisher | Subscribers |
|---|---|---|---|---|
| `/system_state` | `SystemState` | latched | `mode_manager_node.py:398`; `barc_tool_sdk/barc_tool_sdk/check.py:121` (the SDK's check tool, to feed a tool) | `gamepad_driver_node.py:275`, `input_router_node.py:273`, `link_manager_node.py:296`, `motion_controller_node.py:427`, `system_watchdog_node.py:310`, `tool_manager_node.py:309`, `barc_tool_sdk/barc_tool_sdk/barc_tool.py:200`, `barc_tool_sdk/src/barc_tool.cpp:144`, `barc_gui/src/bridge.cpp:187` |
| `/execution_state` | `ExecutionState` | depth 10 | `motion_controller_node.py:447` | `mode_manager_node.py:401`, `link_manager_node.py:305` |
| `/jog_step` | `JogStep` | depth 10 | `input_router_node.py:256` | `motion_controller_node.py:431` |
| `/gamepad_driver/jog` (parameter `jog_topic`) | `JogStep` | depth 10 | `gamepad_driver_node.py:248` | `input_router_node.py:286` (one subscription per entry of its `jog_sources`) |
| `~/ui_jog` of `input_router` (the other default entry of `jog_sources`) | `JogStep` | depth 10 | none in this workspace | `input_router_node.py:286` |
| `/link_state` | `LinkState` | latched | `link_manager_node.py:289` | `input_router_node.py:283`, `mode_manager_node.py:420`, `system_watchdog_node.py:318`, `tool_manager_node.py:313`, `barc_gui/src/bridge.cpp:268` |
| `/active_alarms` | `ActiveAlarms` | latched | `system_watchdog_node.py:294` | `mode_manager_node.py:423`, `barc_gui/src/bridge.cpp:206` |
| `/arm_readiness` | `ArmReadiness` | latched | `arm_control_node.py:346` | `mode_manager_node.py:437`, `barc_gui/src/bridge.cpp:232` |
| `/arm_position` | `ArmPosition` | depth 10 | `mode_manager_node.py:450` | `barc_gui/src/bridge.cpp:193` |
| `/node_heartbeat` | `Heartbeat` | depth 10 | `barc_utils/barc_utils/heartbeat.py:74`, through the `Heartbeat` helper that ten nodes create: `arm_control_node.py:376`, `gamepad_driver_node.py:246`, `input_router_node.py:254`, `link_manager_node.py:291`, `mode_manager_node.py:455`, `motion_controller_node.py:588`, `routine_manager_node.py:398`, `system_watchdog_node.py:363`, `tool_manager_node.py:267`, `translator_node.py:121` | `system_watchdog_node.py:304` (depth 20), `link_manager_node.py:298` (depth 50), `barc_gui/src/bridge.cpp:251` (depth 20) |
| `/ui/event_log` | `EventLog` | depth 20 | `barc_utils/barc_utils/eventlog.py:56`, through the `EventLogger` helper that ten nodes create: `arm_control_node.py:375`, `gamepad_driver_node.py:256`, `input_router_node.py:257`, `link_manager_node.py:290`, `mode_manager_node.py:399`, `motion_controller_node.py:454`, `routine_manager_node.py:418`, `system_watchdog_node.py:290`, `tool_manager_node.py:271`, `translator_node.py:110` | `barc_gui/src/bridge.cpp:201` (depth 50) |
| `/playback_state` | `PlaybackState` | latched | `motion_controller_node.py:504` | `barc_gui/src/bridge.cpp:279` |
| `/routine_values` | `RoutineValues` | latched | `motion_controller_node.py:507` | `barc_gui/src/bridge.cpp:284` |
| `/routine_capture` | `RoutineCapture` | depth 10 | `motion_controller_node.py:449` | none in this workspace |
| `/routine_catalogue` | `RoutineCatalogue` | latched | `routine_manager_node.py:402` | `barc_gui/src/bridge.cpp:276` |
| `/teach_state` | `TeachState` | latched | `routine_manager_node.py:427` | `input_router_node.py:278`, `barc_gui/src/bridge.cpp:323` |
| `/tool_state` | `ToolState` | latched | `tool_manager_node.py:269` | `mode_manager_node.py:427`, `link_manager_node.py:302`, `routine_manager_node.py:416`, `barc_gui/src/bridge.cpp:315` |
| `/tool_library` | `ToolLibrary` | latched | `tool_manager_node.py:270` | `routine_manager_node.py:414`, `barc_gui/src/bridge.cpp:318` |
| `/controller_bindings` | `ControllerBindings` | latched | `gamepad_driver_node.py:254` | `barc_gui/src/bridge.cpp:292` |
| `<tool node>/state` (`~/state` in the tool) | `ExternalToolState` | latched | `barc_tool_sdk/barc_tool_sdk/barc_tool.py:193`, `barc_tool_sdk/src/barc_tool.cpp:131` | `barc_tool_manager/barc_tool_manager/external.py:90`, `barc_tool_sdk/barc_tool_sdk/check.py:119` |

19 rows. Notes on the table:

- `/link_ok` (Bool) is deliberately not latched: the watchdog republishes it
  every cycle from a volatile publisher, and a latched reader would be
  incompatible with it (`mode_manager_node.py:407`, `link_manager_node.py:295`).
  `/estop_button` (Bool) is latched for the opposite reason (`mode_manager_node.py:415`).
- `/node_heartbeat` and `/ui/event_log` are shared topics, one per system and not
  one per node, so a node added later is seen without anyone listing it.
- A routine's own signal topics (`SignalDecl`, `barc_motion_controller/barc_motion_controller/signals.py:132-136`)
  and the pad's signal buttons (`gamepad_driver_node.py:257`) are created from
  names in the routine file or the pad's profile and carry standard types, so
  they are not part of this vocabulary.

## Services

A service name below is `node/name`, as the callers write it. All servers are in
Python except where a file is named otherwise.

| Service | Type | Server | Callers |
|---|---|---|---|
| `mode_manager/set_mode` | `SetMode` | `mode_manager_node.py:429` | `input_router_node.py:323` |
| `mode_manager/set_reference_frame` | `SetReferenceFrame` | `mode_manager_node.py:430` | `input_router_node.py:325` |
| `mode_manager/set_work_space` | `SetWorkSpace` | `mode_manager_node.py:431` | `input_router_node.py:316` |
| `mode_manager/set_zero` | `SetZero` | `mode_manager_node.py:442` | `input_router_node.py:319`, `motion_controller_node.py:491` |
| `mode_manager/raise_alarm` | `RaiseAlarm` | `mode_manager_node.py:440` | `motion_controller_node.py:495`, `system_watchdog_node.py:324` |
| `mode_manager/set_driver` | `SetDriver` | `mode_manager_node.py:436` | `input_router_node.py:306` |
| `motion_controller/set_playback` | `SetPlayback` | `motion_controller_node.py:522` | `input_router_node.py:328` |
| `routine_manager/save_waypoint` | `SaveWaypoint` | `routine_manager_node.py:420` | `input_router_node.py:330` |
| `routine_manager/load_routine` | `LoadRoutine` | `routine_manager_node.py:421` | `motion_controller_node.py:486`, `barc_gui/src/bridge.cpp:287` |
| `routine_manager/list_routines` | `ListRoutines` | `routine_manager_node.py:422` | `input_router_node.py:332` |
| `routine_manager/edit_routine` | `EditRoutine` | `routine_manager_node.py:423` | `input_router_node.py:334` |
| `routine_manager/set_library_path` | `SetLibraryPath` | `routine_manager_node.py:424` | `input_router_node.py:336` |
| `routine_manager/teach` | `TeachCommand` | `routine_manager_node.py:426` | `input_router_node.py:341` |
| `tool_manager/command` | `ToolCommand` | `tool_manager_node.py:301` | `input_router_node.py:339`, `motion_controller_node.py:488` |
| `tool_manager/set_tool` | `SetTool` | `tool_manager_node.py:302` | `input_router_node.py:343` |
| `tool_manager/edit_tool` | `EditTool` | `tool_manager_node.py:303` | `input_router_node.py:345` |
| `input_router/ui_action` (parameter `action_service` in the GUI and the pad driver) | `TriggerAction` | `input_router_node.py:291` | `gamepad_driver_node.py:280`, `barc_gui/src/bridge.cpp:363` |
| `system_watchdog/simulate_arm_fault` | `SimulateFault` | `system_watchdog_node.py:356`, only while the arm's faults are simulated | none in this workspace |
| `arm_control/set_drives` | `SetDrives` | `arm_control_node.py:384` | `system_watchdog_node.py:333` |
| `arm_control/zero_joint` | `ZeroJoint` | `arm_control_node.py:393` | `input_router_node.py:308` |
| `arm_control/set_control_mode` | `SetControlMode` | `arm_control_node.py:395` | `input_router_node.py:310` |
| `barc_translator/translate` (parameter `translate_service` in the GUI) | `Translate` | `translator_node.py:119` | `barc_gui/src/bridge.cpp:365` |
| `link_manager/set_port` and `link_manager/rescan` | `SetPort` | `link_manager_node.py:308` (`set_port`), `link_manager_node.py:310` (`rescan`) | `input_router_node.py:354` (`set_port`), `input_router_node.py:358` (`rescan`) |

23 rows, one per `.srv` file. `mode_manager/estop`, `rearm`, `enable`, `disable`,
`homed`, `clear_alarm`, `clear_zero`, `link_manager/disconnect` and `reset_world`
are `std_srvs/Trigger` services and are not part of this package.

Everything a screen or the pad asks goes through one door,
`input_router/ui_action` (`TriggerAction`: an action name and an optional
argument). `input_router` is the only caller of most of the services above, which
is what keeps "who commanded the arm" answerable with one node.

## Actions

| Action | Type | Server | Clients |
|---|---|---|---|
| `move_to_position` | `MoveToPosition` | `motion_controller_node.py:510` | `input_router_node.py:378` |
| `execute_routine` | `ExecuteRoutine` | `motion_controller_node.py:516` | `input_router_node.py:376` |
| `<tool node>/execute` (`~/execute` in the tool) | `ToolAction` | `barc_tool_sdk/barc_tool_sdk/barc_tool.py:194`, `barc_tool_sdk/src/barc_tool.cpp:135` | `barc_tool_manager/barc_tool_manager/external.py:88`, `barc_tool_sdk/barc_tool_sdk/check.py:122` |

3 rows, one per `.action` file.

## Messages that live inside other definitions

These have no topic of their own. The right column is where each one is a field.

| Message | Contained in |
|---|---|
| `Alarm` | `ActiveAlarms` |
| `ControllerBinding` | `ControllerBindings` |
| `LinkOption` | `LinkPort` |
| `LinkPort` | `LinkState` (`ports`, three entries) |
| `NamedValue` | `ExternalToolState`, `ToolState` (`last_values`, `values`), `ToolCommand.srv` response, `ToolAction.action` result |
| `RoutineStep` | `TeachState`, `LoadRoutine.srv` response, `EditRoutine.srv` request, `TeachCommand.srv` request |
| `RoutineSummary` | `RoutineCatalogue`, `ListRoutines.srv`, `LoadRoutine.srv`, `EditRoutine.srv` (responses) |
| `RoutineValue` | `RoutineValues` |
| `SignalDecl`, `VariableDecl`, `WatchDecl` | `LoadRoutine.srv` response |
| `ToolArg` | `ToolEntry`, `ToolState` (`action_args`) |
| `ToolChannel` | `ToolState` (`channels`) |
| `ToolEntry` | `ToolLibrary` |
| `Waypoint` | `RoutineStep` (`point`), `SaveWaypoint.srv` response |
| `WorkZero` | `LoadRoutine.srv` response |

A few messages that have a topic are also fields elsewhere: `PlaybackState` in
the feedback of `ExecuteRoutine.action`, and `ToolState` in the response of
`SetTool.srv`.

## Interfaces with no user

Every one of the 34 messages, 23 services and 3 actions has a publisher,
subscriber, server, client or container above. Three loose ends, none of them a
whole file unused:

- `RoutineCapture` is published and nothing in this workspace subscribes to it.
- `SimulateFault` is served and nothing in this workspace calls it; it is meant
  for a person at a terminal.
- `~/ui_jog` is one of `input_router`'s default `jog_sources`, and nothing in
  this workspace publishes it.

## The channels

Motion reaches the arm through channels kept apart, because a destination and
an increment are not the same kind of request.

| Channel | Carrier | Used for |
|---------|---------|----------|
| Goals | `MoveToPosition` action | one destination: joints, pose or a stored waypoint |
| Jog | `JogStep` topic | small increments while an operator holds a direction |
| Routines | `ExecuteRoutine` action, `SetPlayback` service | play back a stored routine, with transport controls |
| Commands | services | mode, reference frame, work space, teaching, routines, tools |
| State | `SystemState`, `ExecutionState`, `PlaybackState`, `ToolState`, `EventLog` | what is allowed, what is happening |
| Health | `Heartbeat`, `Alarm`, `ActiveAlarms`; the arm's `ArmFault` is in `arm_interfaces` | who is alive, and what the arm says is wrong |
| The real arm | `ArmReadiness`, `SetDrives`, `SetDriver`, `ZeroJoint`, `SetControlMode` | whether it may be armed, its drivers, one encoder's zero, each joint's control mode |
| Input | `ControllerBindings` | what each control on a peripheral does right now |
| External tools | `ToolAction` action, `ExternalToolState` topic | BARC asking a tool's own node for an action, and the node saying how it is (see `config/tools/README.md`, "External tools") |

A goal is planned, executed and reported on. A jog is throwaway: no plan, no
result, and losing one is invisible. Folding them together would give both a
cancellation policy and a latency budget that suits neither.

## The state is reported, not granted

`SystemState.mode` is what the arm is doing, not a permission handed out in
advance: `Idle`, `Run` and `Jog` on a CNC, not a mode an operator selects.
`ExecutionState` is how it gets there: `motion_controller` publishes what it is
executing, because it is the only node that can know, and the reported state
follows.

`base_mode` is what the system returns to when that ends. Read that, not
`mode`, to decide what to show: jogging inside a teaching session reports `JOG`
for as long as the arm moves, and an interface keyed on `mode` would tear its
teach panel down on every nudge of the stick.

## Health travels two ways

`Heartbeat` is about the software: it is the only way to tell an idle node from a
wedged one, since both are alive in `ps`. It is also the channel by which nodes
report symptoms: they report, `system_watchdog` judges, `mode_manager` is told.

`arm_interfaces/ArmFault` is about the machine, and it carries the name of a
fault rather than the measurement behind it. The thresholds are firmware policy:
the firmware holds the sensor and has to act whether or not ROS is listening, so
a tilt limit in a ROS parameter would be a second opinion that is wrong exactly
when it matters. `ArmFault` has fixed sizes (a fault number and a joint number,
no header and no strings) because the firmware compiles `arm_interfaces` and
nothing else; `system_watchdog` writes the words.

## The real arm's side

The firmware speaks only `arm_interfaces`. What BARC's own nodes say to each
other about the arm is in this package, so that a new service for the GUI never
means a reflash.

| Definition | Between | What it carries |
|---|---|---|
| `ArmReadiness` | `arm_control` to `mode_manager` and the GUI, `/arm_readiness`, latched | whether the real arm may be armed and why not: who the firmware is, its contract version against this BARC's, the failing checks of the arming checklist by name, the drivers energised |
| `SetDrives` | `system_watchdog` to `arm_control` `~/set_drives` | which drivers are on, a mask (63 all, 0 none) |
| `SetDriver` | `input_router` (the door's `set_driver`) to `mode_manager` `~/set_driver` | one driver on or off by hand, armed or disarmed; `joint` 0 is every driver |
| `ZeroJoint` | `input_router` (the door's `zero_joint`) to `arm_control` `~/zero_joint` | one encoder's zero, with the arm disarmed; answered with the firmware's result |
| `SetControlMode` | `input_router` (the door's `control_mode`) to `arm_control` `~/set_control_mode` | each joint open or closed loop, a mask (bit j set: joint j+1 closed; contract version 3), saved in the board's flash; answered with the firmware's result |

`SystemState` carries the drivers too: `drives`, the mask ordered on (63 armed,
0 disarmed, another after one was changed by hand); `drivers_by_hand`, true from
a `SetDriver` until the next arming; and `rearm_due`, true when a stop was
released on an arm that was armed. Released, the arm stays DISABLED and its next
arming is called the rearm on screen. `SimulateFault.joint` is a number (1 to 6,
0 for none), as `ArmFault` carries it.

## Why jog is a topic of increments

A velocity command has to be kept alive: if the link drops, the arm keeps moving
until a watchdog notices. An increment carries no state to keep alive: if the
next message never arrives, the arm stops where it is. Sent fast enough, a run
of small steps reads as continuous motion.

`motion_controller` discards steps that arrive while one is still running
(`barc_motion_controller/barc_motion_controller/jog.py:7`, `:84`). Queueing them
would keep the arm moving after the stick is released.

## Absolute and relative are the same field

`JogStep.header.frame_id` and `MoveToPosition.pose.header.frame_id` select the
reference frame:

- `base_link`: absolute, aligned with the world.
- `tcp`: relative, along the axes of whatever tool is fitted (the flange's,
  `end_efector`, when there is none). The names come from the `tip_frame` and
  `flange_frame` parameters of `motion_controller` (`motion_controller_node.py:181`, `:184`).

TF does the conversion, so fitting a different tool changes how the sticks
behave without touching a node. `SetReferenceFrame` is how an operator picks it.

## Modes, and the two ways to stop

```
IDLE         the base state: holding position, all three kinds of work on offer
JOG          incremental steps, bounded by the operator's gesture
MOVE         single destinations, the arm travels on its own
AUTO         a stored routine is running
TEACH        the one session state: asked for, and left, deliberately

ARRIVED      the last goal got there       a short hold, then IDLE
UNREACHABLE  the last goal did not         a short hold, then IDLE

ESTOP        a stop somebody ASKED for     -> rearm
ALARM        a fault the system DETECTED   -> clear_alarm

NO_PORT      nobody chose a port           -> choose one and open it
DISCONNECTED the chosen port does not answer
TOOL_CHANGE  the planner does not have the fitted tool's TCP yet  -> wait
DISABLED     the arm is not armed (drives_enabled false)
```

IDLE authorises everything; it is the state work starts from, not a state where
nothing may happen. What refuses work is a stop, a blocking alarm, a dead link, a
tool change, a disarmed arm, or one of the two holds.

`TOOL_CHANGE` lasts from the moment the fitted tool's TCP differs from the one the
planner plans for until `ExecutionState.model` comes back `MODEL_OK` with
`model_tcp` equal to the new one (`barc_mode_manager/barc_mode_manager/tool_change.py:112`),
a few seconds while `move_group` is relaunched. It authorises nothing, because a
goal planned meanwhile would put the old tool's working point where the new one
was asked for.

JOG and MOVE are separate because their risk differs: in jog the arm moves only
while the gesture is held, so travel is bounded by the operator's hand; in move
it is given a destination and goes there on its own.

`ARRIVED` and `UNREACHABLE` are the end of a goal, held for `arrival_hold` and
`unreachable_hold` (1.5 s each by default, `mode_manager_node.py:203`, `:209`) so
that it can be read. They authorise nothing while they last, which is what makes
the sign true rather than decorative. `UNREACHABLE` is a warning and not a fault:
`alarm_cause` stays `ALARM_NONE`, and `ExecutionState.last_end` is what tells the
two ends apart.

`ESTOP` and `ALARM` differ in who called them. A stop was requested, so rearming
is the operator's decision. An alarm means something is wrong, and clearing it
without fixing the cause would paper over the fault, so whatever detected it
raises it again on the next check. While a blocking alarm stands, `rearm` is
refused and points to `clear_alarm`, with one exception: an encoder mismatch,
which comes from the stop itself and is cleared by the stop's release
(`barc_mode_manager/barc_mode_manager/estop.py:139-144`). A `NOTICE` does not
count as blocking (`alarms.py:93`).

`SetPlayback`'s STOP is not an estop. It is an operating decision: end this
routine, decelerate normally, go back to idle. Routing the everyday stop through
the emergency path would have the operator rearming several times a day, and a
rearm that happens routinely stops meaning anything.

## estop_latched is a state

`SystemState` carries three booleans about the stop. The first is not derived
from the other two.

| field | what it is | what clears it |
|---|---|---|
| `estop_latched` | the stop itself | the button's release, when the button holds it; `rearm` for a virtual stop, refused while `estop_hw` is true |
| `estop_hw` | the physical button, mirrored from the arm | releasing the button, which releases the stop too. ROS never writes it |
| `estop_sw` | asked for from a screen or the pendant; ignored while the button is down | `rearm`, including a `rearm` that then refuses; the button pressed (it takes command) |

Each stop is released by its own means: the button by releasing it, the virtual
stop by `rearm` (the strip's "Liberar paro"). Pressed while a virtual stop
holds, the button takes command, and a virtual stop asked for while the button is
down is ignored. Released, the arm stays DISABLED (J2, J3 and J5 hold it): nothing
restarts, and arming it again (the rearm: the check, every driver on, the first
HOME) is the operator's deliberate act, which is what ISO 13850 asks of the
reset.

`rearm` while the button is still down refuses and clears `estop_sw` on the way
out, then says "the physical stop is still engaged: release the emergency
button on the arm" (`estop.py:162-167`). A screen that could clear a physical
latch would report a ready machine with the mushroom pressed. Read
`estop_latched`: it is the one that answers "may the arm move".

## authorised_source says less than its name suggests

It carries the kind of source the current state implies, looked up in
`SOURCE_FOR_MODE` (`barc_mode_manager/barc_mode_manager/system_state.py:26`). JOG,
MOVE and TEACH map to `SOURCE_GUI`, AUTO to `SOURCE_ROUTINE`, and every other
state to `SOURCE_NONE`. A jog done with the pendant therefore travels as
`SOURCE_GUI`, and `SOURCE_JOY` is emitted by nobody in this workspace.

The arbitration between the pendant and the screen is real and lives in
`input_router._claim` (`barc_input_router/barc_input_router/jog.py:62`): last
active source wins, and holds the arm for `owner_hold` (0.5 s by default,
`input_router_node.py:163`) after its last step. It is applied to jog only and
never leaves that node. `TriggerAction` has no origin field, so every action
arriving through `~/ui_action` is one claimant, pendant buttons included.

Nothing reads `authorised_source`. Treat it as reserved: making it true means
giving requests an origin and having `input_router` publish who holds the arm.

## Constants that are defined and not used

A frozen constant keeps its number, so nothing recycles the value.

| Frozen | What happens to it |
|---|---|
| `JogStep.SPACE_CYLINDRICAL`, `SPACE_SPHERICAL` | `motion_controller` refuses the step (`jog_targets.py:81`); the pad's `space_next` cycles only cartesian and joint (`barc_gamepad_driver/barc_gamepad_driver/settings.py:24-28`) |
| `Waypoint.COORD_CYLINDRICAL`, `COORD_SPHERICAL` | a routine holding one is refused when it loads (`barc_motion_controller/barc_motion_controller/routine_loading.py:176`, `:199-207`) |
| `MoveToPosition.COORD_CYLINDRICAL`, `COORD_SPHERICAL` | `motion_controller` refuses the goal as an unknown coordinate system (`goals.py:179`) |
| `MoveToPosition.PATH_CIRC` | disabled in `barc_gui` (`barc_gui/src/tabs.cpp:697`), refused by `input_router` (`goals.py:295-297`) and by `motion_controller` (`goals.py:192-196`) on single goals; the arcs of a routine are still flown (`runs.py:210`) |

The curvilinear systems are frozen because three coordinate systems in every
layer triple the cost of each change; the single-goal arc because from the rest
posture the wrist is singular and no arc leaves it.

## The two work-space numbers that have to agree

`SystemState.WORK_SPACES` is 3, and the last field of the same file is
`bool[3] work_space_set`. The 3 is written twice, because a `.msg` array size
cannot take a constant, and nothing checks it at build time or at run time.
Raising one alone gives a space that can be selected and whose "is it marked"
does not fit in the array, and a screen reading it goes off the end. They move
together or not at all.

## The link

The program reaches the arm through one of three ports: the simulator, USB and
WiFi. Which one is in force is decided at run time, from the port selector, not
by which repository or launcher was used. `link_manager` is the node that starts
and stops a port's stack (Gazebo, or the micro-ROS agent).

| Definition | What it is |
|---|---|
| `LinkState` | the port in force, how far the connection has got, and which session (connection) this is. Published by `link_manager` on `/link_state`, latched |
| `LinkPort` | what one port offers on this machine: whether it can open at all, its list of options, the default, a help line and, for the simulator, the worlds folder |
| `LinkOption` | one entry of that list: `value` to send back, `text` to show, whether it is available and why not, and `signal_dbm` (0 = not known) |
| `SetPort` | `~/set_port` (open `port` with `option`; empty = the default) and `~/rescan` (the same shape, `option` empty). Answers `success` and `message` like every other service here |

Closing is not `SetPort` with `PORT_NONE`: it is `link_manager/disconnect`, a
separate `Trigger`, for the same reason estop and rearm are two services and not
a toggle: a network retry must never close the port it meant to open.

The selector has two levels: by where (the port) and to what (the option: a
world file, a serial device, the network this PC is on). The second level is
filled with what `link_manager` found on this machine and travels as data, so the
screen draws the list it is given and sends back `value`, never `text`. Nothing is
typed: no path, no IP, no baud rate.

| `port` | Value | Index in `ports` |
|---|---|---|
| `PORT_NONE` | 0 | none |
| `SIM` | 1 | 0 |
| `USB` | 2 | 1 |
| `WIFI` | 3 | 2 |

| `phase` | Value | Meaning |
|---|---|---|
| `PHASE_NO_PORT` | 0 | nobody chose a port. Not a failure |
| `PHASE_CONNECTING` | 1 | the port's stack is coming up, or waiting for the arm; or a start that did not come up is being raised again (`attempt`) |
| `PHASE_CONNECTED` | 2 | stack up and `/link_ok` true |
| `PHASE_LINK_LOST` | 3 | was connected, lost it, retrying through the same port (`attempt`) |
| `PHASE_DISCONNECTING` | 4 | closing; `port` is already `PORT_NONE` and `detail` names the port |
| `PHASE_FAILED` | 5 | the active attempt gave up; the stack is left up, so a late session still counts |

`max_attempts` is `link_manager`'s parameter of the same name
(`link_manager_node.py:187`), so "attempt N of M" in `LINK_LOST`, and in a start
raised again, carries the real M. `active_option` is the option already resolved:
a port opened with the default says which one, not an empty string. It is empty
only with no port, and for a stack adopted at birth, whose option nobody told
`link_manager`.

`port` is `PORT_NONE` during `DISCONNECTING` on purpose: the decision to leave the
port is taken when Close is pressed, so closing reads as "no port, closing X", not
as disconnected.

One connection is one session. `session` is 0 until the first connection and
`link_manager` adds 1 every time the phase reaches `CONNECTED`
(`barc_link_manager/barc_link_manager/reporting.py:67-70`). The nodes that are not
restarted with the port keep state derived from time across connections (a tf
buffer, the last joints seen), and a new port is a new clock under them. A node
that sees `session` change empties what depends on time and keeps what is a
decision: the stop latch, the base mode, the work zeros, the tool, the routine
library (`mode_manager` does so at `barc_mode_manager/barc_mode_manager/link.py:108-113`).
Compare for a change, not for growth: a `link_manager` that restarts counts from 0
again.

### Why SystemState has two link modes

```
NO_PORT       nobody chose a port             -> choose one and open it
DISCONNECTED  the chosen port does not answer -> wait, fix the cable, or
                                                 close it and try another
```

There are two situations with no arm, and they are two modes rather than one with
two texts for the same reason `ESTOP` and `ALARM` are two: what sets them apart is
who caused it and what the way out is. `mode_manager` derives them from
`/link_state` (`barc_mode_manager/barc_mode_manager/link.py:36-52`); nobody selects
them. No `/link_state` received yet, or `port` none, is `NO_PORT`; a port set with
any phase other than `CONNECTED` is `DISCONNECTED`. They outrank everything,
`ALARM` and `ESTOP` included: with no link nothing is known about the arm. The
latch and the alarm survive underneath and reappear on reconnection;
`status_message` says so meanwhile. `/link_ok` stays the safety net underneath,
independent of `link_manager`.

## Authority

`SystemState` is published by `mode_manager` and is the single source of truth for
what the system accepts right now. `mode_manager` authorises but never commands:
`motion_controller` is the only node that turns an allowed request into movement,
and `routine_manager` only stores and serves.

## Localisation

Every text field (`message`, `detail`, `status_message`, `alarm_detail`,
`alarm_action`, `EventLog.text`) travels in English, exactly as the emitting node
wrote it. An interface that shows another language asks `barc_translator`
(`Translate`), which matches that text; in this workspace the caller is the GUI.
Numeric `error_code` fields stay machine-readable so a caller can branch on the
failure without parsing text.

## Files

Every definition is listed in `CMakeLists.txt`; a definition that is not
generated does not exist, and the failure is a missing import at run time rather
than a build error.

| Folder | Count | Definitions |
|---|---|---|
| `msg/` | 34 | ActiveAlarms, Alarm, ArmPosition, ArmReadiness, ControllerBinding, ControllerBindings, EventLog, ExecutionState, ExternalToolState, Heartbeat, JogStep, LinkOption, LinkPort, LinkState, NamedValue, PlaybackState, RoutineCapture, RoutineCatalogue, RoutineStep, RoutineSummary, RoutineValue, RoutineValues, SignalDecl, SystemState, TeachState, ToolArg, ToolChannel, ToolEntry, ToolLibrary, ToolState, VariableDecl, WatchDecl, Waypoint, WorkZero |
| `srv/` | 23 | EditRoutine, EditTool, ListRoutines, LoadRoutine, RaiseAlarm, SaveWaypoint, SetControlMode, SetDriver, SetDrives, SetLibraryPath, SetMode, SetPlayback, SetPort, SetReferenceFrame, SetTool, SetWorkSpace, SetZero, SimulateFault, TeachCommand, ToolCommand, Translate, TriggerAction, ZeroJoint |
| `action/` | 3 | ExecuteRoutine, MoveToPosition, ToolAction |
