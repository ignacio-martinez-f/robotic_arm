> Spanish version: [../../es/packages/barc_input_router.md](../../es/packages/barc_input_router.md)
> Both files have the same structure; change them together.

# barc_input_router

**The door every operator command comes through.** It is the one place where a
request becomes a system action, whoever is asking. A GUI, a gamepad, a touch
panel, a script: all of them ask here, and nothing downstream learns which it
was.

## Files of the package

The package folder is `projects/barc/ros2_ws/src/barc_input_router/`, and the
Python module is `barc_input_router/` inside it. The node class `InputRouter` is
gathered from partial classes (mixins), one per responsibility. They share the
state of one object, and each lists in its module docstring the node attributes
it reads and writes. The wiring (`__init__`) stays in the node file.

| File | Responsibility |
|------|----------------|
| `input_router_node.py` | The map of the node: header, imports, the `InputRouter` class that gathers the mixins, its wiring (`__init__`: every parameter, publisher, subscription, service, client and action client) and `main`. |
| `arguments.py` | Pure, no ROS node. Reads the operator's argument strings: the degree-to-radian constant `DEG`, joint numbers (`jN`), the control-mode mask (`closed:...`) and the tool request (`action[:value]`). |
| `readings.py` (`ReadingsMixin`) | What is stored from the system's topics: `/system_state`, `/link_state`, `/joint_states` and the joint limits read from `/robot_description`. |
| `door.py` (`DoorMixin`) | The door itself: `~/ui_action`, dispatch by name, the refusal before a motion, and the fire-and-report service call. Holds `SELF_LOGGING_CLIENTS`, `REFUSED_IN_MODE` and `REFUSED_IN_PHASE`. |
| `jog.py` (`JogMixin`) | Jogging: the peripheral jog topics, who holds the arm, the discrete presses, the jog's frame and the step size. |
| `estop.py` (`EstopMixin`) | The stop and the alarms: engage, release, the simulated button, clear alarm. |
| `work_spaces.py` (`WorkSpacesMixin`) | Work spaces, zeros and reference frames. |
| `routines.py` (`RoutinesMixin`) | Teaching from the pad (the TEACH toggle and numbered points) and running stored routines, including playback. |
| `goals.py` (`GoalsMixin`) | Goals: one joint, HOME, a taught point, a point written as numbers, and the joint-goal helper `_send_joints`. |
| `drives.py` (`DrivesMixin`) | The drives: the power-on protocol, drivers by hand, the encoder zero, the control mode and DISABLE. Holds `ENABLE_STATE_WAIT` and `ENABLE_STATE_POLL`. |
| `teach_session.py` (`TeachSessionMixin`) | The teaching session on `routine_manager`'s draft. |
| `tool.py` (`ToolMixin`) | The tool by hand and the tool library. |
| `port.py` (`PortMixin`) | The port: open, close, rescan and reset the world. Holds `PORT_BY_WORD`. |
| `commands.py` | Loads, checks and formats the command catalogue for a terminal. It is also run as a script by `barc_cmd.sh`, so its path is a boundary. |
| `config/commands.yaml` | The command catalogue every console's help reads. |
| `launch/input_router.launch.py` | Launch file for the router alone; takes `teach_routine`. |
| `test/` | Tests of the arguments (`test_arguments.py`), of the catalogue (`test_commands.py`), of DISABLE (`test_disable.py`), of the refusals at the door (`test_door_refusals.py`), of the rearm by hand (`test_rearm_by_hand.py`), and the flake8 check (`test_flake8.py`). |

Which module holds each action is in *The vocabulary* below.

## Why one door

Two interfaces that could each move the arm are **two hands on it**, and the
arbitration between them has to live somewhere. Here it can be decided; spread
across the peripherals it cannot.

It is also what keeps the input layer replaceable. This node knows how to ask
`mode_manager`, `motion_controller`, `routine_manager`, `tool_manager` and
`link_manager` for things; **no peripheral does**. Adding one is writing
something that calls `~/ui_action`.

The gamepad is a separate node, `gamepad_driver`, not part of this one, so the
pad is a peer with no privilege a GUI does not also have. Inside, it would be a
resident and a screen a visitor, and the next peripheral would have to pick
which of the two to imitate. That split is what makes this a door rather than a
house with a side entrance.

## Commands through the door, data through topics

**Only commands come through here.** Reading cannot put two hands on the arm,
and proxying every read would make this a bottleneck coupled to every data shape
in the system.

```
COMMANDS   ~/ui_action  and the jog topics
DATA       /system_state, /routine_catalogue, /tool_state,
           /playback_state, /controller_bindings, /ui/event_log
```

An interface subscribes to those directly and stays current, instead of polling
and being a little behind.

## Interfaces

### Publishes
| Topic | Type | Notes |
|-------|------|-------|
| `/jog_step` | `barc_interfaces/JogStep` | The one channel `motion_controller` jogs from, whichever source the increment came from. |
| `/ui/event_log` | `barc_interfaces/EventLog` | Where a refused action says why. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | From `barc_utils.heartbeat`. |

### Subscribes
| Topic | Type | Notes |
|-------|------|-------|
| `/system_state` | `barc_interfaces/SystemState` | **Latched.** Gates what may be asked for. |
| `/link_state` | `barc_interfaces/LinkState` | **Latched.** Whether there is a port, and an arm answering through it, before anything that moves is sent. |
| `/teach_state` | `barc_interfaces/TeachState` | **Latched.** The teaching session kept by `routine_manager`; read only to know which step the cursor is on and whether a draft is open. |
| `/joint_states` | `sensor_msgs/JointState` | Where the joints are, so `joint` moves one and leaves the others alone. |
| `/robot_description` | `std_msgs/String` | **Latched.** Joint limits, read from the same model the planner uses. |
| every topic in `jog_sources` | `barc_interfaces/JogStep` | One per peripheral asking for an increment. |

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

These are the 28 entries of `self._cli`, plus the two action clients. The label
is the key in `self._cli`; it is what a refusal is logged under.

| Label | Service | Type |
|-------|---------|------|
| `estop` | `mode_manager/estop` | `std_srvs/Trigger` |
| `rearm` | `mode_manager/rearm` | `std_srvs/Trigger` |
| `enable` | `mode_manager/enable` | `std_srvs/Trigger` |
| `disable` | `mode_manager/disable` | `std_srvs/Trigger` |
| `homed` | `mode_manager/homed` | `std_srvs/Trigger` |
| `set_driver` | `mode_manager/set_driver` | `barc_interfaces/SetDriver` |
| `clear_alarm` | `mode_manager/clear_alarm` | `std_srvs/Trigger` |
| `set_work_space` | `mode_manager/set_work_space` | `barc_interfaces/SetWorkSpace` |
| `set_zero` | `mode_manager/set_zero` | `barc_interfaces/SetZero` |
| `clear_zero` | `mode_manager/clear_zero` | `std_srvs/Trigger` |
| `set_mode` | `mode_manager/set_mode` | `barc_interfaces/SetMode` |
| `set_frame` | `mode_manager/set_reference_frame` | `barc_interfaces/SetReferenceFrame` |
| `zero_joint` | `arm_control/zero_joint` | `barc_interfaces/ZeroJoint` |
| `control_mode` | `arm_control/set_control_mode` | `barc_interfaces/SetControlMode` |
| `playback` | `motion_controller/set_playback` | `barc_interfaces/SetPlayback` |
| `save` | `routine_manager/save_waypoint` | `barc_interfaces/SaveWaypoint` |
| `list` | `routine_manager/list_routines` | `barc_interfaces/ListRoutines` |
| `edit` | `routine_manager/edit_routine` | `barc_interfaces/EditRoutine` |
| `library` | `routine_manager/set_library_path` | `barc_interfaces/SetLibraryPath` |
| `teach` | `routine_manager/teach` | `barc_interfaces/TeachCommand` |
| `tool` | `tool_manager/command` | `barc_interfaces/ToolCommand` |
| `set_tool` | `tool_manager/set_tool` | `barc_interfaces/SetTool` |
| `tool_edit` | `tool_manager/edit_tool` | `barc_interfaces/EditTool` |
| `sim_button` | `system_watchdog/simulate_estop_button` | `std_srvs/SetBool` |
| `link_set_port` | `link_manager/set_port` | `barc_interfaces/SetPort` |
| `link_disconnect` | `link_manager/disconnect` | `std_srvs/Trigger` |
| `link_rescan` | `link_manager/rescan` | `barc_interfaces/SetPort` |
| `link_reset_world` | `link_manager/reset_world` | `std_srvs/Trigger` |

| Action | Type | Server |
|--------|------|--------|
| `move_to_position` | `barc_interfaces/MoveToPosition` | `motion_controller` |
| `execute_routine` | `barc_interfaces/ExecuteRoutine` | `motion_controller` |

### Every client is asked for by relative name

`move_to_position` and `execute_routine` are the two long-running things the arm
does, so they are actions and not services. Both clients are created **without a
leading slash**, because `motion_controller` creates both servers with relative
names too: a relative name resolves against the node's own namespace, so the two
sides travel together the day the application layer is launched inside one to
hold two arms. Absolute, the servers would move under the namespace and these
clients would stay pointing at the root: nothing raises, and the symptom is
actions that never answer. In the default namespace they are `/move_to_position`
and `/execute_routine`.

**The service clients in `self._cli` are relative too**: `mode_manager/estop`,
not `/mode_manager/estop`, so the whole layer moves together under a namespace.
The servers match: `mode_manager`, for one, declares each of these with a
**private** name (`~/estop` and the rest), which under a namespace `/arm1`
becomes `/arm1/mode_manager/estop` on its own.

**`set_zero` marks where the TCP IS**, as a rule: the zero lands on the same
transform chain the planner uses. Its argument carries *which axes* (`x`, `y`,
`z` or any combination, empty for all three), so a real part can be zeroed one
face at a time; `rot` takes the TCP's orientation as the zero's axes, and
`space:N` marks a space other than the active one. The one way to give a zero as
numbers is `at:`, in BPos (mm in `base_link`, `rpy:` in degrees), for a zero that
comes from a drawing. Who reads the tip, and who publishes the result for
everyone, is `mode_manager`.

**Goals and the jog go in the active space's TF frame** (`machine_zero` or
`work_N`, from `SystemState.work_frame`), not as sums done here: a `move` is sent
with that frame in its header and `motion_controller` resolves it, axes included.
With the tool frame chosen, goals and jogs are relative to the TCP and no work
space is involved.

## The vocabulary

Dispatch is by method name: `_run` looks `goto` up as `_act_goto`. So the
actions below **are** the code, the two cannot drift apart, and an unknown
action fails by name instead of doing nothing at all. What is not an action is
something a peripheral cannot do, and would therefore have to reach around this
node to do, which is the one thing that must not happen. When something is
missing, the fix is a new action here, not a client somewhere else.

How each one is written and a one-line summary, in English and Spanish, are in
`config/commands.yaml`, the **command catalogue** every console's help reads
(`barc_cmd.sh help`, the interface's `/help`); `commands.py` loads, checks and
formats it for a terminal. It describes the vocabulary and does not define it.
`test_commands.py` fails if an `_act_*` method has no entry in the `door` section,
if an entry has no method, and if `docs/en/barc/terminal.md` has no row for one.

There are **56** actions (56 `_act_*` methods, 56 `door` entries). The argument
is always one string, because that is what `TriggerAction` carries and what a
YAML binding in a pad profile can hold; hence the `:`-separated forms below
rather than typed fields. The module column says where each group lives.

| Area | Actions | Module |
|------|---------|--------|
| Stop and alarms | `estop`, `estop_button`, `clear_alarm` | `estop.py` |
| Drives | `enable`, `disable`, `set_driver`, `zero_joint`, `control_mode` | `drives.py` |
| Work spaces and frames | `set_work_space`, `work_space_next`, `work_space_prev`, `set_zero`, `clear_zero`, `set_frame`, `frame_next` | `work_spaces.py` |
| Jogging | `jog`, `set_jog_step` | `jog.py` |
| Goals | `joint`, `move`, `goto`, `home` | `goals.py` |
| Routines and pad teaching | `teach_toggle`, `save_point`, `run_routine`, `routine_edit`, `set_library`, `play`, `pause`, `stop` | `routines.py` |
| The teaching session | `teach_start`, `teach_resume`, `teach_finish`, `teach_discard`, `teach_save`, `teach_reteach`, `teach_delete`, `teach_move`, `teach_cursor`, `teach_cursor_next`, `teach_cursor_prev`, `teach_update`, `teach_blend`, `teach_step_next`, `teach_step_prev`, `teach_goto`, `teach_tool` | `teach_session.py` |
| The tool | `tool`, `tool_set`, `tool_save`, `tool_delete`, `tool_save_action`, `set_tool` | `tool.py` |
| The port | `connect`, `disconnect`, `rescan`, `reset_world` | `port.py` |

`stop` is the playback stop, in `routines.py`; the emergency stop is `estop`.

### Stopping and drives
| Action | Argument | Asks for |
|--------|----------|----------|
| `estop` | none | Engage the stop, or release it if something is already latched (`mode_manager/rearm`). Released, the arm stays disarmed; `enable` arms it again. With the physical button down it refuses and says so. |
| `estop_button` | `0`/`1`, or empty to toggle | Press or release the **simulated** physical mushroom, through `system_watchdog`. |
| `clear_alarm` | none | `mode_manager/clear_alarm`. |
| `enable` | none | The arming, and the rearm after a stop or after drivers set by hand (one protocol): `mode_manager/enable`, then, as soon as `/system_state` says the drives are on, the first HOME: `home_position` sent unplanned (`MoveToPosition.unplanned`), whose end calls `mode_manager/homed`. `home` does the same while `homed` is false. Answers "already enabled" when the drives are on and none was set by hand. |
| `disable` | none | From IDLE only: a joint goal to `rest_position`, and at its end `mode_manager/disable`. Before the first HOME the goal goes unplanned, because the soft limits do not hold yet. If the goal does not end, the drives stay on. The interface confirms first. |
| `set_driver` | `jN:on` or `jN:off` (N 1..6), or `all:on` / `all:off` | One driver by hand, or all six (`all` is joint 0 in `SetDriver`): `mode_manager/set_driver`. All on by hand is not the arming: the arm stays DISABLED. The permission rules are `mode_manager`'s. |
| `zero_joint` | `jN` (N 1..6) | `arm_control/zero_joint`: joint N's position now becomes its encoder's zero. `arm_control` sends it to the firmware, which refuses it while the arm is armed, and `arm_control` logs the answer. |
| `control_mode` | `closed:jN[,jN...]`, `closed:all` or `closed:none` | Each joint's control mode, the whole set at once: the joints named closed loop, the rest open loop. `arm_control/set_control_mode` with the mask (bit j = joint j+1 closed). A joint outside 1..6, an empty list or another word is refused here: "control_mode takes closed:jN[,jN...], closed:all or closed:none, N from 1 to 6". |

### Where the numbers are measured from
| Action | Argument | Asks for |
|--------|----------|----------|
| `set_work_space` | `abs`, `mpos`, `bpos`, or `1`..`3` | Which work space is active. Choosing is not marking. |
| `work_space_next` / `work_space_prev` | none | Step through the work spaces round the whole list. |
| `set_zero` | `x`, `y`, `z` (any, empty = all), `;rot`, `;space:N`; or `at:x,y,z;rpy:r,p,y;space:N` | Mark a space's zero **where the TCP is** (with its orientation if `rot`), or from BPos numbers. Only spaces 1..3 take a zero. |
| `clear_zero` | none | Drop it. |
| `set_frame` | frame name | The reference frame, said by name; what a dropdown wants. |
| `frame_next` | none | Toggle `base_link` and `tcp`. The same control shaped for a thumb. |

### Moving
| Action | Argument | Asks for |
|--------|----------|----------|
| `jog` | `+x`, `-z:5`, `+rx`, `+j3`, `+x+y` | One increment. mm for `x y z`, degrees for `rx ry rz` and `j1`..`j6`; `:n` overrides the step for this press. |
| `set_jog_step` | mm, or `deg:<degrees>` | What one press is worth from now on. Must be positive. |
| `joint` | `j3:45` | One joint **to** an angle in degrees, as a joint goal. The other joints stay where `/joint_states` says they are. The URDF limits are checked here and stated. |
| `move` | `cart:100,200,300`, `;rpy:0,90,0`, `;lin`, `;ptp` | A destination written as numbers, in mm and degrees. |
| `goto` | `routine/point` | A destination somebody taught and named. |
| `home` | none | Back to the origin being worked from. |

`+x+y` travels as **one** `JogStep` (the message carries a `Vector3`), because in
two requests `motion_controller` drops the second while the first is running, and
the arm would move on one axis with nothing saying so. It combines cartesian
linear axes only: a joint and an axis do not share a space or a unit, and there
is nowhere in one message to put both.

An **empty slot in `move` is not an error**: `cart:150,,` says where X has to end
up and says nothing about the other two. The more slots are filled the more
constrained the move is, and `motion_controller` fills the rest with where the
arm already is. Without `rpy:` the tool is left as it is. `ptp` and `rapid` are
the same path; `lin` is a straight line. With the tool frame chosen the numbers
are relative to the TCP; otherwise they are written in the active work space,
and a space with no zero set is refused. With MPos active the numbers place the
flange (`flange_frame`), whatever tool is fitted.

`home` means *back to the origin I am measuring from*, and the cases are
different moves. While the drives are on and `homed` is false it is the first
HOME: `home_position` in joints, unplanned, whatever the work space. With a fixed
space active (the TCP origin, MPos, BPos) it is a **posture** (`home_position`,
sent as a joint goal, no IK and no ambiguity); with WPos1..3 active it is a
**point** (that space's zero, sent as a cartesian goal in the space's frame, with
the orientation untouched).

### Teaching and routines
| Action | Argument | Asks for |
|--------|----------|----------|
| `teach_toggle` | optional routine name | Enter or leave TEACH. The name is how a screen picks the routine a pad cannot name. |
| `save_point` | `[routine][:point]`, or empty | Append the next `pN`, or re-teach a point by name. TEACH only. |
| `routine_edit` | `op:routine[:point[:extra]]` | Seven operations: `delete`, `move`, `rename`, `clear`, `delete_routine`, `rename_routine`, `declare_tool`. |
| `set_library` | a directory | Point `routine_manager` at another routine library; it is created if missing. |
| `run_routine` | `routine[:loop[:from[:speed[:acceleration]]]]` | **Start** a stored routine. `loop` is `1`, `true`, `yes` or `loop`; `from` is a start index; speed and acceleration are scaling factors. |
| `play`, `pause`, `stop` | none | Act on whatever is running, a goal or a routine. |

`run_routine` and `play` are not the same button: one starts a routine, the other
resumes one already loaded. Without `run_routine` there would be no way to start
one through this node at all, and a GUI would have to reach past it to the action
server.

`routine_edit` exposes seven of `EditRoutine`'s nine operations. The two left out,
`OP_UPDATE_POINT` and `OP_INSERT_TOOL`, carry a `RoutineStep`, and a `RoutineStep`
does not fit in a string argument.

`save_point` appends `p1`, `p2`... to `teach_routine`. The counter is **seeded
from the routine on entering TEACH**, because `routine_manager` matches points by
name: starting at `p1` again in a second session would silently replace the first
session's points instead of continuing the routine. That same name matching is
what makes **re-teaching one point** work: `save_point pick:p3` overwrites `p3` of
`pick` and leaves the rest of the routine alone. A screen passes a routine name
through `TriggerAction.argument`; a pad cannot, since it has no keyboard, which is
why that field exists.

### The teaching session

**A session, a draft and a cursor**, all kept by `routine_manager`
(`TeachState.msg`); this node decides *whether* and passes it on.

| Action | Argument | Asks for |
|--------|----------|----------|
| `teach_start` | optional routine, or a path to a `.yaml` | Open a session on a new routine, or on a copy of that routine of the library or of that file; then TEACH. |
| `teach_resume` | none | Go on with the session: after a stop, or over a draft left on disk; then TEACH. |
| `teach_finish` | `name[\|folder[\|overwrite[\|description]]]` | The draft becomes that routine, in the library unless a folder is given; then IDLE. |
| `teach_discard` | none | Delete the draft; then IDLE. |
| `teach_save` | optional point name | Where the arm is, as a new point after the cursor. TEACH only. |
| `teach_reteach` | none | Where the arm is, into the point under the cursor. TEACH only. |
| `teach_tool` | optional action | Work the tool and, if it did, write the step after the cursor. TEACH only. |
| `teach_delete`, `teach_move` | none, `up`/`down` | The step under the cursor. |
| `teach_cursor`, `teach_cursor_next`, `teach_cursor_prev` | step number from 1, none, none | Move the cursor. |
| `teach_goto` | none | Send the arm to the point under the cursor. |
| `teach_update` | `motion=PTP\|LIN;speed=0..1;dwell=s;blend=mm;name=x;desc=text` | What the point under the cursor is. `motion` is PTP or LIN: the routine manager refuses CIRC while teaching. Every part is optional and what is left out stays; `desc` goes last and takes the rest of the line. |
| `teach_blend` | `first:last:percent` | Join the points from step `first` to step `last` (counted from 1) into one movement: the two ends reached exactly, the corners in between rounded with a radius of that percentage of the way to the nearer point. `0` splits them. This node passes the value on; `routine_manager` clamps it at `RoutineStep.BLEND_MAX_PERCENT` (45). A percentage and not millimetres, because whether a radius fits depends on how far apart the points are. |
| `teach_step_next`, `teach_step_prev` | none | Rehearse: move the cursor one step, round the ends of the draft, and do it. Forwards goes to the point or works the tool as the step says; backwards goes to the point and only walks past a tool step. |

The mode follows the session, in that order: the session is opened and THEN TEACH
is asked for, so a start refused (a draft was left) changes no mode. A stop takes
the system out of TEACH with the session still open; saving is refused until
`teach_resume` puts it back.

`teach_tool` writes the step only if the tool did the action, and with the action
that **ran**: with none named, `tool_manager` chooses (a gripper alternates), and
`ToolCommand` answers which.

The names are asked at the end, by a screen: a pad has no keyboard, which is why
starting, finishing and discarding belong to the menu, while the pad's teach
profile only saves, walks the cursor, goes and works the tool.

### The fitted tool
| Action | Argument | Asks for |
|--------|----------|----------|
| `tool` | an action the tool declares, optionally `action:value` | Work the tool by hand, waiting for it to finish. With no name, the tool's own action. |
| `tool_set` | `channel=value` | One channel of the tool by hand; an output goes to that value, and with a simulated driver an input is forced to that reading. |
| `tool_save` | `name` or `name\|previous`, then a new line and the sheet's YAML | Save a sheet of the tool library; `tool_manager` checks it before writing. |
| `tool_delete` | a tool name | Delete a sheet of the tool library. |
| `tool_save_action` | an action name | Add an action to the fitted tool: its outputs as they are now. |
| `set_tool` | a tool name, empty to remove | Fit or remove a tool. |

Working the tool by hand (`tool`, `tool_set`) is refused while a routine runs and
during TOOL_CHANGE. With the stop latched it is allowed: the stop stops the tool
(each output's `on_estop`) but does not lock it, so the gripper can be opened
from BARC. Changing the tool (`set_tool`) is allowed with the arm IDLE or
DISABLED, whatever drivers are on by hand, and refused while the arm moves, in
AUTO, in TOOL_CHANGE, with the stop still latched ("the stop is latched: release
it first, then change the tool"), and while a teaching session holds points or a
draft is pending.

The tool's vocabulary belongs to the **tool**: `open` and `close` are strings the
library declares, and a probe that only reads declares none at all. This node
passes the string through and lets `tool_manager` answer with the list of what
the fitted tool does have. Working the tool by hand is what makes teaching
possible: an operator has to be able to open the jaws, place the part and close
them before saving the point.

### The port
| Action | Argument | Asks for |
|--------|----------|----------|
| `connect` | `sim`, `usb` or `wifi`, then optionally the option: `sim cube_stacking.sdf` | `link_manager/set_port`. Empty option = the port's default, which `link_manager` announces in `LinkPort.help`. |
| `disconnect` | none | `link_manager/disconnect`: close whichever port is open. |
| `rescan` | `sim` (the default), `usb` or `wifi` | `link_manager/rescan`: look again at what that port offers. |
| `reset_world` | none | `link_manager/reset_world`: put the simulator's loose objects back where its world file has them. |

**None of them looks at a permission**, like the stop: opening or closing a port
moves nothing, and the one who refuses is `link_manager`. It writes that refusal
to `/ui/event_log` itself, once, so this node does not repeat it
(`SELF_LOGGING_CLIENTS`, which also lists `tool`, `set_tool`, `tool_edit`,
`zero_joint` and `control_mode`, whose servers log their own outcomes). The
answer still goes back to whoever asked, and a call with no answer at all is
still logged here. A word that is not a port is refused here, before asking
anyone: `unknown port: lpt1`.

This node turns the word into a number through one table, `PORT_BY_WORD`, and
knows nothing else about ports. What each port needs is `link_manager`'s business.

## Frozen

| Wrote | Answer |
|-------|--------|
| `jog +rho`, `+phi`, `+r`, `+theta` | Not an axis: the curvilinear systems are frozen, because three coordinate systems in every layer triple the cost of each change. |
| `move cyl:...`, `sph:...` | `'cyl' is not a coordinate system; only cart is supported`, for the same reason. |
| `move cart:...;circ:90,0` | `the arc is frozen; use ptp or lin`: from the rest posture the wrist is singular and no arc leaves it. |

`_act_move` carries an `ANGULAR` table whose only entry is empty. The degree
branch it feeds never runs; it is the scaffold for a curvilinear system, which
needs an entry in `SYSTEMS` and its angular indices.

## Parameters

| Name | Default | Unit and notes |
|------|---------|----------------|
| `jog_sources` | `~/ui_jog`, `/gamepad_driver/jog` | Topics. One per peripheral. See *One jog topic per peripheral*. |
| `owner_hold` | 0.5 | s. How long the last source to jog keeps the arm. |
| `teach_routine` | `taught` | Routine a keyboardless peripheral teaches into with `save_point`. |
| `home_position` | `[0, 0, -0.13962634, 0, 0.13962634, 0]` | rad, six joints: the joint zeros with `joint_3` at -8 degrees and `joint_5` at +8 degrees. Where `home` goes with a fixed space active, and where the first HOME after enabling always goes. |
| `rest_position` | `[0, 0.38223, -0.78365, 0, -1.16937, 0]` | rad, six joints (J2 +21.9, J3 -44.9, J5 -67.0 degrees). Where `disable` takes the arm before its drives go off. |
| `jog_step_mm` | 1.0 | mm. What one linear `jog` press is worth. |
| `jog_step_deg` | 1.0 | degrees. The same, for rotations and joints. |
| `jog_step_warn_mm` | 20.0 | mm. Past this a discrete linear jog is warned about, not refused. |
| `base_frame` | `base_link` | TF frame. Where `home` sends a work-space zero, and the frame a jog is rewritten from. Not guessed from the state: `active_frame` says which frame is *fitted*, not which one is the machine's base. |
| `flange_frame` | `end_efector` | TF frame. The flange: what a goal written in MPos places. |

`home_position` is the joint **zeros with the forearm 8 degrees down and the
wrist bent 8 degrees back up** (`joint_3` at -8, `joint_5` at +8: both turn about
-y, so they cancel and the tool stays level, orientation 0 0 0, the easiest to
write programs against). With every joint at zero `joint_4` and `joint_6` share
an axis, a wrist singularity where the IK can come out with the wrist turned half
a turn and the jog stops. `motion_controller` counts the wrist as straight under
its `jog_axis_tol_deg` (2 degrees by default). **Only the posture changes**: the
origins of the coordinate systems (machine zero, TCP origin) stay at the joint
zeros, so at HOME MPos and the TCP origin read a few mm, not 0. It is a parameter
and not a taught point because a taught point belongs to a routine and can be
deleted, while this has to exist on a machine that has never been taught
anything.

`rest_position` leans the arm back onto its own shoulder, the elbow down, and
the tool hanging plumb (J2, J3 and J5 turn the same way, so the tool's pitch is
their sum: plumb is J5 = -90 - (J2 + J3)). It sits just inside the joint limits,
because on a limit the joint goal is refused. The power-on cycle is DISABLE (to
the rest posture), then ENABLE, then HOME.

Nothing here describes a device. Axis indices, button layouts, arming and
profiles belong to the peripheral: see `gamepad_driver`.

## How it is started

`projects/barc/scripts/launch_barc.sh` runs it with a plain
`ros2 run barc_input_router input_router`: every parameter at its default, and
**no `use_sim_time`**. This node never touches Gazebo (it validates, arbitrates
and forwards), so it has no reason to carry the simulator's clock, and a node
that carries it pays for `/clock` at the rate Gazebo publishes it.

`launch/input_router.launch.py` is for the router **alone**: trying a change
against a system that is already up, or putting it back after `stop.sh` took it
down, without having to remember the parameters by hand. It takes one argument,
`teach_routine` (default `taught`).

**That file does not start `joy_node`, and does not start the pad.** Both belong
to `gamepad_driver.launch.py`. Two launch files each starting a `joy_node` would
leave two of them publishing on `/joy`, which fails without an error: just
duplicated messages and a pad that looks like it is sticking.

The node runs on a `MultiThreadedExecutor`, and every callback is in one
`ReentrantCallbackGroup`.

## Two kinds of jog, because there are two kinds of gesture

```
stick    continuous    hold to move; the distance comes from how far you push
button   incremental   press to move exactly the distance you asked for
```

**Only the incremental one is made here.** The continuous kind belongs to
whatever has a stick: `gamepad_driver` builds its own increments and publishes
them on its own jog topic. This node offers the other model to anything with
buttons, and a joint by name (`+j3:2`) for the pose where the cartesian one has
no solution at all.

A screen has arrow buttons, and a button is a **distance**, not a speed: ask for
a millimetre and the arm moves a millimetre. A stick has no such number in it.
Neither replaces the other.

**Both travel as the same `JogStep`**, and `motion_controller` cannot tell them
apart: it gets a delta and resolves it. All that differs is who decides the
distance.

**An incremental jog is a short move, and *short* is load-bearing.** It goes the
unplanned way: one point straight to the controller, no collision checking, and
interpolated in JOINT space. At a millimetre that is indistinguishable from a
straight line; at a hundred it visibly is not. Past `jog_step_warn_mm` it says so
and still does it, because the operator is watching and refusing would be
deciding for them. If the tool has to travel in a straight line, that is a
routine with a `LIN` segment, not a jog.

A joint jog is checked against the URDF limits before it is sent, because a
position the controller accepts and never reaches ends in an execution failure.
Without limits (the URDF has not arrived) the step goes anyway.

A jog from a peripheral's topic is rewritten to the active work space's frame
when its frame is empty or `base_frame`, in the one place every jog goes through, so the
screen, the terminal and any pad move along the same axes.

## Arbitration: last active source wins

Whoever jogged most recently keeps the arm for `owner_hold` after they stop.

**It applies to jogging only.** Actions are never arbitrated: a stop pressed on
one peripheral while somebody is jogging from another has to work, and who "owns"
the arm is not a question an emergency stop should be asking.

### One jog topic per peripheral

Last-active-source-wins is **not decidable if two peripherals arrive on the same
channel**: the source is the topic a message came in on. So each gets its own
name in `jog_sources`, and adding a peripheral is adding a name to that list. A
jog from a topic that the door refuses is dropped without a word: the stick emits
continuously, and the screen already says why nothing moves.

## The estop button is a toggle; the service is not

One button, two meanings, decided by the state: engage when nothing is latched,
release when something is (`rearm`, which leaves the arm disarmed; arming it again
is `enable`). But the *service* stays `estop` and `rearm` separately, because **a
toggling service would release the stop on a repeated or retried call**, which is
ordinary on a network.

With the physical button down, `estop` refuses and says so rather than calling
`rearm` to be refused there: the operator gets the answer at the button they
pressed. See the `barc_mode_manager` README for the ISO 13850 protocol behind
that.

## What it does not do

**It never moves the arm and never decides whether a request is allowed.** It
reads `/system_state` like everyone else and asks. `motion_controller` executes,
`mode_manager` authorises.

**But it answers no when what it already holds says no.** A motion request
(`jog`, `joint`, `home`, `goto`, `move`, `run_routine`, and `disable`, which
sends a goal) is refused at the door, `success` false and the reason in
`message`, when there is no port open, when the port is open and the arm is not
answering through it, or when the `allow_jog`, `allow_goal` or `allow_routine`
flag of its kind is down. The flags are the policy, and they are
`mode_manager`'s; the mode only picks the words (`_motion_refused`, in
`door.py`):

| Situation | Answer |
|---|---|
| no `/system_state` yet | `no system state yet` |
| no `/link_state`, or no port | `no port is open: choose one and open it first` |
| port chosen, still connecting | `the arm is not connected yet: wait for CONNECTED` |
| link lost | `the link to the arm is lost: wait for it to come back, or close the port` |
| connection given up | `the connection gave up: close the port and open it again` |
| any other phase but CONNECTED | `the arm is not connected` |
| ALARM | `alarm active: <detail>` |
| TEACH, for a routine | `routines do not run in TEACH: leave TEACH first` |
| drives on, not homed, not moving | `HOME first: the soft limits hold only after it` |
| ESTOP | `the stop is latched: rearm first` |
| ARRIVED | `the arm has just arrived: wait until it is IDLE again` |
| UNREACHABLE | `the last goal could not be reached: wait until it is IDLE again` |
| busy | `the arm is busy jogging` / `with a goal` / `with a routine` |
| TOOL_CHANGE | `the tool is being changed: wait until the planner has the new one` |
| DISABLED | `the arm is disabled: enable it first` |
| a mode not listed | `moving is not allowed right now` |

The port and the link are looked at before the flag although the flag already
says no without them: the reason to act on is "not connected", not the mode that
follows from it, and `/link_state` can arrive before the `/system_state` derived
from it. What only `motion_controller` knows (whether the IK has an answer, how
far a joint would jump) is not waited for: that would couple the two nodes and put
a round trip inside every press. `motion_controller` writes each of those
refusals to `/ui/event_log` itself.

A refusal given at the door goes back to whoever asked, and the caller writes it
in the operator's log: `barc_gui` in its pane, `gamepad_driver` on
`/ui/event_log` as `<action> refused: <reason>`. Writing it here as well would
put every refusal on the screen twice.

**Service calls are dispatched, not awaited.** `~/ui_action` answering `success`
means the request passed what the door checks and **left**, not that it worked:
the calls behind it run inside that same callback, and awaiting one on a round
trip would hold the callback while the next press waits behind it. What actually
happened arrives where the operator is already watching: `/system_state` for the
outcome, `/ui/event_log` for the refusal, as `<label> refused: <reason>` (or
`<label>: no answer`). The label is the key in `self._cli`, not the node name, so
a refusal from `system_watchdog` reads `sim_button refused: ...` and one from
`routine_manager` reads `library refused: ...` or `edit refused: ...`. Not
awaited is not the same as not read: without that callback, an action that was
refused would be indistinguishable from one that reached a dead node. A client
whose service is not ready answers `<label> is not answering` at once.

## If you are extending this

**To add an action**: add a `_act_<name>` method to the mixin whose responsibility
it belongs to. Dispatch is by method name, so the vocabulary and the code cannot
drift apart and an unknown action fails by name instead of doing nothing. Then
give it its entry in `config/commands.yaml` (`name`, `group`, `usage`, `summary`
in `en` and `es`, optionally `keywords` and `example`) and its row in
`docs/en/barc/terminal.md`; `test_commands.py` fails until both exist. A screen then
calls it by name; a pad binds it in its profile YAML, which is `gamepad_driver`'s
file and not this node's.

**To add a peripheral**: give it a jog topic, add that topic to `jog_sources`, and
have it call `~/ui_action`. That is the entire contract; see `gamepad_driver`,
which is the first one and holds no privilege beyond it.

**Do not** publish `/jog_step` from a peripheral directly. Going through its own
jog topic is what gives the arbitration somewhere to live; a second publisher is
a second hand on the same arm with nothing deciding between them.

**Do not proxy reads through here.** Commands come through one door because two of
them could put two hands on the arm; reading cannot, and proxying every read
would make this a bottleneck coupled to every data shape. Data travels as topics
(see *Commands through the door, data through topics*).
