> Spanish version: [../../es/packages/barc_arm_control.md](../../es/packages/barc_arm_control.md)
> Both files have the same structure; change them together.

# barc_arm_control

The trajectory server of the real arm. It serves
`/arm_controller/follow_joint_trajectory` on the USB and WiFi ports and turns
each goal into what the arm's firmware plays: samples at a fixed period, sent
in chunks into its ring as the ring empties. It is the role
`gz_ros2_control`'s joint trajectory controller plays with the simulator:
code of the real ports only, the way that controller is code of the simulator
only. `motion_controller` is the same on the three ports and does not change.

The package folder is `projects/barc/ros2_ws/src/barc_arm_control/`, and the
Python module is `barc_arm_control/` inside it.

## Files

The node class `ArmControl` is divided into partial classes (mixins), one per
responsibility. They share the state of one object, and each lists in its module
docstring the node attributes it reads and writes. `ArmControl` gathers them in
`arm_control_node.py`, which keeps the header, the wiring (`__init__`: every
parameter, publisher, subscription, service and timer), the firmware's status
callback and `main`.

| File | Responsibility |
|------|----------------|
| [`arm_control_node.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/arm_control_node.py) | The map of the node: header, imports, the class that gathers the partial classes, its wiring and `main`. |
| [`contract.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/contract.py) | Constants of the firmware contract that several blocks share: `SPC` (samples per chunk), `BUSY` (the states in which the arm is busy with a trajectory), `ID_MAX`. Pure, no node. |
| [`trajectory.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/trajectory.py) (`TrajectoryMixin`, `Run`) | Executing a goal on the firmware's ring: accept, preempt, feed chunks, report the end. |
| [`estop_drives.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/estop_drives.py) (`EstopDrivesMixin`) | The host's emergency stop and the drives order on their way to the firmware, their repetition, and the lines when the arm's stop or drives change. |
| [`firmware_session.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/firmware_session.py) (`FirmwareSessionMixin`) | Who the firmware is, the arm's readiness, and the tool and console relays. |
| [`zero_and_mode.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/zero_and_mode.py) (`ZeroModeMixin`, `mode_words`) | The two requests the firmware answers in `EncoderState`, an encoder's zero and the control mode, and the `EncoderState` relay that carries the answers. |
| [`readiness.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/readiness.py) | Pure functions over the contract's messages: whether the arm may be armed, and the stop sources, drivers and checks in words. |
| [`resample.py`](../../../projects/barc/ros2_ws/src/barc_arm_control/barc_arm_control/resample.py) | Pure arithmetic: a goal's points checked and resampled to the firmware's fixed period. |

The tests are in
[`test/`](../../../projects/barc/ros2_ws/src/barc_arm_control/test/):
`test_resample.py` (the arithmetic), `test_estop.py` (the stop and the drives),
`test_contract_v2.py` and `test_contract_v3.py` (the session, readiness, relays
and control mode), `test_service_waits.py` (the zero and control mode requests
that wait for an answer) and `test_flake8.py`.

## Why

`motion_controller` executes everything through
`/arm_controller/follow_joint_trajectory`: the trajectories MoveIt plans for
it, its jog steps and its hold order. It is also the action
[`moveit_controllers.yaml`](../../../projects/barc/ros2_ws/src/barc_moveit_config/config/moveit_controllers.yaml)
names, so `move_group` would execute through it too. Serving that action on the
real ports is what lets all of them work without knowing which arm is at the
other end.

Neither the USB cable nor WiFi can carry a control loop at motor rate, so the
arm is not sent set-points. Its firmware keeps a ring of samples and plays them
back with its own clock, interpolating between two neighbouring samples; it
computes nothing about the trajectory. The contract is
[`arm_interfaces`](../../../projects/barc/ros2_ws/src/arm_interfaces/msg/). This
node is the host side of it.

## What it owns

- **The trajectory on the arm**: at most one executing, and at most one goal
  waiting for it to stop. A new goal **preempts** the one executing: STOP, wait
  for the firmware to hold, then execute the new one. The preempted goal ends
  CANCELED if its client had asked to cancel it (what `motion_controller`
  does right after its hold order, to stop or pause) and ABORTED otherwise.
- **The trajectory ids**: growing, never 0, and always above the one the
  firmware reports, so an id it still holds is never reused (the firmware
  takes the chunks of a held id as repeats).
- **What is in flight**: a chunk goes out only when the last status leaves room
  for a whole one after what was sent and not yet loaded.
- **The host's emergency stop on its way to the arm**: this is the only node
  that talks to the firmware, so the stop `system_watchdog` orders goes out
  from here (*The emergency stop*, below).
- **The drivers' order on its way to the arm**, the same way: the mask
  `system_watchdog` forwards from `SystemState.drives`, with its `seq`
  (*The drivers*, below).
- **Whether the arm may be armed** (`/arm_readiness`), the relays between the
  host and the firmware, and each joint's control mode (*The firmware session,
  readiness and relays*, below).

## Reads

| Topic | Type | What for |
|---|---|---|
| `<firmware_node>/exec_status` | `arm_interfaces/ExecStatus` | RELIABLE, depth 10. Flow control, progress and the end. Silence longer than `status_timeout` ends the goal. `stop`: the arm's emergency stop (its sources as bits); `drives`: the drivers energised (a mask); `checks_failed`: the arming checklist |
| `<firmware_node>/firmware_info` | `arm_interfaces/FirmwareInfo` | RELIABLE, TRANSIENT_LOCAL depth 1 (latched): who the firmware is and its contract version, once a session. A new one is a new session: the tool's configuration goes again |
| `<firmware_node>/encoders`, `tool_status`, `console_out` | `arm_interfaces/EncoderState`, `ToolStatus`, `ConsoleLine` | RELIABLE, depth 10. Relayed (*The firmware session, readiness and relays*); an `EncoderState` also answers a waiting `~/zero_joint` or `~/set_control_mode` |
| `/arm_tool_config` | `arm_interfaces/ToolConfig` | LATCHED: `tool_manager`'s configuration of the tool's ports, relayed and kept |
| `/arm_tool_outputs` | `arm_interfaces/ToolOutputs` | `tool_manager`'s outputs, relayed |
| `/arm_console_in` | `std_msgs/String` | a console command, relayed as one `ConsoleLine` |
| `/joint_states` | `sensor_msgs/JointState` | sensor-data QoS. Where the arm is: the start of a trajectory whose first point is not at t = 0, and the feedback's `actual` |

## Serves

`/arm_controller/follow_joint_trajectory`, `control_msgs/FollowJointTrajectory`.

| Result | When |
|---|---|
| SUCCESSFUL | the firmware played the last sample and holds, with no error |
| ABORTED, with `error_string` | the arm is stopped (its physical button, the host's stop, or both), the ring ran dry, a chunk was refused, the status went quiet, the goal was preempted, or the goal could not be executed |
| CANCELED | after a cancel, once the firmware holds |

A goal whose joints are not the arm's six, that has no points, whose points
carry the wrong number of positions or velocities, whose times do not grow or
that holds a value that is not a number, is refused before it can preempt
anything, and so is every goal while the arm is stopped ("the arm is stopped:
rearm first"). The feedback, once per status, carries the sample being played
(`desired`), the last `/joint_states` (`actual`) and their difference.

| Service | Type | What it does |
|---|---|---|
| `~/estop` | `std_srvs/SetBool` | `true` engages the host's stop, `false` releases it. `system_watchdog` calls it; it answers at once, once the order has gone out |
| `~/set_drives` | `barc_interfaces/SetDrives` | which drivers are on, a mask (63 armed, 0 disarmed, another after one changed by hand, 63 too), and `armed`: whether it is BARC's arming (energised is not armed; kept here for the control mode's refusal, never sent to the firmware). `system_watchdog` calls it from `SystemState.drives`; it answers at once, and what the arm did comes back in `ExecStatus.drives` and `/arm_readiness` |
| `~/zero_joint` | `barc_interfaces/ZeroJoint` | set one encoder's zero (`joint` 1..6). The GUI calls it after "are you sure?"; it sends `arm_interfaces/ZeroJoint` with a new `seq` and answers with the firmware's result (`EncoderState.zero_result`: set and saved, or refused because the arm is moving, the encoder does not read, the CAN bus is down, or no such joint), or after 3 s with "the arm did not answer". It is done at rest, armed or not: the arm holds the posture it was jogged to. It is refused here first while the arm moves: "J2 zero refused: the arm is moving, wait until it is still" |
| `~/set_control_mode` | `barc_interfaces/SetControlMode` | each joint open or closed loop, `closed_mask` (bit j = joint j+1 closed). The GUI's Status tab, Advanced section, asks for it through the door (`control_mode`). Refused here, with nothing sent, while the arm is armed (BARC's arming, `SetDrives.armed`; drivers by hand, all six included, are not armed) or moving (a goal here, or the arm playing or stopping), and before the firmware said who it is, with this BARC's contract, and reported its encoders. Otherwise it sends `arm_interfaces/ControlMode` with a new `seq` and answers with the firmware's result (`EncoderState.mode_result`: saved and running, or refused because the arm is moving or the flash could not be written), or after 3 s with "the arm did not answer" (*The control mode*, below) |

`~/zero_joint` and `~/set_control_mode` wait for the firmware's answer in a
reentrant callback group of their own, so the wait does not hold the rest of the
node (the answer, the trajectories, the stop, the relays).

## Publishes

| Topic | Type | Notes |
|---|---|---|
| `<firmware_node>/trajectory_chunk` | `arm_interfaces/TrajectoryChunk` | RELIABLE, depth 32 (room for every chunk the ring can take at once, and the resend); only while a goal executes |
| `<firmware_node>/exec_command` | `arm_interfaces/ExecCommand` | RELIABLE, depth 10; STOP only |
| `<firmware_node>/estop` | `arm_interfaces/Estop` | RELIABLE; on every order of `~/estop`, and every `estop_repeat` while the stop holds |
| `<firmware_node>/drives` | `arm_interfaces/Drives` | RELIABLE; on every call of `~/set_drives`, and every `estop_repeat` while any driver is ordered on or the arm reports a driver on (*The drivers*) |
| `<firmware_node>/zero_joint` | `arm_interfaces/ZeroJoint` | RELIABLE; one per call of `~/zero_joint` not refused here |
| `<firmware_node>/control_mode` | `arm_interfaces/ControlMode` | RELIABLE; one per call of `~/set_control_mode` not refused here |
| `<firmware_node>/tool_config`, `tool_outputs`, `console_in` | `arm_interfaces/ToolConfig`, `ToolOutputs`, `ConsoleLine` | RELIABLE; relayed |
| `/arm_readiness` | `barc_interfaces/ArmReadiness` | LATCHED; on every change of what it says, checked every 0.5 s so that a status gone quiet shows too |
| `/arm_encoders`, `/arm_tool_status` | `arm_interfaces/EncoderState`, `ToolStatus` | RELIABLE; relayed from the firmware |
| `/arm_console_out` | `std_msgs/String` | RELIABLE; each line of the firmware's console. A line with `seq` 0 nobody asked for is the firmware's own (the node's events, the CAN link, the stops it made): it also goes to `/ui/event_log`, as written (a warning when it says refused, lost, silent, ...: `FIRMWARE_WARN_WORDS` in `firmware_session.py`) |
| `/ui/event_log` | `barc_interfaces/EventLog` | startup, every result that is not SUCCESSFUL, with its reason, every change of the arm's stop or of its drives, as the arm reports them, who the firmware is when a session opens (an ERROR when its contract version is not this BARC's: "it will not be armed"), every zero's result, and every control mode's result or refusal |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | busy while a trajectory executes; degraded while the arm is stopped ("the arm is stopped (host stop)") or any driver is off, naming them ("the arm's drives are de-energised" when all are, "the arm's drivers J1, J4, J5, J6 are de-energised" when those are) |

## The drivers

The order is a mask, one bit per driver (bit j = `joint_(j+1)`). `system_watchdog`
forwards `SystemState.drives` to `~/set_drives`; this node sends `Drives`, with a
new `seq` when the mask changed and the same one when it did not.

It sends the last order again every `estop_repeat` (`_repeat_estop` in
`estop_drives.py`) while **either** any driver is ordered on **or** the arm
reports a driver on in its status (`ExecStatus.drives` not zero). The first case
gives the order again to a firmware that rebooted, which starts with every
driver off and has taken no `seq` yet. The second covers the drivers the arm
keeps on by itself after a stop (J2, J3 and J5 hold the arm), with the host's
order at none: the firmware finds the host silent after 3 s, and would stop
again, if it heard no order. The same `seq` again is only confirmed by the
firmware, nothing changes.

A new `seq` is never below the wall clock in seconds, like the stop's. The
`seq` this node starts with is 0, though, with the mask at none
(`arm_control_node.py`), and it changes only when the mask does. So a first
order of none (drives off) after this node starts goes out with `seq` 0, and so
does every repetition of it; a firmware that kept running ignores it (*Known
limits*).

The firmware obeys it only by its own rules (`arm_interfaces/msg/Drives.msg`):
a `seq` below the last one it took is ignored; at rest; on only with the arming
checklist passing and no stop latched; while a stop holds it never cuts J2, J3
and J5. An order it does not obey is not an error of the topic:
`ExecStatus.drives` keeps saying what the drivers are and, when it refused the
order, `checks_failed` says why, and both reach the operator through
`/arm_readiness`. Like the stop, this node decides nothing about the drives.

## The firmware session, readiness and relays

The interface spoken is `arm_interfaces` contract version 3
(`FirmwareInfo.CONTRACT_VERSION`). The code is in `firmware_session.py` and
`readiness.py`.

**`/arm_readiness`** (`barc_interfaces/ArmReadiness`, latched) says whether
the real arm may be armed, from `barc_arm_control/readiness.py`, pure
functions over the contract's messages:

| It is not ready when | `reason` |
|---|---|
| the firmware has not said who it is this session (no `FirmwareInfo`) | "the arm's firmware has not said who it is (no FirmwareInfo)" |
| its `contract_version` is not `FirmwareInfo.CONTRACT_VERSION` | "the arm's firmware speaks contract N, this BARC speaks 3: flash a matching firmware" |
| no status, or one older than `status_timeout` | "no status from the arm" |
| a check of `ExecStatus.checks_failed` fails | "arming checklist: " and what each failing check means, joined with "; " (the CAN bus, the node's CAN protocol, an encoder, the drivers, the tilt, the configuration, a latched stop); a bit this BARC does not know is "check N" |

It also carries the firmware in one line ("PCB-Central 0.1.0 mock, USB,
contract 3"), both contract versions, the failing checks by name, the drivers
energised and the stop sources (both from a fresh status only). `mode_manager`
reads it and refuses the arming with its `reason` while it is not ready; the
GUI's Status tab shows it.

**The relays.** This is the only node that talks to the firmware, so what the
other nodes say to it, or read from it, goes through here on fixed host topics
that do not depend on `firmware_node`:

| Host topic | Way | Firmware topic | Type |
|---|---|---|---|
| `/arm_encoders` | <- | `<firmware_node>/encoders` | `EncoderState` |
| `/arm_tool_config` | -> | `<firmware_node>/tool_config` | `ToolConfig`; latched on the host side, kept, and sent again to every new session (a new `FirmwareInfo`): a firmware that rebooted knows nothing of the tool |
| `/arm_tool_outputs` | -> | `<firmware_node>/tool_outputs` | `ToolOutputs` |
| `/arm_tool_status` | <- | `<firmware_node>/tool_status` | `ToolStatus` |
| `/arm_console_in` | -> | `<firmware_node>/console_in` | `std_msgs/String` -> `ConsoleLine` (ASCII, cut to `ConsoleLine.MAX_LENGTH` bytes, a growing `seq`) |
| `/arm_console_out` | <- | `<firmware_node>/console_out` | `ConsoleLine` -> `std_msgs/String` |

`/arm_fault` (`arm_interfaces/ArmFault`) is not relayed: the firmware
publishes it itself, as it does `/joint_states`.

`/arm_encoders` is the whole `EncoderState`, so the control modes reach the
GUI with the angles: `closed_loop` (each joint's configured mode) and
`closed_active` (the joints running closed loop now: configured closed, its
encoder reading and its zero saved), with `mode_seq` and `mode_result`.

### The control mode

Each joint runs open loop (the steps alone) or closed loop (a PID on its
encoder corrects the steps). The board owns it: it is saved in its flash (the
console's `closed_loop` key) and runs from then on, also after a reboot. A
joint configured closed runs open loop while its encoder does not read or has no
zero saved; `EncoderState.closed_active` says which run closed now.

`~/set_control_mode` (`barc_interfaces/SetControlMode`, the door's
`control_mode`) takes the whole mask. What it does:

| When | It answers |
|---|---|
| no `FirmwareInfo` this session | "control mode refused: the arm's firmware has not said who it is (no FirmwareInfo)", nothing sent |
| a firmware of another contract version | "control mode refused: the arm's firmware speaks contract N, this BARC speaks 3: flash a matching firmware", nothing sent |
| no `EncoderState` yet | "control mode refused: the arm has not reported its encoders yet", nothing sent |
| the arm armed: the last `~/set_drives` was BARC's arming (`armed` true; all six on by hand is not armed) | "control mode refused: the arm is armed, disarm it first", nothing sent. J2, J3 and J5 holding after a stop, or drivers by hand, are not armed: the firmware accepts it then |
| a goal executing or waiting here, or the arm FILLING, PLAYING or STOPPING | "control mode refused: the arm is moving: wait until it is still", nothing sent |
| otherwise | `ControlMode` goes out with a new `seq` (above the last, never below the wall clock in seconds at the node's start: the firmware ignores a seq not above the last it handled), and the answer waits for the `EncoderState` whose `mode_seq` is that seq |
| `MODE_DONE` | success, "control mode saved: closed loop J1, J2, J3, J5; open loop J4, J6" ("every joint open loop", "every joint closed loop") |
| `MODE_REFUSED_ARMED` | "control mode refused: the arm is moving" (the board refuses only when it is not at rest) |
| `MODE_REFUSED_FLASH` | "control mode refused: the board could not write its flash" |
| no answer in 3 s (`MODE_TIMEOUT`) | "control mode: the arm did not answer in 3 s" |

Every answer also goes to `/ui/event_log` (INFO on success, WARN otherwise),
in English; `barc_translator` has the Spanish. The firmware has the last word:
the refusals here only spare an order that is sure to be refused.

## What a goal becomes

1. **Checked**: the six joints, in any order (reordered to `joint_names`), a
   position for each at every point, times that grow.
2. **Resampled** to `period_ms` with linear interpolation of position and
   velocity over `time_from_start`, the way the firmware joins samples. A
   trajectory without velocities has them derived from the resampled
   positions. A first point later than t = 0 is reached from where the arm
   is, the way a joint trajectory controller starts from its current state; a
   first point at t = 0 is the start, and must be within `start_tolerance` of
   the arm.
3. **Sent** in chunks of 32 samples (`TrajectoryChunk.SAMPLES_PER_CHUNK`), the
   last one marked `last`. Until the firmware reports the new id, only the
   first chunk goes out: a later chunk of a new id that arrived first would be
   refused.
4. **Followed** on the status: feedback while it plays, the result when the
   firmware holds.

A chunk lost on the way shows as `loaded_index` standing still behind what
went out; after `resend_after` everything from `loaded_index` goes again, and
the firmware, which drops out-of-order chunks, carries on. That is the only
resend: the reliable topics already resend while the session lives, and a
session that drops empties the ring, which ends the goal like any other
failure.

**The hold order.** `motion_controller` stops the arm with a goal of one point
at the position it read, all velocities zero. When that goal preempts a
trajectory, the firmware has already brought the arm to rest along its path
with its stop ramp, a little past where the order was computed; driving it
back there would undo the braking. So a hold that preempts a trajectory ends
SUCCESSFUL as soon as the arm holds, and sends nothing. A hold with the arm
still is executed like any other goal: it holds where it is.

**A trajectory nobody owns**, one whose first chunk arrived after its goal had
ended or that was left playing by an earlier run of this node, is stopped.
Nothing here would ever end it.

**What the operator reads.** Every result that is not SUCCESSFUL goes to
`/ui/event_log` as "trajectory aborted: <reason>" or "trajectory cancelled
at sample N of M", and travels in `error_string` to the client.
`motion_controller` puts it into its own line ("arm_controller aborted the
trajectory: the arm's ring ran dry at sample 125 of 248: the chunks did not
arrive in time"), so a goal or a routine that fails on the real arm says why in
the words of the arm, not as a bare execution failure.

## The emergency stop

The firmware has two ways to stop, and both empty the ring. `ExecCommand`
STOP is about a trajectory: the arm brakes along its path and stays powered.
`Estop` is about the arm: the firmware reads it within one tick of its
playback (2 ms) and holds the playback where it is; each joint then brakes on
its own, not along the path, at its emergency deceleration (the board's
`estop_accel`, by default the whole acceleration table); once every joint is
still it cuts the drivers except J2, J3 and J5, which stay on holding the arm,
and it stays stopped until the stop is released (`arm_interfaces`, *The
emergency stop*; [the central's firmware](../firmware/central.md), *Stops and
what holds the arm*). The host's stop is decided in
`mode_manager` (`estop_sw`) and `system_watchdog` turns it into a call to
`~/estop`; this node only carries it.

- **Engage.** An `Estop` with `engage` true goes out at once and again every
  `estop_repeat` while it holds: a micro-ROS subscription keeps nothing
  across a session that is rebuilt, and a firmware that comes back learns it
  is stopped from the next one.
- **Release.** One `Estop` with `engage` false. It is sent also when this node
  holds no stop, so a stop left in the firmware by an earlier run of it goes
  with the next rearm. The physical button is never released from here: the
  firmware clears `STOP_BUTTON` only when the button is.
- **`seq`** grows with every new order and never falls below the wall clock
  in seconds, so a restarted node starts above what the one before it sent
  and the firmware does not take its orders for old ones.
- **While the arm is stopped**, by this node's own order or by `stop` in a
  fresh status, the goal executing and the one waiting end ABORTED, "trajectory
  aborted: the arm is stopped (physical button)", "(host stop)" or
  "(physical button and host stop)", and new goals are refused. The
  firmware's own stops read "(host silent 3 s)", "(CAN bus silent 3 s)" and
  "(a joint does not follow)". The heartbeat says the same, degraded, until the
  stop is released, and then names the drivers that are off while the arm
  reports any off without a stop.

It never engages or releases a stop on its own: it starts with no stop of its
own, and a restart of it does not release one the firmware holds.
`motion_controller` still sends its hold order on the estop edge; with the
stop in place it is refused or aborted like any other goal, and the arm is
already still.

**What the operator reads on a stop.** The stop from the door shows in the
event log from four nodes. `mode_manager` latches it ("ESTOP: emergency stop
requested"); `motion_controller` drops what was running ("emergency stop:
whatever was running is abandoned", then "goal failed: stopped"); this
node ends the goal it was executing ("trajectory aborted: the arm is
stopped (host stop)") and refuses the hold order that follows ("trajectory
refused: the arm is stopped: rearm first"); and `system_watchdog` says the
order went out ("STOP sent to the arm over USB", or WiFi). Then the arm's
own report, as this node reads it in the status: "the arm is stopped (host
stop)" and "the arm's drivers energised: J2, J3, J5 only" (the firmware
keeps those three holding the arm). The button pressed on top of it gives
"the arm is stopped (physical button and host stop)", and released, "(host
stop)" again: only the rearm clears the host's stop. The rearm releases the
stop and leaves the arm DISABLED: it reads "stop released, DISABLED: rearm to
work" (`mode_manager`; "stop released, DISABLED" when the arm was not armed at
the stop), "stop release sent to the arm over USB" (`system_watchdog`), and
here "the arm's stop is released". J2, J3 and J5 stay on. Arming the arm again
(the window's Rearm, `enable`) turns every driver on, and this node then reads
"the arm's drives are energised".

## Parameters

Declared in `arm_control_node.py`.

| Name | Default | Why |
|---|---|---|
| `action_name` | `/arm_controller/follow_joint_trajectory` | the name MoveIt's controller configuration gives, the same as the simulator's |
| `firmware_node` | `/barc_link_mock` | the firmware's node; its topics are private to it |
| `joint_names` | `joint_1` .. `joint_6` | the order a chunk carries them |
| `period_ms` | 10 | close to MoveIt's curves between straight segments; a chunk is then 0.32 s of motion, a few chunks a second |
| `status_timeout` | 1.0 s | the status comes at 20 Hz: a second is the link, not a slow message |
| `resend_after` | 0.5 s | above the time a burst of chunks takes down the serial line, below the seconds the ring holds ahead |
| `stop_timeout` | 4.0 s | a STOP takes the firmware's braking plus the link both ways; the braking is \|v\|/a per joint, up to about 2.3 s for J2 at its top speed; past this the goal waiting behind it is aborted |
| `stop_repeat` | 0.2 s | a STOP that overtook the first chunk is ignored by the firmware, so it is repeated while the trajectory still plays |
| `start_tolerance` | 0.05 rad | the first sample of a trajectory at t = 0 is played in one period: farther than this, it would be a jump |
| `estop_repeat` | 0.5 s | how often the host's stop, and the drives order, go out again: well inside the seconds a session takes to come back |

Besides these, the node runs three timers: the flow of chunks (`_pump`, every
20 ms), the readiness check (every 0.5 s) and the repetition of the stop and
the drives (every `estop_repeat`).

## Where it runs

[`projects/barc/scripts/arm_stack.sh`](../../../projects/barc/scripts/arm_stack.sh)
`up` starts it with `robot_state_publisher` and `move_group`, from
`link_manager`'s
[`real_stack.launch.py`](../../../projects/barc/ros2_ws/src/barc_link_manager/launch/real_stack.launch.py),
on the wall clock. `link_manager` counts it as one more piece of the real arm's
stack: if it dies, `arm_stack.sh up` relaunches it alone. `arm_stack.sh down`
and `stop.sh` bring it down with the rest of that stack. With the simulator
there is no `arm_control`: Gazebo's controller serves the action. Its output
goes to `/tmp/arm_launch.log` with the other nodes'.

`firmware_node` names the firmware's node, whose topics are private to it. Its
default is the node of the test firmware for the controller board; a firmware of
another name is one more entry in the node's `parameters` in
`real_stack.launch.py`, and nothing else changes.

## Measured

A measurement record, not a specification of the present code. With the test
firmware on the controller board (an ESP32-P4 with no motors, which plays the
samples and reports them as its joint states), through the door, with the GUI
up. One build of the test firmware per transport, at arm contract version 1;
contract versions 2 and 3 and the central's `mock` variant were not measured on
the board. The trajectory path (resampling, chunks, flow control) is what these
rows describe.

| | USB (921600 baud) | WiFi |
|---|---|---|
| a goal (`goto demo/P1`) | reached, 3.6 s | reached, 3.0 s |
| the routine `demo` | finished, 5.8 s | finished, 5.8 s |
| each `/joint_states` sample while playing, against the polyline of the samples sent | 0.00000° at most, 348 samples | 0.00000° at most |
| jog `+x`, `-x`, `+j1`, `-j1` | back to the same TCP, 0.00 mm | |
| ring emptied by the firmware 0.3 s into a goal | ABORTED, "the arm's ring ran dry at sample 125 of 248: the chunks did not arrive in time"; the next goal reached | |

The braking measurements (a stop, a paused routine, the emergency stop and its
rearm) were taken with a fixed 300 ms ramp in the firmware and a single boolean
for the drives, which this code does not talk to, so they are not stated here.
The braking is the firmware's plus the link: the hold order goes out when the
stop is asked for, and the arm comes to rest further along its path, each joint
braking at up to 90 % of its acceleration limit; harder only where the path
itself slows down harder, or where the samples loaded end before the arm can
stop ([the central's firmware](../firmware/central.md),
*Stops and what holds the arm*). There is no fixed time: a slow motion stops in
tenths of a second, a fast one takes longer.

## What it does not do

**It does not decide.** It knows nothing of modes, jog, routines or IK, and it
never moves the arm on its own: with no goal it sends no trajectory. The
emergency stop is `mode_manager`'s and `system_watchdog`'s; this node carries
it and does not engage or release it by itself.

**It does not build a ramp.** Stopping is the firmware's, along the samples it
already has; the emergency stop is the firmware's too, each joint braked on
its own at its emergency deceleration (the board's `estop_accel`). The host
cannot brake without the link's latency.

**It does not replan.** A goal that fails fails; what comes next (replanning
from where the arm stands, resuming a paused routine) is `motion_controller`'s.

## Known limits

- **A first "drives off" after this node starts again is ignored by a firmware
  that kept running.** This node starts with the mask at none and `seq` 0, and
  gives a new `seq` only when the mask changes (`_srv_set_drives` in
  `estop_drives.py`). The board forgets the last `seq` it took only when it
  reboots, not when the session is rebuilt. So when `arm_control` is started
  again while the board keeps running with drivers on, and the first order it
  forwards is "drives off" (BARC going to DISABLED), that order and each
  repetition of it go out with `seq` 0, below the board's last one: the
  firmware ignores them (`DRIVES_IGNORED_SEQ` in `drives.c`) and still counts
  the host as heard. The drivers stay on. The event log says the order was sent
  (this node and `system_watchdog`, which does not retry it), no line says the
  arm's drives went off, and `/arm_readiness` keeps showing the drivers on
  while BARC says DISABLED. ENABLE and then DISABLE clear it: both change the
  mask, so both go out with a new `seq`. The numbering is left as it is: a
  different one could let go of joints that are holding the arm up, and that
  is decided with the real arm.
