# barc_arm_control

The trajectory server of the real arm. It serves
`/arm_controller/follow_joint_trajectory` on the USB and WiFi ports and turns
each goal into what the arm's firmware plays: samples at a fixed period, sent
in chunks into its ring as the ring empties. It is the role
`gz_ros2_control`'s joint trajectory controller plays with the simulator:
code of the real ports only, the way that controller is code of the simulator
only. `motion_controller` is the same on the three ports and does not change.

## Why

`motion_controller` executes everything through
`/arm_controller/follow_joint_trajectory`: the trajectories MoveIt plans for
it, its jog steps and its hold order. It is also the action
`barc_moveit_config/config/moveit_controllers.yaml` names, so `move_group`
would execute through it too. Serving that action on the real ports is what
lets all of them work without knowing which arm is at the other end.

Neither the USB cable nor WiFi can carry a control loop at motor rate, so the
arm is not sent set-points. Its firmware keeps a ring of samples and plays them
back with its own clock, interpolating between two neighbouring samples; it
computes nothing about the trajectory. The contract is `arm_interfaces`. This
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
- **Whether the arm may be armed** (`/arm_readiness`), the relays of the
  rest of contract version 2, and each joint's control mode, contract
  version 3 (*Contract versions 2 and 3*, below).

## Reads

| Topic | Type | What for |
|---|---|---|
| `<firmware_node>/exec_status` | `arm_interfaces/ExecStatus` | flow control, progress and the end. Silence longer than `status_timeout` ends the goal. `stop`: the arm's emergency stop (its sources as bits); `drives`: the drivers energised (a mask); `checks_failed`: the arming checklist |
| `<firmware_node>/firmware_info` | `arm_interfaces/FirmwareInfo` | RELIABLE, TRANSIENT_LOCAL depth 1 (latched): who the firmware is and its contract version, once a session. A new one is a new session: the tool's configuration goes again |
| `<firmware_node>/encoders`, `tool_status`, `console_out` | `arm_interfaces/EncoderState`, `ToolStatus`, `ConsoleLine` | relayed (*Contract versions 2 and 3*); an `EncoderState` also answers a waiting `~/zero_joint` or `~/set_control_mode` |
| `/arm_tool_config` | `arm_interfaces/ToolConfig` | LATCHED: `tool_manager`'s configuration of the tool's ports, relayed and kept |
| `/arm_tool_outputs` | `arm_interfaces/ToolOutputs` | `tool_manager`'s outputs, relayed |
| `/arm_console_in` | `std_msgs/String` | a console command, relayed as one `ConsoleLine` |
| `/joint_states` | `sensor_msgs/JointState` | where the arm is: the start of a trajectory whose first point is not at t = 0, and the feedback's `actual` |

## Serves

`/arm_controller/follow_joint_trajectory`, `control_msgs/FollowJointTrajectory`.

| Result | When |
|---|---|
| SUCCESSFUL | the firmware played the last sample and holds, with no error |
| ABORTED, with `error_string` | the arm is stopped (its physical button, the host's stop, or both), the ring ran dry, a chunk was refused, the status went quiet, the goal was preempted, or the goal could not be executed |
| CANCELED | after a cancel, once the firmware holds |

A goal whose joints are not the arm's six, or whose times do not grow, is
refused before it can preempt anything, and so is every goal while the arm is
stopped ("the arm is stopped: rearm first"). The feedback, once per status,
carries the sample being played (`desired`), the last `/joint_states`
(`actual`) and their difference.

| Service | Type | What it does |
|---|---|---|
| `~/estop` | `std_srvs/SetBool` | `true` engages the host's stop, `false` releases it. `system_watchdog` calls it; it answers at once, once the order has gone out |
| `~/set_drives` | `barc_interfaces/SetDrives` | which drivers are on, a mask (63 armed, 0 disarmed, another after one changed by hand, 63 too), and `armed`: whether it is BARC's arming (energised is not armed, 2026-12-01; kept here for the control mode's refusal, never sent to the firmware). `system_watchdog` calls it from `SystemState.drives`; it answers at once, and what the arm did comes back in `ExecStatus.drives` and `/arm_readiness`. It replaces the `std_srvs/SetBool` of contract version 1 |
| `~/zero_joint` | `barc_interfaces/ZeroJoint` | set one encoder's zero (`joint` 1..6). The GUI calls it after "are you sure?"; it sends `arm_interfaces/ZeroJoint` with a new `seq` and answers with the firmware's result (`EncoderState.zero_result`: set and saved, or refused because the arm is moving), at rest armed or not (the owner, 2026-12-08: the arm holds the posture it was jogged to; refused here first while it moves, "J2 zero refused: the arm is moving, wait until it is still"), the encoder does not read, the CAN bus is down, no such joint), or after 3 s with "the arm did not answer" |
| `~/set_control_mode` | `barc_interfaces/SetControlMode` | each joint open or closed loop, `closed_mask` (bit j = joint j+1 closed; contract version 3). The GUI's Status tab → Advanced asks for it through the door (`control_mode`). Refused here, with nothing sent, while the arm is armed (BARC's arming, `SetDrives.armed`; drivers by hand, all six included, are not armed) or moving (a goal here, or the arm playing or stopping), and before the firmware said who it is, with this BARC's contract, and reported its encoders. Otherwise it sends `arm_interfaces/ControlMode` with a new `seq` and answers with the firmware's result (`EncoderState.mode_result`: saved and running, or refused because the arm is armed or moving, or the flash could not be written), or after 3 s with "the arm did not answer" (*The control mode*, below) |

## Publishes

| Topic | Type | Notes |
|---|---|---|
| `<firmware_node>/trajectory_chunk` | `arm_interfaces/TrajectoryChunk` | RELIABLE; only while a goal executes |
| `<firmware_node>/exec_command` | `arm_interfaces/ExecCommand` | RELIABLE; STOP only |
| `<firmware_node>/estop` | `arm_interfaces/Estop` | RELIABLE; on every order of `~/estop`, and every `estop_repeat` while the stop holds |
| `<firmware_node>/drives` | `arm_interfaces/Drives` | RELIABLE; on every call of `~/set_drives`, and every `estop_repeat` while any driver is ordered on |
| `<firmware_node>/zero_joint` | `arm_interfaces/ZeroJoint` | RELIABLE; one per call of `~/zero_joint` |
| `<firmware_node>/control_mode` | `arm_interfaces/ControlMode` | RELIABLE; one per call of `~/set_control_mode` not refused here |
| `<firmware_node>/tool_config`, `tool_outputs`, `console_in` | `arm_interfaces/ToolConfig`, `ToolOutputs`, `ConsoleLine` | RELIABLE; relayed (*Contract versions 2 and 3*) |
| `/arm_readiness` | `barc_interfaces/ArmReadiness` | LATCHED; on every change of what it says, checked every 0.5 s so that a status gone quiet shows too |
| `/arm_encoders`, `/arm_tool_status` | `arm_interfaces/EncoderState`, `ToolStatus` | RELIABLE; relayed from the firmware |
| `/arm_console_out` | `std_msgs/String` | RELIABLE; each line of the firmware's console. A line with `seq` 0 nobody asked for is the firmware's own (the node's events, the CAN link, the stops it made, hw variant): it also goes to `/ui/event_log`, as written (a warning when it says refused, lost, silent, ...: `FIRMWARE_WARN_WORDS`) |
| `/ui/event_log` | `barc_interfaces/EventLog` | startup, every result that is not SUCCESSFUL, with its reason, every change of the arm's stop or of its drives, as the arm reports them, who the firmware is when a session opens (an ERROR when its contract version is not this BARC's: "it will not be armed"), every zero's result, and every control mode's result or refusal |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | busy while a trajectory executes; degraded while the arm is stopped ("the arm is stopped (host stop)") or any driver is off, naming them ("the arm's drives are de-energised" when all are, "the arm's drivers J1, J4, J5, J6 are de-energised" after a stop) |

## The drivers

Since contract version 2 the order is a mask, one bit per driver (bit j =
`joint_(j+1)`), not one bool. `system_watchdog` forwards
`SystemState.drives` to `~/set_drives`; this node sends `Drives`, with a new
`seq` when the mask changed and the same one when it did not, and sends it
again every `estop_repeat` while any driver is ordered on, so a firmware that
rebooted or reconnected does not stay powered by an order it no longer has.
`seq` never falls below the wall clock in seconds, like the stop's.

The firmware obeys it only by its own rules (`arm_interfaces/msg/Drives.msg`):
at rest; on only with the arming checklist passing and no stop latched; while
a stop holds it never cuts J2, J3 and J5. An order it does not obey is not an
error of the topic: `ExecStatus.drives` keeps saying what the drivers are and
`checks_failed` says why, and both reach the operator through
`/arm_readiness`. Like the stop, this node decides nothing about the drives.

## Contract versions 2 and 3

**`/arm_readiness`** (`barc_interfaces/ArmReadiness`, latched) says whether
the real arm may be armed, from `barc_arm_control/readiness.py`, pure
functions over the contract's messages:

| It is not ready when | `reason` |
|---|---|
| the firmware has not said who it is this session (no `FirmwareInfo`) | "the arm's firmware has not said who it is (no FirmwareInfo)" |
| its `contract_version` is not `FirmwareInfo.CONTRACT_VERSION` | "the arm's firmware speaks contract N, this BARC speaks 3: flash a matching firmware" |
| no status, or one older than `status_timeout` | "no status from the arm" |
| a check of `ExecStatus.checks_failed` fails | "arming checklist: " and what each failing check means (the CAN bus, the node's CAN protocol, an encoder, the drivers, the tilt, the configuration, a latched stop); a bit this BARC does not know is "check N" |

It also carries the firmware in one line ("PCB-Central 0.1.0 mock, USB,
contract 3"), both contract versions, the failing checks by name and the
drivers energised. `mode_manager` refuses `enable` with its `reason` while it
is not ready; the GUI's Status tab shows it.

**The relays.** This is still the only node that talks to the firmware, so the
rest of version 2 goes through it, on fixed host topics that do not depend on
`firmware_node`:

| Host topic | Way | Firmware topic | Type |
|---|---|---|---|
| `/arm_encoders` | ← | `<firmware_node>/encoders` | `EncoderState` |
| `/arm_tool_config` | → | `<firmware_node>/tool_config` | `ToolConfig`; latched on the host side, kept, and sent again to every new session (a new `FirmwareInfo`): a firmware that rebooted knows nothing of the tool |
| `/arm_tool_outputs` | → | `<firmware_node>/tool_outputs` | `ToolOutputs` |
| `/arm_tool_status` | ← | `<firmware_node>/tool_status` | `ToolStatus` |
| `/arm_console_in` | → | `<firmware_node>/console_in` | `std_msgs/String` → `ConsoleLine` (ASCII, cut to 96 bytes, a growing `seq`) |
| `/arm_console_out` | ← | `<firmware_node>/console_out` | `ConsoleLine` → `std_msgs/String` |

`/arm_fault` (`arm_interfaces/ArmFault`) is not relayed: the firmware
publishes it itself, as it does `/joint_states`.

`/arm_encoders` is the whole `EncoderState`, so the fields contract version 3
added reach the GUI as they come: `closed_loop` (each joint's configured
mode) and `closed_active` (the joints running closed loop now: configured
closed, its encoder reading and its zero saved), with `mode_seq` and
`mode_result`.

### The control mode

Contract version 3: each joint runs open loop (the steps alone) or closed
loop (a PID on its encoder corrects the steps). The board owns it: it is
saved in its flash (the console's `closed_loop` key) and runs from then on,
also after a reboot. A joint configured closed runs open loop while its
encoder does not read or has no zero saved; `EncoderState.closed_active`
says which run closed now.

`~/set_control_mode` (`barc_interfaces/SetControlMode`, the door's
`control_mode`) takes the whole mask. What it does:

| When | It answers |
|---|---|
| no `FirmwareInfo` this session | "control mode refused: the arm's firmware has not said who it is (no FirmwareInfo)", nothing sent |
| a firmware of another contract version | "control mode refused: the arm's firmware speaks contract N, this BARC speaks 3: flash a matching firmware", nothing sent (a version 2 firmware has no control mode) |
| no `EncoderState` yet | "control mode refused: the arm has not reported its encoders yet", nothing sent |
| the arm armed: the last `~/set_drives` was BARC's arming (`armed` true; all six on by hand is not armed, the owner, 2026-12-01) | "control mode refused: the arm is armed, disarm it first", nothing sent. J2, J3 and J5 holding after a stop, or drivers by hand, are not armed: the firmware accepts it then |
| a goal executing or waiting here, or the arm FILLING, PLAYING or STOPPING | "control mode refused: the arm is moving: wait until it is still", nothing sent |
| otherwise | `ControlMode` goes out with a new `seq` (above the last, never below the wall clock in seconds at the node's start: the firmware ignores a seq not above the last it handled), and the answer waits for the `EncoderState` whose `mode_seq` is that seq |
| `MODE_DONE` | success, "control mode saved: closed loop J1, J2, J3, J5; open loop J4, J6" ("every joint open loop", "every joint closed loop") |
| `MODE_REFUSED_ARMED` | "control mode refused: the arm is moving" (master-slave: the board no longer refuses for being armed, only when it is not at rest) |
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
3. **Sent** in chunks of 32 samples, the last one marked `last`. Until the
   firmware reports the new id, only the first chunk goes out: a later chunk of
   a new id that arrived first would be refused.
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

**A trajectory nobody owns** — its first chunk arrived after its goal had
ended, or it was left playing by an earlier run of this node — is stopped.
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
`Estop` is about the arm: the firmware stops it within one period, without
the ramp, cuts its drives and stays stopped until the stop is released
(`arm_interfaces`, *The emergency stop*). The host's stop is decided in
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
- **While the arm is stopped** — this node's own order, or `stop` in a fresh
  status — the goal executing and the one waiting end ABORTED, "trajectory
  aborted: the arm is stopped (physical button)", "(host stop)" or
  "(physical button and host stop)", and new goals are refused (since
  version 2 also "(host silent 3 s)" and "(CAN bus silent 3 s)", the
  firmware's own stops). The heartbeat says the same, degraded, until the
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
stop)" and, since version 2, "the arm's drivers energised: J2, J3 only"
(the firmware keeps those two holding the arm). The button pressed on top
of it gives "the arm is stopped (physical button and host stop)", and
released, "(host stop)" again: only the rearm clears the host's stop. The
rearm reads "stop released; IDLE" (`mode_manager`), "stop release sent
to the arm over USB" (`system_watchdog`), and here "the arm's stop is
released" and "the arm's drives are energised".

## Parameters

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
| `estop_repeat` | 0.5 s | how often the host's stop goes out again while it holds: well inside the seconds a session takes to come back |

## Where it runs

`projects/barc/scripts/arm_stack.sh up` starts it with `robot_state_publisher` and
`move_group`, from `link_manager`'s `real_stack.launch.py`, on the wall clock.
`link_manager` counts it as one more piece of the real arm's stack: if it dies,
`arm_stack.sh up` relaunches it alone. `arm_stack.sh down` and `stop.sh` bring
it down with the rest of that stack. With the simulator there is no
`arm_control`: Gazebo's controller serves the action. Its output goes to
`/tmp/arm_launch.log` with the other nodes'.

`firmware_node` names the firmware's node, whose topics are private to
it. Its default is the node of the test firmware for the controller board;
a firmware of another name is one more entry in the node's `parameters` in
`real_stack.launch.py`, and nothing else changes.

## Measured

With the test firmware on the controller board (an ESP32-P4 with no motors,
which plays the samples and reports them as its joint states), through the
door, with the GUI up:

These tables were measured with **contract version 1** and
`~/pruebas/barc_link_mock` (one build per transport, a bool `energised` for
the drives); versions 2 and 3 and the central's `mock` variant are not
measured on the board yet.

| | USB (921600 baud) | WiFi |
|---|---|---|
| a goal (`goto demo/P1`) | reached, 3.6 s | reached, 3.0 s |
| the routine `demo` | finished, 5.8 s | finished, 5.8 s |
| each `/joint_states` sample while playing, against the polyline of the samples sent | 0.00000° at most, 348 samples | 0.00000° at most |
| jog `+x`, `-x`, `+j1`, `-j1` | back to the same TCP, 0.00 mm | |
| stop 0.3 s into the routine | "cancelled at sample 150 of 566", still 1.4 s after the order, 2.66° of joint travel and 30.5 mm of TCP along the path while braking | "cancelled at sample 156 of 567", 2.92°, 32.9 mm |
| ring emptied by the firmware 0.3 s into a goal | ABORTED, "the arm's ring ran dry at sample 125 of 248: the chunks did not arrive in time"; the next goal reached | |
| a routine paused in the middle of a straight move, an arc and a free move | braked 14, 8.5 and 24 mm along the path in about 0.65 s, stayed within 0.031 mm of the line and 0.094 mm of the circle's radius, moved again 0.22 to 0.36 s after play, and ended 0.000 mm from its last point | |
| the door's `estop` 0.8 s into a goal (`goto demo/P3`) | `Estop` out 5 to 12 ms after the door, again every 0.5 s; `HOLDING`/`ESTOP`, `stop` `HOST`, `energised` false 5 to 13 ms after it; the arm stopped 0.19 to 1.02 samples past the order by the stamps of `/joint_states`, from full speed to still with nothing in between; the goal ended, "trajectory aborted: the arm is stopped (host stop)" | `Estop` 6 to 9 ms after the door; the status 20 to 39 ms after it; 0.00 samples past the order on the board's own count (0.44 to 2.74 by the stamps, which carry the link) |
| the rearm through the door | `stop` `NONE`, `energised` true, `IDLE` 17 to 30 ms after the door; the next goal reached | 13 to 45 ms; reached |
| the physical button (test scenario 3) on top of the host's stop | `BOTH`; the door's rearm refused ("the physical stop is still pressed: release the button on the arm"); the button released leaves `HOST`; the rearm clears it | |

Measured over five runs on USB and five on WiFi. On the board the order
acts before the next sample: over WiFi the firmware's console counts the
samples it played between taking the order and holding the arm, and it
is 0.00 every time.

The braking is the firmware's plus the link: the hold order goes out when the
stop is asked for, and the arm comes to rest further along its path, each
joint braking at most at 90 % of its studied acceleration limit. There is no
fixed time: a slow motion stops in tenths of a second, a fast one takes longer.
The measurements above were taken with the old fixed 300 ms ramp (before
2026-10-01).

## What it does not do

**It does not decide.** It knows nothing of modes, jog, routines or IK, and it
never moves the arm on its own: with no goal it sends no trajectory. The
emergency stop is `mode_manager`'s and `system_watchdog`'s; this node carries
it and does not engage or release it by itself.

**It does not build a ramp.** Stopping is the firmware's, along the samples it
already has; the emergency stop is the firmware's too, each joint braked on
its own at its maximum deceleration. The host
cannot brake without the link's latency.

**It does not replan.** A goal that fails fails; what comes next (replanning
from where the arm stands, resuming a paused routine) is `motion_controller`'s.
