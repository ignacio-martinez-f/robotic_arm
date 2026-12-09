# arm_interfaces

The contract between the host and the arm's firmware: executing a
trajectory on the real arm, stopping it, arming it, and everything else the
firmware and BARC say to each other, through the USB and WiFi ports.
Fourteen messages and nothing else — no nodes, no logic.

**Contract version 3** (`FirmwareInfo.CONTRACT_VERSION`, 2026-12-01: each
joint's control mode; version 2, 2026-11-29, `projects/barc/firmware/PLAN.md`,
Stage 3). The firmware reports the
version it was built with when its session opens, and BARC refuses to arm
a firmware of another one, saying why. The version is raised with every
change of `test/test_contract.py`, which records the history.

| Message | Direction | Topic | What it carries |
|---------|-----------|-------|-----------------|
| `TrajectoryChunk` | host → firmware | `~/trajectory_chunk` | up to 32 resampled samples of one trajectory, with the end mark |
| `ExecStatus` | firmware → host | `~/exec_status` | what is loaded, what is played, room left, state, why it ended; the arm's stop (its sources as bits), the drivers energised (a mask) and the arming checklist's failing checks |
| `ExecCommand` | host → firmware | `~/exec_command` | `STOP` and `CLEAR` for the trajectory held |
| `Estop` | host → firmware | `~/estop` | the host's emergency stop and its release, repeated twice a second while it holds |
| `Drives` | host → firmware | `~/drives` | which drivers are on, a mask: all to arm, none to disarm, one changed by hand from BARC's Advanced section; repeated twice a second while any is on |
| `FirmwareInfo` | firmware → host | `~/firmware_info` (latched) | the board, its variant (hw, mock) and version, the contract version, the transport its session married |
| `ArmFault` | firmware → host | `/arm_fault` | what the arm says is wrong with itself (tilt, encoders, driver); moved here from `barc_interfaces`, with fixed sizes |
| `EncoderState` | firmware → host | `~/encoders` | each encoder's angle and whether it reads, 5 Hz; the result of the last zero; each joint's control mode, configured and running (version 3), and the result of the last `ControlMode` |
| `ZeroJoint` | host → firmware | `~/zero_joint` | set one encoder's zero (BARC asks "are you sure?" first) |
| `ControlMode` | host → firmware | `~/control_mode` | each joint open or closed loop (version 3), saved in the board's flash, only disarmed and at rest |
| `ToolConfig` | host → firmware | `~/tool_config` | how the tool's ten ports are used, their raw limits, and what each does on a stop, on a CAN loss and in the tool's safe mode |
| `ToolOutputs` | host → firmware | `~/tool_outputs` | some outputs, all at once, raw |
| `ToolStatus` | firmware → host | `~/tool_status` | the ports as the node has them, 10 Hz |
| `ConsoleLine` | both | `~/console_in`, `~/console_out` | one line of the firmware's console, fixed size (the configuration in flash, PLAN.md "Configuration") |

All are RELIABLE. `ExecStatus` is published at 20 Hz and on every change.
`/joint_states` and `/estop_button` are standard messages the firmware
publishes as well; `~` is the firmware's node (`arm_control`'s
`firmware_node`, `/barc_link_mock` today: the name the central's firmware
keeps, in both variants, until BARC changes it on purpose).

## What version 3 changed, and why

| Change | Why |
|---|---|
| `ControlMode` (new); `EncoderState` + `closed_loop`, `closed_active`, `mode_seq`, `mode_result` | each joint may run open loop or closed loop (a PID on its encoder, firmware Stage 7), and a joint configured closed runs open while its encoder does not read or has no zero: the owner (2026-12-01) wants each joint's mode shown beside its encoder in the Status tab and chosen in its own box in Advanced |

## What version 2 changed, and why

| Change | Why |
|---|---|
| `Drives.on` (bool) → `Drives.mask`; `ExecStatus.energised` → `ExecStatus.drives` (masks, bit j = joint_(j+1)) | each driver on its own from the Status tab's Advanced section (decision 3), and an emergency stop leaves J2, J3 and J5 on: one bool could not say that |
| `ExecStatus.stop` gains `STOP_HOST_SILENT` and `STOP_CAN_SILENT` | the host or the CAN bus silent for 3 s is an emergency stop of its own (decision 5), and its reason has to reach BARC's log |
| `ExecStatus.checks_failed` and the `CHECK_*` bits | the arming checklist (decision 1): named checks, so a new one is a new constant, never a new layout |
| `FirmwareInfo` and `CONTRACT_VERSION` | a firmware of another contract connects and reads the layout wrong; now BARC knows and refuses to arm it |
| `ArmFault` moved in, `joint` a number, no header and no strings | the firmware depends on this package only, and micro-ROS allocates statically |
| `EncoderState`, `ZeroJoint` | the encoders' angles beside their joints, and the zero button (decision 7) |
| `ToolConfig`, `ToolOutputs`, `ToolStatus` | the tool's ports driven by the real arm (barc_tool_manager's firmware driver), its stop values, its CAN loss behaviour and its safe mode (decision 9) |
| `ConsoleLine` | the console in USB mode, where micro-ROS owns the only USB |

On BARC's side `arm_control` is still the only node that talks to the
firmware: it publishes `/arm_readiness` (whether the arm may be armed, and
why not) and relays the encoders, the tool and the console on fixed host
topics (`/arm_encoders`, `/arm_tool_config`, `/arm_tool_outputs`,
`/arm_tool_status`, `/arm_console_in`, `/arm_console_out`). Its README has
the details.

The host side is `arm_control`, the node that serves
`/arm_controller/follow_joint_trajectory` for the two real ports, the role the
Gazebo controller plays with the simulator. MoveIt and `motion_controller`
hand it trajectories without knowing which of the three is on the other end.

## Why a package of its own

The firmware compiles these messages inside its micro-ROS build, so every
change here means rebuilding that build and reflashing the arm.
`barc_interfaces` changes whenever the application does, and if the firmware
depended on it, every new service for the GUI would be a reflash. So this
package is small, meant to stay put, and depends on no other message package:
whatever it depended on, the firmware would have to compile too. Since
version 2 it is the whole contract between the arm and BARC: `ArmFault`,
which lived in `barc_interfaces` until then, moved in (with fixed sizes, no
header and no strings), and every message the firmware publishes or reads
is here, apart from the standard `/joint_states` and `/estop_button`.
`test/test_contract.py` pins the fields, their order, their types and the
constants' values, because the micro-ROS agent matches topics by type name
only, and a layout that changed on one side still connects and is read wrong.

## The flow

1. The host resamples the planned trajectory to a fixed period (10 ms), with
   position and velocity per joint, so the firmware only advances an index
   with its own clock and interpolates between two neighbouring samples.
2. It sends the samples in chunks of 32, and a chunk only when `ExecStatus`
   says the ring has room for a whole one. Beyond sending again from
   `loaded_index` when a chunk is plainly lost, there is no retransmission of
   its own, because the reliable topics resend while the session lives and a
   dead session empties the ring, which ends the goal like any other failure.
3. The last chunk carries the end mark, which also starts playback of a
   trajectory too short to reach the start fill, and tells the firmware that
   an empty ring afterwards is the end and not an underrun.
4. Every way of cutting a trajectory short — stop, pause, an empty ring, a
   lost session — is the same one in the firmware: a velocity ramp from 1 to
   0 over the samples it already has, so the arm brakes along its path, then
   the ring is emptied and the position held. The emergency stop is the one
   exception (below). (The ramp is shaped by each joint's acceleration, 90 %
   of `joint_limits.yaml`, not by a fixed time: ExecStatus.msg.)

What the host does after a stop is its own business and not in the contract:
a paused goal or routine resumes as a new trajectory planned from where the arm
stands (`motion_controller`'s README, *Stop and pause*).

## The emergency stop

`ExecCommand` STOP and `Estop` both empty the ring; only the emergency stop
also de-energises the motors, and after it the arm has to be armed again. The
button and `Estop` do the same task; only their propagation differs: the
button acts in the firmware without asking the host and reports it, and the
host latches the stop for the rest of BARC. They differ in three more
ways, and each is why `Estop` is a message of its own and not a third command:

- **Priority.** The firmware sets a flag from `Estop` and its player reads it
  on every tick before it takes the next sample, so the stop acts within one
  period (10 ms) however many chunks are queued. On the topic of the
  trajectory's commands it would wait its turn.
- **Not along the path.** Every joint brakes on its own at its maximum
  deceleration, and then the drives are cut. Which drives is the firmware's
  policy and never travels in the message: all but J2, J3 and J5, which stay
  energised holding, because they hold the arm against gravity.
- **Latched.** It holds until it is released, and while it holds every chunk
  is dropped. `ExecStatus.stop` says who holds it: `STOP_BUTTON` (the
  physical button), `STOP_HOST` (`Estop`), `STOP_BOTH`, and since version 2
  `STOP_HOST_SILENT` and `STOP_CAN_SILENT` (the silences). Each source
  releases only its own: an `Estop` with `engage` false never clears the
  button; a silence clears when its link speaks again. With `stop` back at
  `STOP_NONE` the arm waits in `IDLE` with its
  drives as the stop left them (J2, J3 and J5 holding), and BARC leaves it
  disarmed (the owner, 2026-11-30): nothing re-arms on its own. The rearm is
  the first arming again: after the arming checklist passes, a new `Drives`
  order with `DRIVES_ALL` powers the rest, and the host sends the first
  HOME. While it is disarmed a mask set by hand (one driver at a time) is a
  new order too, and a zero (`ZeroJoint`) is accepted.

Side by side, as the firmware has to honour them:

| | `ExecCommand` STOP | `Estop` |
|---|---|---|
| About | the trajectory held | the arm |
| Topic | `~/exec_command`, in its turn with what the host sent before it | `~/estop`, its own |
| Acts | when the firmware reads it | on the next tick, before the next sample: within one period |
| The arm | brakes along its path, each joint at most at 90 % of its studied acceleration limit: a slow motion stops in tenths of a second, a fast one in up to about 2.3 s | each joint brakes on its own at its maximum deceleration (100 % by default, the firmware's configuration), not along the path |
| The ring | emptied | emptied, and every chunk dropped while it holds |
| The drives | powered | cut once braked, all but J2, J3 and J5, as the firmware's policy says (`drives` shows J2, J3 and J5 only) |
| The status | `HOLDING`, `ERROR_STOPPED` | `HOLDING`, `ERROR_ESTOP`, `stop` `STOP_HOST`, or `STOP_BOTH` with the button |
| Afterwards | the next trajectory plays | nothing, until `Estop` with `engage` false and a `seq` not lower than the stop's; with `stop` at `STOP_NONE`, `IDLE` with the drives as the stop left them (J2, J3 and J5 holding), disarmed, until a new `Drives` order: the rearm (`DRIVES_ALL`, after the arming check) or a mask set by hand |
| Sent again | while the trajectory still plays | twice a second while it holds |
| On the host | `arm_control`, for `motion_controller`'s stop, pause and hold, and for a goal over a running one | `arm_control`, when `system_watchdog` calls its `~/estop` |

The physical button is the same stop as `Estop` inside the firmware, with
`STOP_BUTTON` for its source, and only the button releases it.

The two stops travel in opposite directions. The physical button acts in the
firmware first and is reported up (`/estop_button`, and `ExecStatus`); the
host's stop is decided in ROS and sent down. `seq` grows with every new
order, and the firmware ignores one lower than the last it obeyed, so a
release delayed on the way cannot undo a stop sent after it. The host sends
the stop again twice a second while it holds, because a micro-ROS
subscription keeps nothing across a session that is rebuilt.

## Layout of a chunk

`position` and `velocity` are flat arrays, sample-major, joints `joint_1` to
`joint_6` in that order and always all six:

```
position[s * 6 + j]      sample s = 0..count-1, joint j = 0..5   (rad, rad/s)
```

They are fixed at 192 (`SAMPLES_PER_CHUNK` 32 × `JOINT_COUNT` 6) because
micro-ROS allocates statically: a fixed array is a buffer the firmware
reserves once at boot, with no length to check. A short last chunk still
travels whole and the unused tail is ignored. One chunk is about 1.5 KB,
more than one micro-ROS transport frame, so the firmware's reliable stream has
to be able to hold a fragmented message.

At 10 ms per sample a chunk is 0.32 s of motion, and the ring holds at least
2 s (200 samples): about six chunks ahead, which rides out a WiFi hiccup
without the host having to send faster than about three chunks a second.

## Indices are counts

`executed_index` and `loaded_index` count samples of `trajectory_id`: the
first is the index of the next sample to play, the second the `first_index`
the next chunk must carry. They start at 0, so they need no "nothing yet"
value. A chunk that is not the next one expected is dropped without
complaint, and the host sends again from `loaded_index`: a lost chunk costs
one status period. A goal is done when `executed_index` reaches the
trajectory's length and the state is back at `HOLDING` with `ERROR_NONE`.

## In the firmware

The firmware (`projects/barc/firmware`) builds this package into its
micro-ROS library as an extra package, from a copy of this folder, and
nothing else of BARC. The copy is made **on every build** by
`firmware/tools/sync_arm_interfaces.sh`, which rebuilds the library when
the package changed, and `firmware/tools/check_arm_interfaces.sh` fails the
build (and the CI) when the library does not carry the package as it is
here. `firmware/central/main/contract_check.c` checks, at compile time,
every constant the firmware's own logic uses (`contract.h`) against the
generated headers. A firmware built from an older copy would still connect
and read the new layout wrong: that is what `test/test_contract.py` and
`FirmwareInfo.contract_version` exist to make a deliberate act.
