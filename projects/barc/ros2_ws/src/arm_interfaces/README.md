# arm_interfaces

The contract between the host and the arm's firmware for executing a
trajectory on the real arm, and for stopping it, through the USB and WiFi
ports. Five messages and nothing else — no nodes, no logic.

| Message | Direction | Topic (firmware node) | What it carries |
|---------|-----------|-----------------------|-----------------|
| `TrajectoryChunk` | host → firmware | `~/trajectory_chunk` | up to 32 resampled samples of one trajectory, with the end mark |
| `ExecStatus` | firmware → host | `~/exec_status` | what is loaded, what is played, room left, state, why it ended, the arm's stop and whether its drives are powered |
| `ExecCommand` | host → firmware | `~/exec_command` | `STOP` and `CLEAR` for the trajectory held |
| `Estop` | host → firmware | `~/estop` | the host's emergency stop and its release, repeated twice a second while it holds |
| `Drives` | host → firmware | `~/drives` | the drives on or off: the power-on protocol (ENABLE, DISABLE), repeated twice a second while on. **Defined 2026-11-27, not in the firmware yet** |

All five are RELIABLE. `ExecStatus` is published at 20 Hz and on every change.
What the arm already reports — `/joint_states`, `/estop_button`,
`/arm_fault` — is not part of this package and does not change with it.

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
whatever it depended on, the firmware would have to compile too. One message
the firmware publishes still lives outside it, `barc_interfaces/ArmFault`;
the firmware's plan (`projects/barc/firmware/PLAN.md`, Stage 3) moves it in,
with the contract's own version number, so that this package is the whole
contract between the arm and BARC.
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
also de-energises the motors and has to be rearmed. They differ in three more
ways, and each is why `Estop` is a message of its own and not a third command:

- **Priority.** The firmware sets a flag from `Estop` and its player reads it
  on every tick before it takes the next sample, so the stop acts within one
  period (10 ms) however many chunks are queued. On the topic of the
  trajectory's commands it would wait its turn.
- **Not along the path.** Every joint brakes on its own at its maximum
  deceleration, and then the drives are cut. Which drives is the firmware's
  policy and never travels in the message: all but J2 and J3, which stay
  energised holding, because they hold the arm against gravity.
- **Latched.** It holds until it is released, and while it holds every chunk
  is dropped. `ExecStatus.stop` says who holds it: `STOP_BUTTON` (the
  physical button), `STOP_HOST` (`Estop`) or `STOP_BOTH`. Each source
  releases only its own: an `Estop` with `engage` false never clears the
  button. With `stop` back at `STOP_NONE` the arm waits in `IDLE` with its
  drives still off: only `Drives` (the rearm) powers them again, and the
  host sends HOME; nothing resumes on its own.

Side by side, as the firmware has to honour them:

| | `ExecCommand` STOP | `Estop` |
|---|---|---|
| About | the trajectory held | the arm |
| Topic | `~/exec_command`, in its turn with what the host sent before it | `~/estop`, its own |
| Acts | when the firmware reads it | on the next tick, before the next sample: within one period |
| The arm | brakes along its path, each joint at most at 90 % of its studied acceleration limit: a slow motion stops in tenths of a second, a fast one in up to about 2.3 s | each joint brakes on its own at its maximum deceleration (100 % by default, the firmware's configuration), not along the path |
| The ring | emptied | emptied, and every chunk dropped while it holds |
| The drives | powered | cut once braked, all but J2 and J3, as the firmware's policy says (`energised` false) |
| The status | `HOLDING`, `ERROR_STOPPED` | `HOLDING`, `ERROR_ESTOP`, `stop` `STOP_HOST`, or `STOP_BOTH` with the button |
| Afterwards | the next trajectory plays | nothing, until `Estop` with `engage` false and a `seq` not lower than the stop's; with `stop` at `STOP_NONE`, `IDLE` with the drives off until `Drives` turns them on (the rearm) |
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

The firmware builds this package into its micro-ROS library as an extra
package, from a copy of this folder, and nothing else of BARC:
[`dependencies.md`](../../../dependencies.md), section 7, has the step.
After any change here the copy is replaced and the library rebuilt, on
every build of the firmware; a firmware built from an older copy still
connects and reads the new layout wrong, which is what
`test/test_contract.py` exists to make a deliberate act.
