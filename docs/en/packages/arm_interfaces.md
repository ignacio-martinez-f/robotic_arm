> Spanish version: [../../es/packages/arm_interfaces.md](../../es/packages/arm_interfaces.md)

# arm_interfaces

The contract between the host and the arm's firmware: executing a trajectory
on the real arm, stopping it, arming it, and everything else the firmware and
BARC say to each other through the USB and WiFi ports. Fourteen messages and
nothing else: no nodes, no logic. The package folder is
`projects/barc/ros2_ws/src/arm_interfaces/`.

This page is the reader's index of that contract: which topic each message
travels on, with which QoS and at what rate, who publishes it and who reads it,
on the firmware side and on the host side. Every entry cites the code it was
read from. What the code does not say is not stated here. The fields and their
constants are in the `.msg` files, which are the definition.

## Contract version

`FirmwareInfo.CONTRACT_VERSION` is 3
([`FirmwareInfo.msg`](../../../projects/barc/ros2_ws/src/arm_interfaces/msg/FirmwareInfo.msg)).
The firmware builds with the same number (`CONTRACT_VERSION` in
`projects/barc/firmware/central/main/contract.h:63`, checked against the
generated header by `contract_check.c`) and reports it in `FirmwareInfo` when
its session opens (`uros_v2.c:464`). The host compares it with its own and
refuses to arm a firmware that differs, saying why
(`barc_arm_control/readiness.py:119-121`). The micro-ROS agent matches topics
by type name only, so a firmware built with another layout connects and reads
the messages wrong; the version is what makes that visible. It is raised with
every change of `test/test_contract.py`.

## Where the messages travel

`~` is the firmware's node. Its name is `barc_link_mock` in both firmware
variants (`firmware/central/main/uros.c:144`, `uros_v2.c:87`), and the host
node `arm_control` reads it from its parameter `firmware_node`, default
`/barc_link_mock` (`barc_arm_control/arm_control_node.py:204`). The firmware's
subscriptions are RELIABLE, KEEP_LAST.

| Message | Topic | Direction | Rate | Firmware side | Host side |
|---|---|---|---|---|---|
| `TrajectoryChunk` | `~/trajectory_chunk` | host to firmware | one chunk whenever the ring has room for a whole one | subscribes, depth 16 (`uros.c:218,670-671`) | `arm_control` publishes, RELIABLE depth 32 (`arm_control_node.py:324-326`) |
| `ExecStatus` | `~/exec_status` | firmware to host | 20 Hz on a fixed schedule, and on every change of the player (`uros.c:154,727-785`) | publishes, created with `rclc_publisher_init_default` (`uros.c:655-657`) | `arm_control` subscribes, RELIABLE depth 10 (`arm_control_node.py:333-334`); no other package imports it |
| `ExecCommand` | `~/exec_command` | host to firmware | when the host orders; `arm_control` sends STOP only | subscribes, depth 10 (`uros.c:219,673-674`) | `arm_control` publishes, RELIABLE depth 10 (`arm_control_node.py:327-328`) |
| `Estop` | `~/estop` | host to firmware | on engage and on release, and again every `estop_repeat` (0.5 s) while it holds | subscribes, depth 10 (`uros.c:666-668`) | `arm_control` publishes, RELIABLE depth 10 (`arm_control_node.py:329-330`, `estop_drives.py:111-119`) |
| `Drives` | `~/drives` | host to firmware | on every order, and again every `estop_repeat` (0.5 s) while the ordered mask or the arm's reported drives are not 0 (`estop_drives.py:121-130`) | subscribes, depth 10 (`uros_v2.c:394`) | `arm_control` publishes, RELIABLE depth 10 (`arm_control_node.py:331-332`) |
| `FirmwareInfo` | `~/firmware_info` | firmware to host | once when each session opens | publishes, RELIABLE and TRANSIENT_LOCAL, depth 1 (`uros_v2.c:379-381,334-342`) | `arm_control` subscribes with the same profile (`arm_control_node.py:342-345`) |
| `ArmFault` | `/arm_fault` (absolute name) | firmware to host | on change, and once when the session opens (`uros_v2.c:471,498-503`) | publishes, RELIABLE depth 10 (`uros_v2.c:382-383`) | `system_watchdog` subscribes, depth 10 (`system_watchdog_node.py:312`); the GUI subscribes, depth 10 (`barc_gui/src/bridge.cpp:213`) |
| `EncoderState` | `~/encoders` | firmware to host | 5 Hz (`uros_v2.c:88`), and at once when a zero or a mode result is ready (`uros_v2.c:508,571`) | publishes (`uros_v2.c:385-386`) | `arm_control` subscribes and relays it whole to `/arm_encoders` (`arm_control_node.py:356-358`, `zero_and_mode.py:100`); the GUI reads `/arm_encoders`, RELIABLE depth 10 (`bridge.cpp:221-222`) |
| `ZeroJoint` | `~/zero_joint` | host to firmware | when the operator confirms a zero | subscribes (`uros_v2.c:396-397`) | `arm_control` publishes, RELIABLE depth 10 (`arm_control_node.py:353`), from its service `~/zero_joint` (`:393`) |
| `ControlMode` | `~/control_mode` | host to firmware | one per `~/set_control_mode` request that is not refused | subscribes (`uros_v2.c:408-409`); the handler is `console_port_control_mode` (`uros_v2.c:309-313`) | `arm_control` publishes, RELIABLE depth 10 (`arm_control_node.py:354-355`), from its service `~/set_control_mode` (`:395`) |
| `ToolConfig` | `~/tool_config` | host to firmware | when a tool is fitted; `arm_control` keeps the last one and sends it again to every new session | subscribes (`uros_v2.c:399-400`) | `barc_tool_manager` publishes `/arm_tool_config`, latched (`tool_manager_node.py:320`); `arm_control` subscribes to it, latched, and publishes `~/tool_config`, RELIABLE depth 10 (`arm_control_node.py:359-360,363`) |
| `ToolOutputs` | `~/tool_outputs` | host to firmware | one message per `set` of a tool action | subscribes (`uros_v2.c:402-403`) | `barc_tool_manager` publishes `/arm_tool_outputs`, RELIABLE depth 10 (`tool_manager_node.py:321`); `arm_control` forwards it to `~/tool_outputs` (`arm_control_node.py:361,364-365`) |
| `ToolStatus` | `~/tool_status` | firmware to host | 10 Hz (`uros_v2.c:89,521-527`) | publishes (`uros_v2.c:388-389`) | `arm_control` relays it to `/arm_tool_status` (`arm_control_node.py:366-368`); `barc_tool_manager` subscribes to that, RELIABLE depth 10 (`tool_manager_node.py:323`) |
| `ConsoleLine` | `~/console_in` (host to firmware), `~/console_out` (firmware to host) | both | not stated in the code: a line per command and per answer | subscribes `console_in` (`uros_v2.c:405-406`), publishes `console_out` (`uros_v2.c:391-392`) | `arm_control` turns `/arm_console_in` (`std_msgs/String`) into `~/console_in` and `~/console_out` into `/arm_console_out` (`std_msgs/String`) (`arm_control_node.py:369-373`, `firmware_session.py:110-118`) |

Besides these, the firmware publishes two standard messages that are part of
the same session: `/joint_states` (`sensor_msgs/JointState`, 25 Hz,
`uros.c:150,628-629`), which `arm_control` reads as the arm's position
(`arm_control_node.py:336-337`), and `/estop_button` (`std_msgs/Bool`,
RELIABLE, TRANSIENT_LOCAL, depth 1, `uros.c:640-646`), repeated every 500 ms
(`uros.c:174,807`).

On the host side `arm_control` is the only node that talks to the firmware
over these topics. It relays the encoders, the tool and the console on fixed
host topics (`/arm_encoders`, `/arm_tool_config`, `/arm_tool_outputs`,
`/arm_tool_status`, `/arm_console_in`, `/arm_console_out`) whatever the
firmware node is called (`arm_control_node.py:86-100`). `/arm_fault` is not
relayed: the firmware publishes it itself. With the simulator,
`system_watchdog` publishes `/arm_fault` when a fault is injected through its
service `~/simulate_arm_fault` (`system_watchdog_node.py:355`,
`seams.py:60-79`); the same node refuses it over a real port.

The host side of the trajectory is the node `arm_control` of
[barc_arm_control](barc_arm_control.md), which serves
`/arm_controller/follow_joint_trajectory` for the two real ports, the role the
Gazebo controller plays with the simulator.

## The flow

1. The host resamples the planned trajectory to a fixed period, with position
   and velocity per joint, so that the firmware only advances an index with its
   own clock and interpolates linearly between two neighbouring samples. The
   period is the `period_ms` parameter of `arm_control`, 10 ms by default
   (`arm_control_node.py:213`).
2. It sends the samples in chunks of 32 (`TrajectoryChunk.SAMPLES_PER_CHUNK`),
   and sends one only when `ExecStatus.free_slots` has room for a whole one
   (`trajectory.py:342-343`). Besides sending again from `loaded_index` when a
   chunk is plainly lost (`trajectory.py:306,336`, after `resend_after`, 0.5 s
   by default), there is no retransmission of its own: the reliable topics
   resend while the session lives, and a dead session empties the ring, which
   ends the goal like any other failure.
3. The last chunk carries the end mark (`last`). It also starts playback of a
   trajectory too short to reach the start fill (`PLAYER_START_FILL`, 50
   samples, `player.h:29`; `player.c:379`), and tells the firmware that an empty
   ring afterwards is the end and not an underrun.
4. Every way of cutting a trajectory short (a STOP, a pause, an empty ring, a
   lost session, a chunk that breaks the contract) is the same one in the
   firmware: the playback clock slows down along the samples already in the
   ring, so that the arm brakes along its path, as fast as each joint's braking
   acceleration allows; then the ring is emptied and the position is held
   (`player.c:36-53`). The braking acceleration is 90 % of the firmware's
   per-joint table `ARM_JOINT_MAX_ACCEL`
   (`firmware/central/config/arm_default.h:22-30`; its comment says it follows
   `joint_limits.yaml`, whose values differ, see the `barc_moveit_config`
   page), so the stop takes as long as
   the motion needs and not a fixed time. The emergency stop is the one
   exception (next section).

What the host does after a stop is its own business and is not in the contract:
a paused goal or routine resumes as a new trajectory planned from where the arm
stands (`ExecCommand.msg`).

The firmware's ring holds `PLAYER_RING_CAPACITY` samples, 400
(`player.h:25`), reported to the host in `ExecStatus.ring_capacity`; at 10 ms
that is 4 s of motion, a little over twelve chunks.

## The emergency stop

`ExecCommand` STOP and `Estop` both empty the ring. Only the emergency stop
also de-energises the motors, and after it the arm has to be armed again. They
are two messages on two topics for three reasons.

- **Priority.** `Estop` travels on a topic of its own and never queues behind a
  trajectory's commands. The firmware's session handles the stop subscription
  before the chunks in the same pass (`uros.c:693-695`), and the player applies
  the stop flag on every tick before it advances the playhead (`player.c:46-48`),
  so the stop acts within one period however many chunks are waiting.
- **Not along the path.** Each joint brakes on its own at its emergency
  deceleration, `ARM_ESTOP_ACCEL`, 100 % of `ARM_JOINT_MAX_ACCEL` by default
  (`arm_default.h:34-36`), and then the drives are cut. Which drives are cut is
  the firmware's policy and never travels in the message: all but J2, J3 and
  J5, which stay energised holding (`firmware/central/main/drives.h:39-42`,
  `drives.c:84`).
- **Latched.** It holds until it is released, and while it holds every chunk is
  dropped (`player.c:50-51`). `ExecStatus.stop` says who holds it, as bits:
  `STOP_BUTTON` (the physical button), `STOP_HOST` (`Estop`), `STOP_BOTH`,
  `STOP_HOST_SILENT` (the host heard nothing for 3 s while a driver is on,
  `drives.h:35-36`), `STOP_CAN_SILENT` (the CAN bus to the encoders' node
  silent) and `STOP_FOLLOWING` (a joint does not follow its order). Each source
  is released only by itself: an `Estop` with `engage` false never clears the
  button, and a silence clears when its link speaks again. A silent stop
  brakes the same way and cuts no driver (`drives.h:24-26`).

After every source is gone the arm is in `IDLE` with its drives as the stop
left them (`drives.h:19-23`). Nothing re-energises them until the host sends a
new `Drives` order: `DRIVES_ALL` is the arming, which only energises, and
`DRIVES_NONE` at rest is the disarm, the one order that cuts them all. While a
stop holds, no `Drives` order changes anything.

| | `ExecCommand` STOP | `Estop` |
|---|---|---|
| About | the trajectory held | the arm |
| Topic | `~/exec_command`, in order with the other commands | `~/estop`, its own |
| The arm | brakes along its path | each joint brakes on its own, then the drives are cut |
| The ring | emptied | emptied, and every chunk dropped while it holds |
| The status | `HOLDING` with `ERROR_STOPPED` | `HOLDING` with `ERROR_ESTOP`, and `stop` says who |
| Sent again | while the trajectory still plays (`stop_repeat`, 0.2 s) | every `estop_repeat` (0.5 s) while it holds |
| On the host | `arm_control`, for a stop, a pause, a hold, and a goal over a running one | `arm_control`, when `system_watchdog` calls its `~/estop` |

The physical button is the same stop as `Estop` inside the firmware, with
`STOP_BUTTON` as its source, and only the button releases it. The two travel in
opposite directions: the button acts in the firmware first and is reported up
(`/estop_button`, and `ExecStatus`); the host's stop is decided in ROS and sent
down.

`seq` grows with every new order, and the firmware ignores an `Estop` whose
`seq` is lower than the last it obeyed (`uros.c:447-452`), so a release delayed
on the way cannot undo a stop sent after it. `Drives` follows the same rule
(`drives.h:15-16`). The host repeats both while they hold because a micro-ROS
subscription keeps nothing across a session that is rebuilt
(`estop_drives.py:111-130`).

## Layout of a chunk

`position` and `velocity` are flat arrays, sample-major, joints `joint_1` to
`joint_6` in that order and always all six:

```
position[s * 6 + j]      sample s = 0..count-1, joint j = 0..5   (rad, rad/s)
```

They are fixed at 192 (`SAMPLES_PER_CHUNK` 32 times `JOINT_COUNT` 6) because
micro-ROS allocates statically: a fixed array is a buffer the firmware reserves
once at boot, with no length to check. A short last chunk still travels whole
and the unused tail is ignored. The two arrays alone are 1536 bytes (2 x 192 x
4). At 10 ms per sample a chunk is 0.32 s of motion.

## Indices are counts

`executed_index` and `loaded_index` count samples of `trajectory_id`: the
first is the index of the next sample to play, the second the `first_index` the
next chunk must carry. They start at 0, so they need no "nothing yet" value. A
chunk that is not the next one expected is dropped without complaint
(`player.c:33-35`), and the host sends again from `loaded_index`: a lost chunk
costs one status period. A goal is done when `executed_index` reaches the
trajectory's length and the state is back at `HOLDING` with `ERROR_NONE`.

## Why a package of its own

The firmware compiles these messages inside its micro-ROS build, so every
change here means rebuilding that build and reflashing the arm.
`barc_interfaces` changes whenever the application does, and if the firmware
depended on it, every new service for the GUI would mean a reflash. So this
package is small, meant to stay put, and depends on no other message package:
whatever it depended on, the firmware would have to compile too
(`CMakeLists.txt`, `package.xml`, checked by `test/test_package_xml.py`). Every
message the firmware publishes or reads is here, apart from the standard
`/joint_states` and `/estop_button`. `ArmFault` has fixed sizes (no header, no
strings) for the same reason as the rest: micro-ROS allocates statically.

`test/test_contract.py` pins the fields, their order, their types and the
constants' values, because a layout that differs on one side still connects and
is read wrong.

## In the firmware

The firmware (`projects/barc/firmware`) builds this package into its micro-ROS
library as an extra package, from a copy of this folder, and nothing else of
BARC. `firmware/central/CMakeLists.txt:31-61` runs
`firmware/tools/sync_arm_interfaces.sh` on every configure, which copies the
package and has the library rebuilt when it changed; the configure runs again
whenever a file of the package changes. `firmware/tools/check_arm_interfaces.sh`
verifies after the build that the library carries the package as it is here.
`firmware/central/main/contract_check.c` checks at compile time, against the
generated headers, every constant the firmware's own logic uses
(`contract.h`).

## Tests

`test/` holds `test_contract.py` (field order, types and constants of every
message), `test_package_xml.py` (the manifest parses and depends on no other
message package) and `test_flake8.py` (defects only, selection `F,E9`).
