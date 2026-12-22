> Spanish version: [../../es/firmware/central.md](../../es/firmware/central.md)
> Both files have the same structure; change them together.

# PCB-Central firmware (ESP32-P4)

## What the board is

The central is the arm's controller board. It holds the link to BARC (the PC
side) over micro-ROS, drives the six stepper drivers, reads the STOP button, and
talks to the PCB-Nodo over CAN with the protocol of
[`can_protocol.h`](../../../projects/barc/firmware/common/can_protocol.h)
(`CAN_PROTOCOL_VERSION` 1; layouts in [`can_protocol.md`](can_protocol.md)). The
contract with BARC is the `arm_interfaces` package, `CONTRACT_VERSION` 3
(`main/contract.h`).

One code base builds two variants. `main/Kconfig.projbuild` has the choice
`BARC_VARIANT`, set by `sdkconfig.hw` or `sdkconfig.mock`; `build.sh` passes one
of them.

| Variant | What it is |
|---|---|
| `hw` | Drives the arm: the 74HC595 enables, the step generator, the STOP button, the CAN bus to the node, the control task. |
| `mock` | No drivers and no CAN. It plays the trajectory ring and reports the played position as the joint states, so BARC's side can be tried without the arm. |

Both share the micro-ROS session (`uros.c`, `uros_v2.c`), the transports
(`link*.c`), the player (`player.c`), the console and the stored configuration.
`FirmwareInfo.variant` tells BARC which one it talks to.

The code is in
[`projects/barc/firmware/central/`](../../../projects/barc/firmware/central/).
The pure modules (no board header) are also compiled by the host tests (see
"Host tests").

## Tasks, priorities and cores

| Task | File | Priority | Stack [bytes] | Core | Runs |
|---|---|---|---|---|---|
| `arm` (control task, hw) | `arm_hw.c`, `control_task` | `configMAX_PRIORITIES - 2` (`CONTROL_PRIO`) | 6144 (`CONTROL_STACK`) | 1 (`CONTROL_CORE`) | one `control_tick` per wake-up, every `PLAYER_TICK_US` (2000 us = 2 ms) |
| `arm_store` (hw) | `arm_hw.c`, `store_task` | 2 | 3072 | 0 | when the control task queues an encoder count for flash |
| `uros` | `main.c` (`UROS_TASK_*`), body in `uros.c` | 5 | 12288 | 0 | the session loop, one pass every `LOOP_MS` (10 ms) |
| `console` (WiFi mode only) | `console_port.c`, `serial_task` | 3 (`SERIAL_PRIO`) | 4096 (`SERIAL_STACK`) | 0 | reads UART0 with a 20 ms timeout |
| `reset_listener` (WiFi mode only) | `reset_listener.c` | 5 (`TASK_PRIO`) | 4096 (`TASK_STACK`) | not pinned | blocks on a UDP socket |

Two periodic `esp_timer`s, both dispatched from ESP-IDF's `esp_timer` task
(`ESP_TIMER_TASK`) with period `PLAYER_TICK_US`:

| Timer | File | What it does |
|---|---|---|
| `arm_tick` (hw) | `arm_hw.c`, `arm_hw_boot` | wakes the control task |
| `player` (mock) | `player_port_esp.c`, `player_start` | calls `player_tick` |

The link code (`link.c`, `link_uart.c`, `link_udp.c`, `link_softap.c`) creates no
task of its own: `link_marry` runs inside the `uros` task, and the WiFi stack
runs in ESP-IDF's tasks. In the hw variant the player's tick is not a timer: the
control task calls `player_tick` first thing in every `control_tick`, whether a
micro-ROS session is up or not, so the stops and the brake do not wait for BARC.

`app_main` (`main.c`) starts the arm first in hw (`arm_hw_boot`: the 74HC595 is
loaded with "all disabled" before anything else, because it powers up with
random outputs), or the configuration and the player in mock. Then it starts the
console lock (`console_port_init`) and the `uros` task.

## The flow of a trajectory

1. BARC cuts a planned trajectory into `TrajectoryChunk` messages
   (`CONTRACT_SAMPLES_PER_CHUNK`, 32 samples each) and publishes them on
   `~/trajectory_chunk`.
2. `uros.c`, `on_chunk` hands the chunk to `player_offer_chunk` (`player.c`) as a
   `player_chunk_t` that points at the received message. The player appends it
   only when its `first_index` is the next sample expected; a repeated or
   out-of-order chunk is dropped without a word, since BARC sends again from
   `loaded_index`. A chunk of another `trajectory_id` is taken only while the
   state is IDLE or HOLDING and must start at sample 0. While a stop holds, every
   chunk is dropped.
3. The ring holds `PLAYER_RING_CAPACITY` (400) samples. The playback starts when
   `PLAYER_START_FILL` (50) samples are in, or at the chunk marked `last` if the
   trajectory is shorter.
4. Every tick, `player_tick` advances a playhead by the elapsed time over the
   trajectory's `period_ms` and interpolates linearly between the two samples
   around it. The state is one of IDLE, FILLING, PLAYING, STOPPING, HOLDING
   (`CONTRACT_STATE_*`).
5. mock: `joints_fill` in `uros.c` takes `player_output` as the position and
   velocity of `/joint_states`. Before any trajectory has been played it
   reports a slow sine of 0.3 rad (`WAVE_AMPLITUDE_RAD`), period 20 s
   (`WAVE_PERIOD_S`), each joint with its own phase.
6. hw: in `control_tick` the mode `MODE_FOLLOW` takes `player_output` as each
   joint's target and `follow_targets` turns the targets into step rates with
   `step_follow_tick_corrected` (`step_follow.c`). The rate of a joint is the one
   that reaches the target's step count by the next tick from the count already
   emitted; it is limited to `follow_vel_margin` times the joint's `max_vel` and
   its change per tick to `follow_accel_factor` times `max_accel`, and never
   above the speed from which the joint can still stop at the target. The rates
   go to `hw_stepper_set_rate` (`hw_stepper.c`), which counts every pulse.
7. The arm enters `MODE_FOLLOW` only when it is armed (every driver ordered on)
   and the player starts PLAYING a trajectory whose id differs from the one it
   held when the arm was armed. The first trajectory after arming is BARC's HOME.
8. `ExecStatus` goes back to BARC at 20 Hz (`EXEC_STATUS_HZ`) and at once on
   every change of state, error, trajectory or stop (`player_changes`). It
   carries `executed_index`, `loaded_index`, `free_slots`, `state`, `error`,
   `stop`, `drives` and `checks_failed`. It is BARC's flow control and its
   heartbeat for the board.

**Flow control.** `free_slots` is `PLAYER_RING_CAPACITY - (loaded - executed)`
(`free_slots` in `player.c`). BARC sends only as many chunks as fit. A chunk that
does not fit, or whose `period_ms` differs from the trajectory's, makes the player
stop the trajectory with error `REJECTED`. If the ring runs dry before a chunk
marked `last` has arrived, the player brakes with error `UNDERRUN`.

**Open and closed loop, per joint.** With the key `closed_loop` at 0 (the
default) the steps are aimed at the setpoint offset by the joint's backlash for
the way it moves (`backlash_up`, `backlash_down`; `closed_loop.c`). With 1, and
while the joint's encoder reads and its zero is saved, a PID on the encoder
(`pid_kp`, `pid_ki`, `pid_kd`) adds a speed correction at every new angle
reading, up to `pid_max_correction` times `max_vel`. `EncoderState` reports
`closed_loop` (configured) and `closed_active` (running closed now). BARC's
`ControlMode` message sets the modes: the board saves them as `set closed_loop`
plus `save` would, refused only while the arm moves, and answers in
`EncoderState.mode_seq` and `mode_result` (`console_port_control_mode`).

**The encoders.** `/joint_states` carries the encoders' angles where they read,
and the angles the steps stand for otherwise, with the speed the steps run at.
By default J1, J2, J3 and J5 have the encoder on the joint, and J4 and J6 on the
motor (`encoder_on_motor`, `ARM_ENCODER_ON_MOTOR`). For a motor-side encoder the
central counts the turns (`joint_unwrap.c`) and keeps the count in flash: the
control task queues it to `store_task` when the arm is still and the count has
moved more than `SAVE_DRIFT` (1024 counts, a quarter of `CAN_ANGLE_COUNTS` 4096)
from the saved one. At boot `unwrap_restore` takes the first reading as the
nearest to the saved count, which is right within half a turn.
`~/encoders` is each encoder's own angle in one turn.

**Zero and tool.** `~/zero_joint` (`arm_hw_zero`) is refused when the joint is
outside 1..6 (`ZERO_REFUSED_JOINT`), while the arm moves (`ZERO_REFUSED_ARMED`,
meaning "moving"), with the CAN link down (`ZERO_REFUSED_CAN`) or with the
joint's encoder not reading (`ZERO_REFUSED_ENCODER`). Otherwise it goes to the
node as `CMD_ZERO` and the answer is the node's event; no answer within
`ZERO_TIMEOUT_MS` (1000) gives `ZERO_REFUSED_CAN`. When the node reports
`ZERO_DONE`, the step counts go to the encoders once the arm is at rest and every
zeroed joint reads again, so nothing moves. `~/tool_config` goes to the node port
by port and is committed there; `~/tool_outputs` goes as three-value frames and a
commit. When the node reports `TOOL_REFUSED` the central sends the configuration
or the outputs again, and it sends the configuration again whenever the CAN link
comes back.

## Stops and what holds the arm

BARC is the master: it decides, and the board obeys and reports. The firmware
holds no rule of BARC's, such as "armed, so no zero". It refuses only what it
physically cannot do (a zero or a flash write while the arm moves, drivers on
with a check failing or a stop latched, a zero with the CAN bus down or the
encoder not reading) and says why. "Armed" is BARC's state (its HOME and
accepted motion); the board's own state is which drivers are on.

**Sources.** The player latches the stop sources apart (`player_set_stop_source`).
`ExecStatus.stop` carries their bits:

| Source | Bit | Set by | Kind |
|---|---|---|---|
| The physical button | `CONTRACT_STOP_BUTTON` | `control_tick`, from `hw_stop_button_pressed` (mock: test knob 3) | cutting |
| BARC's `Estop` | `CONTRACT_STOP_HOST` | `on_host_stop` in `uros.c` | cutting |
| The host silent | `CONTRACT_STOP_HOST_SILENT` | `drives_host_silent`: with a driver on, nothing heard for `DRIVES_HOST_SILENCE_US` (3 s) | silent |
| The CAN link silent | `CONTRACT_STOP_CAN_SILENT` | `control_tick`: the link with the node is down while a driver is on (the link needs `CAN_LINK_TIMEOUT_MS`, 3 s, of silence to go down) | silent |
| A joint not following | `CONTRACT_STOP_FOLLOWING` | `following_tick`, see below | silent |

A **cutting** stop brakes the arm and then cuts the drivers. A **silent** stop
brakes it and cuts nothing: a loss of information is not a physical risk, so the
arm stays held where the brake left it. The host counts as heard on any
`Estop`, any `Drives` order and at session start; BARC repeats its `Estop` while it
holds (its `estop_repeat` parameter, 0.5 s), so a board that rebooted learns it
again.

**Braking.** Two brakes exist, by the kind of stop.

- The emergency stop (any source of the table). The player holds its position at
  once, without a ramp, empties the ring and reports HOLDING with error `ESTOP`
  (`stop_apply` in `player.c`). In hw the control task goes to `MODE_BRAKING` and
  `step_follow_brake` takes each joint on its own, not along the path, to rate 0 at the
  configuration's `estop_accel` (default `ARM_ESTOP_ACCEL`, 100 % of
  `ARM_JOINT_MAX_ACCEL`, `ARM_ESTOP_ACCEL_FRACTION`).
- A trajectory stop: BARC's `ExecCommand` STOP (or CLEAR on a moving arm), a
  rejected chunk, or the ring running dry. The player slows its clock along the
  samples already loaded, so the arm brakes on its path, with each joint
  limited to `stop_accel` (default `ARM_STOP_ACCEL`, 90 % of the acceleration
  table, `ARM_STOP_ACCEL_FRACTION`), then empties the ring and holds
  (`brake_rate` in `player.c`). There is no fixed ramp. Each tick the clock
  slows as fast as every joint allows within `stop_accel`, counting the path's
  own acceleration: where the path already slows down harder, the arm just
  follows it. Two cases stop harder than `stop_accel`. When the samples loaded
  end before the arm has stopped (no `last` mark in the ring), the clock still
  stops by the last sample it has; the ring running dry is called early enough
  (`BRAKE_MARGIN`) that this is rare, and with nothing left ahead the clock
  stops at once. A stop while the ring is still filling, before anything moved,
  holds at once.

**What holds the arm.** When every joint is still after the brake of a cutting
stop, `drives_on_stop` clears every driver except those in `DRIVES_HOLD_MASK`
(`drives.h`): J2, J3 and J5. J2 and J3 carry the arm's weight and J5 the wrist's,
which would swing down and hit whatever is near. A silent stop does not call
`drives_on_stop`. After a stop the mode is `MODE_HOLD` (rates 0) and the arm does
not follow trajectories until it is armed again. While a stop holds, no `Drives`
order changes the drivers (`DRIVES_REFUSED_STOP`); an order is taken as far as
it lowers the mask ordered (a disarm), so that a rearm after the release is a
real arming.

**The STOP button.** An LA38-11ZS wired by its normally closed contact: at rest
it holds GPIO27 at GND; pressing it opens the contact and the pull-up takes the
pin high (`STOP_PRESSED_LEVEL` 1 in `hw_stop_button.c`). A broken wire, a loose
connector or a failed button also reads as pressed, so the arm stops (fail-safe).
The reading is pressed after `STOP_PRESS_MS` (4 ms) steady and released after
`STOP_RELEASE_MS` (50 ms). The board boots with the button read as pressed, so
it starts in a button stop (`CONTRACT_STOP_BUTTON`) that is released only after
50 ms of released readings; its boot line says "stop button PRESSED" and the
control task then tells "STOP button released". The board cannot arm while the
button reads pressed (`CHECK_STOP`).

**The following monitor** (`following.c`). It runs only while every driver is
ordered on and the arm is not braking. A joint is watched while its driver is
on and its encoder reads, and only when the node reports a zero saved in flash
for every joint (`CAN_NS_ZEROS_SAVED` in `can_protocol.h`): with one joint
without a saved zero, no joint is watched. A watched joint whose angle is apart
from its order by more than `following_limit` degrees (default
`ARM_FOLLOWING_LIMIT_DEG`, 5) for `following_time_ms` (default
`ARM_FOLLOWING_TIME_MS`, 200 ms) sets `CONTRACT_STOP_FOLLOWING` and the fault
`FOLLOWING` with the joint's number. The "order" is the setpoint in
`MODE_FOLLOW` and `MODE_CAL`, and where the steps stand otherwise.

**The release.**

| Source | Released when |
|---|---|
| Button | the button reads released |
| Host `Estop` | BARC publishes `Estop` with `engage` false |
| Host silent | the host is heard again, or no driver is on |
| CAN silent | the two boards accept each other again, or no driver is on |
| Following | BARC releases its `Estop` (`arm_hw_host_released`) |

A release does not re-energise anything. With every source gone the player goes
back to IDLE, the drivers stay as the stop left them, and the arm is disarmed for
the board once BARC's disarm has been taken: only a new `Drives` order changes
them (the rearm). Releasing the host `Estop` also forgets the following fault: on
the next tick at rest the control task logs "following fault forgotten" if one was
set, takes every step count to its encoder (`sync_counts_to_encoders`: the
counts, the setpoints, the following monitor, the backlash and the PID states),
so the stale gap of the stopped move does not trip the monitor again. The same
count synchronisation happens at arming.

**Arming.** A `Drives` order is weighed in this order (`drives_order`): a `seq`
below the last one taken is ignored (`DRIVES_IGNORED_SEQ`) and the same `seq`
again only confirms (`DRIVES_REPEATED`); while a stop is latched the order
changes no driver (`DRIVES_REFUSED_STOP`, see *What holds the arm*); with the
arm not at rest it is refused (`DRIVES_REFUSED_MOVING`); an order that turns on
any driver that is off is refused while a check fails
(`DRIVES_REFUSED_CHECKS`). So turning drivers off needs the arm at rest and no
stop latched, and turning any on needs the checklist passing too. When the
ordered mask becomes `CONTRACT_DRIVES_ALL` the control task synchronises the
counts to the encoders and holds there until BARC's next trajectory.

**The checklist** (`arm_checks.c`, `ExecStatus.checks_failed`):

| Check | Fails when |
|---|---|
| `CONTRACT_CHECK_CAN` | the link with the node is not up (`central_link_up`) |
| `CONTRACT_CHECK_NODE` | the node was not heard on this CAN protocol version |
| `CONTRACT_CHECK_ENCODERS` | an encoder does not read, or no angles arrived for `ANGLES_STALE_MS` (200 ms) |
| `CONTRACT_CHECK_DRIVERS` | the 74HC595 does not hold the mask ordered (its last write failed, or the latched mask differs from `drives_actual`) |
| `CONTRACT_CHECK_TILT` | the tilt is unknown (MPU not reading, or no tilt for `TILT_STALE_MS`, 1000 ms) or past `tilt_warn` |
| `CONTRACT_CHECK_CONFIG` | the flash block was bad or of another layout, until a configuration is saved |
| `CONTRACT_CHECK_STOP` | a stop is latched |

**Faults** (`/arm_fault`, the worst one first, `arm_hw_fault`): `TILT_CRITICAL`,
`FOLLOWING` (with the joint), `ENCODER_BUS` (no fresh angles), `ENCODER_LOST`
(with the first joint not reading), `DRIVER` (the 595 write failed), `TILT_WARN`.
It is published at session start and on every change.

**The mock** has no CAN, no encoders and no steps; `drives.c` has the same rules.
The drivers' masks are only reported. The button is the test knob 3
(`~/test_knob`), a cutting stop calls `drives_on_stop` when it engages, a silent
stop (the host silent for 3 s) cuts nothing and clears when the host is heard.
`STOP_CAN_SILENT` and `STOP_FOLLOWING` never show. The checklist fails only on
`CHECK_STOP` and `CHECK_CONFIG`. Encoders report the played position minus the
zeros set since boot (kept in RAM). A zero is refused while the player is
playing or stopping (`ZERO_REFUSED_ARMED`). The tool keeps the configuration,
applies the outputs clamped to the ports' limits where the mode is an output,
and applies each port's `on_estop` when any stop engages; inputs read 0. The
console is the same as hw's, except that `cal` is refused and `save` only
applies the stop braking.

## The connection

One firmware carries both transports; the choice is made once, at boot, in
`link_marry` (`link.c`):

1. UART0 (the CH343) is installed as micro-ROS's custom transport at
   `CONFIG_BARC_USB_BAUD` (default 921600; it must match BARC's agent, the CH343
   line of `SERIAL_CHIPS` in `projects/barc/config/link.env`). The board pings the
   agent for `CONFIG_BARC_USB_WINDOW_MS` (default 10000, range 1000..60000): each
   try is a ping with a 500 ms timeout (`AGENT_PING_TIMEOUT_MS`), with 100 ms
   between tries (`AGENT_RETRY_MS`).
2. An answer marries the session to USB. No access point is raised.
3. No answer: the board raises its WiFi access point (`link_softap.c`, through
   the ESP32-C6 with `esp_hosted` and `esp_wifi_remote`) and the session goes
   over UDP to the agent's address (`link_udp.c`). `reset_listener_start` starts
   the UDP reset listener.
4. The marriage holds until the board resets. A lost session is looked for again
   on the same transport only (`uros_task` loops `agent_wait`, `entities_create`,
   `session_run`).
5. If the access point or the UDP transport cannot start, the board stays on USB,
   looking for the agent there.

The session is judged lost when the output stream has taken no `/joint_states`
sample for `LINK_LOSS_MS` (1500 ms). An agent that was restarted answers pings but
does not know the session, so only the acknowledgements tell. The entities are
destroyed and `uros_task` starts again at the agent wait. Every session of one
boot uses the same XRCE client key, taken from the MAC, so the agent replaces the
old client instead of keeping two. The session asks the agent for its time at
open and every `CLOCK_SYNC_EVERY_MS` (30 s) and stamps `/joint_states` on it.

**The agent address.** The arm's network and the agent's address come from a
file read by `CMakeLists.txt` on every configure: `config/network.local` (not in
git) if it exists, else `config/network.defaults` (generic values, public). The
build writes them as `barc_network.h` in the build directory; an edit takes effect
on the next build, without touching the `sdkconfig`. A bad value fails the build
with the key named; the build warns while the password is the generic one.

| Key | Default | Rule | BARC's side (`projects/barc/config/link.env`) |
|---|---|---|---|
| `ARM_NETWORK` | `ArmNet` | 1 to 32 characters | `ARM_NETWORK` must match |
| `ARM_NETWORK_PASSWORD` | generic | 8 to 63 characters, or empty for an open network | none: only the PC's network settings |
| `ARM_NETWORK_CHANNEL` | 11 | 1 to 13 | none |
| `AGENT_ADDRESS` | `192.168.4.2` | IPv4 | `AGENT_ADDRESS` must match |
| `AGENT_UDP_PORT` | 8888 | number | `AGENT_UDP_PORT` must match |

The board is 192.168.4.1 and leases from .2, so the first machine that joins is
the agent. After changing the file: rebuild, flash, and join the new network from
the PC's network settings.

**The UDP reset listener** (`reset_listener.c`). A UDP socket bound to port 9999
(`RESET_PORT`) on every interface, on its own task, independent of micro-ROS. A
datagram that starts with `RESET_NEMA_P4` (`RESET_MAGIC`) restarts the chip after
200 ms (`RESET_DELAY_MS`). BARC's `scripts/reset_p4.sh wifi` sends it; `reset_p4.sh usb` pulses DTR and
RTS of the CH343 instead.

What BARC sees in each case:

| Situation | What happens |
|---|---|
| USB plugged in and BARC's port open before the board boots, or within its first 10 s | married to USB; BARC reaches `CONNECTED` |
| BARC on WiFi, the PC on the arm's network, nobody on USB | after the window the access point comes up, the PC joins it, the session opens over UDP |
| The board is married to WiFi and BARC opens USB | nothing answers on USB: reset the board with BARC's USB port open, so the next boot finds the agent within its window |
| The board is married to USB and BARC opens WiFi | there is no access point: reset the board with nothing answering on USB |
| A session lost on the same port | the board finds the agent again by itself; BARC's `link_manager` relaunches a dead agent |

BARC's `link.env` gives the CH343 line `-hupcl`, so that stopping the agent does
not reset the board.

## The micro-ROS topics

The node is `/barc_link_mock` in both variants (`NODE_NAME` in `uros.c`,
`NODE_PREFIX` in `uros_v2.c`). It keeps that name because it is the default of
the `firmware_node` parameter of BARC's `arm_control`, and a node name is a
boundary: BARC finds the firmware by it. `~` below is that node. The session has
8 publishers and 10 subscriptions; `micro_ros/colcon.meta` sets
`RMW_UXRCE_MAX_PUBLISHERS` and `RMW_UXRCE_MAX_SUBSCRIPTIONS` to 10 each (the
subscriptions use all of it), `RMW_UXRCE_MAX_SERVICES` to 6 (none used), and the
streams' history to 16 (`RMW_UXRCE_STREAM_HISTORY_INPUT` and `_OUTPUT`). Every
publisher and subscription is reliable. Nothing waits for the agent to confirm a
publish (`PUBLISH_CONFIRM_MS` 0).

Publishers (board to BARC):

| Topic | Type | Rate | QoS beyond reliable | File |
|---|---|---|---|---|
| `/joint_states` | `sensor_msgs/JointState`, `joint_1`..`joint_6` | 25 Hz (`JOINT_STATES_HZ`) | default depth | `uros.c` |
| `/estop_button` | `std_msgs/Bool` | 2 Hz (`ESTOP_PERIOD_MS` 500) and at once on a change | transient local, depth 1 | `uros.c` |
| `~/exec_status` | `arm_interfaces/ExecStatus` | 20 Hz (`EXEC_STATUS_HZ`) and at once on a change | default depth | `uros.c` |
| `~/firmware_info` | `arm_interfaces/FirmwareInfo` | once at session start | transient local, depth 1 | `uros_v2.c` |
| `/arm_fault` | `arm_interfaces/ArmFault` | at session start; hw: and on every change | depth 10 (`QUEUE_DEPTH`) | `uros_v2.c` |
| `~/encoders` | `arm_interfaces/EncoderState` | 5 Hz (`ENCODERS_HZ`) and when a zero or a mode is handled | depth 10 | `uros_v2.c` |
| `~/tool_status` | `arm_interfaces/ToolStatus` | 10 Hz (`TOOL_STATUS_HZ`); hw: once the node's status has arrived | depth 10 | `uros_v2.c` |
| `~/console_out` | `arm_interfaces/ConsoleLine` | per answer, and the unsolicited lines of the hw variant | depth 10 | `uros_v2.c` |

Subscriptions (BARC to board):

| Topic | Type | Depth | What |
|---|---|---|---|
| `~/estop` | `arm_interfaces/Estop` | 10 | the host's emergency stop; a lower `seq` than the last obeyed is ignored, the same `seq` again is a repeat |
| `~/trajectory_chunk` | `arm_interfaces/TrajectoryChunk` | 16 (`CHUNK_QUEUE_DEPTH`) | into the ring |
| `~/exec_command` | `arm_interfaces/ExecCommand` | 10 | STOP or CLEAR for the trajectory held |
| `~/test_knob` | `std_msgs/UInt8` | 10 | test scenarios: 1 drop the next chunk, 2 run the ring dry now, 3 press or release the physical stop (mock only), 4 publish no `exec_status` for 3 s (`STATUS_MUTE_MS`) |
| `~/drives` | `arm_interfaces/Drives` | 10 | the drivers' mask |
| `~/zero_joint` | `arm_interfaces/ZeroJoint` | 10 | zero of one joint |
| `~/tool_config` | `arm_interfaces/ToolConfig` | 10 | the tool's ports |
| `~/tool_outputs` | `arm_interfaces/ToolOutputs` | 10 | the tool's outputs |
| `~/control_mode` | `arm_interfaces/ControlMode` | 10 | each joint open or closed loop |
| `~/console_in` | `arm_interfaces/ConsoleLine` | 10 | the console |

The executor runs the handles in the order they were added: `~/estop` first, so a
stop comes before any chunk taken in the same pass. A pass takes at most one frame
off the link, and a trajectory chunk is several frames, so one session loop does
`DRAIN_PASSES` (16) passes.

## The console

One set of commands, two ways in: micro-ROS (`~/console_in` and `~/console_out`,
`ConsoleLine`, both modes; BARC relays them as `/arm_console_in` and
`/arm_console_out`) and, in WiFi mode only, plain text on UART0 at
`CONFIG_BARC_CONSOLE_BAUD` (default 115200; USB mode keeps UART0 for micro-ROS).
A line is at most `CONSOLE_LINE_MAX` (96) characters, ASCII. The commands
(`console.c`, `console.h`):

| Command | What |
|---|---|
| `help [keys]` | the commands; with `keys`, every key with its help and a `(boot)` mark |
| `version` | the board, its version, the variant, the contract, the CAN protocol, the config layout |
| `show [config\|staged]` | the arm's state and where the configuration came from; `config`: every key as it runs; `staged`: the keys that differ from what is saved |
| `get KEY[.N]` | a key as it runs; also as saved for the next boot and as staged, where they differ |
| `set KEY[.N] VALUES` | stages a change, for one joint (`.N`, 1..6), all six, or a single value |
| `defaults` | stages the compiled defaults |
| `discard` | stages what is saved again |
| `save` | validates what is staged, writes it to flash and runs with it; refused only while the arm moves |
| `cal ...` | a calibration test (hw only; the mock refuses it) |

Nothing changes in the running arm until `save`. The micro-ROS way answers on
`~/console_out` with the command's `seq`. On the serial way a command's lines
carry `seq` 0 and end in `\r\n`; the serial way greets with
"PCB-Central console (help)". One command runs at a time (a mutex in
`console_port.c`).

**Unsolicited lines.** In the hw variant the control task keeps a queue of 8
lines (`LINES`, `LINE_LEN` 96; the oldest goes when it is full) that the session
publishes on `~/console_out` with `seq` 0, and BARC writes them to its event log.
They are English and ASCII. The operator reads them in the GUI's language:
`barc_translator` translates each from its table of this firmware,
`tables/central_firmware.py`, keyed on the line exactly as `tell()` and
`node_words()` build it, and its test `test_firmware_lines.py` reads these
sources and fails when a line has no entry. Rewording one of these lines here
means changing that table too. They are: the node's events in words
(`node_words.c`), `STOP button pressed|released`, `CAN link with the node up|lost`,
the node speaking another CAN protocol, `host silent for 3 s: silent stop`, `host
heard again`, `CAN bus silent with a driver on: silent stop`, `CAN link back`,
`J<n> does not follow its order (<x> deg apart): silent stop`, `J<n>'s following
fault forgotten: the stop was released`, `braked: drivers cut but J2, J3 and J5`,
`braked: the drivers stay as they are`, and the `calibration: ...` lines.

## The stored configuration

Three copies (`arm_config.h`, `config_store.c`):

- **defaults**: compiled in, `config/arm_default.h`, in git;
- **active**: what the firmware runs with: the flash block at boot if it is good,
  else the defaults;
- **staged**: what the console edits (`set`, `defaults`, `discard`); `save`
  validates it (`arm_config_valid`), writes it and makes it active. The control
  task takes the new active copy at the start of its next tick
  (`config_store_generation`).

**Where it is kept.** NVS, namespace `barc`, blob key `config` (`config_store.c`):
a header (`ARM_CONFIG_MAGIC`, `ARM_CONFIG_LAYOUT`, payload size, CRC-32) and the
`arm_config_t` payload. The layout number is `ARM_CONFIG_LAYOUT`, 2: adding a field
to `arm_config_t` raises it, and a block of another layout is refused. The encoder
counts of motor-side joints are in the same namespace, one `int32` per joint under
`cnt0`..`cnt5` (`hw_store.c`); a save that would write the stored value writes
nothing.

| Block in flash at boot | Runs with | `CHECK_CONFIG` |
|---|---|---|
| none (a new board) | the defaults | passes |
| good | the block | passes |
| bad magic, another layout, wrong size, CRC failure, or a value out of range | the defaults | fails until a configuration is saved |

**Keys.** Every key can be read with `get`. A "boot" key is saved like the rest
but takes effect at the next boot, because a driver's connector or an encoder's
mounting is not changed under a running control task. Ranges are those of
`KEYS` in `arm_config.c`; `save` also refuses a `drv_conn` that uses a connector
twice and a `tilt_critical` that is not above `tilt_warn`.

| Key | Per joint | Unit and range | Default | Takes effect |
|---|---|---|---|---|
| `steps_per_rev` | yes | pulses per motor turn, 200..51200 | 1600 1600 1600 1600 6400 6400 | at `save` |
| `reduction` | yes | motor turns per joint turn, 0.1..1000 | 44/30, 17.85, 19.32, 26+103/121, 34/22, 1 | at `save` |
| `direction` | yes | +1 or -1 | +1 on all | at `save` |
| `drv_conn` | yes | connector 0..5 = M1..M6 | 5 4 3 2 1 0 | next boot |
| `max_vel` | yes | rad/s, 0.01..10 | 2.0944 2.0944 2.0944 2.1061 2.0944 2.0944 | at `save` |
| `max_accel` | yes | rad/s2, 0.01..50 | 2.0 1.0 1.0 2.0 2.25 2.0 | at `save` |
| `stop_accel` | yes | rad/s2, 0.01..50: the trajectory stop's braking | 90 % of `max_accel` | at `save` |
| `estop_accel` | yes | rad/s2, 0.01..50: the emergency brake | 100 % of `max_accel` | at `save` |
| `follow_vel_margin` | no | 1..2, times `max_vel` | 1.1 | at `save` |
| `follow_accel_factor` | no | 1..5, times `max_accel` | 2 | at `save` |
| `encoder_on_motor` | yes | 0 or 1 | 0 0 0 1 0 1 | next boot |
| `encoder_sign` | yes | +1 or -1 | +1 on all | at `save` |
| `following_limit` | yes | degrees, 0.5..90 | 5 | at `save` |
| `following_time_ms` | no | ms, 20..5000 | 200 | at `save` |
| `tilt_warn` | no | degrees, 0.5..45 | 10 | at `save` |
| `tilt_critical` | no | degrees, 1..90, above `tilt_warn` | 25 | at `save` |
| `closed_loop` | yes | 0 open, 1 closed (PID) | 0 | at `save` |
| `pid_kp` | yes | 1/s, 0..100 | 2 | at `save` |
| `pid_ki` | yes | 1/s2, 0..1000 | 0 | at `save` |
| `pid_kd` | yes | s, 0..10 | 0 | at `save` |
| `pid_max_correction` | no | fraction of `max_vel`, 0..1 | 0.2 | at `save` |
| `backlash_up` | yes | degrees, -10..10: the output's error after approaching going up | 0 | at `save` |
| `backlash_down` | yes | degrees, -10..10: the same going down | 0 | at `save` |

Examples: `set direction.3 -1`, `set encoder_sign 1 -1 1 1 1 -1`, `set tilt_warn 7`.
`ARM_JOINT_MAX_ACCEL` and `ARM_STOP_ACCEL` are the compiled defaults, the figures
the arm was sized for; the working limits are the stored ones, and the planner's
`joint_limits.yaml` is kept at or below them.

## Calibration tests

The `cal` command (hw only) runs a test on one joint from the console, with every
driver on, the arm at rest and no stop, and with room around the joint: the
motion is relative to where the joint stands. `cal_parse` (`cal_profile.c`)
reads:

| Command | Motion | Measures |
|---|---|---|
| `cal reduction J DEG` | DEG out and back at `CAL_MOVE_FRACTION` (25 %) of the limits, dwelling 1 s | the real reduction; with the encoder on the motor, the steps against the motor (`enc=motor`) |
| `cal backlash J DEG [REPS]` | `REPS` times (default 3): below and up to the start, above and down to it, dwelling 1.5 s | `backlash_up`, `backlash_down`; on a motor-side joint each dwell waits for `cal next` (5 min at most), while the operator measures the link |
| `cal step J DEG` | the setpoint jumps DEG (at most `CAL_STEP_MAX_DEG`, 10) and back, 2 s each | rise, overshoot, settling, steady error: the PID |
| `cal sweep J DEG F0 F1 S` | a chirp from F0 to F1 Hz for S s; refused past `CAL_SWEEP_FRACTION` (50 %) of the joint's limits | gain and lag per frequency |
| `cal next` | the operator measured: a waiting test goes on | |
| `cal stop` | ends the test; the joint holds | |

J is the joint, 1..6. Ranges in `cal_profile.h`: amplitude 0.5..45 degrees
(`CAL_AMP_MIN_DEG`, `CAL_AMP_MAX_DEG`), at most 10 repetitions (`CAL_REPS_MAX`),
frequencies up to 10 Hz (`CAL_FREQ_MAX_HZ`), sweep duration 2..60 s. The reduction
and backlash tests run their joint in open loop and without backlash
compensation, since they measure the joint as the steps move it. A test ends by
itself (`cal done`), with `cal stop`, a stop, a disarm, a trajectory from BARC, or
its encoder lost (`cal aborted: ...`). BARC should be idle meanwhile: it sees the
joint move in `/joint_states` without a trajectory of its own.

**The stream.** The control task puts the lines in a queue of `CAL_LINES` (32)
and the way in that asked (micro-ROS or the serial console) drains them, with the
command's `seq`:

```
cal start <kind> j=<J> amp=<deg> reps=<n> f0=<Hz> f1=<Hz> s=<s>  [outside=1] [enc=motor]
cal config red=<> closed=<0|1> kp=<> ki=<> kd=<> bu=<deg> bd=<deg>
cal wait up|down <n>                    (a backlash test waiting for cal next)
cal <t_ms> <set_deg> <meas_deg> <motor_deg>                     (every reading)
cal done dropped=<n>        (or: cal aborted: <why> dropped=<n>)
```

`cal config` gives what is in effect for the test. `motor_deg` is the angle the
steps sent stand for, with the configured reduction. A sample that finds the
queue full is lost and counted in `dropped`; the start, wait and end lines keep
`CAL_RESERVED` (3) slots and are not lost. The firmware runs the tests and
streams; the analysis is on the host:

```
tools/arm_console.py --record step.txt "cal step 2 5"      (--serial PORT in WiFi mode)
tools/cal_analyze.py step.txt                              (--expected DEG, --csv OUT)
```

`arm_console.py` and `cal_analyze.py` read these lines, so their words are a
boundary. `cal_analyze.py` prints the analysis and the `set` lines to apply; the
values are then entered by hand and saved. For `backlash` on J4 and J6 the
backlash is in the link after the joint, which the motor-side encoder does not
see: `arm_console.py --record` asks for each measurement of the link's level and
writes it into the recording as `cal ext ...`, and `cal_analyze.py` takes the
difference between the two ways, split evenly around their middle or against
`--expected`.

## Build and flash

From `projects/barc/firmware/central/`:

```bash
bash build.sh hw|mock|all       # build_hw/, build_mock/
bash flash.sh hw|mock [port]    # writes build_<variant>/flash_args with esptool
```

`build.sh` loads ESP-IDF from `IDF_PATH` (default `~/esp/esp-idf`) when
`idf.py` is not on the path. Each variant builds in its own directory with its own
`sdkconfig`: `-DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.<variant>"`, and
`set-target esp32p4` the first time. It exports `IDF_COMPONENT_CHECK_NEW_VERSION=0`:
the versions of `esp_hosted` (2.12.7) and `esp_wifi_remote` (1.5.2) are pinned in
`main/idf_component.yml` and the resolved tree in `dependencies.lock.esp32p4`,
which is kept in git. After the build it runs `../tools/check_arm_interfaces.sh`
to confirm the micro-ROS library carries `arm_interfaces` as it is in the repo.

**The toolchain pin.** `../toolchains.env` holds `IDF_VERSION` (v5.3.5).
`CMakeLists.txt` reads it and stops when ESP-IDF is another version; with
`-DBARC_ALLOW_OTHER_TOOLCHAIN=ON` it builds with a warning.

**micro-ROS.** `CMakeLists.txt` runs two scripts of `../tools/` on every
configure, before the component builds `libmicroros`: `fetch_micro_ros.sh`
fetches micro-ROS at the commits pinned in `micro_ros/sources.lock` (through
`uros_pinned_clone.sh`) into `components/`, and `sync_arm_interfaces.sh` copies
the `arm_interfaces` messages into its build. The configure runs again when a
message file, `sources.lock`, `colcon.meta` or one of those scripts changes. The
first build needs the network and takes several minutes. `components/` and
`managed_components/` are fetched, third-party code.

`flash.sh` does not rebuild. Environment: `IDF_PATH` and `FLASH_BAUD` (default
460800). The port defaults to `/dev/ttyACM0`, the CH343. Only one process can
hold the port, so bring BARC down first (`scripts/stop.sh`). The script checks
that the build exists, that the port exists and that nothing holds it; the board
resets into the new firmware. Flash the hw variant the first time with the motor
power off: [`first_flash.md`](first_flash.md).

## Host tests

`projects/barc/firmware/test/CMakeLists.txt` compiles, from `central/main/`, these
files with plain gcc (`bash test/run.sh` from `projects/barc/firmware/`), with
`central/main` and `central/config` on the include path:

| Test | Compiles |
|---|---|
| `test_player` | `player.c` (with the test's own clock, `player_port_host.c`) |
| `test_drives` | `drives.c` |
| `test_step_follow` | `step_follow.c`, `arm_config.c` |
| `test_joint_unwrap` | `joint_unwrap.c`, `arm_config.c` |
| `test_central_checks` | `following.c`, `arm_checks.c`, `central_link.c`, `node_words.c`, `arm_config.c` |
| `test_arm_config` | `arm_config.c` |
| `test_console` | `console.c`, `arm_config.c` |
| `test_closed_loop` | `closed_loop.c`, `step_follow.c`, `arm_config.c` |
| `test_cal_profile` | `cal_profile.c` |

`tools/test_cal_analyze.py` tests `cal_analyze.py` in the same run.

## Known limits

- `on_knob` (`uros.c`), case 3: in the `hw` variant the case logs that the
  variant has the real button and ends with `break`. The lines after it, which
  would flip the simulated physical stop (`player_set_estop` with the opposite of
  `player_estop_pressed`) and log "pressed" or "released", are compiled but never
  run there. In the mock variant the `break` is not compiled and they run.
- `config_store_drv_conn(joint)` (`config_store.c`) does not check `joint`. It
  indexes the `drv_conn` array of the active configuration (6 entries), so a
  value outside 0 to 5 reads the memory next to the array and returns whatever is
  there, with no error. Its two callers, `byte_of_mask` (`hw_enables.c`) and
  `init_channel` (`hw_stepper.c`), pass loop indices from 0 to
  `ARM_JOINT_COUNT - 1`. `init_channel` checks the connector it gets back;
  `byte_of_mask` uses it to index `EN_BIT` without a check.
- `config_store_boot` reads any failure of `nvs_open` (not only a missing
  namespace) as "nothing saved". The load result is then `ARM_CONFIG_NONE`, which
  is not a fault: the board runs on the compiled defaults of `arm_default.h` and
  arming is not refused. A failure of `nvs_flash_init` is different: the result is
  a bad block, the board uses the defaults and refuses arming until one is saved.

## File map

`main/`:

| File | What |
|---|---|
| `main.c` | `app_main`: the arm or the player, the console lock, the `uros` task |
| `CMakeLists.txt`, `Kconfig.projbuild`, `idf_component.yml` | the sources of each variant, the options (`BARC_VARIANT`, `BARC_USB_BAUD`, `BARC_USB_WINDOW_MS`, `BARC_CONSOLE_BAUD`), the pinned WiFi components |
| `uros.c`, `uros.h` | the micro-ROS session task: entities, the loop, the clock, the client key, `/joint_states`, `/estop_button`, `~/exec_status` |
| `uros_v2.c`, `uros_v2.h` | the contract's other entities (firmware info, fault, encoders, tool, console, drives, zero, control mode) |
| `contract.h`, `contract_check.c` | the contract's constants as plain C, and the board-side check against the generated headers |
| `player.c`, `player.h` | the trajectory ring, the playback, the stops and the trajectory braking (pure) |
| `player_port.h`, `player_port_esp.c`, `player_port_esp.h` | the player's clock and lock on the board, and the mock's tick timer |
| `drives.c`, `drives.h` | the drivers' masks and the rules of who may change them (pure) |
| `link.c`, `link.h`, `link_transports.h` | the choice of transport at boot |
| `link_uart.c`, `link_udp.c`, `link_softap.c` | the two custom transports and the access point |
| `reset_listener.c` | the UDP reset |
| `console.c`, `console.h` | the console's commands (pure) |
| `console_port.c`, `console_port.h` | the console on the board: the lock, the hooks, `ControlMode`, the serial way in |
| `arm_config.c`, `arm_config.h` | the configuration: defaults, flash block, keys (pure) |
| `config_store.c`, `config_store.h` | the three copies and the NVS block |
| `arm_hw.c`, `arm_hw.h` | hw: the control task, the CAN in and out, the judgements, the calibration, the session's API |
| `arm_checks.c`, `arm_checks.h` | hw: the arming checklist (pure) |
| `following.c`, `following.h` | hw: the following monitor (pure) |
| `step_follow.c`, `step_follow.h` | hw: targets to step rates, and the emergency brake (pure) |
| `closed_loop.c`, `closed_loop.h` | hw: the PID and the backlash (pure) |
| `cal_profile.c`, `cal_profile.h` | hw: the calibration tests' motions and `cal_parse` (pure) |
| `joint_unwrap.c`, `joint_unwrap.h` | hw: the encoders' angles into continuous counts, J4's turns (pure) |
| `central_link.c`, `central_link.h` | hw: the central's side of the link with the node (pure) |
| `node_words.c`, `node_words.h` | hw: the node's events in words (pure) |
| `hw_io.h` | hw: the interface of the board drivers |
| `hw_enables.c` | hw: the 74HC595 on GPIO26, 22, 23; EN high is disabled, "all disabled" is 0x7E |
| `hw_stepper.c` | hw: one MCPWM timer per connector in rate mode, 10 us pulses, at most 20000 steps/s, 50 us DIR setup, every pulse counted in the comparator's ISR |
| `hw_stop_button.c` | hw: GPIO27 with the debounce |
| `hw_can.c` | hw: TWAI on GPIO20 (TX) and GPIO21 (RX) through an SN65HVD230, `CAN_BITRATE_KBPS`; bus-off recovery |
| `hw_store.c` | hw: the encoder counts in NVS |

`config/`:

| File | What |
|---|---|
| `arm_default.h` | the compiled defaults of the configuration (pure C, also used by the host tests) |
| `network.defaults` | the arm's WiFi network and the agent's address; `network.local` (not in git) replaces it |

Beside them: `micro_ros/colcon.meta` and `sources.lock` (micro-ROS's build options
and pinned commits), `sdkconfig.defaults`, `sdkconfig.hw`, `sdkconfig.mock`,
`dependencies.lock.esp32p4`, `version.txt` (the firmware's version, reported in
`FirmwareInfo`), `build.sh`, `flash.sh`.
