# PCB-Central (ESP32-P4)

The arm's controller board: the link to BARC over micro-ROS (USB **or**
WiFi), the six drivers and the STOP button (Stage 5), the CAN bus to the
node (Stages 4–5). One code base, two variants (`hw`, `mock`); how to build
them is in [`../README.md`](../README.md).

**State: Stage 5.** The `hw` variant drives the arm in open loop (below);
it builds and is ready for its first flash, which nothing here does: it has
not run on a board. The `mock` variant is `barc_link_mock` brought into the
repo, with both transports in one build, and it speaks the contract's
version 2 (it is the contract's reference). Both share the session, the
transports and the player.

## The hw variant

`main/arm_hw.c` is the arm. `app_main` calls `arm_hw_boot` before anything
else: the 74HC595 is loaded with "all disabled" (it powers up random), then
the drivers, the flash and the **control task** start. That task runs every
2 ms (`PLAYER_TICK_US`) on core 1, whether a micro-ROS session is up or
not: safety does not wait for BARC. The session only hands orders in and
reports what the task says.

Each tick:

1. the player's tick; the STOP button (GPIO27) into the player's latch;
2. the CAN frames from the node: the link (`central_link.c`, the mirror of
   the node's), the encoders (`joint_unwrap.c`), the tilt, the node's events
   (`node_words.c`: into BARC's event log) and the tool's status;
3. the silences and the following: the host silent 3 s with a driver on
   (`STOP_HOST_SILENT`), the link down with a driver on (`STOP_CAN_SILENT`),
   a joint apart from its order by more than 5° for 200 ms
   (`STOP_FOLLOWING`, `following.c`; only joints with their zero saved);
4. the steps (`step_follow.c`, `hw_stepper.c`): while armed and playing a
   trajectory that began after the arming, each joint's step rate is the
   one that reaches the player's position by the next tick (the target's
   speed fed forward, limited to 110 % of the joint's velocity and twice its
   acceleration, never faster than it can still stop at the target from).
   On **any** stop, the **emergency brake**: each joint on its own to 0 at
   100 % of its acceleration limit (`ARM_ESTOP_ACCEL`); once all are still,
   the button or the host's Estop cut every driver but J2, J3 and J5, a silent
   stop cuts none;
5. the enables as `drives.c` says, the central's heartbeat (10 Hz), and
   J4's turn count to flash (only still).

**The arming** (`Drives` with every driver on, obeyed only with the
checklist passing): the step counts are set to where the encoders say the
joints are, the following monitor starts again, and the arm holds there
until the host's next trajectory (BARC's HOME). A stop leaves the arm held
where the brake left it, not following, until it is armed again.

**The arming checklist** (`main/arm_checks.c`, `ExecStatus.checks_failed`):

| Check | Fails when |
|---|---|
| `CHECK_CAN` | the link with the node is not up |
| `CHECK_NODE` | the node was not heard on this CAN protocol |
| `CHECK_ENCODERS` | an encoder does not read (or no angles for 200 ms) |
| `CHECK_DRIVERS` | the 595 does not hold the mask ordered (its last write failed) |
| `CHECK_TILT` | the tilt is past `ARM_TILT_WARN_DEG`, or the MPU does not read |
| `CHECK_CONFIG` | the flash block was bad or of another layout, until a configuration is saved |
| `CHECK_STOP` | a stop is latched |

**Faults** (`/arm_fault`, the worst one): `TILT_CRITICAL`, `FOLLOWING` (with
the joint), `ENCODER_BUS` (no angles), `ENCODER_LOST` (with the first joint
not reading), `DRIVER`, `TILT_WARN`.

**The stops' release.** `STOP_HOST_SILENT` clears when the host is heard,
`STOP_CAN_SILENT` when the two boards accept each other again,
`STOP_FOLLOWING` with the host's release of its Estop (BARC's "Liberar
paro"). Released, the arm stays disarmed: the rearm is the arming.

**The encoders.** `/joint_states` is the encoders where they read (the
steps sent otherwise), with the speed the steps run at. J1, J2, J3 and J5
have the encoder on the joint; J4 and J6 on the motor, so the central
counts their turns, and J4's count survives a power cycle in NVS: saved when
it moved a quarter turn from the saved one (the restore takes the nearest
within half a turn). `~/encoders` is each encoder's own angle minus its
zero. `~/zero_joint` goes to the node (`CMD_ZERO`) and is answered from its
event (1 s without an answer: `ZERO_REFUSED_CAN`).

**The tool.** `~/tool_config` goes to the node port by port and is committed
there; `~/tool_outputs` as three-value frames and a commit. When the node
says a frame was lost (`TOOL_REFUSED`), the central sends it all again, and
it sends the configuration again whenever the link comes back.

**The board's drivers** (`main/hw_io.h`), ported from
`~/pruebas/pcb_central_test` (t1–t4), every pin in a `#define` naming its
source:

| Driver | File | What |
|---|---|---|
| Enables | `hw_enables.c` | 74HC595 on GPIO26/22/23, EN high = disabled, "all disabled" 0x7E |
| Steps | `hw_stepper.c` | one MCPWM timer per connector, rate mode, period changed at the timer's empty event, every pulse counted in the comparator ISR; 10 µs pulses, at most 20 000 steps/s, 50 µs DIR setup |
| STOP | `hw_stop_button.c` | GPIO27 with pull-up, normally closed contact to GND (pressed = high, fail-safe); pressed reported after 4 ms steady, released after 50 ms |
| CAN | `hw_can.c` | TWAI on GPIO20 (TX) / 21 (RX), SN65HVD230, 250 kbps; bus-off recovered |
| Flash | `hw_store.c` | NVS namespace `barc`, `cnt0`..`cnt5` |

**Not measured yet** (to check at the first flash; the console sets them
without recompiling, below): each joint's direction `ARM_DIRECTION` (+1 for
all; t2 inverted J3 and J6), the encoders' signs `ARM_ENCODER_SIGN`, the
and the tilt limits.

**The STOP button** (an LA38-11ZS) is wired by its **normally closed**
contact (the owner, 2026-12-01): at rest it holds GPIO27 at GND; pressing
it opens the contact and the pull-up takes the pin high. So a broken wire,
a loose connector or a failed button also reads as **pressed**: the arm
stops (fail-safe). The board cannot arm until the button reads closed.

The node name is still `/barc_link_mock` in both variants (`firmware_node`'s
default in `arm_control`); `FirmwareInfo.variant` tells them apart.

## Master and slave

The contract between BARC and the arm is **master-slave** (the owner,
2026-12-01): BARC decides, the board obeys and reports when it fails or
cannot comply. So the firmware holds no policy of BARC's, such as "armed,
so no zero": it refuses only what it physically cannot do, and says why --
a zero or a flash write while the arm moves, drivers on with a check
failing or a stop latched, a zero with the CAN bus down or the encoder not
reading. Energised is not armed: armed (HOME, motion accepted) is BARC's
state; the drivers on by hand, all six too, are only drivers on. The one
local rule left is the node's own buttons (a zero by hand only while not
armed, the safe mode), which are not BARC's orders.

**With no master, the arm decides** (the owner, 2026-12-01): when the host
or the CAN bus goes silent there is nobody commanding it, so it acts on its
own -- the safe mode: the silent stop (brake, hold, cut nothing), the
tool's `on_can_loss`, the node retrying the link -- and follows the
rejoining protocols (the link's handshake; the stop latched until BARC
releases it and rearms with the checklist). That is the one place where
the board takes decisions.

## The configuration and the console

**The configuration** (`main/arm_config.c`, `main/config_store.c`) has three
copies: the **defaults** compiled in (`config/arm_default.h`, in git), the
**active** one the firmware runs with, and the **staged** one the console
edits. At boot the flash block (NVS `barc`/`config`: magic, layout version,
size, CRC-32 and the values) is read:

| Block in flash | Runs with | `CHECK_CONFIG` |
|---|---|---|
| none (a new board) | the defaults | passes |
| good | the block | passes |
| damaged (CRC), another layout, wrong size, a value out of range | the defaults | **fails** until a configuration is saved |

**The console** answers the same commands on two ways in: micro-ROS
(`~/console_in` / `~/console_out`, both modes; BARC relays it as
`/arm_console_in` / `/arm_console_out`) and, in WiFi mode, plain serial on
the USB (UART0, the CH343, 115200 baud), which micro-ROS leaves free then.
From the host: `tools/arm_console.py` (micro-ROS, or `--serial` in WiFi
mode).

| Command | What |
|---|---|
| `help [keys]` | the commands; every key with its unit and whether it waits for a boot |
| `version` | board, version, variant, contract, CAN protocol, config layout |
| `show [config\|staged]` | the arm's state and where the configuration came from; every key as it runs; what is staged |
| `get KEY[.N]` | a key as it runs (all six joints, or joint N); also as saved for the next boot and as staged, where they differ |
| `set KEY[.N] VALUES` | stages a change: `set direction.3 -1`, `set encoder_sign 1 -1 1 1 1 -1`, `set tilt_warn 7` |
| `defaults` | stages the compiled defaults |
| `discard` | stages what is saved again |
| `save` | validates what is staged, writes it and runs with it: refused only while the arm moves (BARC decides the rest: master-slave) |

Nothing changes in the running arm until `save`. Keys marked **boot**
(`drv_conn`, `encoder_on_motor`) are saved like the rest but take effect at
the next boot: changing a driver's connector or an encoder's mounting under
a running control task is not done.

| Key | Per joint | Unit, range | Default |
|---|---|---|---|
| `steps_per_rev` | yes | pulses per motor turn, 200–51200 | 1600 |
| `reduction` | yes | motor turns per joint turn, 0.1–1000 | 1.46667 17.85 19.32 26.8512 1.54546 1 |
| `direction` | yes | ±1 | +1 (not measured) |
| `drv_conn` | yes, boot | connector 0..5 = M1..M6, each once | 5 4 3 2 1 0 |
| `max_vel`, `max_accel` | yes | rad/s, rad/s² | `joint_limits.yaml` |
| `stop_accel` | yes | rad/s², STOP along the path | 90 % of max_accel |
| `estop_accel` | yes | rad/s², the emergency brake | 100 % of max_accel |
| `follow_vel_margin`, `follow_accel_factor` | no | 1–2, 1–5 | 1.1, 2 |
| `encoder_on_motor` | yes, boot | 0 or 1 | 0 0 0 1 0 1 |
| `encoder_sign` | yes | ±1 | +1 (not measured) |
| `following_limit` | yes | degrees, 0.5–90 | 5 |
| `following_time_ms` | no | 20–5000 | 200 |
| `tilt_warn`, `tilt_critical` | no | degrees, critical above warn | 10, 25 (the owner, 2026-12-14; 5, 15 tripped on shakes) |
| `closed_loop` | yes | 0 open loop, 1 closed (the PID) | 0 |
| `pid_kp`, `pid_ki`, `pid_kd` | yes | 1/s, 1/s², s | 2, 0, 0 (not calibrated) |
| `pid_max_correction` | no | fraction of max_vel, 0–1 | 0.2 |
| `backlash_up`, `backlash_down` | yes | degrees, ±10: the output's error after approaching going up / down | 0 (not measured) |

A new field is a new layout (`ARM_CONFIG_LAYOUT`): a block of the old one
is then refused (defaults and `CHECK_CONFIG`) until saved again. Layout 2
(Stage 7) added the closed loop, the PID gains and the backlash.

## The closed loop and the calibration

**One firmware for both** (PLAN.md, "Calibration: a mode of the final
firmware"). The braking decides the **setpoint** (the player slows its
clock along the path; the emergency brake stops each joint); the step
follower turns the setpoint into steps. Per joint (`closed_loop`):

- **open loop** (the default): the steps alone, aimed at the setpoint minus
  the joint's backlash for the way it is moving (`backlash_up` /
  `backlash_down`, with a small hysteresis so a still setpoint never flips
  it);
- **closed loop**: the same, plus a PID on the encoder at every reading
  (50 Hz) whose speed correction moves the target the steps aim at (so the
  steps never fight it), within `pid_max_correction` of the joint's speed;
  the integral grows only off the clamp, or when the error pulls it back.
  A closed joint whose encoder does not read, or without its zero, runs
  open loop meanwhile.

The contract with the host does not change between them. The following
monitor (5° for 200 ms) compares the encoder with the setpoint in both.

**Each joint's mode is BARC's to see and choose** (the owner, 2026-12-01;
contract 3). `EncoderState` reports `closed_loop` (configured) and
`closed_active` (running closed now: configured, its encoder reading and
its zero saved), shown beside each encoder's angle in BARC's Status tab.
`ControlMode` (from its own box in Advanced, through input_router's door)
sets the modes: the board saves them in its flash, like `set closed_loop`
and `save`, refused only while the arm moves, and answers in `EncoderState`
`mode_seq` / `mode_result`. The mock reports the configured modes as
running.

**The calibration tests** (`main/cal_profile.c`), from the console, with
the arm **armed, at rest, with no stop**, and with room around the joint:
it moves relative to where it stands.

| Command | Motion | Measures | Joints |
|---|---|---|---|
| `cal reduction J DEG` | DEG out and back at 25 % of the limits, dwelling 1 s | the real reduction (motor turns vs joint turns); with the encoder on the motor, only the steps against the motor | any; the reduction itself only J1–J3, J5 (encoder on the joint) |
| `cal backlash J DEG [REPS]` | REPS times below and up to the start, above and down to it, dwelling 1.5 s | `backlash_up`, `backlash_down` | J1–J3, J5 |
| `cal backlash J DEG [REPS]` on J4, J6 | the same, but each dwell **waits** (`cal wait up\|down N`) until the operator measures the link and answers `cal next` (5 min at most) | `backlash_up`, `backlash_down`, from the measurements | J4, J6 |
| `cal next` | the operator measured: the waiting test goes on | | |
| `cal step J DEG` | the setpoint jumps DEG (≤ 10°) and back, 2 s each | rise, overshoot, settling, steady error: the PID | all |
| `cal sweep J DEG F0 F1 S` | a chirp F0→F1 Hz for S s (refused past half the joint's limits) | gain and lag per frequency | all |
| `cal stop` | ends the test (the joint holds) | | |

The reduction and backlash tests run their joint **open loop and without
backlash compensation** (they measure the joint as the steps move it). A
test ends by itself (`cal done`), with `cal stop`, a stop (it brakes as
always), a disarm, a trajectory from the host, or its encoder lost
(`cal aborted: ...`). It streams, with the command's seq, to the way in
that asked (micro-ROS or the serial console):

```
cal start <kind> j=<J> amp=<deg> reps=<n> f0=<Hz> f1=<Hz> s=<s>
cal config red=<> closed=<0|1> kp=<> ki=<> kd=<> bu=<deg> bd=<deg>   (in effect for the test)
cal <t_ms> <set_deg> <meas_deg> <motor_deg>                         (every reading, ~50 Hz)
cal done dropped=<n>          (or: cal aborted: <why> dropped=<n>)
```

`motor_deg` is the angle the steps sent stand for (configured reduction).
Samples that find the queue full are lost and counted (`dropped`); the
header and the end are never lost. On the host:

```
tools/arm_console.py --record step.txt "cal step 2 5"
tools/cal_analyze.py step.txt
```

prints the analysis and the `set` lines to apply (then `save`). The firmware
runs the tests and streams; the analysis is on the host; the values are
written by hand (PLAN.md). **BARC** should be idle meanwhile: it sees the
joint move in `/joint_states` without a trajectory of its own.

**J4's and J6's backlash, measured from outside** (the owner, 2026-12-01;
PLAN.md open question 2). Their encoders are on the motor, and the backlash
is in the link after the joint, which the encoder does not see. So the
link's **level** (its angle to the ground) is measured by hand at each
dwell, with the joint's axis horizontal (J4: put the forearm level and
measure the wrist; J6: measure the flange or the tool), always the same way,
positive the joint's positive way; or, where a level is impractical, how far
a point of the link moved (mm) and its distance to the joint's axis (the
link's real dimension, measured: only that one is needed), which becomes an
angle (atan(offset / lever)). `arm_console.py --record` asks for each
measurement and writes it into the recording (`cal ext ...`);
`cal_analyze.py` takes the difference between the two ways as the backlash,
split evenly around their middle, or against `--expected DEG` (the level
the link should read there) when it is known. `cal reduction` runs on J4
and J6 too (the owner, 2026-12-08), but their encoder cannot see the
reduction: there it checks the steps against the motor (`enc=motor` in the
header).

## The mock variant

The arm with the motors taken out, for trying BARC's side without the arm
(PLAN.md, decision 10). The link mock's behaviour, node name and topics,
plus what contract versions 2 and 3 add:

| Topic | Type | Direction | Rate | QoS |
|---|---|---|---|---|
| `/joint_states` | `sensor_msgs/JointState`, `joint_1`..`joint_6` | up | 25 Hz | reliable |
| `/estop_button` | `std_msgs/Bool` | up | 2 Hz and on a change | reliable, transient local, depth 1 |
| `~/exec_status` | `arm_interfaces/ExecStatus` | up | 20 Hz and on a change | reliable |
| `~/firmware_info` | `arm_interfaces/FirmwareInfo` | up | at session start | reliable, transient local, depth 1 |
| `/arm_fault` | `arm_interfaces/ArmFault` | up | `FAULT_NONE` at session start | reliable |
| `~/encoders` | `arm_interfaces/EncoderState` | up | 5 Hz and on a zero or a mode | reliable |
| `~/tool_status` | `arm_interfaces/ToolStatus` | up | 10 Hz | reliable |
| `~/console_out` | `arm_interfaces/ConsoleLine` | up | per command | reliable |
| `~/estop` | `arm_interfaces/Estop` | down | the host repeats it at 2 Hz while it holds | reliable, depth 10 |
| `~/trajectory_chunk` | `arm_interfaces/TrajectoryChunk` | down | | reliable, depth 16 |
| `~/exec_command` | `arm_interfaces/ExecCommand` | down | | reliable |
| `~/drives` | `arm_interfaces/Drives` | down | the host repeats it at 2 Hz while any is on | reliable |
| `~/zero_joint` | `arm_interfaces/ZeroJoint` | down | | reliable |
| `~/control_mode` | `arm_interfaces/ControlMode` (contract 3) | down | | reliable |
| `~/tool_config`, `~/tool_outputs` | `arm_interfaces/ToolConfig`, `ToolOutputs` | down | | reliable |
| `~/console_in` | `arm_interfaces/ConsoleLine` | down | | reliable |
| `~/test_knob` | `std_msgs/UInt8` | down | | reliable |

`~` is `/barc_link_mock`, the default of `arm_control`'s `firmware_node`
(it stays so until BARC changes it on purpose). The test scenarios on
`~/test_knob`: 1 drop the next chunk, 2 run the ring dry now, 3 press or
release the physical stop, 4 publish no status for 3 s.

What the mock does with version 2, where it has nothing behind:

| | In the mock |
|---|---|
| Drivers (`Drives`, `ExecStatus.drives`) | the rules of `main/drives.c`, the same the hw variant will use: boot all off; obeyed only at rest; on only with the checklist passing and no stop; the same `seq` again only confirms; a stop cuts all but J2, J3 and J5, and while it holds no order cuts those two; released, they stay until a new order (the rearm). Nothing is switched: the masks are only reported |
| The host's silence | 3 s without `Drives` or `Estop` with a driver on: `STOP_HOST_SILENT`, released when the host is heard again |
| CAN silence | never: the mock has no CAN |
| Arming checklist | fails only on a latched stop (`CHECK_STOP`) |
| Encoders | the played position as each encoder's angle, minus the zeros set since boot (no flash yet) |
| Zero (`ZeroJoint`) | refused while the arm moves (`ZERO_REFUSED_ARMED`), else `ZERO_DONE`; at rest armed (BARC allows it, 2026-12-08) the step counts go to the encoders once the joint reads again, so nothing moves |
| Tool | the configuration kept, outputs applied and clamped where the mode is an output, `on_estop` applied on a stop; inputs read 0 |
| Console | the same as the hw variant's ("The configuration and the console"); `save` only applies STOP's braking (the mock has nothing else) |

| File | What it is |
|---|---|
| `main/main.c` | starts the player and the session task (mock); empty for hw |
| `main/player.c` | the ring and its playback: pure logic, also compiled by the host tests |
| `main/player_port_esp.c` | the player's clock, lock and 2 ms tick on the board |
| `main/drives.c` | the drivers' masks and their rules: pure logic, host-tested |
| `main/uros.c` | the micro-ROS session: entities, publishing, reconnection, the clock, the client key |
| `main/uros_v2.c` | the entities of contract versions 2 and 3, hooked into the session |
| `main/link.c` | the choice of transport at boot (below) |
| `main/link_uart.c`, `main/link_udp.c` | the two custom transports |
| `main/link_softap.c`, `main/reset_listener.c` | the access point, and the UDP reset |
| `main/contract.h`, `main/contract_check.c` | the contract's constants as plain C, checked against the generated headers |
| `config/arm_default.h` | compiled-in defaults: the STOP's braking (90 % of `joint_limits.yaml`) |
| `config/network.defaults` | the arm's WiFi network, generic (below) |

**micro-ROS's entity limits** (`micro_ros/colcon.meta`): 10 publishers and
10 subscriptions per node, for the 8 and 9 the session uses with
version 2 (the link mock had 4 and 5).

## The connection protocol

One firmware, both ports, chosen at boot (PLAN.md, decision 6). micro-ROS
is built with a custom transport, so the firmware supplies the bytes' way
itself (`main/link.c`):

1. **At boot, USB for 10 s.** The board pings the agent on UART0 (the
   CH343, at `CONFIG_BARC_USB_BAUD`, 921600) every ~0.6 s for
   `CONFIG_BARC_USB_WINDOW_MS` (10000).
2. **An answer marries the session to USB.** No access point is raised.
3. **No answer: WiFi.** The board raises its access point
   (`config/network.*`: `ArmNet` by default) and the session goes over UDP
   to the agent's address (`192.168.4.2:8888`), the first machine that
   joins. The UDP reset listener starts with it.
4. **The marriage holds until the board resets.** There is no hot switch,
   and BARC does not allow one either. A lost session (the agent killed,
   the cable pulled, the PC off the network) is looked for again **on the
   same port only**, forever.
5. If the access point cannot start (the C6 not answering), the board stays
   on USB, looking for the agent there.

What BARC sees in each case:

| The situation | What happens |
|---|---|
| USB plugged in and BARC's USB port opened before the board boots, or within its first 10 s | married to USB; BARC reaches `CONNECTED` |
| BARC on WiFi, the PC on the arm's network, nobody on USB | after the 10 s window the access point comes up, the PC (re)joins it, and the session opens over UDP |
| The board already married to WiFi, and BARC opens USB | nothing answers on USB: **reset the board** (`scripts/reset_p4.sh usb` pulses DTR/RTS; `reset_p4.sh wifi` sends the UDP reset; or the board's button) with BARC's USB port open, so the next boot finds the agent within its 10 s |
| The board married to USB, and BARC opens WiFi | there is no access point: reset the board with nothing answering on USB, so the next boot goes to WiFi |
| A session lost, same port | the board finds the agent again on that port by itself; BARC's `link_manager` relaunches a dead agent |

So, as the plan says: if the USB cable was plugged in before BARC started,
reset the board before arming over USB. The DTR/RTS lines of the CH343
drive the chip's reset; BARC's `link.env` sets `-hupcl` so that stopping
the agent does not reset the board.

**Not measured yet.** Nothing of this code has run on the board (this plan
writes and compiles; flashing comes later). The link mock's measurements
(`~/pruebas/barc_link_mock/README.md`, "Measured behaviour" and "With
BARC") were taken with one build per transport and the fixed ramp of an
older player; they are not copied here. The table of this firmware's
behaviour goes here when it is measured with this code.

## The arm's network

The WiFi network is the arm's own: the board is the access point, and the
PC joins it from the system's network settings. Its name and password come
from a file, read on every build:

- `config/network.defaults`, in git: **generic values, public**, with a
  warning at the top saying so. The build warns while the password is the
  generic one.
- `config/network.local`, **not in git**: your own. Copy the defaults and
  change them; if it exists, the build uses it instead:

  ```bash
  cp config/network.defaults config/network.local    # then edit it
  ```

| Key | Default | Rule | BARC's side (`config/link.env`) |
|---|---|---|---|
| `ARM_NETWORK` | `ArmNet` | 1 to 32 characters | `ARM_NETWORK` must match |
| `ARM_NETWORK_PASSWORD` | generic | 8 to 63 characters, or empty for an open network | none: only the PC's network settings |
| `ARM_NETWORK_CHANNEL` | `11` | 1 to 13 | none |
| `AGENT_ADDRESS` | `192.168.4.2` | IPv4 | `AGENT_ADDRESS` must match |
| `AGENT_UDP_PORT` | `8888` | number | `AGENT_UDP_PORT` must match |

A bad value fails the build with the key named. The values reach the code
as `barc_network.h`, generated in the build directory; an edit takes
effect on the next build, without touching the `sdkconfig`. After a change:
rebuild, flash, and join the new network from the PC.

## WiFi components

The P4 reaches its radio, the ESP32-C6, through `esp_hosted` (SDIO) and
`esp_wifi_remote`, at the exact versions the link mock was proven with
(`main/idf_component.yml`), and the resolved tree is pinned in
`dependencies.lock.esp32p4` (kept in git). Both variants carry them.

`build.sh` exports `IDF_COMPONENT_CHECK_NEW_VERSION=0`: with the lock in
place the component manager would still ask the registry whether newer
versions exist. The versions are pinned on purpose, and asking also fails
today: the registry's current metadata for `esp_hosted` names optional USB
host dependencies that the component manager of ESP-IDF 5.3.5 cannot
validate. Without the lock (deleted, or a manifest changed) the manager
solves again against the registry and meets the same metadata: keep the
lock, and change `main/idf_component.yml` only on purpose.

## Options and alternatives

| What | Choice | Where | Alternatives |
|---|---|---|---|
| USB window | 10 s | `CONFIG_BARC_USB_WINDOW_MS` | 1–60 s |
| USB rate | 921600 | `CONFIG_BARC_USB_BAUD` | must match BARC's `link.env`; 115200 does not carry a trajectory |
| The network | generic defaults | `config/network.defaults` | your own in `config/network.local` |
| Open network | no | empty `ARM_NETWORK_PASSWORD` | not advised |
| Logs | USB-Serial-JTAG (the chip's own USB) in both modes | `sdkconfig.defaults` | |
| Console | micro-ROS in both modes; also plain serial on the USB (UART0) in WiFi mode, 115200 baud | `main/console_port.c`, `CONFIG_BARC_CONSOLE_BAUD` | |
| Configuration | compiled defaults, overridden by the flash block; `set` only stages, `save` applies (still) | `main/arm_config.c`, `main/config_store.c` | |
| No block in flash | the defaults, not a fault | `arm_config_unpack` | treat it as a fault (every new board saved once on purpose) |
| Reset over WiFi | UDP `RESET_NEMA_P4` to port 9999 | `main/reset_listener.c` | the board's button, DTR/RTS over USB |
| Ring | 400 samples (4 s), start at 50 | `main/player.h` | |
| STOP's braking | 90 % of `joint_limits.yaml` per joint | `config/arm_default.h` | the console: `stop_accel` |
| Emergency brake (hw) | 100 % of `joint_limits.yaml` per joint, each joint on its own | `ARM_ESTOP_ACCEL`, `ARM_ESTOP_ACCEL_FRACTION` | the console: `estop_accel` |
| Step follower (hw) | 110 % of max velocity, twice max acceleration | `ARM_FOLLOW_VEL_MARGIN`, `ARM_FOLLOW_ACCEL_FACTOR` | |
| A joint that does not follow (hw) | 5° for 200 ms, per joint, only with its zero saved | `ARM_FOLLOWING_LIMIT_DEG`, `ARM_FOLLOWING_TIME_MS` | the console: `following_limit`, `following_time_ms` |
| Silences (hw) | 3 s, host and CAN | `ARM_SILENCE_MS`, `CAN_LINK_TIMEOUT_MS` | |
| Tilt (hw) | warn 10°, critical 25° (the owner, 2026-12-14) | `ARM_TILT_WARN_DEG`, `ARM_TILT_CRITICAL_DEG` | |
| Drivers (hw) | reductions, `DRV_CONN` (D1->M6 ... D6->M1), 1600 pulses/turn, directions +1 (not measured) | `config/arm_default.h` | the console: `reduction`, `steps_per_rev`, `direction`, `drv_conn` (boot) |
| STOP button (hw) | normally closed contact to GND (pressed or a broken wire = high: fail-safe) | `hw_stop_button.c`, `STOP_PRESSED_LEVEL` 1 | the normally open contact, `STOP_PRESSED_LEVEL` 0: not advised, a broken wire would not stop the arm |
| Control (hw) | open loop per joint by default; closed loop with a PID per joint | `closed_loop`, `pid_*` | |
| Backlash (hw) | by direction, compensated in the steps | `backlash_up`, `backlash_down` | 0: none |
| Calibration (hw) | tests in the firmware, analysis on the host, values by hand | `main/cal_profile.c`, `tools/cal_analyze.py` | |
| J4's turns to flash (hw) | still, moved a quarter turn | `main/arm_hw.c`, `SAVE_DRIFT` | |
