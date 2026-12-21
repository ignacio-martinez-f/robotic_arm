> Spanish version: [../../es/test_bench/firmware.md](../../es/test_bench/firmware.md)
> Both files have the same structure; change them together.

# The test bench's firmware

Two boards run firmware written and built in this repository, in
[`projects/test_bench/firmware/`](../../../projects/test_bench/firmware/):

| | Motor controller | Encoder node |
|---|---|---|
| Folder | `motor_controller_esp32p4/` | `sensor_node_rp2040/` |
| Board | ESP32-P4 | RP2040 |
| Toolchain | ESP-IDF (the tracked `sdkconfig` is from 5.3.5) | Pico SDK, C++ |
| Talks to | ROS 2 over micro-ROS (UDP, over WiFi); the encoder node over CAN | The motor controller over CAN |
| Does | Steps the motor, closes the position loop on the encoder, exposes the ROS 2 interfaces | Reads the AS5600, counts turns, keeps the zero in flash |

How the two fit with the PC is in [`index.md`](index.md). The ROS 2 side of the
interfaces named here is in [`ros.md`](ros.md).

## The ESP32-P4 motor controller

### Files

| File | What |
|---|---|
| `main/main.c` | `app_main`: brings everything up and starts the tasks |
| `main/motor.c`, `motor.h` | Step generation, the two motion modes, the limits |
| `main/pid.c`, `pid.h` | The PID controller |
| `main/pico_encoder.c`, `pico_encoder.h` | The CAN link to the encoder node |
| `main/node_config.h` | The joint's compile-time configuration and the CAN pins |
| `main/uros.c`, `uros.h` | The micro-ROS entities and their callbacks |
| `main/wifi.c`, `wifi.h` | The SoftAP |
| `main/wifi_reset_listener.c`, `.h` | The remote reset over UDP |
| `main/Kconfig.projbuild` | The SoftAP and agent options |
| `main/idf_component.yml`, `main/CMakeLists.txt`, `CMakeLists.txt` | The build |
| `sdkconfig.defaults`, `sdkconfig` | The ESP-IDF configuration. `sdkconfig` is generated, tracked, and edited by `config/apply_config.sh` |

### Start-up and tasks

`app_main` runs six steps and logs each as `APP step N`:

1. `pico_encoder_init`: the TWAI (CAN) driver on GPIO 20 (TX) and GPIO 21 (RX),
   250 kbit/s.
2. `motor_init`: the DIR pin (GPIO 23) and the RMT channel on the STEP pin
   (GPIO 22).
3. The direction inversion and the PID gains of the first active joint of
   `NODE_CONFIG`.
4. `wifi_init_ap`: the SoftAP. If it does not start within 5 s, `app_main` logs
   "WiFi SoftAP failed" and returns without starting any task, so the motor does
   not move.
5. `wifi_reset_listener_start`.
6. The tasks:

| Task | Core | Stack | Does |
|---|---|---|---|
| `MotorTask` (`motor_task`) | 1 | 4096 | The 50 Hz motion loop |
| `URosTask` (`uros_task`) | 0 | 10000 | The micro-ROS session, publishing, callbacks |
| `PicoEncTask` (`pico_encoder_task`) | 0 | 4096 | Receives the encoder node's frames |
| `ResetLis` | any | 4096 | Waits for the reset packet |

All have priority 5. The ESP-IDF task watchdog is disabled in
`sdkconfig.defaults`, because the RMT transmit blocks the loop briefly.

The joint's configuration is in `NODE_CONFIG` (`node_config.h`), at compile
time: for J1, node id 1, 200 steps per revolution, 8 microsteps, gear ratio 1.0,
`dir_invert` true, `encoder_dir_invert` false, and the gains Kp 0.15, Ki 0.02,
Kd 0.005. J2 to J6 are inactive. Only the first active joint is used. The
joint's fields in the PC's `config.yaml` are not sent to the firmware.

### Motion

`motor_task` runs every `CTRL_TS_MS` (20 ms, 50 Hz). In each tick it computes
how many steps fit in the period at the present speed
(`rpm / 60 x 1600 x 0.02`) and sends them as one block through the RMT with DMA.
The motor is a NEMA23 on a TB6600 driver at 1/8 microstepping:
`STEPS_PER_REV` is 1600, and the DIR pin level is the direction XOR
`g_motor_dir_invert`. When the direction changes, one tick is skipped so the
driver can settle.

**Limits.** `MAX_STEPS` is 800 steps (plus and minus 180 degrees). A position
target beyond it is clamped. In velocity mode the step count of each tick is cut
to the room left, and at the limit the speed is set to 0 and the target pinned to
the limit. `VEL_MAX_RPM` is 60; `cb_vel_target` clamps the received speed to
it and truncates it to an integer. These limits are the firmware's. The limits in
`system_config` are applied by the PC (see [`ros.md`](ros.md)).

**Velocity mode** (`g_vel_target_rpm` is not 0). A trapezoidal ramp of
`ACCEL_VEL_RPM_S` (460 RPM/s), starting at `RPM_VEL_START` (10 RPM). When the
command returns to 0 the motor brakes along the same ramp, and below half of the
start speed it stops. At that point:

- if a forced position target had asked for it (`g_home_requested`), the target
  becomes 0;
- otherwise, if the encoder is usable, the open-loop position takes the
  encoder's and, if it is inside the limits, becomes the target, so the position
  loop starts with no error;
- if the motor stopped beyond a limit, the target stays at the limit and the
  position loop brings it back.

While in this mode `g_motor_moving` is 1, and a non-forced position target is
rejected.

**Position mode** (`g_vel_target_rpm` is 0). A state machine
`DEADBAND -> SCURVE -> PID -> DEADBAND`:

| State | Does |
|---|---|
| `POS_DEADBAND` | At rest. It leaves when the error is more than `DEADBAND_EXIT` (6 steps). If the PID can run (encoder usable, Kp not 0) and the error is no more than about 33 steps (the braking distance from `SCURVE_HANDOVER`), it goes straight to the PID; otherwise to the S-curve |
| `POS_SCURVE` | Accelerates at `ACCEL_RPM_S` (120 RPM/s) from `RPM_START` (10 RPM) up to `RPM_MAX_POS` (60 RPM), and brakes when the remaining distance equals the braking distance. When it has gone above `SCURVE_HANDOVER` (20 RPM) and come back down to it, it hands over to the PID (or to the deadband if there is no PID) |
| `POS_PID` | The final correction, at no less than 10 RPM, until the error is at most `DEADBAND_STEPS` (2 steps) |

The error is the target minus the encoder's position when the encoder is usable,
and minus the open-loop count (`g_current_steps`) when it is not. The PID is used
only when the encoder is usable and Kp is not 0. A change of the target restarts
the state machine. The block of each tick never goes past the target.

**PID** (`pid.c`). A discrete PID. The input is the error in steps, the output
is a signed speed in RPM, saturated at `VEL_MAX_RPM`. The integral accumulates as
`error x dt`, and only while the output is not saturated (conditional
anti-windup). Kp is in RPM per step, Ki in RPM per step-second, Kd in RPM-seconds
per step. `pid_reset` clears the integral and the previous error; it runs when
the mode changes, the target changes, and in the deadband.

**ESTOP.** While `g_estop` is 1, every tick sets the speed to 0, resets the
motion states and the PID, sets the target to the present position and clears
`g_motor_moving` and `g_home_requested`, and sends no steps. On release the
error is 0, so the motor does not resume the earlier move.

**A forced target.** `/esp32/set_position_target` with `force` true sets
`g_vel_target_rpm` to 0, sets `g_home_requested` and stores the target. If the
motor was running in velocity mode, it brakes first, and when it stops the
target becomes 0 (above). If the motor was already at rest, the flag is cleared
on the next tick and the target is kept.

### The encoder link (`pico_encoder.c`)

The controller listens on the CAN bus with the TWAI controller and a
transceiver (the code names an SN65HVD230). It accepts every frame, drops the
ones it sent itself (node id 0), and keeps only those from the active joint's
node id. The frame layouts are in the encoder node's section below.

- **Connection.** The first valid frame marks the node connected
  (`g_encoder_connected`). The controller then sends the motor configuration
  (`MSG_CFG_MOTOR` with 200 steps and 8 microsteps, direction 0; every direction
  correction is made in the controller), the gear ratio (`MSG_CFG_GEAR`), and asks
  for the status and the calibration. The first position frame after a
  connection is adopted as both the open-loop position and the target.
- **Loss.** No frame for `CONN_TIMEOUT_MS` (500 ms) marks it disconnected.
  `pico_encoder_usable()` is true only when the node is connected and the magnet
  is valid; everything that closes the loop asks that, so the loop is never
  closed on a stale reading.
- **Magnet.** A position frame sets the magnet valid. A status frame sets it to
  "detected and not too weak". `EVT_MAG_LOST` and `EVT_MAG_OK` set it to 0 and 1
  and ask for a fresh status.
- **Zero.** `EVT_ZERO_BTN` and `EVT_ZERO_SER` set the open-loop position, the
  target and the encoder position to 0. `/esp32/zero_encoder` raises
  `g_zeroing_pending`, broadcasts `MSG_CMD_ZERO`, and position frames are ignored
  until `EVT_ZERO_SER` arrives or 1 s passes.
- **Bus errors.** On a TWAI bus-off the task starts recovery, and restarts the
  driver once it has stopped.

### micro-ROS (`uros.c`)

The session is XRCE-DDS over UDP to the agent at `CONFIG_UROS_AGENT_IP` and
`CONFIG_UROS_AGENT_PORT`. The node is `esp32_nema_node`, with no namespace. It
has seven executor handles.

| Entity | Name | Type | Notes |
|---|---|---|---|
| Subscription | `cmd_vel_target` | `std_msgs/Float32` | Signed RPM, clamped to plus and minus 60 |
| Subscription | `esp32/link_ping_req` | `std_msgs/UInt32` | Answered at once on `esp32/link_ping_resp` |
| Publisher | `joint_states` | `sensor_msgs/JointState` | 25 Hz; joint `nema_joint`, frame `base_link`, position from the encoder (or the open-loop count) as `steps x 2 pi / 1600`; the stamp counts from boot |
| Publisher | `control_status` | `nema_bench_interfaces/ControlStatus` | Transient local, depth 1; sent when a value changes or a refresh asks |
| Publisher | `esp32/link_ping_resp` | `std_msgs/UInt32` | |
| Service | `esp32/refresh_status` | `std_srvs/Empty` | Asks the encoder node for a fresh status and forces a `control_status` |
| Service | `esp32/zero_encoder` | `std_srvs/Trigger` | The zero (above) |
| Service | `esp32/set_estop` | `std_srvs/SetBool` | `true` sets `g_estop`, the speed 0 and clears the home request; `false` clears `g_estop` |
| Service | `esp32/set_position_target` | `Esp32SetPositionTarget` | Radians to steps, clamped (`ok_clamped`); without `force`, `rejected_velocity_mode` while `g_motor_moving` is 1 |
| Service | `esp32/soft_reset` | `std_srvs/Trigger` | Answers, then restarts the chip 500 ms later |

`control_status` slot 0 carries `encoder_connected`, `agc`, `mag`, `mag_flags`,
`raw_zero`, `calib_source` and, in `fault_flags` bit 0, "connected with an
unusable magnet". The alarm, the physical E-stop, the tilt and the tool fields
are fixed placeholders (false and 0).

**Session recovery.** `uros_task` creates the entities, waits 500 ms, and pings
the agent (3 tries, 500 ms each); if it does not answer, it destroys the
entities and tries again. In the publish loop, five publish failures in a row
trigger a ping of the agent: no answer rebuilds the session; an answer counts one
"stale cycle", and the third one rebuilds it too (the agent or the ROS 2 nodes
restarted and left the client's session orphaned). Nothing in this task changes
the motor's commands: after a lost session the last speed command stays in force
until a new command, `set_estop`, a limit or a restart changes it.

`uros_init_transport` has no caller; the socket is opened when the session is
created.

### WiFi (`wifi.c`)

The P4 is the access point. The WiFi radio is a separate chip reached through
esp-hosted over SDIO (`esp_hosted` and `esp_wifi_remote` in
`idf_component.yml`). The SoftAP uses the SSID, password and channel of
`CONFIG_ESP_WIFI_*` (WPA2-PSK, or an open network when the password is empty),
up to 4 stations, no power saving. The P4's address is 192.168.4.1, and its DHCP
server leases from .2; the PC takes .2 or a fixed address that matches
`CONFIG_UROS_AGENT_IP`. The options and their defaults are in
`main/Kconfig.projbuild`; `config/apply_config.sh` keeps them in step with
`config/network.env` (see [`../../../projects/test_bench/config/README.md`](../../../projects/test_bench/config/README.md)).

### The reset listener (`wifi_reset_listener.c`)

A task that binds UDP port 9999 (`RESET_LISTENER_PORT`) and restarts the chip
(`esp_restart`) 200 ms after a datagram that starts with `RESET_NEMA_P4`. It does
not depend on micro-ROS, so it works while the session is stuck, as long as WiFi
is up. `scripts/reset_p4.sh wifi` sends it; the watchdog calls that script.

### Build and flash

The build needs the micro-ROS component, which is third party and is kept
outside the repository: `main/CMakeLists.txt` requires
`micro_ros_espidf_component`, and the firmware looks for it in
`components/micro_ros_espidf_component`. That path is a link made by
`scripts/bootstrap.sh` to `<umbrella>/robotic_arm_external/test_bench/esp_components/`
(git ignores it). Without the component the build fails. Set it up as
[`dependencies.md`](../../../projects/test_bench/dependencies.md) says, and build
the `nema_bench_interfaces` messages into the component too, since `uros.c`
includes them.

```bash
source ~/esp/esp-idf/export.sh
cd projects/test_bench/firmware/motor_controller_esp32p4
idf.py build
idf.py -p <port> flash monitor
```

The first build downloads `esp_wifi_remote` and `esp_hosted` into
`managed_components/`. After changing `config/network.env`, run
`config/apply_config.sh` before building.

## The RP2040 encoder node

### Files

| File | What |
|---|---|
| `main.cpp` | The loop: reads the angle, counts turns, sends position, checks the magnet, handles the zero button |
| `config.h` | The pins, the timing, the CAN ids and codes |
| `as5600.h`, `as5600.cpp` | The AS5600 over I2C |
| `can_protocol.h`, `can_protocol.cpp` | The CAN frames, sent and received, and the recovery of the MCP2515 |
| `storage.h`, `storage.cpp` | The record in flash and the mechanical configuration |
| `mcp2515_lib/` | The MCP2515 driver (a Pico SDK port of `arduino-mcp2515`), MIT, with its `LICENSE` |
| `pico_sdk_import.cmake`, `CMakeLists.txt`, `setup_toolchain.sh` | The build |

### Hardware

| Part | Pins |
|---|---|
| AS5600, address 0x36 | I2C0, SDA GP4, SCL GP5, 400 kHz, with a 2 ms timeout on every transfer |
| MCP2515 | SPI1 at 1 MHz: SCK GP10, MOSI GP11, MISO GP12, CS GP13; INT GP14 is configured but not used (the receive buffer is polled); 250 kbit/s, set for an 8 MHz crystal |
| Zero button | GP22, to ground, internal pull-up |
| LED | The board's LED |

The CAN transceiver (the code names an SN65HVD230) connects the MCP2515 to the
bus.

### The loop

The loop runs every `PERIOD_US` (6897 us, about 145 Hz). Each pass:

1. Reads the frames from the controller (`can_poll_rx`).
2. If the controller sent `MSG_CMD_ZERO`, takes the present angle as the zero,
   stores it in flash with source `ser`, and sends `EVT_ZERO_SER` and
   `MSG_CALIB`.
3. Reads the 12-bit angle and adds the wrapped difference from the last reading
   to a running count (only while the magnet is valid), so the count follows
   turns. Position in steps is `count x steps_per_rev / 4096`, rounded, negated
   if the direction is inverted. `steps_per_rev` is 1600 until the controller or
   the flash gives another.
4. With a valid magnet, sends `MSG_POS`. Without one it sends no position, but a
   `MSG_STATUS` every 30 passes (about 0.2 s), so the controller still sees the
   node online with a fault. The LED shows two short blinks and a pause.
5. Every 145 passes (about 1 s) reads the magnet status. Three bad readings in a
   row (magnet not detected, or too weak) send `EVT_MAG_LOST` and set the alert;
   two good ones in a row clear it, re-baseline the angle so the position does not
   jump, and send `EVT_MAG_OK` and a status.
6. Runs the CAN recovery (`can_recovery_tick`, at most once a second).
7. Once, at pass 300 (about 2 s after boot), sends the status again, because the
   first one is read before the sensor settles.
8. If the button is held for `BTN_HOLD_MS` (5000 ms), takes the present angle as
   the zero, stores it with source `btn`, sends `EVT_ZERO_BTN` and `MSG_CALIB`,
   and flashes the LED 5 times.

At boot it sends one `MSG_STATUS` and one `MSG_CALIB` before the loop. If the
flash holds a valid record, the first position is the angle relative to the
stored zero, wrapped to plus or minus half a turn; otherwise the zero is the
angle at that moment, and nothing is written.

The MCP2515 is reset when the transmit error counter is above 100, when the bus-off
flag is set, or after 4 failed sends in a row; the receive-overflow flags are
cleared.

### CAN protocol

Standard 11-bit frames at 250 kbit/s, always 4 bytes of data. The id is
`(node << 7) | message`, where `node` is the sender: 0 for the controller (the
ESP32-P4), 1 for this joint (`NODE_ID`). The frame set is the bench's own; the
arm's protocol in [`can_protocol.md`](../firmware/can_protocol.md) is a different
one.

Encoder node to controller (node 1):

| Id | Message | Data |
|---|---|---|
| 0x090 | `MSG_POS` (0x10) | int32 steps, little-endian |
| 0x091 | `MSG_EVENT` (0x11) | byte 0 the code, the rest 0: `EVT_ZERO_BTN` 0x01, `EVT_ZERO_SER` 0x02, `EVT_MAG_LOST` 0x03, `EVT_MAG_OK` 0x04 |
| 0x092 | `MSG_STATUS` (0x12) | flags (bit 2 magnet detected, bit 1 too strong, bit 0 too weak), AGC, magnitude high byte, magnitude low byte |
| 0x093 | `MSG_CALIB` (0x13) | raw zero low byte, raw zero high byte, source (0 button, 1 serial, 0xFF none), 0 |

Controller to encoder node (node 0):

| Id | Message | Data |
|---|---|---|
| 0x021 | `MSG_CFG_MOTOR` (0x21) | steps per turn of the motor (high, low), microsteps, direction invert. Applied only if both numbers are above 0 |
| 0x022 | `MSG_CFG_GEAR` (0x22) | gear ratio, float32 little-endian. Applied if above 0: multiplies the steps per revolution and writes the record to flash |
| 0x030 | `MSG_CMD_ZERO` (0x30) | none used. Sets the zero |
| 0x040 | `MSG_REQ_STATUS` (0x40) | none used. The node reads the status and sends `MSG_STATUS` |
| 0x041 | `MSG_REQ_CALIB` (0x41) | none used. The node sends `MSG_CALIB` |

The encoder node ignores any frame whose sender is not 0.

### The flash record

One record in the last sector of the flash (`PICO_FLASH_SIZE_BYTES -
FLASH_SECTOR_SIZE`), erased and rewritten as a whole (`storage_save`). Fields:
the magic word `0xA55601CA`, the raw zero (16 bits), its source, the steps per
joint revolution (32 bits) and the direction-invert flag. A sector without the
magic word counts as uncalibrated: `MSG_CALIB` then reports zero 0 and source
`0xFF`. The mechanical configuration (steps per revolution, direction) is
restored from the same record at boot.

### Build and flash

```bash
bash projects/test_bench/firmware/sensor_node_rp2040/setup_toolchain.sh   # once
cd projects/test_bench/firmware/sensor_node_rp2040
mkdir -p build && cd build && cmake .. && make
```

`setup_toolchain.sh` installs the compiler and the Pico SDK and sets
`PICO_SDK_PATH` (see [`dependencies.md`](../../../projects/test_bench/dependencies.md)).
The build produces `sensor_node.uf2` (`pico_add_extra_outputs`). Copy it to the
board while it is in its USB boot mode. USB stdio is enabled in `CMakeLists.txt`
for the 1200-baud reflash trick, and the UART is not used; the firmware prints
nothing.

## Known limits

- `cb_srv_set_pos` (`uros.c`) with `motor.c`: a request with `force` set stores
  the target, zeroes `g_vel_target_rpm` and sets `g_home_requested`. If the motor
  is still braking out of velocity mode, the stop branch of the control task in
  `motor.c` sees `g_home_requested` and writes target 0 over the one just
  stored. A non-zero target sent in that window is therefore never reached, and
  the `MoveToPosition` goal ends with `timeout`.
- The firmware has no command timeout. `g_vel_target_rpm` holds the last
  `/cmd_vel_target` until another command, `set_estop`, a position limit or a
  restart changes it, so after a lost session the motor keeps the last speed.
