> Spanish version: [../../es/test_bench/index.md](../../es/test_bench/index.md)
> Both files have the same structure; change them together.

# The test bench

The test bench is a single-axis NEMA23 stepper that is controlled from ROS 2
through a microcontroller, with an absolute magnetic encoder closing the loop. It
is a small version of the arm's control chain, used to test that chain on its
own: ROS 2, micro-ROS, a motor controller, a CAN bus and an encoder node. It
stands on its own in
[`projects/test_bench/`](../../../projects/test_bench/) and does not need the rest
of the repository.

The manual has three pages:

- this page: the hardware, how the pieces talk, the configuration, how to run it
  and the safety rules;
- [`ros.md`](ros.md): the ROS 2 workspace, node by node, and the interfaces;
- [`firmware.md`](firmware.md): the ESP32-P4 motor controller and the RP2040
  encoder node.

The bench's own short guide, with the list of folders, is the
[`README.md`](../../../projects/test_bench/README.md) of the project, and what to
install is in [`dependencies.md`](../../../projects/test_bench/dependencies.md).

## Hardware

| Part | What | Connection |
|---|---|---|
| ESP32-P4 board | The motor controller. Runs the firmware of `motor_controller_esp32p4/`. It has a separate WiFi radio chip, reached over SDIO | STEP on GPIO 22, DIR on GPIO 23; CAN TX on GPIO 20, RX on GPIO 21 |
| NEMA23 stepper and TB6600 driver | The motor, at 1/8 microstepping: 200 x 8 = 1600 steps per revolution | STEP and DIR from the ESP32-P4 |
| RP2040 board | The encoder node. Runs `sensor_node_rp2040/` | I2C0 to the AS5600; SPI1 to the MCP2515 |
| AS5600 | A 12-bit absolute magnetic encoder (address 0x36), read over I2C | SDA GP4, SCL GP5 |
| MCP2515 and a CAN transceiver | The RP2040's CAN interface | SCK GP10, MOSI GP11, MISO GP12, CS GP13 |
| Zero button | On the RP2040, to ground | GP22 |
| Gamepad | An Xbox-type pad read by ROS 2's `joy_node`. The project's pad is a Bluetooth one, and its mapping is the `xbox_arthos` profile | The PC |
| PC | Ubuntu with ROS 2 Jazzy, a display, and WiFi | |

The ESP32-P4 uses its own CAN controller (TWAI) with a transceiver; the MCP2515
is on the RP2040's side. The pins, the electrical settings and the node's
behaviour are in [`firmware.md`](firmware.md).

## How the pieces talk

```
 gamepad --USB/BT--> PC (ROS 2 Jazzy) ---- WiFi (the P4's SoftAP) ----> ESP32-P4
                     joy_node                  UDP, micro-ROS agent       motor_task
                     input_router              (XRCE-DDS, port 8888)      uros_task
                     motion_controller                                    PicoEncTask
                     system_watchdog                                          |
                     system_config                                  CAN, 250 kbit/s
                     nema_gui + RViz2 (in Xephyr)                             |
                                                                          RP2040 + AS5600
```

- **PC to ESP32-P4: micro-ROS.** The ESP32-P4 runs a micro-ROS client that talks
  to the micro-ROS agent on the PC. The ESP32-P4 is a WiFi access point
  (SoftAP); the PC joins it, the P4 is at 192.168.4.1 and the PC takes
  192.168.4.2 by default. The firmware in this repository opens a UDP session
  only (`rmw_uros_options_set_udp_address` in `uros.c`). The launcher also
  offers two serial options, for firmware built with a serial transport (see
  "Starting it").
- **ESP32-P4 to RP2040: CAN.** 250 kbit/s, with the frame set of the bench's own
  protocol (ids 0x090 to 0x093 from the encoder node, 0x021 to 0x041 from the
  controller). The encoder node sends the position in steps; the controller sends
  its configuration and its requests. The frames are in
  [`firmware.md`](firmware.md).
- **Reset path.** The ESP32-P4 also listens on UDP port 9999 for a reset packet,
  independent of micro-ROS, and `scripts/reset_p4.sh` can also reset it by
  toggling DTR and RTS on its USB serial port.

The PC side is six nodes and the launch file; see [`ros.md`](ros.md) for which
topic goes where.

## Configuration

Two kinds of configuration exist: the bench's paths and network, which are fixed
before a run, and the runtime configuration, which the nodes read and write
while running.

### Paths and network: `config/`

| File | Holds |
|---|---|
| `config/paths.env` | The repository root, the runtime store (`NEMA_RUNTIME_DIR`), the micro-ROS agent workspace (`MICROROS_WS`, default `~/microros_ws`) and the reset script (`RESET_SCRIPT`) |
| `config/network.env` | The SoftAP's SSID, password, channel and address, the agent's address and port, and the values of the reset packet |
| `config/apply_config.sh` | Writes the network values into the firmware's build configuration |
| `config/config.example.yaml` | A reference of the runtime schema (not read by any program) |

The SoftAP and the agent address are compile-time settings of the firmware, so
after editing `network.env` you run `apply_config.sh` and rebuild the firmware.
The procedure is in
[`config/README.md`](../../../projects/test_bench/config/README.md).

### The runtime store and `config.yaml`

`system_config` keeps the runtime configuration in `<config_dir>/config.yaml`.
The launcher sets `config_dir` to `NEMA_RUNTIME_DIR`, which is
`<umbrella>/robotic_arm_external/test_bench/runtime`, outside the repository;
without the launcher the folder is `~/.nema_bench`. The file is created from the
node's built-in defaults on the first run, and read when the node starts. To
change it while the bench runs, call `/system_config/set`; to change it by hand,
edit the file and restart. A file in the legacy layout (a `node_configs` or
`motion_tuning` key) is migrated, and a copy kept as `config.yaml.bak`.

Units: angles are stored in degrees (`*_deg`); the nodes convert to radians when
they read.

| Category and key | Default | Who reads it |
|---|---|---|
| `joints.J1.limit_neg_deg`, `limit_pos_deg` | -180.0, 180.0 | `motion_controller`: limits for moves and increments |
| `joints.J1.goal_tolerance_deg` | 1.15 | `motion_controller`: a move ends when the error is below it |
| `joints.J1.goal_timeout_s` | 15.0 | `motion_controller`: a move that has not arrived in this time ends with `timeout` |
| `joints.J1.encoder_alive_timeout_s` | 2.0 | Read by `motion_controller`; no code uses it |
| `joints.J1.node_id`, `active`, `steps_base`, `microsteps`, `gear_ratio`, `dir_invert`, `pid` | 1, true, 200, 8, 1.0, false, `{kp: 0, ki: 0, kd: 0}` | Stored only. The firmware takes these from `node_config.h` |
| `tools.active`, `tools.profiles` | null, `{}` | Validated and stored; no node reads them |
| `calibration.J1` to `J6`, `TOOL` | `raw_zero` 0, `source` `none`, `timestamp` empty | Written by `motion_controller` for `J1` when the encoder zero changes; a copy of what the encoder node holds in flash |
| `system_tuning.feedback_period_s` | 0.1 | `motion_controller`: the period of a move's feedback |
| `system_tuning.state_pub_period_s` | 0.05 | `motion_controller`: the period of `/controller_state`, read at start |
| `feature_flags.debug_usb`, `motion_log_verbose` | false, false | Stored only |
| `ui.language` | `en` | `nema_gui`, `motion_controller`, `system_watchdog`: `en` or `es`, read at start |

`system_config` validates what it is given: the limits must satisfy
`limit_neg_deg <= 0 <= limit_pos_deg`, the tolerance must be 0 or more, the
timeouts and the periods above 0, and the language `en` or `es`. A `set` replaces
the whole value of the key. Limits and tunables that `motion_controller` follows
live apply to the next move, not to one in flight.

To switch the interface to Spanish, then restart the bench:

```bash
ros2 service call /system_config/set nema_bench_interfaces/srv/SetConfig \
  "{category: ui, key: language, value_json: '\"es\"', persist: true}"
```

## Starting it and running it

### Once

1. Install what [`dependencies.md`](../../../projects/test_bench/dependencies.md)
   lists, and run `scripts/bootstrap.sh`.
2. Set `config/paths.env` and `config/network.env`, and run
   `config/apply_config.sh`.
3. Build and flash the two firmwares ([`firmware.md`](firmware.md)).
4. Build the workspace: `cd projects/test_bench/ros2_ws && colcon build`.

### Each time

Run `projects/test_bench/scripts/launch_nema_bench.sh`
(`scripts/desktop/install.sh` puts a desktop icon for it on `~/Desktop`). With the
ESP32-P4 powered, and the PC joined to its SoftAP at the address in
`network.env`:

1. It loads `config/paths.env` and `config/network.env`, and sources ROS 2
   Jazzy and the agent workspace.
2. It asks for the transport:

   | Option | Agent | Transport value |
   |---|---|---|
   | 1 | `serial` on `/dev/ttyUSB0` at 921600 | `usb` |
   | 2 | `udp4` on the agent port (8888) | `wifi` |
   | 3 | `serial` on `/dev/ttyACM1` at 115200, after `stty -hupcl` on the port | `usb` |

   The firmware of this repository speaks UDP only, so option 2 is the one that
   matches it. The transport value goes to `system_watchdog` and tells
   `reset_p4.sh` how to reset the board.
3. It stops any earlier agent (`pkill`), starts the new one in the background,
   checks that the workspace is built, and runs
   `ros2 launch nema_bench nema_twin.launch.py` with the transport, the reset
   script and the runtime folder.
4. When the launch ends, which happens when the panel is closed, it stops the
   agent.

The launcher does not reset the firmware at start. The ESP32-P4 builds its
micro-ROS session by itself when the agent appears, and the watchdog uses the
reset only as a last resort.

Running `ros2 launch nema_bench nema_twin.launch.py` directly works for
debugging, but it does not start the agent, leaves the automatic reset disabled
(no reset script) and uses `~/.nema_bench` for the configuration.

### The agent and reset tools

| Script | What it does |
|---|---|
| `scripts/launch_agent.sh` | Asks for the same three options and runs the agent in the foreground |
| `scripts/start_agent_bg.sh [verbosity]` | Starts a `udp4` agent in the background, with `-v` set to the argument (4 by default). The log is `/tmp/agent.log` and the process id `/tmp/agent.pid` |
| `scripts/reset_p4.sh usb\|wifi\|both` | Resets the ESP32-P4. `usb` toggles DTR and RTS on `/dev/ttyACM0`, `ACM1` or `ttyUSB0` (whichever exists first, needs pyserial). `wifi` sends 5 packets of the magic string, 100 ms apart, to each address in `P4_IPS`. It then waits `BOOT_WAIT` (5 s). The environment can override `P4_IPS`, `P4_UDP_PORT`, `MAGIC`, `BOOT_WAIT` and `WIFI_RETRIES`; the launcher exports the first three from `network.env` |

`reset_p4.sh` runs in two cases: the `system_watchdog` starts it when the link has
been down for more than 10 s (see "Safety"), and you can run it by hand.

### The panel

The launch opens a nested X display (Xephyr, 1920 x 1080) with the panel on the
left (420 pixels wide) and RViz2, with the motor's twin, on the right.
`xephyr_resize` keeps them tiled when you resize the window.

| Area | Content |
|---|---|
| Safety | A banner (operational, paused or ESTOP active), the ESTOP and PLAY buttons |
| Status | The link ping to the board (a dot that changes colour at 50, 200 and 500 ms, and shows the link as down on a lost ping), the gamepad, the motor, the encoder and its magnet, the controller's mode, and a progress bar for the move in progress |
| Gamepad | The active profile, the stick value and its speed zone, the D-pad, and the speed command |
| Motor | The position, the target, the error, and a position bar |
| Manual control | A slider (a move starts when you release it), an angle field with a "Go" button, HOME, ZERO, STATUS, and CCW and CW buttons (15 degrees; hold to repeat) |
| Log | The operator lines from `/ui/event_log` |

### The gamepad

With the default profile (`xbox_arthos`):

| Control | Does |
|---|---|
| Stick, horizontal (axis 0) | Speed, by zones: 10, 20, 35, 45, 53 and 60 RPM, with a dead zone of 0.30 |
| D-pad, horizontal | A 15-degree step, repeated while held |
| Button 1 (B) | ESTOP on and off |
| Button 11 (Start) | PLAY and pause |
| Button 15 (Guide) | HOME: move to 0 |
| Button 4 (Y) | ZERO |
| Button 0 (A) | STATUS: a line in the log |

The stick must be in its dead zone once before it will send speed, at start and
after a lost gamepad or HOME.

## Safety

The rules below are what the code does. They are written against
`safety.py`, `jog.py`, `move_action.py`, `config_client.py` and
`firmware_link.py` of `motion_controller`, `system_watchdog_node.py`,
`input_router_node.py` and the firmware's `motor.c` and `uros.c`.

### ESTOP

The ESTOP is a latch held in two places: the `motion_controller` and the
firmware.

- **Engaging** (the button, the gamepad's B, or `ESTOP_ENGAGE` or
  `ESTOP_TOGGLE` on `/ui/intent/safety`): the controller enters the `estop` state,
  calls `/esp32/set_estop(true)`, publishes speed 0 on `/cmd_vel_target` and
  aborts the move in progress. In the firmware, `g_estop` is set and the speed
  command and the home request are cleared. From the next 20 ms tick `motor_task`
  sends no steps, and each tick it sets the target to the present position.
- **While engaged**: velocity intents are ignored; moves, increments, PLAY and
  ZERO are rejected. Only releasing it works.
- **Releasing** always goes to `paused`, never straight to `operational`, and
  calls `/esp32/set_estop(false)`. As the firmware's target was kept at the
  present position, the motor stays where it is. Resuming is up to the operator.
- **Limits of the latch.** The call to `/esp32/set_estop` is not waited for: if
  the service is not ready, the controller logs a warning and the firmware is not
  told. The latch lives in the controller's memory, which starts in
  `operational`; the firmware's flag is cleared by `set_estop(false)` or by a
  restart of the board.

### PAUSE

`PLAY_TOGGLE` from `operational` saves the current target, enters `paused`,
aborts the move, publishes speed 0 and tells the firmware to hold the present
position. In `paused`, the gamepad's D-pad and the panel's CW and CCW buttons do
not act. A speed command, a move or an increment leaves `paused` for
`operational` at once. PLAY from `paused` goes back to `operational`, and moves
to the saved target if the motor is more than 0.01 rad away from it.

### Limits

Three layers apply, and the narrowest wins for a given command:

1. **Configuration** (`joints.J1.limit_neg_deg` and `limit_pos_deg`, default plus
   and minus 180 degrees). `motion_controller` clamps the target of every move
   and increment to them, and rejects an increment that points away from a limit
   the motor is already beyond. They do not apply to the speed stream.
2. **The firmware's range**, plus and minus 800 steps (plus and minus 180
   degrees), fixed in `motor.h` (`MAX_STEPS`). Position targets are clamped to
   it. In velocity mode the motor does not step past it, and a stop beyond it
   sends the motor back to the limit.
3. **Speed**: the firmware clamps `/cmd_vel_target` to plus and minus 60 RPM
   (`VEL_MAX_RPM`).

### The gamepad's safeguards

The stick is inactive until it has been centred (arming). The ESTOP button is
served first and always. A gamepad that stops sending for more than 1.0 s makes
the router send speed 0. A frame older than 0.15 s counts as a centred stick.
Buttons ignore repeated presses within 0.25 s.

### When the link is lost

- The `system_watchdog` sends a counter every second; a counter not echoed within
  2 s is a lost ping, and it publishes `-1.0` on `/esp32/link_ping_ms` (the panel
  shows the link as down). The first lost ping logs the "link lost" event.
- If the link stays down for more than 10 s, the watchdog runs
  `reset_p4.sh <transport>`. It then waits up to 20 s for the link to return,
  logs the outcome, and may try again. The ten seconds give the firmware time to
  rebuild its own session first.
- Without a `reset_script` (a bare `ros2 launch`) the watchdog does not reset.
- **The watchdog does not stop the motor and does not engage the ESTOP.**
  `motion_controller` does not react to a lost link either. The firmware has no
  command timeout: in `motor.c` and `uros.c` nothing clears the speed command when
  the session is lost, so a speed command in force stays in force until a new
  command, `set_estop`, the +-180 degree limit or a restart of the board. A
  position move continues to its target. The gamepad's loss (above) sends speed 0
  through the same link, so it does not help when the link itself is the thing
  lost. The ESTOP button has the same dependence on the link.

### When the encoder is lost

If the encoder node sends no frame for 500 ms, or its magnet is missing or too
weak, the controller does not use the encoder: positions come from counting the
steps it sent, and the PID is not used. The position on `/joint_states` is then
the open-loop count. The panel shows the encoder as disconnected when no
frames arrive, and `control_status.fault_flags[0]` bit 0 is set when the node is
online but its reading is not usable.

### What is not there

The firmware does not read a hardware E-stop, a tilt sensor, or an alarm from the
driver: `alarm`, `alarm_source`, `estop_physical` and `tilt_deg` of
`/control_status` are published as false, 0, false and 0.0. The motor's power is
not switched by the software.

## Troubleshooting

| Symptom | Cause the code points to |
|---|---|
| The launcher prints `workspace not built` | `ros2_ws/install/setup.bash` is missing: run `colcon build` in `projects/test_bench/ros2_ws` |
| Option 3 prints `/dev/ttyACM1 does not exist` | The board is not on that port; the option only checks that the port exists |
| The agent cannot bind its port | Another process holds it. The launcher first runs `pkill -f 'micro_ros_agent '` to clear earlier agents |
| The panel shows the gamepad as disconnected | `/joy` has not arrived for 1 s: check `joy_node` and the pad |
| The stick does nothing | It must be centred first (arming), and the controller must not be in `estop`. The router logs `Joystick armed` |
| The D-pad does nothing | The controller is paused, or the stick is out of its dead zone |
| A move ends with `timeout` | It did not arrive in `goal_timeout_s`. With the encoder lost the position is open-loop; check the STATUS line |
| A move is `rejected` | The ESTOP is engaged |
| The log says `config_server did not respond in 5s` | `system_config` was not up when `motion_controller` started; it keeps the defaults until it is restarted or a value arrives through `/system_config/set` |
| The console of `motion_controller` says `unavailable` and `command lost` for a service | The firmware's service is not ready: the micro-ROS session is not up |
| `no 'reset_script' parameter` in the watchdog's console | The launch ran without the launcher |
| `Magnet:not detected`, `too weak` or `too strong` in the STATUS line | The AS5600 flags: check the magnet's distance and alignment |
| The panel or RViz2 do not appear | The launch forces Qt onto X11 inside Xephyr; if RViz2 fails to open the rest keeps running |
| `Auto-recovery #n` appears in the log | The link was down for more than 10 s and the reset was run; `reset_p4.sh` needs pyserial for `usb` |
| The board's console shows `WiFi SoftAP failed` | The SoftAP did not start in 5 s, and the motor tasks were not started |
| The P4's console shows `Agent not responding after create_entities, retrying...` | The agent is not running or not reachable at `CONFIG_UROS_AGENT_IP` and port |

## Other pages

- [`ros.md`](ros.md): the nodes, the topics, the interfaces, the launch file, the
  tests.
- [`firmware.md`](firmware.md): the motor controller, the encoder node, the CAN
  frames, how to build and flash.
- [`../conventions.md`](../conventions.md): how the code of the repository is
  written.
