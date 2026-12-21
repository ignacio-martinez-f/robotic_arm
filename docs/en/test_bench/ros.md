> Spanish version: [../../es/test_bench/ros.md](../../es/test_bench/ros.md)
> Both files have the same structure; change them together.

# The test bench's ROS 2 workspace

The workspace is
[`projects/test_bench/ros2_ws/`](../../../projects/test_bench/ros2_ws/). It holds
two packages: `nema_bench`, the nodes, the launch file, the model of the motor
and the tests, and `nema_bench_interfaces`, the messages, services and action
the nodes and the firmware share. How the whole bench fits together is in
[`index.md`](index.md); the firmware that answers these interfaces is in
[`firmware.md`](firmware.md).

Build it with `colcon build` from `projects/test_bench/ros2_ws/`. The launcher
([`scripts/launch_nema_bench.sh`](../../../projects/test_bench/scripts/launch_nema_bench.sh))
refuses to start when `install/setup.bash` is missing.

## The nodes

`setup.py` of `nema_bench` declares six executables.

| Executable | Node name | Role |
|---|---|---|
| `system_config` | `system_config` | Keeps the bench configuration and serves it |
| `motion_controller` | `motion_controller` | The only node with authority over the firmware: state machine, limits, moves |
| `input_router` | `input_router` | Turns the gamepad into the same intents the panel sends |
| `system_watchdog` | `system_watchdog` | Link ping, automatic reset, the STATUS line |
| `nema_gui` | `nema_gui` | The operator panel (Qt) |
| `xephyr_resize` | none (it does not use ROS) | Keeps the panel and RViz2 tiled inside the Xephyr window |

The firmware's own node is `esp32_nema_node`; its interfaces are the `esp32/*`
names below.

### Who talks to whom

Topics:

| Topic | Type | Published by | Read by |
|---|---|---|---|
| `/joy` | `sensor_msgs/Joy` | `joy_node` | `input_router`, `nema_gui` |
| `/ui/intent/velocity` | `std_msgs/Float32` (signed RPM) | `input_router` | `motion_controller`, `nema_gui` |
| `/cmd_vel_target` | `std_msgs/Float32` (signed RPM) | `motion_controller` | firmware |
| `/joint_states` | `sensor_msgs/JointState` | firmware | `motion_controller`, `nema_gui`, `robot_state_publisher` |
| `/control_status` | `ControlStatus` (transient local, depth 1) | firmware | `motion_controller`, `system_watchdog`, `nema_gui` |
| `/controller_state` | `ControllerState` | `motion_controller` | `input_router`, `system_watchdog`, `nema_gui` |
| `/ui/event_log` | `std_msgs/String` | `motion_controller`, `system_watchdog` | `nema_gui` |
| `/esp32/link_ping_req` | `std_msgs/UInt32` | `system_watchdog` | firmware |
| `/esp32/link_ping_resp` | `std_msgs/UInt32` | firmware | `system_watchdog` |
| `/esp32/link_ping_ms` | `std_msgs/Float32` | `system_watchdog` | `motion_controller`, `nema_gui` |
| `/input_router/active_profile` | `RouterProfile` (transient local, depth 1) | `input_router` | `nema_gui` |
| `/system_config/changes` | `ConfigChange` (transient local, depth 10) | `system_config` | `motion_controller` |

Services and action:

| Name | Type | Served by | Called by |
|---|---|---|---|
| `/ui/intent/safety` | `SafetyAction` | `motion_controller` | `input_router`, `nema_gui` |
| `/ui/intent/pos_incr` | `PositionIncrement` | `motion_controller` | `input_router`, `nema_gui` |
| `/ui/intent/move_to_position` (action) | `MoveToPosition` | `motion_controller` | `input_router`, `nema_gui` |
| `/motion_controller/get_state` | `GetControllerState` | `motion_controller` | nobody in the package; for tests and debugging |
| `/ui/intent/refresh_status` | `std_srvs/Trigger` | `system_watchdog` | `input_router`, `nema_gui` |
| `/input_router/get_profile` | `GetRouterProfile` | `input_router` | nobody in the package; for scripts and debugging |
| `/system_config/get`, `/set`, `/list` | `GetConfig`, `SetConfig`, `ListConfigKeys` | `system_config` | `motion_controller` (get, set), `system_watchdog` and `nema_gui` (get, through `read_language`) |
| `/system_config/save` | `std_srvs/Trigger` | `system_config` | nobody in the package |
| `/esp32/set_position_target` | `Esp32SetPositionTarget` | firmware | `motion_controller` |
| `/esp32/set_estop` | `std_srvs/SetBool` | firmware | `motion_controller` |
| `/esp32/zero_encoder` | `std_srvs/Trigger` | firmware | `motion_controller` |
| `/esp32/refresh_status` | `std_srvs/Empty` | firmware | `system_watchdog` |
| `/esp32/soft_reset` | `std_srvs/Trigger` | firmware | nobody in the package |

### system_config

File: `system_config_node.py`. The one source of truth for the bench's
configuration. It keeps a YAML file, validates every write, and announces each
change on a latched topic so other nodes can pick it up while they run.

- **Parameter** `config_dir` (string, default empty). The folder that holds
  `config.yaml`. Empty means `~/.nema_bench`. The launcher passes
  `NEMA_RUNTIME_DIR` from `config/paths.env`.
- **Start-up.** If `config.yaml` does not exist it is created from
  `DEFAULT_CONFIG`. If it uses the legacy layout (it has a `node_configs` or a
  `motion_tuning` key), it is copied to `config.yaml.bak` and migrated
  (`_migrate_schema`). A category that is missing from an existing file is added
  from the defaults.
- **Services.** `/system_config/get` returns one value as JSON,
  `/system_config/set` validates and stores one value, `/system_config/list`
  returns the keys of a category, `/system_config/save` writes the whole
  configuration to disk.
- **Set.** `value_json` is the whole new value of the key (a `set` of
  `joints.J1` replaces the whole `J1` dictionary). With `persist` true the file
  is written at once; otherwise the value stays in memory until
  `/system_config/save`. Every accepted set is published on
  `/system_config/changes`.
- **Validation** (`_validate`): `joints.<J>` must be a dictionary, with
  `limit_neg_deg <= 0`, `limit_pos_deg >= 0`, `limit_neg_deg <= limit_pos_deg`,
  `goal_tolerance_deg >= 0`, `goal_timeout_s > 0` and
  `encoder_alive_timeout_s > 0` when present; `tools.active` is a profile name
  or null, and `tools.profiles` entries have a `type` of `servo`, `pneumatic` or
  `digital_output` with that type's required fields; every `system_tuning` value
  is a number greater than 0; `ui.language` is `en` or `es`. Other categories
  (`feature_flags`, `calibration`, unknown ones) are accepted as they come.

The schema, the defaults and which nodes read what are in the configuration
section of [`index.md`](index.md).

### motion_controller

File: `motion_controller_node.py` holds the header, the wiring and `main`; the
rest is in partial classes, one per responsibility, that share the state of one
object.

| File | Responsibility |
|---|---|
| `controller_states.py` | The names of the motor modes (`idle`, `velocity`, `position`) and of the three system states (`operational`, `paused`, `estop`) |
| `config_client.py` (`ConfigClientMixin`) | Tunables and limits from `system_config`: the read at start-up, degrees to radians, hot reload |
| `safety.py` (`SafetyMixin`) | The ESTOP / PAUSE / OPERATIONAL state machine and `/ui/intent/safety` |
| `jog.py` (`JogMixin`) | The velocity stream and `/ui/intent/pos_incr` |
| `move_action.py` (`MoveActionMixin`) | The `MoveToPosition` action: accept, preempt, run, brake |
| `firmware_link.py` (`FirmwareLinkMixin`) | The calls to the firmware, the position target, the caches of joint position and link ping |
| `calibration_sync.py` (`CalibrationSyncMixin`) | Mirrors the encoder zero reported in `/control_status` into `system_config` |
| `state_report.py` (`StateReportMixin`) | `/controller_state`, `/motion_controller/get_state` and `/ui/event_log` |

It has no ROS parameters. It runs on a `MultiThreadedExecutor`: its
subscriptions, services and clients share one mutually exclusive callback group,
and the action server has its own reentrant one, so a move can run its loop
while the other callbacks are served.

**State.** Three system states, one of three motor modes, and two targets:

- `operational`: no restriction. It is the state at start-up.
- `paused`: braked, with the target saved. A velocity command or a new position
  target takes it back to `operational`; so does PLAY.
- `estop`: locked out. Velocity intents are ignored, goals and increments are
  rejected. Releasing it always goes to `paused`.

**Services.** `/ui/intent/safety` takes the action codes of `SafetyAction`:

| Action | What it does |
|---|---|
| `ESTOP_ENGAGE` | Enters `estop` (rejected with `already_engaged` if it is). Saves the current target if it came from `operational`, calls `/esp32/set_estop(true)`, publishes velocity 0, aborts the active goal |
| `ESTOP_RELEASE` | Leaves `estop` for `paused` (rejected with `not_engaged` if it is not engaged) and calls `/esp32/set_estop(false)` |
| `ESTOP_TOGGLE` | Releases if engaged, engages otherwise |
| `PLAY_TOGGLE` | From `paused`: back to `operational`, and a move to the saved target if the motor is more than 0.01 rad away from it. Otherwise: saves the current target, enters `paused`, aborts the goal, publishes velocity 0 and anchors the firmware's target at the present position. Rejected with `estop_active` in `estop` |
| `ZERO` | Aborts the goal, publishes velocity 0, calls `/esp32/zero_encoder`, sets the target to 0. Rejected in `estop` |
| `REQ_STATUS` | Always rejected, with the reason `use_/ui/intent/refresh_status`; the STATUS line is the watchdog's |

`/ui/intent/pos_incr` moves to `current target + delta_rad`, clamped to the
limits, and sends it to the firmware with `force` true. It rejects in `estop`
(`estop_active`), and rejects a delta that points away from a limit the motor is
already beyond (`over_pos_limit_no_outward`, `over_neg_limit_no_outward`).

**Velocity.** `/ui/intent/velocity` is forwarded to `/cmd_vel_target`. It is
ignored in `estop`. A value of 0 stops the stream and returns the mode to `idle`;
any other value aborts the active goal, takes the controller out of `paused`,
and sets the mode to `velocity`. The limits from the configuration are not
applied to this stream; the firmware's own limit is.

**Action** `/ui/intent/move_to_position`:

- A goal is rejected only in `estop`. A new goal aborts the one that is running.
- The target is clamped to the limits in force when the goal starts, and sent to
  the firmware with `force` true. The tolerance, timeout and feedback period are
  read at the same moment, so a configuration change during a goal applies to the
  next one.
- The loop runs every `feedback_period_s`. It ends, in this order of priority,
  with `estop`, `paused`, `canceled`, `preempted`, `timeout` (longer than
  `goal_timeout_s`), or `completed` (distance below the tolerance). Only
  `completed` succeeds. After `estop`, `canceled` and `timeout` it brakes:
  velocity 0 and the firmware's target set to the present position.
- The result has `success`, `reason`, `final_pos_rad` and `elapsed_s`; the
  feedback has the position, the distance left and the progress.

**Configuration.** At start it waits up to 5 s for `/system_config/get`, then
reads `system_tuning.feedback_period_s`, `system_tuning.state_pub_period_s`,
`joints.J1` and `ui.language` (one second each). If the service does not answer
it keeps the defaults and logs a warning.

| Value | Default | From |
|---|---|---|
| `goal_tolerance_rad` | 0.02 | `joints.J1.goal_tolerance_deg` |
| `goal_timeout_s` | 15.0 | `joints.J1.goal_timeout_s` |
| `encoder_alive_timeout_s` | 2.0 | `joints.J1.encoder_alive_timeout_s` (read, not used; see below) |
| `feedback_period_s` | 0.1 | `system_tuning.feedback_period_s` |
| `state_pub_period_s` | 0.05 | `system_tuning.state_pub_period_s` (read once, when the node starts) |
| limits | -pi, +pi | `joints.J1.limit_neg_deg`, `limit_pos_deg` |

After start-up it follows `/system_config/changes` for `system_tuning` and
`joints.J1`.

**Calibration.** When `raw_zero[0]` or `calib_source[0]` of `/control_status`
changes, it writes `calibration.J1` (`raw_zero`, `source` as `btn`, `ser` or
`none`, and a UTC `timestamp`) to `system_config` with `persist` true. The
encoder node's flash is the authority; the YAML is a readable copy.

**Event log.** Each handler publishes the operator-facing line to
`/ui/event_log`, in the language of `ui.language`. A line equal to the previous
one is dropped.

**Not wired in.** `_fetch_tunable` (`config_client.py`) and
`_motor_is_connected` (`firmware_link.py`) have no caller. As a consequence the
controller does not react to a lost link, and `encoder_alive_timeout_s` is read
but not used.

### input_router

Files: `input_router_node.py` (the node) and `gamepad_profiles.py` (the
`GamepadProfile` type and the table of known gamepads, no ROS).

It reads `/joy` and `/controller_state`, and sends the intents that the panel
sends: `/ui/intent/velocity`, `/ui/intent/safety`, `/ui/intent/pos_incr`,
`/ui/intent/refresh_status` and the `MoveToPosition` action. It publishes the
active profile on `/input_router/active_profile` (latched) and serves
`/input_router/get_profile`.

- **Parameter** `gamepad_profile` (string, default `xbox_arthos`). An unknown
  name logs an error and falls back to `xbox_arthos`. The profile cannot change
  while the node runs.
- **Loop.** 100 Hz (`TICK_HZ`). A button fires on its rising edge, and not again
  within `BTN_DEBOUNCE_S` (0.25 s).
- **Profile `xbox_arthos`:**

  | Control | Index | Action |
  |---|---|---|
  | Stick, axis 0 (inverted) | `axis_vel_x` | Velocity |
  | D-pad, axis 6 (inverted) | `axis_fine_x` | Fine steps of 15 degrees; after 0.40 s held, one more every 0.30 s |
  | Button 1 (B in the code's comments) | `btn_estop` | `ESTOP_TOGGLE`; always served, ahead of everything else |
  | Button 15 (Guide) | `btn_home` | `MoveToPosition(0)` |
  | Button 11 (Start) | `btn_play` | `PLAY_TOGGLE` |
  | Button 4 (Y) | `btn_zero` | `ZERO` |
  | Button 0 (A) | `btn_status` | `/ui/intent/refresh_status` |

- **Velocity zones.** Dead zone 0.30. The stick's deflection, as an absolute
  value, picks the first zone whose threshold it is below: 0.42 gives 10 RPM,
  0.53 20, 0.65 35, 0.77 45, 0.88 53, and anything above 60 RPM. The speed is
  sent on every tick while the stick is out of the dead zone, and one 0 when it
  returns.
- **Arming.** The stick must be inside the dead zone once before it sends
  speed: at start, after the gamepad has been lost, and after the HOME button.
- **Gamepad lost.** If `/joy` stops for more than `joy_timeout_s` (1.0 s) it
  sends velocity 0 (unless in `estop`). A frame older than `joy_stale_s`
  (0.15 s) is treated as a centred stick; the launch file runs `joy_node` with
  `autorepeat_rate` 20 so a held stick keeps arriving.
- **While in `estop`** only the ESTOP button acts. The D-pad does not act while
  the controller is `paused`, or while the stick is out of the dead zone.

To add a gamepad, add a `GamepadProfile` to `GAMEPAD_PROFILES`, with the indices
that `ros2 topic echo /joy` shows, and select it with the parameter.

### system_watchdog

File: `system_watchdog_node.py`. It holds no control state: it observes, warns
and recovers.

- **Parameters.** `transport` (string, default `usb`; `usb` or `wifi`, anything
  else logs a warning and uses `usb`) is the mode it hands to the reset script.
  `reset_script` (string, default empty) is the path of that script; empty
  disables the automatic reset, and a warning says so. The launch file sets both.
- **Link ping.** Every `LINK_PING_PERIOD_S` (1.0 s) it publishes a counter on
  `/esp32/link_ping_req`; the firmware echoes it on `/esp32/link_ping_resp`; the
  round trip, in milliseconds, goes to `/esp32/link_ping_ms`. A request without an
  answer after `LINK_PING_TIMEOUT_S` (2.0 s) is dropped and `-1.0` is published,
  once per tick while it lasts.
- **Automatic reset.** The first lost ping starts the clock and logs the
  "link lost" event. If the link stays down for more than
  `LINK_DOWN_THRESHOLD_S` (10.0 s), it runs `<reset_script> <transport>` without
  waiting for it, and ignores further losses until the link answers or
  `RESET_COOLDOWN_S` (20.0 s) has passed. The first answered ping afterwards
  logs the recovery. The ten seconds are the time the firmware has to rebuild its
  session on its own; the reset is the last resort.
- **First connection.** On the first `/controller_state` seen with
  `/esp32/refresh_status` ready, it asks for a status refresh and logs the time
  until `/control_status` first shows the encoder connected ("Connection
  successful", with the seconds). It does this again after an automatic reset.
- **STATUS line.** `/ui/intent/refresh_status` calls the firmware's
  `/esp32/refresh_status`, waits for the next `/control_status` and logs one
  line to `/ui/event_log`: the motor (OK, or resetting while a reset runs), the
  encoder (connected or not), the magnet (OK, too weak, too strong or not detected,
  from the AS5600 flags), and the AGC. After `STATUS_FRESH_TIMEOUT_S` (1.0 s) without
  a new `/control_status` it logs the cached values and adds
  `[cached, no refresh]`.

It does not stop the motor and does not engage the ESTOP when the link drops.

### nema_gui

Files: `nema_gui_node.py` (the window's wiring, the tick and `main`),
`gui_ros.py` (`NemaNode`, the node that holds every subscription and client and
the caches they fill), `gui_range.py` (`MAX_POS_RAD`, the angle at the end of
the slider and the position bar), and the window's three partial classes:
`gui_layout.py` (`LayoutMixin`, builds the widgets), `gui_render.py`
(`RenderMixin`, paints the state) and `gui_commands.py` (`CommandsMixin`, what
the controls send).

The panel makes no decision. It shows what it reads and sends the operator's
intents.

- **Reads.** `/joy` and `/ui/intent/velocity` (to display), `/joint_states`,
  `/control_status`, `/controller_state`, `/esp32/link_ping_ms`,
  `/ui/event_log` (written to the log widget) and `/input_router/active_profile`
  (the zones and dead zone it draws). It reads `ui.language` at start-up.
- **Sends.** ESTOP, PLAY and ZERO through `/ui/intent/safety`; STATUS through
  `/ui/intent/refresh_status`; HOME, the slider (on release) and the "Go" angle
  field through the `MoveToPosition` action; the CW and CCW buttons through
  `/ui/intent/pos_incr` (15 degrees, with the same hold and repeat times as the
  gamepad's D-pad, and not while `estop` or `paused`).
- **Range.** The slider and the position bar run to plus and minus pi
  (`MAX_POS_RAD`); the "Go" field clamps what you type to plus and minus 180
  degrees.
- **Timeouts.** It marks the motor as disconnected after 2.0 s without
  `/joint_states`, the gamepad after 1.0 s without `/joy`, and the controller
  after 1.0 s without `/controller_state`. These only change the display.
- **Environment.** `NEMA_GUI_X`, `NEMA_GUI_Y`, `NEMA_GUI_W` and `NEMA_GUI_H`
  (defaults 0, 0, 420, 1080) place the window; the launch file sets them.

### xephyr_resize

File: `xephyr_resize.py`. A small program, not a ROS node, that uses libX11
through `ctypes`. It finds the panel and the RViz2 windows in the Xephyr display
(`DISPLAY`, default `:10`), tiles them with the panel on the left at the ratio
`NEMA_GUI_RATIO` (default 0.2; the launch file passes 420 / 1920), re-tiles when
the Xephyr window is resized, and moves a window back when someone moves it. It
waits up to 30 s (60 tries every 0.5 s) for both windows to appear.

### i18n

File: `i18n.py`. The operator's texts in English and Spanish (`STRINGS`),
`tr(lang, key)` (falls back to English, then to the key) and
`read_language(node)`, which reads `ui.language` from `system_config` and
returns `en` if it cannot (it waits up to 2 s for the service and 2 s for the
reply). The panel and `system_watchdog` use it; `motion_controller` reads
`ui.language` with its own `_fetch_value`.

## The interfaces

Package `nema_bench_interfaces` (CMake, `rosidl_generate_interfaces`). The
firmware is built against the same definitions.

### Messages

**`ControllerState`**, published by `motion_controller` (20 Hz by default).

| Field | Meaning |
|---|---|
| `bool estop_active` | The ESTOP latch is engaged |
| `bool paused` | The controller is paused |
| `string mode` | `idle`, `velocity` or `position` |
| `float32 current_target_rad` | The target the firmware was last given |
| `float32 saved_target_rad` | The target saved when pausing or engaging the ESTOP |
| `builtin_interfaces/Time stamp` | When the message was built |

**`ControlStatus`**, published by the firmware when a value changes, or when a
refresh is asked for. Six slots per array (`NUM_JOINTS = 6`); the bench fills
index 0.

| Field | Meaning |
|---|---|
| `bool[6] encoder_connected` | The encoder node is sending frames on the CAN bus |
| `uint8[6] agc` | AS5600 automatic gain control |
| `uint16[6] mag` | AS5600 field magnitude |
| `uint8[6] mag_flags` | AS5600 status: bit 2 magnet detected, bit 1 too strong, bit 0 too weak |
| `int32[6] raw_zero` | The raw encoder angle that defines zero |
| `uint8[6] calib_source` | Where that zero came from: 0 button, 1 serial command, 0xFF none |
| `uint8[6] fault_flags` | Bit 0: the node is online but its reading is not usable |
| `bool alarm`, `uint8 alarm_source`, `bool estop_physical`, `float32 tilt_deg` | The firmware publishes false, 0, false and 0.0; nothing in the bench reads a tilt sensor or a hardware E-stop |
| `bool tool_present`, `uint8 tool_type` | Published as false and 0 |

**`RouterProfile`**, latched, published by `input_router`.

| Field | Meaning |
|---|---|
| `string name`, `string description` | The profile's name and description |
| `float32 deadzone` | Stick deflection below this is treated as centred |
| `float32[] zone_thresholds` | Upper limit of each speed zone, ascending |
| `float32[] zone_rpms` | The speed of each zone, parallel to the thresholds |

**`ConfigChange`**, latched, published by `system_config` on every set.
`category`, `key` and `value_json` (the new value as JSON).

### Services

| Service | Request | Response |
|---|---|---|
| `SafetyAction` | `uint8 action`: `ESTOP_ENGAGE` 1, `ESTOP_RELEASE` 2, `ESTOP_TOGGLE` 3, `PLAY_TOGGLE` 4, `ZERO` 6, `REQ_STATUS` 7 | `bool accepted`, `string reason` |
| `PositionIncrement` | `float32 delta_rad` | `bool accepted`, `string reason`, `float32 effective_target_rad` (the target after the sum and the clamp) |
| `Esp32SetPositionTarget` | `float32 target_rad`, `bool force` | `bool accepted`, `string reason` (`ok`, `ok_clamped`, `rejected_velocity_mode`), `float32 effective_target_rad` |
| `GetControllerState` | none | `ControllerState state` |
| `GetRouterProfile` | none | `RouterProfile profile` |
| `GetConfig` | `string category`, `string key` | `bool success`, `string value_json`, `string error` |
| `SetConfig` | `string category`, `string key`, `string value_json`, `bool persist` | `bool success`, `string error` |
| `ListConfigKeys` | `string category` | `bool success`, `string[] keys`, `string error` |

### Action

**`MoveToPosition`**

| Part | Fields |
|---|---|
| Goal | `float32 target_rad` |
| Result | `bool success`; `string reason` (`completed`, `canceled`, `estop`, `paused`, `preempted`, `timeout`); `float32 final_pos_rad`; `float32 elapsed_s` |
| Feedback | `float32 current_pos_rad`; `float32 distance_remaining_rad`; `float32 progress_pct` (0.0 at the start, 1.0 at the target) |

## The launch file

`launch/nema_twin.launch.py` starts the whole PC side. Arguments:

| Argument | Default | Meaning |
|---|---|---|
| `transport` | `usb` | `usb` or `wifi`; handed to `system_watchdog` |
| `reset_script` | empty | Path of `reset_p4.sh`; empty disables the automatic reset |
| `config_dir` | empty | Folder of `config.yaml`; empty uses `~/.nema_bench` |

What it starts, in order: Xephyr on display `:10` (1920 x 1080, resizable),
`joy_node` (`autorepeat_rate` 20), `robot_state_publisher` with `urdf/nema.urdf`,
`system_config`, `motion_controller`, `input_router`, `system_watchdog`; then
after 0.5 s `nema_gui` and `rviz2` (with `rviz/nema.rviz`), and after 1.5 s
`xephyr_resize`. The panel, RViz2 and the layout manager run with
`DISPLAY=:10` and `QT_QPA_PLATFORM=xcb`, which makes Qt use X11 even on a
Wayland desktop. Closing the panel shuts the whole launch down; `rviz2` is not
tied to it, so the panel stays usable if RViz2 fails to open.

The launch file does not start the micro-ROS agent. The launcher does.

## The model and the layout

`urdf/nema.urdf` is the twin: a `base_link` (the motor body) and a `shaft_link`,
joined by the continuous joint `nema_joint`, the name the firmware puts in
`/joint_states`. `rviz/nema.rviz` shows the robot model and a grid, with
`base_link` as the fixed frame.

## The tests

`nema_bench/test/` holds the three ament lint tests:

| Test | Runs | State |
|---|---|---|
| `test_flake8.py` | `ament_flake8` on the whole package | runs |
| `test_pep257.py` | `ament_pep257` on the package and `test` | runs |
| `test_copyright.py` | `ament_copyright` | skipped by its `@pytest.mark.skip` decorator |

The package has no tests of the nodes' behaviour, and `nema_bench_interfaces`
has none. Run them with `colcon test --packages-select nema_bench` and read them
with `colcon test-result --verbose`.

## Known limits

- `launch_nema_bench.sh` offers two serial agent options (1, `/dev/ttyUSB0`, and
  3, `/dev/ttyACM1`). The firmware has only a UDP transport (the UART transport
  is off in `sdkconfig.defaults`), so with those options the agent never meets a
  client. Option 2 (UDP) is the one that works.
- Before it starts its agent the launcher runs `pkill -f 'micro_ros_agent '`. That
  ends every process of the user whose command line contains the text, including
  agents started for other work, not only the agent of an earlier bench run.
- `xephyr_resize.py` finds the panel by the title text 'Control Panel'. The
  panel's title is the `win_title` of the language in `ui.language`: with `es` it
  is 'Panel de Control', which does not match. The program then waits the 30 s,
  prints that it found only RViz2 and leaves the panel at the size and position
  the panel gave itself. The title depends on `ui.language`, not on the language
  of the desktop.
