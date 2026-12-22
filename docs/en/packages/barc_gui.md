> Spanish version: [../../es/packages/barc_gui.md](../../es/packages/barc_gui.md)
> Both files have the same structure; change them together.

# barc_gui

**The operator's window: one more peripheral of the system.** It shows what the
other nodes publish and sends its orders through the same door as the pad and
the terminal (`input_router`). Nothing is painted for having pressed a button:
a control changes only when the topic that reports the change arrives.

It is a C++ and Qt5 program because the 3D view is RViz's own `RenderPanel`
embedded in the window, and RViz has no Python binding for it (`view.hpp`,
`package.xml`).

## Files of the package

The package folder is `projects/barc/ros2_ws/src/barc_gui/`. Sources are in
`src/`, headers in `include/barc_gui/`, tests in `test/`. Every `.cpp` has a
header of the same name unless it says otherwise.

| Path | Responsibility |
|---|---|
| `src/main.cpp` | Starts rclcpp and Qt, creates the `Bridge` and the `Window`, spins ROS in its own thread, and closes in order. Sends RViz's logging to rcutils under the logger `barc_gui.rviz`. |
| `src/bridge.cpp` | The `Bridge` constructor: declares the parameters, creates every subscription, client and timer. |
| `src/bridge_port.cpp` | The link: port names to and from the words of the router, clearing the readings on a new session, and the worlds folder. |
| `src/bridge_readings.cpp` | Digests messages into the structs of `readings.hpp`: joints, encoders, node heartbeats, the tip (`tcpReading`). |
| `src/bridge_requests.cpp` | The request queue and `ui_action` calls, the wrappers for `set_driver`, `zero_joint` and `control_mode`, and the routine loads. |
| `src/bridge_teach.cpp` | Forward kinematics of taught points (`/compute_fk`), for the millimetres of a join. |
| `src/bridge_translation.cpp` | The batches sent to the translator. |
| `src/window.cpp` | The `Window` constructor, the menus, `closeEvent`, `releaseResources`. |
| `src/window_commands.cpp` | The stop button's press, the local commands (`localCommand`, `/status`, `/help`), `sendCommand`, and `launchDetached`. |
| `src/window_language.cpp` | Language change, `retranslate`, `paintEstop`, the status bar. |
| `src/window_layout.cpp` | The column, the Status tab, the permanent block under the tabs, the confirmations. |
| `src/window_updates.cpp` | The slots of state, events, alarms, joints, tip, nodes and fps; the Gazebo and pad actions; translations. |
| `src/window_help.cpp` | About, Shortcuts, Pad map, opening folders and URLs. |
| `src/window_restart.cpp` | Restarting the layer and the dialog that follows it. |
| `src/window_teach.cpp` | The window's side of teaching: recording marks, the pending-draft question. |
| `src/view.cpp` | The 3D view: RViz displays, camera, fps, the "no model" label. |
| `src/spinner.cpp` | The wheel shown while the link is changing. |
| `src/status_logic.cpp` | The decisions behind the status controls, as plain functions with no widgets (`drivesLook`, `driversBlocked`, `zeroBlocked`, `controlModeBlocked`, `checkKey`...). |
| `src/status_look.cpp` | Colours, severity names and HTML escaping. |
| `src/mode_panel.cpp` | The mode banner, its colour table, the alarm-cause table, the recording mark. |
| `src/alarms_panel.cpp`, `src/alarm_dialog.cpp` | The alarm strip and the dialog it opens (`alarmKey` names the alarms). |
| `src/link_panel.cpp`, `src/link_panel_draw.cpp`, `src/link_port.cpp` | The link panel: construction, state and readiness; the drawing of the port, options, help and link; the port table `kPortSides`. |
| `src/position_panel.cpp`, `src/coordinates_panel.cpp`, `src/units.cpp`, `src/number_text.cpp` | The position lines, the coordinate fields, degrees and radians, number formatting. |
| `src/joints_panel.cpp`, `src/drivers_panel.cpp`, `src/control_mode_panel.cpp`, `src/nodes_panel.cpp` | The joints table with Set zero, the drivers boxes, the control-mode boxes, the nodes list. |
| `src/log_panel.cpp`, `src/command_line.cpp`, `src/commands.cpp` | The log, the command line, and the command catalogue read from `commands.yaml`. |
| `src/motion_tab.cpp`, `src/motion_tab_jog.cpp`, `src/motion_tab_goals.cpp` | The Motion tab: construction and refresh; the jog pad, joints and steps; the Goals box and its saved points. |
| `src/routines_tab.cpp`, `src/routines_tab_list.cpp`, `src/routines_tab_run.cpp`, `src/routine_table.cpp` | The Routines tab: construction; the library, catalogue and steps table; the run panel, playback and keys; the table helper. |
| `src/teach_tab.cpp`, `src/teach_tab_steps.cpp`, `src/teach_ask.cpp`, `src/teach_cells.cpp`, `src/teach_mini.cpp` | Teaching: the page; the step box and the join; the questions; cell helpers; the small floating panel. |
| `src/tool_tab.cpp`, `src/tool_tab_build.cpp`, `src/tool_tab_library.cpp`, `src/tool_tab_orders.cpp` | The Tool tab: the page; the menu built from the tool's sheet; the library row; the orders and their permissions. |
| `src/pad_map.cpp`, `src/pad_canvas.cpp` | The pad map window and its drawing (`kSpots`, `kRoutes`). |
| `src/texts.cpp`, `src/translator.cpp` | The table of the window's texts in both languages, and the language switch. |
| `src/clickable.cpp`, `src/fonts.cpp`, `src/no_wheel_combo.cpp`, `src/separators.cpp`, `src/wrapped_tip.cpp` | Small widgets and helpers. |
| `include/barc_gui/readings.hpp` | The digested readings the `Bridge` emits (`JointReading`, `TcpReading`, `PortState`, `PadState`...). |
| `include/barc_gui/colors.hpp`, `pad_drawing.hpp`, `clamped_label.hpp` | Axis colours as RViz draws them, `kBoxOpacity`, and a label clamped to some lines (header only). |
| `include/barc_gui/*.hpp` | One header per `.cpp` above. |
| `test/` | Five gtest executables (see Tests). |
| `icons/` | `arm6dof.ico`, `arm6dof_{16,32,48,64,128,256,512}.png` and `SOURCE.txt`. The only run-time asset; installed to the share folder. |
| `CMakeLists.txt`, `package.xml` | Builds the library `barc_gui_lib` (everything but `main.cpp`) and the executable `barc_gui` (`main.cpp`). |

## The rule: orders go out, state comes in

The window keeps no state of its own about the arm. A press sends an action word
to the `input_router` service `ui_action` (`barc_interfaces/srv/TriggerAction`:
`action`, `argument`); the router decides, and a refusal comes back as a log
line (`log_rejected`: the action and the reason, the reason translated). If the
router is not ready, or does not answer, the log says so (`log_no_router`,
`log_no_response`) and the request is dropped, not retried.

## Threads

| Thread | What runs | Rule |
|---|---|---|
| Main | Qt: every widget, every slot. | Never calls into rclcpp. |
| Spin | The rclcpp `SingleThreadedExecutor` (`main.cpp`). | Never touches a widget. |

- **ROS to Qt**: the callbacks emit Qt signals. The types they carry are
  registered with `qRegisterMetaType` in the `Bridge` constructor.
- **Qt to ROS**: `Bridge::request` pushes into a queue guarded by a mutex; a
  50 ms wall timer on the ROS side drains it (`drainQueue`, `drainLoads`).
- `QT_XCB_GL_INTEGRATION` is left untouched.
- **Closing**: `executor.cancel()`, join the thread, `delete bridge`, then
  `rclcpp::shutdown()`.

The `Bridge` timers: the queue 50 ms; the connection watch 500 ms; the readings
at `readout_rate`; the translations 200 ms; the node graph 1 s.

## The two languages

The window speaks `es` and `en` (menu names "Espanol" and "English").

- **The window's own texts** are the compiled table in `texts.cpp`: `T("key")`
  gives the text in the current language, with positional `%1`, `%2`. A key
  missing from the table paints `<key?>`. `check()` (`translator.cpp`) and the
  tests `test_texts` and `test_keys` keep the table complete.
- **Other nodes' texts** (an alarm detail, a status message, a routine
  problem) go through the service `barc_translator/translate`: batched every
  200 ms, cached by (text, language); the original is shown until the
  translation arrives. With no translator running the phrases are not
  translated.
- The log keeps each line's original (`text`, `key`, arguments) and repaints it
  when the language changes.
- The parameter `language` picks the language at start; an unknown value warns
  and uses `es`. File > Language switches it at run time.

## Interfaces

### Subscriptions

"Latched" is reliable with transient-local durability, depth 1.

| Topic | Type of use | QoS | What it feeds |
|---|---|---|---|
| `/system_state` | `SystemState` | latched | Mode, permissions, alarm, stop flags, drives. |
| `/arm_position` | `ArmPosition` | depth 10 | The tip: BPos, MPos, WPos0, WPos, active work space. |
| `/ui/event_log` | event log | depth 50 | The log. |
| `/active_alarms` | alarms | latched | The alarm strip and dialog. |
| `/arm_fault` | `ArmFault` | depth 10 | Firmware fault and drive bits. |
| `/arm_encoders` | `EncoderState` | reliable, depth 10 | The enc, mode and zero columns, control mode. |
| `/arm_readiness` | `ArmReadiness` | latched | Readiness line, drivers boxes, contract check. |
| `/node_heartbeat` | heartbeats | depth 20 | The nodes list and the pad's driver mark. |
| `/joint_states` | `JointState` | depth 10 | The joints table. |
| `/link_state` | `LinkState` | latched | Port, phase, session, signal. |
| `/routine_catalogue` | catalogue | latched | The library. |
| `/playback_state` | `Playback` | latched | The run panel. |
| `/routine_values` | values | latched | The routine-values table. |
| `/controller_bindings` | bindings | latched | The pad map. |
| `/tool_state`, `/tool_library` | tool | latched | The Tool tab. |
| `/teach_state` | teach | latched | The Teach page and `TeachMini`. |
| `/gamepad_driver/ui_request` | `std_msgs/String` | depth 10 | Pad presses on the Goals box and Motion tab. |
| the `joy_topic` parameter | `Joy` | sensor data (best effort) | The pad map; throttled to one in `pad_input_period`. |
| `/robot_description`, `/tool_description` | RViz displays | RViz's | The robot and tool models in the 3D view. |

A `tf2_ros` buffer and listener exist in the `Bridge`, and the buffer is cleared
on a new session, but nothing reads a transform from it: the tip comes from
`/arm_position`.

### Services called

| Service | Used for |
|---|---|
| `input_router/ui_action` (parameter `action_service`) | Every order of the window. |
| `barc_translator/translate` (`translate_service`) | The translation batches. |
| `routine_manager/load_routine` (`load_routine_service`) | Reading a routine's steps. One at a time, with `load_timeout`. |
| `/compute_fk` (`fk_service`, absolute) | The millimetres of taught points (`moveit_msgs/GetPositionFK`, with `base_frame` and `tcp_frame`). The answers are cached by joint values. |

The node graph is read once a second; a node in the graph with no heartbeat shows
as "starting".

### Action words sent to `ui_action`

| Word | From |
|---|---|
| `estop` | The stop button, and the drives strip's Release stop. |
| `enable`, `disable` | The drives strip. |
| `home`, `set_zero` (argument `x`, `y`, `z`, each optionally with `;rot`, or `rot`) | The permanent block. |
| `connect` (argument: the port word `sim`, `usb` or `wifi`, then an option), `disconnect`, `rescan` (a port word) | The link panel. |
| `reset_world` | Utilities. |
| `clear_alarm` | The alarm dialog. |
| `set_driver` (`jN:on`, `jN:off`, `all:on`, `all:off`) | The drivers boxes. |
| `zero_joint` (`jN`) | Set zero. |
| `control_mode` (`closed:none`, `closed:all` or `closed:j1,j2,...`) | The control-mode panel. |
| `set_work_space` (`abs` or `N`) | The work-space selector. |
| `move` (`cart:x,y,z`, optional `;rpy:r,p,y`, `;lin`) | The Goals box. |
| `jog` (such as `+x`, `-z`, `+x+y`, `+rx`), `joint` (`jN:deg`), `set_jog_step` (`<mm>`, `deg:<deg>`) | The Motion tab. |
| `run_routine` (`name:loop` or `once:from:speed:accel`), `play`, `pause`, `stop`, `goto` (`routine/point`) | The Routines tab and its keys. |
| `routine_edit` (`declare_tool:name:tool` or `none`) | The Declare-tool button. |
| `tool`, `tool_set` (`name=value`), `set_tool`, `tool_save_action` | The Tool tab. |
| `teach_start`, `teach_resume`, `teach_discard`, `teach_finish`, `teach_save`, `teach_goto`, `teach_tool`, `teach_reteach`, `teach_delete`, `teach_cursor`, `teach_cursor_prev`, `teach_cursor_next`, `teach_step_prev`, `teach_step_next`, `teach_move` (`up` or `down`), `teach_blend` (`a:b:pct`), `teach_update` | The Teach page and `TeachMini`. |
| Whatever is typed | The command line: the first word is the action, the rest its argument. |

### The command line

A line that starts with `/` is the window's own and never reaches the arm
(`Window::localCommand`). Any other line goes to the router.

| Command | What it does |
|---|---|
| `/clear` | Empties the log. |
| `/clear_point_<n>` or `/clear_point_all` | Deletes a saved point of the Goals box, or all. |
| `/status` | Prints mode, port, routine and pad. |
| `/help` | The help by topic; `/help <topic>`, `/help <command>`, `/help <words>` search; `/help console` for the console commands. Read from the `door`, `gui` and `terminal` sections of `commands.yaml` in the `barc_input_router` share folder (through `ament_index`), in the current language. |
| `/pad [on|off]` | Starts or stops the gamepad driver; says so if `gamepad_command` is empty. |
| `/gui_off` | Closes this window alone; the system stays up. |

An unknown `/` command logs `cmd_local_unknown`. The box keeps 100 lines of
history (Up and Down), Tab takes the highlighted row or the first, and the
drop-down shows at most 10 rows from `commands().completions`. `test_commands`
checks that the `gui` section of the catalogue and `localCommand` name the same
commands.

## Parameters

All are declared in `bridge.cpp`.

| Parameter | Default | Meaning |
|---|---|---|
| `action_service` | `input_router/ui_action` | The door. |
| `state_timeout` | 3.0 s | Without `/system_state` for this long the log says so (`log_no_state`). |
| `language` | `es` | Language at start (`es` or `en`). |
| `arm_network` | `ArmNet` | A network name handed to the link panel (`LinkPanel`). |
| `stop_command` | empty | Run by Close BARC to stop the system. Empty: closing closes the window only. |
| `restart_command` | empty | Run by the restart button. Empty: not offered. |
| `gazebo_gui_command` | empty | Run by Utilities > Gazebo window. Empty: disabled. |
| `gamepad_command` | empty | Run as `"<cmd>" start` or `stop`. Empty: the Pad entry is hidden. |
| `docs_url` | `https://github.com/ignacio-martinez-f/robotic_arm/blob/main` | Base of the Help entries. Empty: they are hidden. |
| `log_folder` | empty | Folder of File > Open logs folder. Empty: hidden. |
| `version` | empty | Shown by About; empty shows "unknown". |
| `repo_url` | `https://github.com/ignacio-martinez-f/robotic_arm` | The link in About. Empty falls back to the same address. |
| `jog_steps_mm` | 0.5, 1, 5, 10, 50, 100 | The linear steps offered. |
| `jog_steps_deg` | 0.25, 0.5, 1, 5, 10, 45, 90 | The angular steps offered. |
| `translate_service` | `barc_translator/translate` | The translator. |
| `base_frame` | `base_link` | Header frame of the FK requests. |
| `tcp_frame` | `tcp` | Link asked of FK, and the reference of the TCP axes in the 3D view. |
| `readout_rate` | 10.0 Hz | How often the readings are emitted (at least 1). |
| `heartbeat_timeout` | 5.0 s | A node is down after this without a heartbeat. |
| `known_nodes` | `mode_manager`, `system_watchdog`, `link_manager`, `input_router`, `motion_controller`, `routine_manager`, `tool_manager`, `gamepad_driver`, `barc_translator` | The nodes the nodes panel lists. |
| `core_nodes` | `mode_manager`, `link_manager`, `motion_controller`, `input_router` | Nodes that show as DOWN (red) rather than absent when missing. |
| `load_routine_service` | `routine_manager/load_routine` | |
| `load_timeout` | 3.0 s | Waiting for one routine load. |
| `joy_topic` | `/gamepad_driver/joy` | The pad's input. |
| `fk_service` | `/compute_fk` | Forward kinematics. |
| `joint_names` | `joint_1` to `joint_6` | Order of the joints table. |
| `pad_input_period` | 0.03 s | Minimum time between pad inputs handled. |
| `encoder_timeout` | 1.0 s | An encoder reading older than this is shown as dashes. |

The launcher (`projects/barc/scripts/nodes_common.sh`) sets `restart_command`,
`language`, `stop_command`, `gazebo_gui_command`, `gamepad_command`,
`log_folder`, `version` and `repo_url`. A hand launch is
`ros2 run barc_gui barc_gui --ros-args -p language:=en`; RViz's own log lines are
hidden unless asked for with `--log-level barc_gui.rviz:=debug`.

## The window

A splitter with a fixed-width column on the left and the 3D view on the right.
The column holds a tab widget with its own tab bar hidden, a rule, and the
permanent block. Four buttons in a toolbar choose the tab: Status, Motion,
Routines, Tool. The title is `BARC Sim` when the port of `/link_state` is the
simulator and `BARC` otherwise.

The permanent block, always visible under the rule:

- **HOME** sends `home`.
- **SET ZERO** sends `set_zero`; the box "surface normal" adds `rot`. X=0, Y=0
  and Z=0 send `set_zero x`, `y`, `z` (with `;rot` if ticked).
- **The stop button** (next section).
- The log (8 lines shown, 500 kept, no filter; levels info, warn, error, the
  mark shown only for warn and error) and the command line.

The status bar shows the work position and roll, pitch and yaw, and the view's
frames per second.

### Menus and keys

| Menu | Entries |
|---|---|
| File | Open routines folder; Open worlds folder; Open logs folder (only if `log_folder` is set); Language; Quit (Ctrl+Q). |
| Utilities | Gazebo window (enabled when the simulator is connected and `gazebo_gui_command` is set); Put the world back (sends `reset_world`; enabled when the simulator is connected); Pad (checkable; shown only if `gamepad_command` is set; runs `"<cmd>" start` or `stop`; the mark follows the `gamepad_driver` heartbeat). |
| Help | BARC guide: opens `<docs_url>/docs/<lang>/index.md`. Using it from a terminal: opens `<docs_url>/docs/<lang>/barc/terminal.md`. `<lang>` is the interface's language, `es` or `en`. Both are hidden if `docs_url` is empty. Pad map (checkable; opening it starts the pad if it is off and `gamepad_command` is set; closing it does not stop the pad). Shortcuts and commands. About: the `version` parameter, `ROS_DISTRO` and a link to `repo_url`. |

Keys, from any tab: **P** or **Space** pauses or resumes a routine, **M** stops
it. No key starts a routine. Ctrl+Q is File > Quit.

## The stop button and the rearm

Code: `Window::estopPressed` (`window_commands.cpp`), `Window::paintEstop`
(`window_language.cpp`), `drivesLook` and `stopReleasable` (`status_logic.cpp`).

- The stop button sends one word, `estop`. `input_router` decides whether that
  is a stop or the release of a latched stop. The window does not decide.
- It has no disabled state, a minimum height of 56 pixels, and is always
  visible.
- With no stop latched it reads EMERGENCY STOP (`estop_button`), red.
- With a stop latched it reads RELEASE STOP (`release_stop`): orange when
  `stopReleasable`, dark red when not.
- `stopReleasable` is: the stop is latched, the physical button is not held
  (`estop_hw` false), and the mode is not ALARM, unless the alarm cause is an
  encoder mismatch.
- A press on a dark red button still sends `estop`; the router's refusal reaches
  the log.
- Releasing a stop only releases it. Arming again is the drives strip's job.

### The drives strip

At the bottom of the link panel, one button whose look and action come from
`drivesLook`:

| State | Text | Colour | Action | Enabled when |
|---|---|---|---|---|
| No state, or mode NO_PORT or DISCONNECTED | Disarmed | grey | none | no |
| Stop latched and `stopReleasable` | Release stop | orange | `estop` | yes |
| Stop latched, not releasable | Stopped | dark red | `estop` | no |
| Drives not enabled, and a rearm is due or the drivers are on by hand | Rearm | orange | `enable` | mode DISABLED |
| Drives not enabled otherwise | Disarmed | red | `enable` | mode DISABLED |
| Drives enabled, not yet homed | Armed | amber | `disable` | mode IDLE |
| Drives enabled and homed | Armed | green | `disable` | mode IDLE |

Disabling asks first (yes or no). When the drivers are on by hand the button has a
tip saying so.

## Alarms

- The alarm strip is always in the same place and reads "no alarms" when empty.
  Its colour follows the worst severity: any `SEVERITY_DEENERGISE` dark red; all
  `SEVERITY_NOTICE` amber with black text; otherwise red.
- It lists the union of `/active_alarms` and the alarm raised in `/system_state`
  (added if its cause is not already listed).
- A click opens the alarm dialog (non-modal, 420 by 320): Clear alarm sends
  `clear_alarm`; Restart the layer is there only if `restart_command` is set;
  Close.
- A click on the mode banner shows only the alarms that are not notices.
- The names in the dialog are in `alarmKey` (`alarm_dialog.cpp`), default
  `al_other`.
- The banner's cause table (`mode_panel.cpp`) covers TILT, JOINT_LIMIT,
  ENCODER_MISMATCH, HOMING_FAILED, ROUTINE_INVALID, OTHER, ENCODER_LOST,
  ENCODER_BUS, DRIVER_FAULT and ROUTINE_FAILED (keys `cause_*`). An unknown cause
  falls back to `mode_alarm_code` with the number.

## The mode banner

The text is white on the colour of the mode (`mode_panel.cpp`):

| Mode | Colour |
|---|---|
| IDLE | #2d6a4f |
| JOG, ARRIVED, AUTO | #1d4e89 |
| MOVE | #a06000 |
| UNREACHABLE | #b02a37 |
| TEACH | #9c6f19 |
| ESTOP, ALARM | #a4161a |
| NO_PORT | #6c757d |
| DISCONNECTED | #5c4b8a |
| TOOL_CHANGE | #16697a |
| DISABLED | #495057 |

In TEACH mode the banner uses the IDLE colour with the suffix TEACHING; when the
base mode is TEACH and the mode is another, it reads "mode, teaching". The full
banner (Status tab) adds the detail (the status message, translated) and the
permissions jog, goals and routines; the compact one above the Motion, Routines
and Tool tabs shows only the band. A red dot (hollow if the base mode is not
TEACH) with "REC n" appears when a teaching session is active.

## The Status tab

![The Status tab with the simulator connected and the arm at HOME](../../media/barc_status_en.png)

In order: Mode, Alarms, Link, Position, Joints, and the Advanced checkbox,
which reveals Drivers, Control mode and Nodes.

### The link panel

- "Connect via": a combo (select, Simulator, USB, WiFi; table `kPortSides` in
  `link_port.cpp`), the Open or Close button (pending for 3000 ms after a
  press), a second row with the option combo, a rescan button and, for the
  simulator only, a Folder button for the worlds folder.
- The link label and detail, a busy bar, the physical-button label, the frame
  label, the age of the last frame (shown from 1.5 s), a how-to-connect box (only
  when help is needed), the firmware line, and the readiness line in red:
  "Cannot be armed. Failing: ..." with the names `check_can`, `check_node`,
  `check_encoders`, `check_drivers`, `check_tilt`, `check_config`, `check_stop`,
  followed by the drives strip.
- Signal bars: 4 from -55 dBm, 3 from -65, 2 from -75, else 1.
- Close is dimmed while the arm is moving in CONNECTED.
- Phases shown: no port, connecting, connected, link lost (with "attempt N of
  M"), closing, failed.
- If `/system_state` stops, the panel keeps the port.

### A connection is a session

When `/link_state.session` changes (any change, not only an increase), or the
phase leaves CONNECTED, the `Bridge` clears its readings (`clearReadings`): the
TF buffer, the joints, the arm fault and the encoders. On a new session it also
forgets the heartbeats of nodes not in `known_nodes`, emits `sessionStarted`
before `portChanged`, and the view resets RViz's time. `/arm_readiness` is not
cleared. Joints, encoders and the tip show dashes outside CONNECTED; a tip older
than 1 s or not valid shows dashes too.

### Position

Four lines: WPos (the active work space), TCP origin, MPos, BPos, and a note.
Only Cartesian coordinates are shown. The work-space combo lists Absolute,
Relative 1 to 3, machine and base, and sends `set_work_space abs` or `N`.

### Joints and Set zero

The table shows the angle of each joint; the columns enc, mode and zero appear
only on the real arm (USB or WiFi). The enc column is the encoder angle minus its
zero, in grey when the encoder is not valid. The mode label is one of open loop
(grey), closed loop (green), closed (running open) (amber).

**Set zero** (`zeroBlocked`, `joints_panel.cpp`) is refused in the window, with
the reason as a tip, when:

1. it is not the real arm, or not CONNECTED, or there is no state (`real_arm_only`);
2. a zero (of any joint) is still waiting for its answer (`zero_block_pending`);
3. the arm is moving (`drv_block_moving`);
4. the joint's encoder is not valid (`zero_block_invalid`).

It is not refused for being armed. When allowed it asks first (a warning, No by
default), then sends `zero_joint jN`; a pending mark clears after 6 s or on the
answer.

### Drivers (Advanced)

`driversBlocked`: refused unless it is the real arm, CONNECTED and with a state
(`real_arm_only`); refused with a stop latched (`drv_block_stop`) or while the
arm is moving (`drv_block_moving`). Armed or disarmed does not matter. The boxes
show the `ArmReadiness.drives` bits and return to them at once; a click asks
first (a warning, No by default) and then sends `set_driver jN:on` or `off`.
The all-six button toggles: with all on it offers to de-energise all, otherwise to
energise all, and sends `set_driver all:on` or `all:off`. An amber line says
"drivers on by hand" when `drivers_by_hand` is set on the real arm.

### Control mode (Advanced)

`controlModeBlocked` returns the first of: not the real arm, CONNECTED and with a
state (`real_arm_only`); the firmware is known and the contract does not match
(`ctl_block_contract`); no encoder data (`ctl_block_no_data`); a change pending
(`ctl_block_pending`); the drives enabled (`zero_block_armed`); the arm moving
(`drv_block_moving`). Boxes J1 to J6 show the board's mode until one is edited;
Apply is enabled only when the edit differs from the board; a toggle button sets
all to open or all to closed. A confirmation (a warning, No by default) precedes
`control_mode closed:none`, `closed:all` or `closed:j1,j2,...`. The pending mark
clears after 6 s; a refusal by the router clears it and keeps the choice. A line
lists joints "running open" (closed loop requested but not active) in amber.

### Nodes (Advanced)

Four groups: running; starting (a node in the graph with no heartbeat);
core and DOWN (red); absent (grey). The status of a running node is coloured
ok, degraded or busy.

## The Motion tab

![The Motion tab: position, jog pad, step and goals](../../media/barc_motion_en.png)

- **Jog pad**: a 3 by 3 grid, with the corners sending both axes in one request
  (`+x+y`) and HOME in the middle; RX, RY and RZ with plus and minus. Held
  buttons repeat after 400 ms every 250 ms.
- **Joints**: plus and minus per joint, and a field (Enter sends `joint jN:deg`).
- **Steps**: a linear and an angular step, from `jog_steps_mm` and
  `jog_steps_deg`, the first chosen being the entry closest to 1. A change sends
  `set_jog_step`; the initial step is not sent at start. x10 and /10 act on the
  linear step only.
- **Units**: one button toggles degrees and radians for the whole window
  (internally always degrees; 2 decimals for degrees, 3 for radians).
- **Goals**: PTP or LIN (CIRC and its fields are disabled); position and
  orientation fields (an empty field means not asked); Take current copies WPos;
  Clear; Go sends `move`. A session list of up to 10 saved points, not kept
  between sessions: Add stores the typed point with its work space, Delete removes
  the point whose figures match. Loading a point requests its work space and waits
  for the state to confirm it. The pad can press these buttons.

## The Routines tab

![The Routines tab with the example routine loaded](../../media/barc_routines_en.png)

Two sub-tabs, Library and Teach.

**Library**: a combo of routines (a warning sign in front of a broken one, the
reason on hover), a reload button and a Folder button, the description, the steps
table (red rows for steps that cannot run), a problems label, and Declare tool
(`routine_edit declare_tool`). The run panel shows a band, the action "N of M", a
progress bar and the routine-values table (hidden when empty), which sits above
the transport controls. The controls: play, pause and stop, From step, Loop,
Go to point, and the speed and acceleration sliders (5 to 100 percent, defaults 50
and 20). Play resumes a paused routine, otherwise sends
`run_routine routine:loop:from:speed:accel`. The Run button gives its reason as a
tip when blocked: no routine, unread, tool problem, invalid steps, empty, already
running, no permission (`allow_routine`) or TEACH mode. Go to point is for taught
points only. A Show button appears when the running routine is not the selected one.

**Teach** (`TeachTab`): new and open; the status line; resume, finish and discard;
the draft table, where the picked row is the cursor; the step box (name, PTP or LIN,
speed 5 to 100 percent with a "routine's" tick, dwell 0 to 600 s in steps of 0.5,
description, Apply); the join box (a percentage 1 to 100, default 25, clamped to
`BLEND_MAX_PERCENT` of `RoutineStep.msg`, with the millimetres of each corner from
the FK); rehearse previous, go to and next; save point, tool, re-teach, delete,
up and down. Re-teach, delete and discard ask first. `TeachMini` is a frameless
panel at the top left of the 3D view with the cursor and the same actions, shown
while a session is open and the Teach page is not. A pending draft makes the
window ask once whether to resume or discard it.

## The Tool tab

![The Tool tab with the AR4 gripper fitted](../../media/barc_tool_en.png)

Built from the fitted tool's sheet (`/tool_state`, `/tool_library`). The tool's
buttons are allowed unless there is no tool, it is busy, or the mode is AUTO.
Changing the tool (Mount, Remove, both asking first) needs it not busy and either
no state or mode IDLE or DISABLED with no stop latched. A row of the library has a
Folder button. Forcing an input is offered when the tool driver is simulated
(`tool_->simulated`). Save as action stores the current value as an action. The
buttons send `tool [action[:value]]`, `tool_set name=value` and `set_tool`.

## The 3D view

`view.cpp`: an `rviz_common::RenderPanel` in the window, with its own node
`barc_gui_view`. Displays: Grid; Robot (`/robot_description`); Tool
(`/tool_description`); TF (off by default); Axes "TCP" (off by default, reference
frame `tcp_frame`, length 0.12, radius 0.006). Only the MoveCamera tool is
mounted. The orbit camera starts at yaw 0.785, pitch 0.615, distance 2.2, focal
point z 0.4. The robot and tool displays are enabled only in CONNECTED. A label
over the view says why there is no model: connecting, no link, closing, no answer,
or no model (the wheel spins while connecting, closing or link lost). `View::start()`
runs after the window is shown (`win->startView()`). `View::release()` is
idempotent; it is called from `~View`, from `Window::releaseResources` on
`aboutToQuit`, and from `closeEvent`.

## The pad map

Help > Pad map: a frameless tool window over the top right of the view, its width
six tenths of the view's, clamped to 560 to 860, at the opacity `kBoxOpacity`
(0.6). It shows "no pad" when no `/joy` arrives for 1500 ms, and the driver mark
from the heartbeat. Leaders from labels to controls follow lanes (`kRoutes` in
`pad_canvas.cpp`); `test_pad_map` checks them.

## Closing and restarting

**Close** (`Window::closeEvent`): if `/gui_off` was used, or `stop_command` is
empty, the window closes alone (`releaseResources`). Otherwise a dialog asks with
Close BARC (accept) and Cancel (default). It adds a warning if the mode is JOG,
MOVE or AUTO, and, if a teaching session is active or has a pending draft, a
note and a "discard the draft" checkbox. On accept with the box ticked it sends
`teach_discard` and waits 600 ms, then releases the view, runs `bash -lc
"<stop_command>"` detached, and closes. Cancel ignores the event.

**Restart the layer** (`window_restart.cpp`): present only if `restart_command` is
set. After a yes-or-no question it runs the command detached and shows a
non-modal list of the nodes that were alive at that moment, each ok or waiting.
It closes when someone was seen going down and every node on the list is back;
after 90 s with some missing it adds the `restart_slow` line to the dialog's header.

## Tests

Five gtest executables (`colcon test --packages-select barc_gui`); none needs a
display.

| Executable | What it checks |
|---|---|
| `test_texts` | The table is complete in both languages with the same placeholders; the number of keys is pinned; the language change; `<key?>` for a missing key; positional placeholders. |
| `test_keys` | Reads the sources: every `T("key")` exists in the table; no key is unused unless listed in `kept()`; the kept keys exist. |
| `test_pad_map` | Every labelled control has a leader; leaders run straight or at 45 degrees, do not touch each other and keep clear of other controls. |
| `test_status_logic` | `drivesLook`, `driversBlocked`, `zeroBlocked`, `controlModeBlocked`, `controlModeToggle`, `controlModeArgument`, `controlModeKey`, `allDriversToggle`, `checkKey`, and that every key they return is in the table. |
| `test_commands` | The catalogue loads with usage, group and summary in both languages; the `gui` section equals what `localCommand` answers; lookups with and without the slash; search without accents; topics; completions; an unreadable file says so. |
