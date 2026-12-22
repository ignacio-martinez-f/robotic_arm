# Changelog

BARC's versions, newest first.

## How versions are numbered

`vX.Y.Z`, read against the interface:

- **X** — the complete program. `0` while it is being built; `1.0` is the
  first version with every menu finished, which is when tool management is
  done.
- **Y** — a feature: one menu of the interface (a tab of the ribbon) finished,
  or something of that size.
- **Z** — a sub-menu completed, an internal feature added, or a fix.

The version is the git tag (`git tag v0.3.2`); the interface shows it in
Help → About, read from the tree it runs from. The packages' `package.xml`
and `setup.py` carry the same number.

## [1.0.0] — 2026-12-21 — the code laid out to be read, the manual in two languages

### Added

- **Base correction**: each installation says where its own `joint_1` is
  against the CAD, in `base_correction.yaml` of the data folder (`x_mm`,
  `y_mm`, `z_mm`; nothing in the repository, so a new installation runs on
  the CAD). Every model built at a stack start carries it: the planner's, the
  simulator's and the real arm's. A file that cannot be used is ignored whole
  and the event log says why (`docs/en/barc/base_correction.md`).
- **The manual**, in English (`docs/en`) and in Spanish (`docs/es`), page for
  page: BARC's guides, one page per package, the firmware, the test bench, the
  probe tower, the MATLAB study, the conventions and the repository itself.
  The Help menu opens it in the interface's language.
- The new-pad guide in both languages (`NEW_PAD.md`, `NEW_PAD.es.md`); the
  gamepad driver copies both next to the profiles.
- Screenshots and a GIF of the program as it is, per interface language
  (`docs/media`).

### Changed

- **The code is laid out to be read.** Each large node is split into files
  with one responsibility; the node's main file opens with what the node is
  for, what it reads and publishes, and where each of its parts is. No
  function, topic, service, message or CAN identifier changed name or
  behaviour in the split. Comments say what the code does; the rules are in
  `docs/en/conventions.md`.
- The MATLAB sizing study is a project of its own, `projects/matlab_sizing`,
  with one set of numbers for its English and Spanish versions.
- The plans of finished work moved to `docs/archive`; the documents next to
  the code are short and point at the manual.
- The example tool sheets and routines describe themselves, and label their
  states, in English.
- `barc_cmd.sh help` takes one word; the usage texts name the Utilities menu
  and the world `cube_stacking.sdf`.

### Fixed

- A world file with an unnamed model and a bad pose is reported as a problem
  (it raised `KeyError`).
- The Python gripper adapter answers 0.0 mm when no opening is known, as the
  C++ one does.
- A teaching session does not finish over a routine file that is broken,
  whatever `overwrite` says.
- A pad signal is refused on every topic the routine logic refuses.
- Two tool checks run at once no longer share a ROS domain.
- The translator keeps the language codes and the texts it has reported apart.
- The probe node falls back to `active_level` low, as its configuration does.
- The interface's turn labels and its help on unknown values go through the
  text table.
- The lines the central firmware sends to the operator are translated from a
  table of their own, tried before any other, and a test reads the firmware
  sources so that a line with no entry fails. The tool-refused lines, which
  never matched, are translated now.
- **A lost link no longer drops the arm** (the owner, 2026-12-15): losing the
  link to the real arm, or a new session, disarmed it with a "drives off"
  that the firmware, its silent stop already over, obeyed: J2, J3 and J5 let
  go and the arm fell (J2 to -53, J5 to +103 degrees) for a link back within
  a second. Now the arm is DISABLED as before (the next HOME is the first),
  but J2, J3 and J5 stay on if they were (mode_manager `_drives_off_holding`),
  as after a stop. The simulator is unchanged.

### Changed

- DISABLE always takes the arm to the rest posture before the drives go off,
  homed or not (the owner, 2026-12-15): before the first HOME the way there
  goes unplanned, in joints, as the first HOME does; after it, planned with
  the soft limits as before. It used to turn the drives off where an unhomed
  arm stood (input_router `_act_disable`, `test_disable.py`).

### Licenses
- **Noncommercial from now on**, by agreement of both authors: the software
  under the PolyForm Noncommercial License 1.0.0 (`LICENSE`), documentation
  and 3D models under CC BY-NC-SA 4.0. Versions up to 980c5e0 stay under
  Apache-2.0 and CC BY 4.0 for whoever obtained them.
- Every source file of the authors carries an SPDX notice with both names;
  every package lists both as authors; `NOTICE` credits Sebastián Weith for
  the arm's mechanical design and 3D models.
- The third-party parts keep their licenses: the MCP2515 driver (MIT), the
  AR4 gripper (CC BY 4.0) and the ament test templates (Apache-2.0).

## [0.6.3] — 2026-12-14 — arm_control no longer hangs on a zero

### Fixed

- **arm_control hung for good on "Set zero"** (and on a control-mode change):
  `~/zero_joint` and `~/set_control_mode` await the firmware's answer, and
  rclpy holds a coroutine's callback group while it waits. In the node's
  default, mutually exclusive group neither the answer (`_on_encoders`) nor
  the timeout could run, nor anything else: trajectories, the emergency
  stop, arming and the `/arm_*` relays stopped reaching the arm, while BARC
  kept going as if they did (a J6 move that never started; "STOP not sent to
  the arm over USB: arm_control did not answer"). The two services now have
  their own reentrant callback group. New `test_service_waits.py` calls them
  through a real executor; on the old code its three tests hang.

### Changed

- Firmware (central): the tilt's default limits raised to **10° warn /
  25° critical** (were 5° / 15°, never measured): the table shaking and the
  arm's own swings tripped them. A board with a saved configuration keeps
  its own values until `set tilt_warn 10`, `set tilt_critical 25`, `save`.

## [0.6.2] — 2026-12-09 — the real arm calibrated

### Changed

- **Joint limits for the real arm** (URDF, MoveIt, system_watchdog,
  routine_manager): J1 ±175° (±180 trips the encoder's seam), J2 −95..22°,
  J3 ±45°, J5 ±100°. MoveIt accelerations 0.5, 0.35, 1, 2, 2, 2 rad/s²
  (J2 0.35: no rebound, ~1 % overshoot).
- **The emergency stop keeps J2, J3 and J5 powered** (firmware
  `DRIVES_HOLD_MASK`): the wrist no longer swings down. BARC's texts and the
  translator say so.
- The example routines follow the cartesian rules: `ejemplo_rutinas` is a
  new equivalent demo (PTP up, LIN down, gripper close, CIRC, open, back);
  `stack_cubes`/`unstack_cubes` at their original places with J2's sign
  fixed; `deadman_example` J2 flipped.
- The terminal banner credits Ignacio Martínez & Sebastián Weith.
- Firmware: J5 and J6 at 6400 microsteps (no more trembling at rest), J6's
  driver documented as a DM556; the node's LED is off while all is well and
  blinks only for its buttons or a fault; `node/flash.sh` puts a running
  node in BOOTSEL by itself. Detail in `projects/barc/firmware/CHANGELOG.md`
  and `firmware/calibration/2026-12-08.md`.
- The zeros are set at rest, armed or not (the owner, 2026-12-08): the arm is
  jogged to the URDF's zero posture and holds it while each "Fijar cero" goes.
  Refused only while the arm moves (`arm_control`, the GUI's Status tab). The
  node's buttons do the same (refused only while the arm moves).

## [0.6.1] — 2026-12-07 — the stop released after a joint that did not follow

### Fixed
- **A stop caused by a joint that did not follow its order could not be
  released** (found calibrating the real arm, 2026-12-07). The firmware's
  silent stop raises "encoder mismatch", mode_manager refused the release
  while that alarm stood, and the firmware raised it again every few seconds
  while the stop stayed latched: a loop that only arming broke, and arming
  sends the first HOME. Now the release (`rearm`) clears that alarm with it;
  any other blocking alarm still has to be cleared first.
- **The big stop button said "REARMAR" while latched, and only released the
  stop.** It now says **LIBERAR PARO** (RELEASE STOP), and it asks the same
  question as the drives strip (`stopReleasable`): with the "encoder
  mismatch" alarm it can be pressed. Arming again stays on the drives strip
  (Rearmar, which goes HOME first).
- The translator knows the two new log lines.
- **3 s after the stop's release, the arm stopped again ("host silent").**
  After a stop the host's drives order is NONE, but the arm keeps J2 and J3
  on; arm_control repeated its last order only while it had ordered a
  driver on, so the firmware heard nothing and found the host silent.
  arm_control now repeats its last order (the same seq: the firmware only
  confirms it) also while the arm reports a driver on.

## [0.6.0] — 2026-12-07 — routines with logic, and the real arm's firmware

### Added
- **The probe tower** (`projects/probe_tower`, 2026-12-04): a project of
  its own beside BARC, which does not build, start or know it; it meets
  BARC through its topics and the data folder (`install_into_barc.sh`
  copies its world, model and routine there; its own CI). Three
  limit switches for the arm's physical calibration, read by an Arduino Uno
  or an ESP32-S3 (one sketch for both, compiled for both) and published as
  `std_msgs/Bool` (`/probe/x|y|z`, `/probe/contact`, `/probe/ok`), or
  simulated from the tip's TF against the tower's discs at the template's
  positions C, I, D. Its own line protocol with checksums and sequence
  numbers, leading-edge debounce, port only by `/dev/serial/by-id`, a
  stand-in board on a pty (`fake_probe`). A signal producer: BARC does not
  start it. Tests against the stand-in and a TF; no test opens a real port.
  In Gazebo: the model `probe_tower` and the world `probe_calibration.sdf`
  (the tower at C); `make_tip_tool` makes the tool `ar4_gripper_tip`, the
  gripper with the tip in its jaws and its TCP at the tip's end.
  `REAL_MEASUREMENTS.md`: flashing the board and measuring the real tower.
  **Touches**: the node writes each routine capture (`/routine_capture`)
  against the trip plane of the disc pressed (the error along its press
  direction, the TCP and the joints) to a CSV file per run, says the result
  on `/probe/touch` and `/probe/touch_error`, and reads a label from
  `/probe/label`; `probe_touch_report` sums them up. The routine
  `probe_tower_z.yaml` (Z's disc at C, five places, a double touch, three
  passes) ran in Gazebo: 30 captures, the slow touch +0.09 to +0.16 mm
  (the simulated pipeline's latency). `routine-logic` and
  `fix-cartesian-reach` merged into `probe`, then `main`; the package
  first lived in BARC's workspace as `barc_probe` and was moved out.
- **Routines with logic** (branch `routine-logic`, `ROUTINE_LOGIC_PLAN.md`;
  the format is `barc_routine_manager/README.md`, "Signals and logic").
  A routine file may declare `signals:` (topics it reads or writes, any
  message type and field, with `stale`), `variables:` and `subroutines:`,
  and hold logic steps: `wait`, `wait_until` (timeout), `set`, `publish`,
  `if`/`else`, `while` (`max_passes` ends it like a `break`), `break`,
  `continue`, `call`/`return`, `home`, `read_pose`, `pause`, `end`,
  `fail`; expressions with math, text and poses; computed points (`at:`,
  any number an expression) and `move_by`; `watch:` (pause until, stop,
  or run steps, `then: resume`) and guarded moves (`stop_when`, `capture`).
  New package `barc_routine_logic` (the language, and the compiler that
  flattens blocks into jumps); `routine_manager` loads and checks,
  `motion_controller` runs it. A logic failure is `ALARM_ROUTINE_FAILED`,
  a halt with the reason. It runs inside AUTO under the stop, and is not a
  safety function: no signal arms, releases a stop or bypasses a mode.
  The Routines tab shows the blocks indented, what the routine waits for
  and its signals and variables live (`/routine_values`, latched);
  `barc_cmd.sh status` prints them too. A routine with logic is edited in
  its file (the screen does not edit it).
- **`barc_signal_examples`**: producers of signals, not BARC. A generic
  serial bridge (a pin file per board, Arduino Uno or ESP32-S3; inputs,
  outputs, PWM, analog; checksummed lines; opened only by
  `/dev/serial/by-id`; a simulated board), its sketch (untried on
  hardware), and two example routines: a dead-man and a double-touch
  probe. `gamepad_driver` gains `signal_buttons`: chosen pad buttons as
  `std_msgs/Bool` topics.
- **Actions in two steps, and a squeeze.** A tool sheet's action may say
  `then:` -- a second `set` once the first has arrived -- and `squeeze_us:`
  -- each servo named pushed on, last, by so many µs of pulse, never past its
  `pulse_us`. For a gear train with backlash (come to a place always from the
  same side) and for gripping (sent to the part's width, then past it). The
  toggle goes by where an action ends. External tools' sheets refuse both.
- **The arm's firmware, both boards** (`projects/barc/firmware/`, branch
  `firmware`, stages 1–7 of its `PLAN.md`): PCB-Central (ESP32-P4, `hw`
  and `mock` variants, USB and WiFi in one build) and PCB-Nodo (RP2040),
  each with its own version (`central-v0.1.0`, `node-v0.1.0`, in
  `firmware/CHANGELOG.md`), the CAN protocol 1, the configuration in flash
  with its console, closed loop and calibration tests, and
  `firmware/FIRST_FLASH.md`. Built by the CI (`firmware.yml`). Flashed on
  both boards by the owner on 2026-12-07; calibration comes next.

### Changed
- **The Tool tab's action buttons, the sheet's own first.** Two blocks of
  three equal columns: on top the sheet's own actions (taller, bold), the
  `toggle` pair first; below, under *Saved*, the ones added later with Save
  as action, plain. An action with a value takes a row of its own, button
  across two columns and the box in the third. Before, the value box widened
  the first column and `open`/`close` came out smaller than saved actions.
  Save as action now writes `saved: true` (new optional action key);
  `ToolState` carries `toggle_pair` and `action_saved`. The example
  `ar4_gripper` marks `open_9`…`open_22` as saved.
- **`ar4_gripper` calibrated on the built gripper** (2026-11-27, caliper):
  `pulse_us` 500–1166 µs (60°: past it the jaws hit the stop), seven measured
  points, opening 2–27.7 mm. Made for pick and place: `open_9`, `open_13`,
  `open_18`, `open_22` and `open` (the only openings, at measured points),
  `close` (down to 500 µs and back to 2 mm) and `grip` (the part's width, then
  166 µs, ~15°, on). `close_to` and `close_pct` are gone; the example cube
  routines use `grip 20`.
- **The firmware contract, version 2** (`arm_interfaces`, 2026-11-29, the
  firmware's Stage 3; `arm_interfaces/README.md` has every change and why).
  Thirteen messages where there were five. `Drives` is a mask, one bit per
  driver (`DRIVES_ALL` 63, `DRIVES_NONE` 0), with the firmware's rules in
  `Drives.msg`: a stop cuts all but J2 and J3; while it holds no order cuts
  those two nor turns anything on; the same `seq` only confirms; released,
  J2 and J3 keep holding until a new order. `ExecStatus.energised` became
  `ExecStatus.drives` (a mask), and `ExecStatus` gained `checks_failed` (the
  arming checklist, `CHECK_*` bits) and the stop sources `STOP_HOST_SILENT`
  and `STOP_CAN_SILENT` (3 s of silence). `ArmFault` moved in from
  `barc_interfaces`, with fixed sizes: the joint a number, no header, no
  text. New: `FirmwareInfo` (with `CONTRACT_VERSION`, 2), `EncoderState`,
  `ZeroJoint`, `ToolConfig`, `ToolOutputs`, `ToolStatus`, `ConsoleLine`.
  A firmware built with contract 1 is not armed.
  - `barc_interfaces`: `ArmReadiness`; `SetDrives` (a mask, replacing
    `std_srvs/SetBool`), `SetDriver`, `ZeroJoint`; `SystemState.drives`,
    `drivers_by_hand` and `rearm_due`; `SimulateFault.joint` a number.
  - `arm_control` publishes `/arm_readiness` (latched: who the firmware is,
    its contract version, the failing checks), serves `~/set_drives` with a
    mask and `~/zero_joint`, and relays the encoders, the tool's ports and
    the console on `/arm_encoders`, `/arm_tool_config` (sent again to every
    new session), `/arm_tool_outputs`, `/arm_tool_status`, `/arm_console_in`
    and `/arm_console_out`. Its heartbeat names the drivers that are off.
  - `system_watchdog` reads `arm_interfaces/ArmFault` and writes each
    fault's words itself, and forwards `SystemState.drives` (the mask) to
    `arm_control/set_drives`.
  - `mode_manager` refuses arming on USB and WiFi until `/arm_readiness` is
    ready ("the arm cannot be armed: <reason>"), and has `~/set_driver`:
    one driver by hand, on the real arm, armed or disarmed, with no stop and
    the arm still; then the arm is DISABLED with that mask and every motion
    is refused until the next enable, which turns every driver on again and
    wants HOME first.
  - The GUI's Status tab: the firmware and why it cannot be armed (the
    failing checks named in Spanish), each encoder's angle with a "Fijar
    cero" button behind an explicit confirmation, and, behind "Avanzado",
    one toggle per driver with a warning; the power strip invites the
    rearm after a driver changed by hand. `barc_translator` translates the
    new messages.
  - Releasing a stop leaves the arm disarmed; the rearm is the arming
    (`enable`), one protocol: on the real arm it waits for `/arm_readiness`.
  - The stop's sequence (the owner, 2026-11-30): button and `Estop` do the
    same (brake, all but J2 and J3 cut, latched, the tool per `on_estop`: the
    gripper holds); released ("Liberar paro"), the arm stays DISABLED
    (`rearm_due`) and "Rearmar" is the first arming; a driver by hand, armed
    or disarmed, leaves it DISABLED; zeros whenever disarmed, from BARC or
    one node button held 2 s; E1+E6 (the safe mode) works with the bus down.
    Each stop is released by its own means: the button by releasing it
    (the virtual stop follows the button: pressed during a virtual stop it
    takes command, and a virtual stop while it is down is ignored), the
    virtual one by "Liberar paro".
  - The silent stop (the owner, 2026-11-30): the host or the CAN bus silent
    for 3 s, or a joint that does not follow its order (`STOP_FOLLOWING`,
    `FAULT_FOLLOWING` naming the joint), brake and cut no driver; BARC
    latches it like any stop (`ArmReadiness.stop`), and the rearm's check
    makes sure the CAN bus is back. While any stop holds the firmware
    takes no `Drives` order; arming only energises, the disarm at rest is
    the one order that cuts them all.
  - The door's `set_driver jN:on|off` and `zero_joint jN`: the GUI (and any
    other interface) asks input_router, which calls the services.
  - `ar4_gripper`'s sheet: `safe_mode` open (27.7 mm) and `on_can_loss:
    hold`; `config/tools/README.md` documents both keys.
  - `input_router`: ENABLE with a driver changed by hand is the rearm, and
    its HOME waits until the state is no longer by hand.
  - `tool_manager`'s firmware driver on USB and WiFi: the fitted tool's
    `ToolConfig` (latched, on fitting, on arming, on a new port) and one
    `ToolOutputs` per `set`, the inputs from `ToolStatus`; the sheets gain
    the optional `on_can_loss` per output and a `safe_mode` block (the
    node's E1+E6), both `hold` by default.
  - The firmware builds `arm_interfaces` into its micro-ROS library on
    every build (`firmware/tools`), no longer by hand; the central's `mock`
    variant speaks version 2, in one build for USB and WiFi, and replaces
    `~/pruebas/barc_link_mock` as the test firmware (dependencies.md,
    section 7). The measurements in `arm_control`'s README are still
    version 1's.

### To come, for 1.0
- A full audit of the program, in several aspects, before 1.0 is declared.

## [0.5.1] — 2026-11-27 — the gripper in the simulator, /help, and arming the arm

### Added
- **Enabling the arm: the power-on protocol.** Every connection starts
  DISARMED (`MODE_DISABLED`, `SystemState.drives_enabled` false): nothing
  moves until the operator arms the arm, from a strip at the bottom of the
  link panel in the Status tab -- *Desarmado*, *Armado*, *En paro*, *Rearmar*,
  grey and dead with no port -- or the door's `enable`. A stop is in between:
  rearming arms the arm again if it was armed and sends it to the first HOME
  without the soft limits (a stop does not de-energise everything, and the
  arm may be anywhere). The big stop button follows the strip's colours: red
  to stop, orange to rearm (an action), dark red latched with the button down
  (it was green to rearm). Enabling turns the drives on and sends the arm HOME at once -- the
  first HOME in joint angles, **unplanned and without the soft limits**
  (`MoveToPosition.unplanned`: one point to the controller, at half the jog's
  pace; MoveIt refuses a start outside the limits, and the real arm with its
  drives off rests where it fell, past them), with the joint-limit alarm held
  until it ends (`SystemState.homed`) -- and then the tool's `initial`
  action. Disabling (from IDLE, confirmed) takes the arm to `rest_position`
  -- J1 0, J2 -34.9, J3 -28.9, J5 -95 degrees: leaning on its shoulder, the
  tool looking down -- and turns the drives off. A stop, a power-cut alarm, a
  new session and a lost port turn them off too. `mode_manager` keeps the
  state (`~/enable`, `~/disable`, `~/homed`), `input_router` the sequence,
  `system_watchdog` forwards it to the arm as it does the stop, and
  `arm_control/set_drives` sends `arm_interfaces/Drives`, **defined for the
  firmware, not in it yet**. A tool may be changed with the arm DISABLED.
  ARCHITECTURE.md, "Enabling the arm".
- **A tool's `initial` action: BARC and the tool start in the same state.**
  A sheet may name, beside its `toggle`, the action that puts the tool in a
  known state (`initial: open` for the grippers). BARC cannot read where a
  servo is, so tool_manager does it whenever the two could have parted: the
  arm enabled (the last step of the power-on protocol), the tool fitted (the
  one remembered from last time too), and the simulator giving the arm back
  after a tool change. It waits for the port up and not reloading, the stop
  released and the tool free (an external one, ready), and is logged; a part
  in the tool is let go (the user's choice). Checked in both sheet checkers
  (an action of the tool's, with a default if it takes a value); saving an
  action from the Tool tab keeps `toggle` and `initial` last; `new_tool`
  skips it. `ar4_gripper` and `example_gripper` have `initial: open`.
- **`/help` in both consoles, from one command catalogue.**
  `barc_input_router/config/commands.yaml` holds every command's name, how it
  is written, its topic, a one-line summary and keywords in English and
  Spanish, and an example, in three sections: `door` (input_router's
  actions), `gui` (the interface's `/` commands) and `terminal` (barc_cmd.sh's
  own). Each console shows the door and its own section, nothing of
  another's.
  - The interface, by topic and as lists read downwards, one item per line, so
    the eight-line log is never flooded: `/help` (the topics), `/help <topic>`
    (its commands), `/help <command>` (usage, summary, example), `/help
    <word>` (a search by name, keyword and summary, either language, accents
    ignored) and `/help console` (how the box works). In the interface's
    language, repainted on a switch; works with the system down.
  - The command box drops down, as one types, the commands the text finds
    (`zero`, `pinza`); arrows, Enter or click, Tab (the highlighted or the
    first, with a space for an argument), Esc.
  - `barc_cmd.sh help [topic|command|word] [--es|--en]`: the whole list, one
    topic, one command or a search, in English (default) or Spanish, with
    BARC down and nothing sourced. `commands.py` loads, checks, searches and
    formats the catalogue.
  - Topics: `safety`, `spaces`, `motion`, `routines`, `teaching`, `editing`,
    `cursor`, `tools`, `port`, `window`, `terminal` (teaching split in three).
  - Tests: every `_act_*` method has an entry and every door entry a method;
    TERMINAL.md has a row for each; the `gui` section equals the commands
    `Window::localCommand` answers; summaries in both languages; no topic
    named like a command; search, topics and the drop-down rows.

### Changed
- **The Tool tab in the order of daily use**: how the fitted tool is now (a
  frame on top: name, last action, simulated, an external tool's node and
  progress), then its actions, outputs and inputs, what it is (its sheet's
  description, TCP, mass), and the library -- where a tool is changed, which
  is rare in manual work -- last. Was: library first, actions last.
- **The simulated servo of a tool's joints is tuned to what the joint moves.**
  `ToolModel.sim_gains` works the PID out from the `<inertial>` of the joint's
  child and what hangs from it, for a loop at 100 rad/s (a quarter of what the
  5 ms control period allows), critically damped, with an integral five times
  slower that is the squeeze: a jaw held back by a part pushes harder and
  harder, up to 2 N (0.1 N m revolute) or the joint's effort limit
  (`i_clamp_max`/`i_clamp_min`, `antiwindup_strategy: legacy`). A joint and
  its mimics share the gains of the lightest, so two jaws hold a part
  centred. For the AR4 gripper: p 80 N/m, i 1600, d 1.6 (was p 2000, d 10
  for every tool). Each joint is sent 1 % of its travel inside its limits
  (`sim_target`): sent onto the stop, the integral loaded on a long opening
  pushed into it for good and the wrist swung ±50° with the gripper open.
- **The AR4 gripper's jaws collide as boxes**, the bounding box of each
  finger beyond the body (16.9 x 13.3 x 20.9 mm), in the library's URDF and
  the repository's (`config/tools/ar4_gripper/`), and in the authors' generator
  (`export_urdf.py`, outside the repository); drawn with their meshes. The
  sheet guide says to give the parts that touch the work primitives.
- barc_cmd.sh's help no longer keeps its own descriptions (`describe()`) nor
  reads the router's source: both now come from the catalogue.
- The interface's command-box tooltip, the Shortcuts dialog and "not a command
  of this window" point at `/help`.

### Fixed
- **The gripper's jaws shook in the simulator**, ±0.15 mm at ~75 Hz with
  nothing between them and against a part, and the 3D view drew them shaking:
  the fixed gains put the loop at two radians per control period, at the edge
  of what a 5 ms controller can hold. Gripping a cube with them cost Gazebo
  its real time (factor 0.86 on average while gripping, down to 0.5), and a
  tool action could wait up to its 1.5 s more for jaws that never came to
  rest (`GZ_SETTLE_MAX`).
  Now still, and with the jaws as boxes the cube example runs at 0.995-0.998.
- **The first press of the tool key did nothing on a gripper just started.**
  The toggle went by the last action done, and with none it did the first of
  the pair, `close`, on a gripper that starts closed (an output never set is
  at the low end of its range, where Gazebo spawns the jaws and the view draws
  them): BARC and the gripper disagreed until a second press. A tool on pins
  now goes by where its outputs are: the second action when the first would
  change nothing. An external tool still goes by its last action.
- TERMINAL.md lacked rows for 24 actions (the teaching session's,
  `work_space_next`/`prev`, `tool_set`, `tool_save`, `tool_delete`,
  `tool_save_action`, `reset_world`) and had `set_work_space` and `set_zero`
  out of date; now it names every one, and a test keeps it so.

### To come, for 1.0
- A full audit of the program, in several aspects, before 1.0 is declared.
- The drives' order in the firmware (`arm_interfaces/Drives`): until then the
  real arm cannot be armed from BARC over USB or WiFi. (Moved off the road to
  1.0 by the owner, 2026-11-27: the firmware has a plan of its own,
  `projects/barc/firmware/PLAN.md`.)

## [0.5.0] — 2026-11-26 — the Tool menu, second part: tools with a node of their own

### Added
- **`barc_tool_sdk`: the template of an external tool's node, in Python and
  C++.** A base class `BarcTool` does BARC's side -- the action
  `~/execute` (each goal in a thread of its own, refusals with their reason),
  the latched state `~/state` every 0.5 s, the stop from `/system_state`
  (`goal.stopped`, a mandatory `on_estop()`), the `simulated` and `tool`
  parameters -- so the programmer writes only the tool. The same names in both
  languages. Guide: `NEW_TOOL_NODE.md` (adapter or driver from scratch, the
  template, the API, the rules, the package).
- **`barc_tool_examples`**, each in Python and in C++:
  - a screwdriver that stops at a torque, written from scratch on simulated
    hardware;
  - a gripper adapter to a ROS 2 driver that already exists: ros2_control's
    `parallel_gripper_controller` (the interface of Robotiq's, Franka's hand
    and others) on mock hardware, under a namespace of its own. BARC's
    actions become the driver's goals and its answer the results (`opening`,
    `gripped`, `reached`); ready only while the driver is up; the stop
    cancels the driver's goal.
  `test_contract.py` plays BARC against all four: state, results and
  progress, an unknown action, one at a time, cancelling, the stop without
  BARC cancelling, no hardware; the adapter without, with and after losing
  its driver.
- **`new_tool`, the generator**: `ros2 run barc_tool_sdk new_tool NAME
  [--lang python|cpp] [--adapter]` writes a tool's package with BARC's side
  in place and one method per action, taken from the tool's sheet (its value
  and results in the comments) or from `--actions`, and a draft sheet in the
  library (`driver: external`, `start` already listing the node) when there
  is none. Nothing is overwritten. The four kinds are built and started by
  `test_generated.py`.
- **`check`, the checker**: `ros2 run barc_tool_sdk check SHEET` starts a
  tool from its sheet as BARC does -- each `start` entry in order, in a
  process group of its own, with `simulated` and `tool` passed to it -- in a
  ROS domain of its own, and holds it to the contract and its sheet: the
  sheet's driver block and actions, the state (its period, ready, fault), the
  actions served, an unknown action refused, every action run with its
  results and units (in the simulator; with `--real` only those asked with
  `--action`), the stop halfway, refusal while latched and work after it, a
  cancel, and everything brought down in reverse by SIGINT with nothing
  left. Each line ✓, ! or ✗; exit 1 on any ✗. `sheet.py` and `processes.py`,
  the reading of the driver block and the starting of `start`, are shared
  with BARC. The examples' sheets go in `barc_tool_examples/sheets/`.
- **External tools in BARC**: a sheet with `driver: external` is checked
  (tool_schema, with barc_tool_sdk's `sheet.py`) and fitted like any other.
  tool_manager brings its `start` entries up once the port is known
  (`simulated` on SIM), waits for its node to be ready and to serve the
  sheet's actions, forwards its actions with their timeout, cancels on the
  E-stop, notices a silent node, and brings everything down in reverse when
  it is removed, its sheet edited or the port changed. What a killed
  tool_manager leaves is reaped by stop.sh or the next one. The Tool tab
  shows the node, its readings, the progress and the results, and the mount
  question lists what fitting starts. Tried end to end in the simulator: the
  example gripper (driver and adapter) and screwdriver fitted, their actions
  from the terminal and from a routine, swapped, and nothing left after.
- **The contract** in `barc_interfaces`: `ToolAction`, `ExternalToolState`,
  `NamedValue`; `values` in `ToolCommand` and `ToolState`.

### Changed
- **The tool is changed only with the arm IDLE.** Fitting, removing or
  swapping a tool is refused in every other mode, the stop included: someone
  works at the flange, and with the stop latched some motors are unpowered and
  the arm can drop under its own weight. Before, it was refused only while a
  routine ran or the arm moved. The door, tool_manager's own `~/set_tool` and
  the Tool tab's buttons all say so.

### To come, for 1.0
- `/help` in the command consoles of the GUI and of barc_cmd.
- The simulator's performance, and the gripper's routines when it starts.
- A full audit of the program, in several aspects, before 1.0 is declared.

## [0.4.0] — 2026-11-26 — the Tool menu, first part

### Added
- **Tool sheets.** A tool is one YAML file in `~/.local/share/barc/tools/`,
  made of fixed blocks (`info`, `mount`, `outputs`, `inputs`, `streams`,
  `actions`), checked against the arm's ports in
  `projects/barc/config/tool_ports.yaml`: `output1`–`output5` (GP6–GP10, PWM
  pairs) and `input1`–`input5` (GP11–GP15; `input3`, `input5` measure).
  Calibrations turn raw signals into physical units. Examples and a README of
  every block in `projects/barc/config/tools/`. The old `tools.yaml`
  migrates to sheets on first run.
- **Actions** that set outputs, wait for inputs (`until`, with a timeout that
  makes them fail) and wait; outputs set by hand; inputs forced by hand with
  the simulated driver; `on_estop` per output.
- **The Tool tab**: the fitted tool (mount, payload left, status), a control
  per output in its unit, a reading per input, a button per action, *Save as
  action…*; on top, the library as a drop-down with **Folder…** to open the
  sheets, and *Mount* and *Remove* that ask first.
- **The planner works to the tool.** MoveIt's model ends at a `tcp` link
  built with the fitted tool's TCP, so goals, lines, arcs and the IK are for
  the tool's working point, not the flange. The tool on the arm is written to
  `~/.local/share/barc/fitted_tool.yaml` and survives a restart.
- **TOOL_CHANGE**, a state of its own: changing tools with the port open
  relaunches only move_group (about 7 s in the simulator), and nothing but
  the emergency stop is accepted until the planner has the new tool. One
  that does not end in 60 s is an alarm.
- **The tool's 3D model.** A sheet's block `model` names a URDF beside it.
  MoveIt gets the tool in its collision model, its moving parts frozen open;
  the 3D view draws it on the flange, its jaws where the outputs that drive
  them (`joint`) have them. A tool with another model relaunches move_group
  as one with another TCP does, even with the same TCP. Gazebo's arm has no
  tool. `mount.mesh`, never used, is gone: it is the block `model`.
- **Actions that take a value.** A sheet's action may declare one argument,
  `arg: {unit, range, default}`, and write `arg` where a number goes in its
  `set`: `close_to` 22 mm, `close_pct` 50 %. With unit `%` the value spreads
  over each output's range. A routine step gives it in `value` (without it,
  the default), the Tool tab in a box beside the button, the door as
  `tool close_to:22` and `teach_tool close_to:22`, and a taught tool step
  keeps the value it ran with. A value out of range, or one given to an action
  that takes none, makes the routine unusable before it runs; the `value: 0.0`
  of steps written before is still read as no value. New `ToolArg` in
  `ToolState` and `ToolEntry`; `has_value` in `RoutineStep`, `ToolCommand`
  and `TeachCommand`.
- **The tool in the simulator.** Gazebo spawns the arm with the fitted tool
  (its 3D model), its joints driven by effort through a PID like a servo:
  tool_manager sends the outputs' positions to `tool_controller` and draws
  the jaws where Gazebo has them. `/joint_states` stays the arm's six joints;
  the tool's go out on `/tool_state_broadcaster/joint_states`.
  robot_state_publisher keeps the bare arm. Changing tools with the
  simulator open spawns the arm again with the new tool, at its zero
  posture, keeping the world; TOOL_CHANGE holds until its joints are back
  (`LinkState.reloading`).
- **A pick-and-place example in the simulator.** The world
  `cube_stacking.sdf` (three 20 mm cubes and a place to stack them) and the
  routines `stack_cubes` and `unstack_cubes` in `config/examples/routines/`.
  **Extras → Put the world back** (`reset_world`) puts the cubes back where
  the world has them without restarting the simulator. The shipped worlds
  are always offered in the port's list. In Gazebo a tool action ends when
  its joints are at rest, so a routine never lifts before the jaws grip.
- **`reset_world` works with any world.** The world open becomes what its
  file says: every model but the arm and the file's static ones is removed
  (including what was added by hand or from Gazebo's window) and the file's
  objects are created again, at rest (moved with `set_pose`, a cube kept its
  velocity). The file is read the way Gazebo reads it: `<include>`s
  (`model://`, relative paths, model folders, Fuel), poses `relative_to`
  frames and other models, in degrees or as quaternions, nested models.
  Talks to Gazebo through gz-transport's Python bindings.
- **A folder for the objects worlds include**: `~/.local/share/barc/models/`
  (and `barc_gazebo/models/` for the examples'), on Gazebo's resource path,
  so a world includes one as `model://NAME`. A world with an include whose
  file is not found is greyed out in the port's list with the include named,
  and refused at once (Gazebo does not load it, and the port spent three
  minutes finding out). `red_cube` ships as `model://red_cube`.
- **English identifiers in the sheets.** Channels and actions of the example
  sheets are in English (`jaw`, `pump`, `light`...; `pick`/`release`,
  `light_on`/`light_off`), and the examples are `example_probe.yaml` and
  `example_suction.yaml`. Texts for the operator (`description`, `if`,
  `when_active`) stay as they were.
- **Every routine says its tool** (`tool:`, `none` for no tool). It runs only
  with that tool fitted, its tool steps are checked against that tool's
  actions, teaching takes the tool fitted when it starts, and the tool cannot
  be changed while a teaching draft holds points. A routine from before is
  declared once (*Declare tool…* in the Routines tab): its programmed poses
  move from the flange to that TCP, so the arm makes the same movement, and
  the file as it was is kept as `.bak`.
- **Routes are routines** (*rutinas*), everywhere: the tab, the texts in both
  languages, and the inside: `barc_routine_manager` and its node
  `routine_manager`, `RoutineStep`, `RoutineCatalogue`, `ExecuteRoutine`...,
  the door's `run_routine` and `routine_edit`, `BARC_ROUTINES_DIR`, the data
  folder `routines/`. A machine with `routes/` gets it copied to `routines/`
  the first time, and the files need no change.
- The door: `tool_set`, `tool_save`, `tool_delete`, `tool_save_action`; the
  tool is not worked while a route runs nor changed while the arm moves.

- **Coordinate systems, TCP and flange** (branch `coord-frames`).
  - **MPos is the flange (FCP)** from the machine zero, the flange at HOME:
    0, 0, 0 at HOME with any tool. **WPos** and **BPos** are the TCP, from the
    active zero and from `base_link`. With no tool the TCP is the flange.
  - **The TCP origin (WPos0) replaces the absolute space** and is the
    default: its zero is
    the TCP at HOME with the tool fitted, so it reads 0, 0, 0 at HOME like
    MPos, and moves with the TCP when the tool changes. The Motion tab
    offers "Origen TCP", WPos1 to WPos3, MPos and BPos; the Status panel
    shows, top down, the active WPos, TCP origin, MPos (machine) and
    BPos (base), all alike.
  - **WPos1 to WPos3 follow the TCP origin** until a zero is set in them,
    and again once it is cleared. SET ZERO pressed in a fixed space (TCP
    origin, MPos, BPos) switches to WPos1 and sets the zero there, and the
    log says so; a fixed space named explicitly is refused with the reason.
  - **HOME bends the wrist 8° with the tool level** (joint_3 at -8°,
    joint_5 at +8°, TCP 30 mm under the TCP origin; input_router's
    `home_position` and the SRDF `home`), out of the wrist singularity. The
    origins stay at the joint zeros: at HOME, MPos and the TCP origin read a
    few mm instead of 0.
  - **About links to the project's repository** (the tree's `origin`).
  - **The launcher opens with a banner**: BARC in large letters, the
    version and the branch, so the console says which BARC is starting.
  - **Goals written in MPos place the flange** (MoveToPosition.tip_frame),
    as MPos reads; in BPos they are the TCP in base_link.
  - **mode_manager computes the three** and publishes them on
    `/arm_position`; the GUI only shows them. The position panel says what
    each line measures; the corner and the Motion tab show WPos.
  - **Each work space is a TF frame** (`work_0`..`work_3`, and the
    machine zero `machine_zero`):
    goals, the jog in the work space and routine points with `work_frame:`
    are resolved through it by motion_controller.
  - **A zero may take the TCP's orientation** ("surface normal" box next to
    SET ZERO, `set_zero rot`): WPos, goals and the jog then follow the part.
  - **A zero from numbers**: `set_zero at:x,y,z;rpy:r,p,y;space:N`, in BPos;
    and a routine may declare its own zeros (`work_zeros:`), set when it
    starts, like a G10.

- **Any pad, one order** (`barc_gamepad_driver/layouts.py`). The driver
  finds the plugged-in pad in `/proc/bus/input/devices` (bus, vendor,
  product) on every connection and reads `/joy` through its layout into one
  canonical order, so the profiles and the GUI hold for every pad. Layouts:
  `glap` (the glap.play p/1, the default) and `xbox_bt` (Xbox Wireless
  Controller over Bluetooth: HOME on the Xbox key, View the stop, Menu
  arms). An unknown pad is read with `glap` and named in the log;
  `pad_layout` forces one. The pad in canonical order on
  `/gamepad_driver/joy`; `/controller_bindings` names the pad and the
  layout; the GUI's pad map reads those, shows the pad's name and the
  Xbox's key marks, and keeps no copy of the indices.
- **`NEW_PAD.md` next to the pad's profiles**: the operator's guide, in
  Spanish, to the profiles and to adding a pad (measuring it, writing its
  layout). gamepad_driver writes it into the data folder on start.
- **The pad's arming guards motion only.** Disarmed, the keys that move
  nothing work (saving and walking points and steps, the jog space, the
  speed, the work spaces and the zero, pause, stop, clear alarm; the stop as
  always); the sticks and the keys that move the arm or the tool (go to the
  point, home, the tool, resume) need arming, and say so when pressed
  disarmed.
- **The pad map's leaders** are black, thicker and routed in lanes of
  horizontal, vertical and 45-degree stretches that never touch (checked by
  `test_pad_map`): with single diagonal lines X and B were read for each
  other. On an Xbox the keys carry its own marks (View, Menu, the Xbox key,
  LB/RB/LT/RT), on the drawing and in the labels.

### To come, for 1.0
- Tools with a node of their own (`driver: external`), which closes the Tool
  menu. See projects/barc/ROADMAP.md.

### Fixed
- **A pad that goes quiet stops the jog and disarms.** With no `/joy` for
  more than a second (Bluetooth lost, battery, the pad switched off), the
  driver kept the last message: a stick pushed when the link went kept the
  arm jogging, and the pad never disarmed itself. Now the sticks read at
  rest, the jog in flight is braked and the pad disarms, saying so.
- The simulator's move_group, when it died, was relaunched under the
  package's old name and never came back.
- A routine refused before its first move said nothing: the reason is now in
  the log.
- A pad jog ignored a work space marked with surface normal: the pad writes
  base_link, and input_router now gives its steps the work space's axes, as
  it does for the screen's.
- A `move` with the tool frame chosen added the work origin to a
  TCP-relative goal, and the fields a goal left out were filled from
  base_link whatever frame it was written in.

## [0.3.3] — 2026-10-18

The repo put in order before it is published. Nothing the operator sees
changes; where things are does.

### Changed
- **One folder per project.** `scripts/barc` and `config/barc` move into
  `projects/barc/` (`scripts/`, `config/`), and the same for the test bench:
  everything of a project is under its folder.
- **One prefix for every package.** `barc_description`, `barc_moveit_config`,
  `barc_gazebo`, `barc_arm_control`, `barc_utils` and `barc_<node>` for the
  application nodes. Nodes, executables, topics and launch files keep their
  names. `arm_interfaces` keeps its own: it is compiled into the firmware.
- **The operator's data lives in `~/.local/share/barc/`** (the XDG data
  folder) instead of `robotic_arm_external/barc/` beside the repo. The first
  run copies it from the old place and leaves that one as it was.
- **Variables:** `BARC_DATA_DIR`, `BARC_ROUTES_DIR`, `BARC_TOOL_LIBRARY`,
  `BARC_CONTROLLER_PROFILES`, `BARC_LANG` (were `ARM_*`).
- **`docs/`:** one MATLAB study (the Spanish set, with `modelo/`), its meshes
  read from `barc_description`; no older copies, no empty folders.

### Added
- GitHub Actions: every change to BARC runs `install.sh --test` on a clean
  Ubuntu 24.04.
- `CITATION.cff`, a screenshot in the README, and `projects/barc/ROADMAP.md`
  with the work planned after 1.0.

## [0.3.2] — 2026-10-18

The first numbered version. Everything before it is in the git history only;
this entry says what that history adds up to.

Menus finished (Y = 3): **Status**, **Motion**, **Routes**.
Sub-menus of Routes (Z = 2): **Library** and **Teach**.

### The system
- Application layer of ROS 2 Jazzy nodes: `mode_manager` (modes, virtual
  emergency stop, alarms), `system_watchdog`, `link_manager` (ports),
  `input_router` (the one door every order comes through), `motion_controller`
  (jog, goals and routes on MoveIt and Pilz), `route_manager` (route library
  and teaching session), `tool_manager` (tool library and TCP).
- Three ports to the arm: the simulator (Gazebo Harmonic + MoveIt), USB and
  WiFi (the real arm through the micro-ROS agent and `arm_control`).
- Terminal operation without interface: `barc_headless.sh`, `barc_cmd.sh`.

### Interface (`barc_gui`, Qt 5 with embedded RViz, Spanish and English)
- **Status**: mode, alarms, the port (open, close, choose simulator, USB or
  WiFi) and the arm's position.
- **Motion**: jog by steps in cartesian or joint space, work spaces and zero,
  the Goals box with saved points, the pad and its live map.
- **Routes → Library**: play, pause, resume and stop routes, progress by step,
  speed and acceleration, rehearsing step by step.
- **Routes → Teach**: teaching session with a draft that survives a stop,
  points numbered by place, PTP/LIN, speed, dwell and description per point,
  points joined into one movement (blend as a percentage, up to 45 %), tool
  steps, rehearsing, emergency-stop handling, saving to any folder.

### Pad
- Jog in mm and degrees from x0.25 to x10, combined translations and turns,
  braking on release, speed and space kept for the session.
- Profiles per mode (idle, teach, auto, estop, alarm) that reach what the
  menus already offer.

### Installation
- `projects/barc/scripts/install.sh`: checks the machine, installs what is missing
  after asking once, builds, and puts BARC in the desktop and the
  applications menu. Native on Ubuntu 24.04 and its derivatives; in an
  Ubuntu 24.04 distrobox elsewhere.

### Licenses
- Software under Apache-2.0, documentation and 3D models under CC BY 4.0
  (`NOTICE`).

### Next: 1.0
- The **Tool** menu: tool management from the interface. After it, see
  [`docs/archive/barc/ROADMAP.md`](docs/archive/barc/ROADMAP.md).
