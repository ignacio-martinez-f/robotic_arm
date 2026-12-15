# Changelog of the arm's firmware

Each board has its own version, independent of BARC's and of each other:
`central-vX.Y.Z` (PCB-Central) and `node-vX.Y.Z` (PCB-Nodo), both from
`0.1.0`; `1.0.0` is the first that runs the real arm end to end. X/Y/Z read
like BARC's (the root `CHANGELOG.md`, "How versions are numbered"). A
version is tagged only when the owner asks. The version lives in
`central/version.txt` and `node/version.txt`.

## PCB-Central

### [Unreleased] — 0.1.0

#### Fixed (calibration, 2026-12-15)

- A calibration test, and the host's first trajectory after HOLD, start
  with every joint where it is: a joint in closed loop takes its encoder as
  the setpoint and keeps what its steps are off from it as the closed
  loop's shift (`step_follow_shift_to`). Before, the shift was zeroed and
  the steps' count taken as the setpoint, so each test moved every joint in
  closed loop by its steps' offset: J2, J3 and J5 rose by their pull
  against gravity at every test until a static limit stopped the arm, and
  J1 ended a test at its step count, 3 deg from BARC's target.

#### Changed (2026-12-14)

- The tilt's default limits are 10° warn / 25° critical (`ARM_TILT_WARN_DEG`,
  `ARM_TILT_CRITICAL_DEG`; were 5° / 15°, never measured), by the owner: the
  table shaking and the arm's own swings tripped them. Only a board without
  a saved configuration takes them; one with it keeps its values until
  `set tilt_warn 10`, `set tilt_critical 25`, `save`.

#### Changed (calibration, 2026-12-08)

- An emergency stop (the button or the host's Estop) keeps J5 energised as
  well as J2 and J3 (`DRIVES_HOLD_MASK` 0x16): cut, the wrist fell from 8
  to -76 deg under its own weight in a stop on 2026-12-09, a swing that can
  hit whoever is near (the owner). The texts that state the rule, the host
  tests' fixtures and the docs follow; the .msg comments and their
  generated copies still say J2 and J3.
- The PID compares the encoder with where the steps put the joint (the
  steps less its own shift and the backlash lead), not with the setpoint.
  Against the setpoint a jump's lag behind the rate-limited steps was
  integrated into the shift and every joint went 30-68 % past a 5 deg
  `cal step`; still, the two are the same.
- The PID has a deadband of 1.5 encoder counts around the setpoint (0.13 deg
  at the joint; over the reduction where the encoder is on the motor): no
  correction and no integral within it. Without it a joint in closed loop
  chased the encoder's one-count flicker, its steps never stopped, the arm
  never read as at rest and every `cal` test was refused.
- `cal reduction` is no longer refused on a joint whose encoder is on the
  motor (J4, J6 here; other arms): it checks the steps against the motor
  there, says so (`enc=motor` in `cal start`, a line to the host), and
  `cal_analyze.py` proposes no `set reduction` for it.
- The heartbeat says when the arm moves (`CAN_HB_MOVING`, b3, new): the
  node's zero buttons refuse only then. `CAN_HB_ARMED` now only gates the
  tool's safe mode.
- A zero set at rest with the arm armed (BARC allows it now) takes the step
  counts to the encoders once the zeroed joints read again (`arm_hw.c`), as
  the arming does: nothing moves, the following monitor sees no jump, and
  the next trajectory starts where the joint is.

#### Fixed (calibration, 2026-12-07)
- A drives order refused under a stop keeps its seq (`drives.c`): repeated
  by the host after the release, it only confirms. Before, the host's
  "drives off" sent with the stop, repeated, cut J2 and J3 the moment the
  stop was released, and the arm fell.
- The rearm after a stop moves the arm again (`drives.c`). A disarm refused
  under a stop now lowers the mask ordered (never the drivers, which stay as
  the stop left them), so the rearm's "all on" is an arming edge and the
  board follows the first HOME. Before, `ordered` stayed ALL through the
  stop: the board held still while BARC played the HOME to its end.
- Releasing the host stop forgets the joint that tripped the following
  monitor (`ArmFault` FOLLOWING clears), and takes every count to its
  encoder, as the arming does, once the arm is at rest. Before, the fault
  stayed until the next arming, so BARC raised its alarm again and again,
  and the joints still holding (J2, J3) tripped again on the stale gap of
  the stopped move the moment the stop was released (`arm_hw.c`).

#### Added
- The ESP-IDF project (ESP-IDF v5.3.5, ESP32-P4), in two variants from one
  code base: `hw` and `mock` (`sdkconfig.hw`, `sdkconfig.mock`; `build.sh
  hw|mock|all`). An empty `app_main` (PLAN.md, Stage 1).
- micro-ROS pinned: `micro_ros_espidf_component` and the 29 repositories its
  build clones, at the commits the link mock was proven with
  (`micro_ros/sources.lock`), with the mock's `colcon.meta` (custom
  transport) and its IDF 5.3 atomic workaround (`tools/fetch_micro_ros.sh`).
- `arm_interfaces` copied into the micro-ROS build on every build, the
  library rebuilt when it changed, and checked after the build
  (`tools/sync_arm_interfaces.sh`, `tools/check_arm_interfaces.sh`,
  `main/contract_check.c`).
- `config/arm_default.h`, the compiled-in defaults: the joint count, and
  the trajectory STOP's braking (90 % of `joint_limits.yaml`, Stage 2).
- Stage 2, the mock variant: `barc_link_mock` brought into the repo with
  the same behaviour, node name (`/barc_link_mock`) and topics: the ring
  and its playback (`player.c`, now pure logic with its clock and lock in
  `player_port_esp.c`), the micro-ROS session (`uros.c`), the test knob.
- Stage 2, one firmware for both ports: the transport chosen at boot, USB
  for 10 s and then WiFi, married until the board resets, a lost session
  looked for on the same port only (`link.c`); micro-ROS over UART0 and
  over UDP as custom transports (`link_uart.c`, `link_udp.c`); the access
  point and the UDP reset from the mock (`link_softap.c`,
  `reset_listener.c`). The protocol is written in `central/README.md`.
- Stage 2, the arm's network in a file: `config/network.defaults` (generic,
  in git, with a warning to change it) and `config/network.local` (the
  user's, not in git), read on every build; the build warns while the
  password is the generic one.
- `esp_hosted` 2.12.7 and `esp_wifi_remote` 1.5.2 pinned, with their tree in
  `dependencies.lock.esp32p4`.
- `main/contract.h`: the contract's constants as plain C for the pure
  logic, checked against the generated headers in `contract_check.c`.
- Stage 3, contract version 2 in the mock (`uros_v2.c`): `FirmwareInfo`
  (latched, at session start), `/arm_fault` from `arm_interfaces`, the
  encoders and their zero, the tool's configuration, outputs and status,
  the console (`help`, `version`, `show`), `Drives` as a mask with the
  rules of `drives.c` (boot off, only at rest, on only with the checklist
  passing, a stop cuts all but J2 and J3 and no order cuts those two while
  it holds, the same seq only confirms, released they stay until the
  rearm), the host silent 3 s as `STOP_HOST_SILENT`, the arming checklist
  (`CHECK_STOP` in the mock). micro-ROS's limits raised to 10 publishers
  and 10 subscriptions.

- Stage 5, the **hw variant drives the arm in open loop**: a control task
  every 2 ms whatever the session (the player into the steppers through a
  step follower; the STOP button; the emergency brake, each joint on its
  own at 100 % of its acceleration, then the drivers the stop cuts; the
  host's and the bus's silences and a joint that does not follow as silent
  stops; the arming checklist; the enables), the CAN protocol version 1
  with the node (the link, the encoders to `/joint_states` with J4's turns
  in NVS, the zero, the tool's configuration and outputs sent again when
  refused, the node's events in words to BARC's event log), `ArmFault`,
  `FirmwareInfo` with variant hw. The board's drivers ported from
  `pcb_central_test` t1–t4 (595, MCPWM, GPIO27, TWAI, NVS). Pure logic
  host-tested: `step_follow.c`, `joint_unwrap.c`, `following.c`,
  `arm_checks.c`, `central_link.c`, `node_words.c`.

- Stage 6, **the configuration and the console**: the defaults compiled in,
  overridden by a flash block (NVS, with magic, layout version and CRC-32;
  a bad or older block runs the defaults and fails `CHECK_CONFIG` until
  saved), keys with ranges per joint or single (`drv_conn` and
  `encoder_on_motor` at the next boot); the console (`help`, `version`,
  `show`, `get`, `set`, `defaults`, `discard`, `save`, the last refused
  armed or moving) over micro-ROS and, in WiFi mode, plain serial on the
  USB; `tools/arm_console.py`. Both variants.

- Stage 7, **the closed loop and the calibration**: configuration layout 2
  (`closed_loop`, `pid_kp/ki/kd`, `pid_max_correction`, `backlash_up/down`);
  a PID per joint on the encoder moving the steps' target, open loop with
  the same braking kept and the default; backlash compensated by
  direction; the calibration tests (`cal reduction`, `backlash`, `step`,
  `sweep`, `stop`) streamed to the console that asked;
  `tools/cal_analyze.py` and `arm_console.py --record` on the host.

- **Contract 3** (the owner, 2026-12-01): each joint's control mode,
  reported in `EncoderState` (`closed_loop`, `closed_active`, `mode_seq`,
  `mode_result`) and set by `ControlMode` (saved to flash, disarmed and at
  rest only); BARC shows it beside each encoder and chooses it in its own
  box in Advanced.
- J4's and J6's backlash measured from outside: their backlash test waits
  at each dwell for the operator's measurement of the link (`cal wait`,
  `cal next`); the recorder asks for it and the analysis takes the
  difference of the two ways.
- **Master-slave** (the owner, 2026-12-01): the board obeys BARC and
  refuses only for physical reasons. Zeros ordered by BARC, the control mode
  and the console's save are no longer refused for "every driver on" (only
  while the arm moves); the node obeys a zero ordered through the central
  (its buttons keep their local rule); J4's turns are saved whenever the
  arm is still.
- **The stop stops the tool, it does not lock it** (the owner, 2026-12-01):
  on a stop each output does its `on_estop` once (a screwdriver turns off),
  and BARC's `ToolOutputs` are still obeyed afterwards (it may open the
  gripper); only without BARC or the bus is E1+E6 the one way left.
- After a trajectory the arm holds its last sample, and that is still:
  zeros, `save`, the calibration tests and J4's turns were refused as
  "moving" until the next arming (found writing FIRST_FLASH.md). Moving is
  now braking, a test, the player playing or stopping, or a step rate on;
  and a still target within half a step is reached with the rate 0 (no
  dither around a fractional count; a host test).
- `central/flash.sh hw|mock [port]` and `node/flash.sh`, and
  `FIRST_FLASH.md`: the first flash and the calibration, step by step.

#### Known
- Not run on a board yet: nothing measured with this code. The directions,
  the encoders' signs and the tilt limits are to check at the first flash.
  The STOP button is wired normally closed (pressed = GPIO27 high): a
  broken wire stops the arm.

## PCB-Nodo

### [Unreleased] — 0.1.0

#### Changed (calibration, 2026-12-08)
- `node/flash.sh` reboots a running node into BOOTSEL itself (its USB
  port opened at 1200 baud) when none is found, then copies the UF2; the
  picotool built in node/build has no USB support.
- The LED is off while all is well (the link up, the six encoders and the
  MPU answering, no button held), not a 1 Hz pulse: the board has its own
  power LED. It lights, blinking, only for something to see: 5 Hz the link down, 2 Hz an encoder or the
  MPU silent, 10 Hz for 1 s after a button action, 1 Hz while a button
  is held (the owner, 2026-12-09). `node_led.{h,c}`, host test
  `test_node_led`.
- A zero button held 2 s works with the arm still, armed or not (the owner):
  refused only while the arm moves (`CAN_ZREF_MOVING`, new) or with the link
  down. The safe mode (E1+E6) keeps its disarmed-only rule.

#### Added
- The Pico SDK project (SDK 2.2.0, arm-none-eabi-gcc 13.2.1, board `pico`):
  an empty `main` with USB stdio (PLAN.md, Stage 1).
- Stage 4, the node's firmware, from `nodo_brazo`'s proven drivers: the six
  AS5600 through the TCA9548A on software I2C, the MPU6050 (tilt and
  temperature), the zeros in flash (nodo_brazo's layout, so calibrated zeros
  carry over), the MCP2515 (autowp/arduino-mcp2515, MIT, in `node/mcp2515/`)
  and the tool's ten ports (servo, PWM, digital in and out), speaking the CAN
  protocol version 1 at 50 Hz (angles) and 10 Hz (status, tilt, tool status).
- The buttons as the owner set them (one held 2 s: that joint's zero,
  disarmed with the link up; E1+E6 held 1 s: the tool's safe mode, also with
  the link down; any other combination: nothing, and an event saying so),
  the link with the central (accepted on the same protocol version; 3 s of
  silence: the tool's CAN-loss state, and retries), and the tool's
  situations; all pure logic (`node_buttons.c`, `node_link.c`,
  `node_tool.c`), host-tested.

#### Known
- Not run on a board yet. `PWM_IN` and `FREQUENCY_IN` inputs are to come
  (they read 0). The central's side of the protocol is Stage 5.

## Common

- `common/can_protocol.h`, **CAN protocol version 1** (Stage 4): the link as
  the boards' own contract (heartbeat and status, each accepting the other on
  the same version; 3 s of silence a loss on both sides), the angles in two
  frames with a seq, the tilt, events, diagnostics with the I2C timing, the
  zero, the tool's ports (configuration and outputs applied on a commit,
  refused when a frame was lost) and status; packing for every frame.
  `common/CAN_PROTOCOL.md` explains it.

- `common/can_protocol.h` with `CAN_PROTOCOL_VERSION` 0 ("no protocol yet";
  Stage 4 writes it and makes it 1), and the host unit tests (`test/`).
- `test/test_player.c` (Stage 2): the central's ring and braking on the
  host, with a clock moved by hand: playing to the end, following the path,
  the STOP along the path within 90 % of each joint's limit and lasting
  max(|v|/a), the ring run dry, which chunks are taken, overflow, the
  emergency stop and its two sources.
- `test/test_drives.c` (Stage 3): the drivers' rules of contract 2: boot
  and arming, one by hand, a stop holding J2 and J3, the host's silence.
- CI: `.github/workflows/firmware.yml` builds both boards and both central
  variants and runs the host tests on every push.
