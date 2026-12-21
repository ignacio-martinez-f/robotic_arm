# The arm's firmware — plan

The firmware of the real arm's two boards, written in this repo and built by
the CI. This page is the plan agreed with the owner (2026-11-29); each stage
ends with its own commit(s), its CHANGELOG entry and the CI green. **Scope of
this plan: write and compile.** Flashing the boards is a later step, done on
arthos-IX over USB; WiFi updates (OTA) are an extra, wanted once the main
firmware exists and only small, frequent changes are left.

Outside the road to BARC 1.0 (the owner's decision, 2026-11-27): BARC's
version does not wait for this.

## The boards

| | PCB-Central | PCB-Nodo |
|---|---|---|
| MCU | ESP32-P4, WiFi through an ESP32-C6 (esp_hosted); USB-serial CH343 on UART0 | RP2040-Plus |
| Toolchain | ESP-IDF (pinned version, see Stage 1) | Pico SDK (pinned version) |
| Talks to | BARC over micro-ROS (USB **or** WiFi); the node over CAN | the central over CAN (MCP2515 on SPI0, GP1–GP5) |
| Drives | 6 stepper drivers: PUL/DIR straight from GPIO, EN through a 74HC595 (SER 26, SRCLK 22, RCLK 23); DM542 on J1–J5, DM556 on J6 (a TB6600 before; the owner, 2026-12-09) | — |
| Reads | the STOP button (GPIO27); CAN (TWAI, GPIO20/21, SN65HVD230) | 6 AS5600 through a TCA9548A on software I²C (SDA GP26, SCL GP22), an MPU6050; buttons J1–J6 (GP18 21 17 20 16 19) |
| Tool | — | outputs T1–T10 = GP6–GP15 (digital, servo pulse) |
| Proven on the board | `~/pruebas/pcb_central_test/t1_enable_drivers`, `t2_lazo_abierto` (6 joints at once, no lost steps, 2026-11-17), `t3_can`, `t4_pasarela` | `~/pruebas/pcb_nodo_test/nodo_brazo` (2026-11-22): 6 encoders, zeros in flash, tilt, CAN |

The hardware fixes of this prototype are **final** (the owner, 2026-11-29):
J1–J4 wired straight from the ESP32 at 3.3 V without the TXS0108E P1,
common cathode; J5/J6 through P2; J6 on a DM556 (1600 pulses/turn; it was a TB6600). The
drivers' cables are reversed (`DRV_CONN = {M6, M5, M4, M3, M2, M1}`). The
74HC595 powers up with random outputs until the first byte is loaded, so the
first thing the firmware does is load "all disabled". Pinout and history:
`~/pruebas/pcb_central_test/TRABAJO_FUTURO_PCB_CENTRAL.md` and
`t1_enable_drivers/README.md`.

Encoders: **on the joint's output for J1, J2, J3, J5; on the motor for J4 and
J6.** J6 has little backlash. J4 may show it, from the inertia and the
flexible coupling between M4 and the elbow's shaft; J4's reduction is
26 + 103/121 = 26.8512 (PG27), so its encoder turns about 27 times per turn
of the joint and its absolute angle is only absolute within one motor turn.

## Where it lives, and its versions

```
projects/barc/firmware/
  PLAN.md                 this page
  README.md               how to build, the layout, the versions
  CHANGELOG.md            one section per board, each with its own versions
  common/
    can_protocol.h        the CAN contract between the two boards (one file, both compile it)
    CAN_PROTOCOL.md       the same, explained
  central/                ESP-IDF project (PCB-Central)
    main/ ...
    config/arm_default.h  the per-arm default configuration, compiled in (see Configuration)
    sdkconfig.defaults, sdkconfig.mock, ...
  node/                   Pico SDK project (PCB-Nodo)
  tools/                  host-side scripts: copy arm_interfaces into the micro-ROS build, the console client
  test/                   host unit tests of the pure logic (gcc, no board)
```

- **Each board has its own version**, `vX.Y.Z`, tagged `central-vX.Y.Z` and
  `node-vX.Y.Z`, independent of BARC's `vX.Y.Z`. Both start at `0.1.0`;
  `1.0.0` is the first that runs the real arm end to end. X/Y/Z read like
  BARC's (CHANGELOG.md, "How versions are numbered").
- **The contract has its own number.** `arm_interfaces` carries a
  `CONTRACT_VERSION` constant (Stage 3), raised whenever
  `test/test_contract.py` changes. The central reports, when its session
  opens, its board, its version, the contract version it was built with and
  the transport it married (`FirmwareInfo`, Stage 3); BARC refuses to arm a
  firmware of another contract version and says why. The CAN protocol has
  its own number too (`CAN_PROTOCOL_VERSION` in `can_protocol.h`); the node
  reports it, and the central refuses a node of another one.
- **Who owns the configuration: the board.** Calibration and configuration
  are set by hand on the board and kept in its flash. BARC sends
  instructions and receives the (corrected) position; it does not need to
  know the configuration, only that the contract is respected.
- The old folders in `~/pruebas` stay where they are as history; nothing is
  deleted. `barc_link_mock_stale_v1` is not used.

## Decisions the firmware must honour

From the owner, 2026-11-29. Where the documents said otherwise they were
corrected on this branch (Stage 0).

1. **Power-on.** The drivers start disabled (the 595 loaded "all disabled"
   before anything else). Arming (`Drives` on) enables them, and BARC then
   sends HOME. Arming is accepted only when the **arming checklist** passes:
   CAN healthy, every encoder reading, the drivers in the state ordered,
   tilt within limits, a valid configuration, no stop latched. The checklist
   is a list of named checks the central reports (Stage 3), so new checks
   are added without changing the message's layout.
2. **Releasing a stop leaves the arm disarmed** (the owner, 2026-11-30).
   Each stop is released by its own means: the button by releasing it,
   the virtual stop by BARC's release ("Liberar paro"). The virtual stop
   follows the button: pressed while a virtual stop holds, the button takes
   command, and a virtual stop asked for while the button is down is
   ignored. Released, the arm stays DISABLED with J2, J3 and J5 still holding
   it: nothing re-arms by itself. The **rearm is exactly the first
   arming**: the arming checklist, a new `Drives` order with every driver
   on, and the first HOME (unplanned, no soft limits). BARC only calls it
   "Rearmar" when the arm was armed at the stop.
3. **Each driver on its own** (the owner, 2026-11-30), from BARC's Status
   tab → Advanced: energise or de-energise one driver, after a warning,
   accepted only with the arm still and no stop latched, armed or disarmed.
   It leaves the arm DISABLED with that mask (J2, J3 and J5 holding after a
   stop count as the mask they start from) until it is armed again, which
   turns every driver on.
4. **The emergency stop** (the button, BARC's `Estop`; a lost link is point 5's
   silent stop): **every
   joint brakes at its maximum deceleration first**, each on its own, not
   along the path; **then** every driver is cut **except J2, J3 and J5**, which
   stay energised holding their position (they carry the arm's weight: cut,
   the arm falls and can hurt itself and the operator). The maximum
   deceleration is per joint, in the configuration; default 100 % of
   `joint_limits.yaml` (the trajectory STOP keeps braking at 90 %, along the
   path). The stop is latched and every motion blocked; the tool's outputs
   do what their sheet's `on_estop` says. The physical and the virtual stop
   do the same task (the owner, 2026-11-30); only their propagation
   differs: the button acts on the hardware in the firmware without asking
   BARC and reports the change, and BARC latches the stop for the rest of
   the system.
5. **Silence: a silent stop** (the owner, 2026-11-30). CAN silent for 3 s
   (central↔node), or the host silent for 3 s (no `Drives` repeat, no
   session) → a **silent stop**: every joint brakes as in point 4, but no
   driver is cut -- it is a loss of information, not a physical risk. It
   follows a stop's sequence all the same: BARC latches it
   (`/arm_readiness` carries the stop bits), it is released, and the
   rearm's check is what makes sure every subsystem is back, the CAN bus
   included (`CHECK_CAN`, `CHECK_NODE`). Which drivers each case leaves:
   a disarm at rest, none; the button or `Estop`, J2, J3 and J5; a silent stop,
   all of them as they were. While any stop holds no `Drives` order
   changes them; arming only energises (every driver on), never cuts.
   **The link between the boards is their own contract**, not BARC's: the
   node, having lost the bus, puts the tool in its safe state (each
   output's `on_can_loss`: the gripper holds) and keeps trying to reach
   the central; once the link is back and both boards judge it sound they
   accept each other (Stage 4's handshake). BARC only hears the central.
   **A joint that does not follow** (the owner, 2026-11-30) is a silent
   stop too: ordered to move, its encoder does not see the motion (the
   closed loop's following error, Stages 5 and 7) → `STOP_FOLLOWING`, and
   `ArmFault` `FAULT_FOLLOWING` names the joint, so BARC's log says which
   one does not respond.
6. **Transport: one firmware, both ports, chosen at boot.** At boot the
   central looks for the micro-ROS agent on USB for 10 s; if nobody answers
   it goes to WiFi (its access point). The session is then **married** to
   that port until the board resets: no hot switch, BARC does not allow one
   either. So if the USB cable was plugged in before BARC started, the board
   is reset (or the USB replugged) before arming over USB. A lost session is
   looked for again on the same port only. Stage 2 writes the connection
   protocol out in full.
7. **Zeros.** BARC's Status tab shows each encoder's angle beside its joint
   and a "set zero" button per joint; BARC asks "are you sure?" and only an
   explicit yes sends it. The zero is kept in the board's flash. J4's motor
   turn count is kept in flash too, so its joint angle survives a power
   cycle; the zero button is the practical fix whenever BARC and the real
   arm disagree. A zero is accepted **whenever the arm is disarmed** (not
   every driver ordered on), also with J2, J3 and J5 holding after a stop or
   drivers on by hand, from BARC (the Status tab, the door's
   `zero_joint jN`) or from the node's buttons (decision 8) (the owner,
   2026-11-30). With the CAN bus down a zero is refused: the central and
   BARC would not know it.
8. **The node's buttons** (the owner, 2026-11-30). **One** joint's button
   held 2 s sets that joint's zero, as today, **only with the arm disarmed
   and the CAN bus up** (it is how the initial zero calibration is done).
   Two or more buttons at once set nothing, and a log message says the
   combination ("Ex+Ey") is not valid, **except E1+E6 held 1 s**: it runs
   the fitted tool's **safe mode**, with the CAN bus up or down (down, the
   node does it alone).
9. **The tool's safe mode.** Each tool sheet may describe one (a position of
   its servos and outputs, or a designated protocol); BARC loads it into the
   node when the tool is fitted or the arm armed. On an emergency stop the
   tool's outputs do what the sheet's `on_estop` says: the AR4 gripper's
   servo **holds its place**, it does **not** open on a stop (the owner,
   2026-11-30). On a CAN loss it **holds its place** too (`on_can_loss`
   hold: it does not drop the part). E1+E6 then opens it (the safe mode of
   the gripper), with the arm disarmed and the bus up or down, to release
   the part before rearming.
10. **The mock stays.** The central builds in two variants from the same
    code: `hw` (the arm) and `mock` (no drivers, no CAN: it plays the ring
    and reports the samples as joint states, like `barc_link_mock` today).
    The mock is how BARC's side is tried without the arm, and the CI builds
    both.
11. **The CI approves the firmware**: both boards and both central variants
    build on every push, and the host unit tests pass.
12. **I²C speed is measured by the firmware**: the node times its reads of
    the six encoders and reports it (diagnostics frame), so the CAN rate is
    chosen from a measurement.

## Calibration: a mode of the final firmware

One firmware, not a separate calibration build: the same drivers, CAN and
step generator calibrate and work, so they cannot drift apart. The open-loop
mode with braking stays as the fallback, selectable (memory: the braking is
the setpoint generator, the PID the tracker).

What is calibrated, in this order:

| # | What | How | Where it ends |
|---|---|---|---|
| 1 | Encoder zeros vs the URDF | the zero button (BARC, or the node's button disarmed) at a known posture | node flash (J1–J3, J5, J6), central flash (J4 turns) |
| 2 | Real reductions | N motor turns commanded vs the joint encoder (J1–J3, J5) | central config |
| 3 | Backlash per joint and direction | J1–J3, J5: reversal tests against the joint encoder; J4 and J6 (motor-side encoder): measured from outside — the protocol is decided when we get there (owner) | central config, compensated on reversal |
| 4 | PID per joint | step / sweep tests streamed to the host, gains set by hand | central config; closed-loop mode selectable |
| 5 | Link lengths (URDF vs real) | a photo with a ruler, with some parts measured, if that is precise enough (~1–2 mm); otherwise studied further | BARC's URDF (not the firmware) |

The firmware runs the tests and streams the data; the analysis is done on
the host; the values are written to the board by hand (Configuration).

## Configuration

Both ways (the owner chose both):

- **Defaults compiled in**: `central/config/arm_default.h` (and the node's),
  versioned in git: reductions, directions, `DRV_CONN`, accelerations
  (STOP 90 %, emergency 100 %), timeouts (3 s), PID gains, backlash.
- **A console that writes the flash** without recompiling: `get`, `set`,
  `save`, `defaults`, `show`; the flash block has a layout version and a
  CRC, and a bad or older block falls back to the defaults and fails the
  arming checklist ("configuration") until saved again.
- **The console's port** (the owner, 2026-11-29): the board has a single
  USB (the CH343 on UART0). In **USB mode** micro-ROS owns it, so the
  console goes **through micro-ROS**: a pair of topics of the contract,
  lines in and lines out with fixed sizes (Stage 3), and a client in
  `tools/` (and later BARC). In **WiFi mode** the USB is free and the same
  console also answers on it as plain serial. One set of commands, two ways
  in; writing the flash is refused while the arm is armed.

## Stages

Each stage: written, built by the CI, host tests where there is logic,
documented (README of the folder, CHANGELOG of the board). Nothing is
flashed in this plan.

**Stage 0 — coherence (done in this session, before the agent).** The
contradictions found on 2026-11-29 corrected in `arm_interfaces` (comments),
ARCHITECTURE.md, ROADMAP.md, CHANGELOG.md; this plan written.

**Stage 1 — the skeleton and the CI.** `projects/barc/firmware/` as above;
ESP-IDF and the Pico SDK pinned (the versions the proven tests built with on
arthos-IX: read them there); a CI job that builds `central` (`hw`, `mock`)
and `node`, and runs `test/`. `tools/` copies `arm_interfaces` into the
micro-ROS build on every build, and the CI fails if the copy differs from
the package (the mock's copy fell behind before: it has no `Drives.msg`).
Done when: an empty `app_main` and an empty `main` build in the CI, tagged
nothing yet.

**Stage 2 — the central's link, and the mock in the repo.** `barc_link_mock`
(`~/pruebas/barc_link_mock`: `player.c`, `uros.c`) brought in as the
`mock` variant: same behaviour, same node name (`firmware_node` default
stays `/barc_link_mock` until BARC changes it on purpose). Both transports in
one build, chosen at boot (decision 6), with the connection protocol written
in `central/README.md`: the 10 s USB window, the WiFi access point
(`ArmNet`, agent `192.168.4.2:8888`, as `config/link.env`), the marriage, a
lost session looked for on the same port, what BARC sees in each case.
Host tests: the player's ring and braking. Done when: the mock variant
builds, and its README carries the measured-behaviour table only for what
was measured with this code (the old fixed-ramp rows go).

**Stage 3 — the contract, version 2.** In `arm_interfaces`, with BARC's side
in the same stage (`arm_control`, `system_watchdog`, `mode_manager`, GUI)
and `test_contract.py` updated on purpose:
- `CONTRACT_VERSION`; `FirmwareInfo` (board, version, contract version,
  transport), latched at session start; BARC checks it before arming.
- `Drives` per driver (a mask), accepted only at rest; `ExecStatus` reports
  the drivers' state per driver, not one `energised`.
- `ExecStatus.stop` gains the link sources (host silent, CAN silent) as bits.
- The arming checklist: a bitmask of named checks in `ExecStatus` (or its
  own message), the failing ones shown in BARC.
- `ArmFault` moved from `barc_interfaces` into `arm_interfaces`, with fixed
  sizes (no `std_msgs/Header`, no unbounded strings), so the firmware
  depends on this package only.
- The console over micro-ROS (`~/console_in`, `~/console_out`: one line
  each, fixed-size), for USB mode (Configuration).
- Set zero per joint (with BARC's confirmation dialog), and the tool's
  outputs, servo pulses and safe mode (today "to come" in
  `docs/en/packages/barc_tool_manager.md`).
- The mock implements version 2 (it is the reference).
Done when: BARC's tests and the contract test pass, and the mock builds.

**Stage 4 — the CAN protocol and the node.** `common/can_protocol.h` and
`CAN_PROTOCOL.md`: one node for the six encoders, the six angles packed in
two frames with a sequence counter, the tilt, the diagnostics (with the
I²C timing, decision 12), events, the tool's outputs and servo, the safe
mode, the zero; bus speed chosen by measurement (250 kbps today; the
SN65HVD230 and the MCP2515 take 1 Mbps). This replaces the two incompatible
schemes (`nodo_brazo`'s single node and `test_bench`'s node per joint, where
`0x10` means different things). The node's final firmware from `nodo_brazo`:
buttons and E1+E6, bus up or down (decision 8), the safe mode (decision 9),
outputs safe on CAN loss and on a stop as the sheet says. Host tests:
pack/unpack.
Done when: `node` builds and `CAN_PROTOCOL_VERSION` is 1.

**Stage 5 — the central drives the arm (open loop).** The `hw` variant: the
step generator of `t2_lazo_abierto` (MCPWM per connector, exact ramp, ns
timing), `DRV_CONN`, J4's exact reduction; the player of Stage 2 feeding it;
boot with the 595 "all disabled"; `Drives` per driver; the emergency stop of
decision 4; the STOP button; the 3 s silences; the arming checklist;
encoders from CAN to `/joint_states` (J4 through its turn count in flash);
`ArmFault`. Host tests: the emergency braking, the checklist.
Done when: `hw` builds; this is `central-v0.x` ready for the first flash.

**Stage 6 — configuration and console.** Decision "Configuration": the
compiled defaults, the flash block (layout version, CRC), the console and
its host client in `tools/`; over micro-ROS in USB mode, also plain serial
in WiFi mode (Configuration).

**Stage 7 — calibration and closed loop.** The calibration table above, rows
1–4: the tests in the firmware, the data streamed, the analysis scripts in
`tools/`; the PID per joint, closed loop selectable, open loop with braking
kept. Row 5 is BARC's (the URDF), studied on its own.

**Later — OTA over WiFi**, an extra (decision in the header).

## How the agent works

- Branch `firmware`, off `main`. Commits on the branch only, each message
  ending with BARC's `Co-Authored-By` line. Merged to `main` only when the
  owner asks.
- Write, build, test on the host. **Never flash a board** and never touch a
  serial port in this plan.
- Code and comments in English; texts for the operator may be Spanish.
- Every option and alternative written in the folder's `.md`.
- The repo is private; nothing is published.
- Report at the end of each stage in the async channel
  (`~/claudio_ws/desarrollo_barc_asincrono/COMMON.md`), and stop for the
  owner's review after Stages 1, 3 and 5.

## Open questions

1. The bus speed and the encoder rate: measured in Stage 4 (decision 12).
2. J4's and J6's backlash protocol: when we get there (owner). **Answered
   2026-12-01:** the link's level (or a point's offset and its lever) measured
   by hand at each dwell of the backlash test (central/README.md).
