> Spanish version: [../../es/firmware/first_flash.md](../../es/firmware/first_flash.md)
> Both files have the same structure; change them together.

# First flash and calibration

The procedure for flashing the arm's two boards and calibrating the arm: the
zeros, the directions and encoder signs, the reductions, the backlash and the
PID. The boards are described in [overview.md](overview.md),
[node.md](node.md) and [central.md](central.md); the CAN protocol between them
in [can_protocol.md](can_protocol.md). Paths below are from
`projects/barc/firmware/` unless they start with `projects/`.

**An operator is present for every step that powers a motor, with the STOP
button at hand.** Start every motion small (2 to 5 degrees) and on one joint.

## Rules that hold throughout

- **One BARC at a time.** In USB mode BARC's micro-ROS agent holds
  `/dev/ttyACM0`. `central/flash.sh` refuses when another process holds the
  port (`... is in use (BARC's micro-ROS agent?): bring BARC down first`).
  Bring BARC down with `projects/barc/scripts/stop.sh` before flashing, and
  after each change bring it down and start it again; do not restart nodes one
  by one.
- **BARC decides, the board obeys.** The board refuses only for physical
  reasons, and says why: the arm moving, a stop, the CAN link down, an encoder
  not reading, the flash. With no master (the host silent for 3 s), the central
  decides on its own: a silent stop.
- **Energised is not armed.** Turning the drivers on by hand in BARC (Status
  tab, Advanced, Drivers; even `Energise all`) leaves the arm DISARMED. Only
  arming (the checklist, then HOME) arms it. To the board, every driver on
  looks the same.
- **Write down what was measured.** Put each value, how it was measured and the
  console's `show config` at the end into
  `calibration/<date>.md`. The board's flash is the configuration; the file is
  the record.

The safety statements of this page, and the code that confirms each, are:

| Statement | Confirmed in |
|---|---|
| The drivers are disabled at boot, before anything else | `central/main/main.c` (`app_main` calls `arm_hw_boot` first), `arm_hw.c` (`arm_hw_boot`), `hw_enables.c` (`hw_enables_init` applies mask 0; `EN_LEVEL_DISABLED` is high) |
| The STOP button is wired by its normally closed contact: pressed or a broken wire reads high on GPIO27 and is a stop | `central/main/hw_stop_button.c` (`STOP_PRESSED_LEVEL` 1, pull-up, `hw_stop_button_pressed`) |
| The console says `STOP button pressed` and `STOP button released` | `arm_hw.c` (`control_tick`) |
| A joint more than 5 degrees from its order for 200 ms stops the arm silently (`STOP_FOLLOWING`), only for joints with their driver on, their encoder reading and every zero saved | `central/config/arm_default.h` (`ARM_FOLLOWING_LIMIT_DEG`, `ARM_FOLLOWING_TIME_MS`), `following.c` (`following_tick`), `arm_hw.c` (`control_tick`) |
| Releasing the stop in BARC clears that stop | `arm_hw.c` (`arm_hw_host_released`) |
| `save` is refused only while the arm moves (or when the staged configuration is not valid) | `arm_hw.c` (`arm_hw_may_write_flash`), `console.c` (`cmd_save`) |
| `cal` is refused unless every driver is on, the arm at rest, no stop, and that encoder reading | `arm_hw.c` (`arm_hw_cal`) |
| The central refuses a zero for no such joint, the arm moving, the link down, or the encoder not reading | `arm_hw.c` (`arm_hw_zero`) |
| The node refuses a zero by command for no such joint, the link not up, or the encoder not reading; by button, for the link not up or the arm moving (or the encoder not reading) | `node/node_main.cpp` (`cmd_zero`, `zero_set`), `node/node_buttons.c` |
| The host silent for 3 s with a driver on, or the CAN link down with a driver on, is a silent stop that cuts no driver | `central/main/drives.c` (`drives_host_silent`, `DRIVES_HOST_SILENCE_US`), `arm_hw.c` (`control_tick`) |
| Turning a driver on, by arming or by hand, is refused while the checklist fails | `central/main/arm_checks.c` (`arm_checks`), `drives.c` (`drives_order`) |
| Energised by hand is not armed | `barc_arm_control/zero_and_mode.py` (`_mode_refused`), the GUI's text of `Energise all` (`barc_gui/src/texts.cpp`, `drv_all_help`) |

## 0. Build

```bash
bash central/build.sh hw
bash node/build.sh
bash test/run.sh
```

`central/build.sh` loads ESP-IDF itself when `idf.py` is not on the PATH
(`$IDF_PATH` or `~/esp/esp-idf`); the version is the one in `toolchains.env`.
`test/run.sh` runs the 16 host tests.

## 1. The node (RP2040)

1. The arm disarmed. A node that already runs this firmware needs nothing
   special: `node/flash.sh` reboots it into BOOTSEL by opening its USB serial
   port at 1200 baud. The first time, or for a node that does not answer: hold
   its BOOTSEL button, plug its USB in, release.
2. `bash node/flash.sh`. It uses `picotool` when one that reaches the board is
   installed; otherwise it copies the UF2 onto the `RPI-RP2` drive the board
   shows. It does not rebuild.
3. Its USB serial port (`/dev/serial/by-id/usb-Raspberry_Pi_Pico_*`) prints, once
   the boot has waited for the console: `# barc_node ...`, `MCP2515 OK`, the
   zeros read from flash (`zeros in flash: J1..J6 0x..`, or `no zeros in flash:
   the raw angle is sent`), the TCA9548A, the MPU6050, and one line per
   encoder (`J1: ok, zero saved`, `no zero`, `not answering`, `MAGNET OUT OF
   RANGE`). Without the central it also reports `link with the central DOWN: the
   tool in its CAN-loss state`: expected.

## 2. The central (ESP32-P4), motor power off

Disconnect the drivers' supply: logic power only. The 74HC595 powers up with
random outputs, and the firmware loads "all disabled" first; this step checks it.

1. `bash central/flash.sh hw` (port `/dev/ttyACM0` by default, the board's CH343
   bridge; a port as the second argument). It does not rebuild, and refuses
   when no build exists.
2. The log is on the chip's own USB (USB-Serial-JTAG). Check:
   - `configuration: the defaults (nothing saved yet)` on a board with no
     saved configuration;
   - `control task every 2000 us; CAN protocol 1; stop button released`. The
     button is read as pressed until it has read released for 50 ms, so the
     line may say `PRESSED` and be followed by `STOP button released` a moment
     later;
   - with the button released, no `STOP button pressed` line. Press it: `STOP
     button pressed`; release it: `STOP button released`. If it reads pressed
     with the button released, the button is not wired by its normally closed
     contact: stop, and fix the wiring.
3. The drivers' ENABLE LEDs are all red (disabled; EN high is disabled, as the
   comment of `hw_enables.c` says) right after boot.
4. `CAN link with the node up` within a second or two of both boards being on.

## 3. BARC on the real arm, still no motor power

1. `projects/barc/scripts/launch_barc.sh --port usb` (or the GUI's port
   selector). The board looks for the agent on USB for its 10 s window
   (`CONFIG_BARC_USB_WINDOW_MS`); if it went to WiFi, reset the board
   (`projects/barc/scripts/reset_p4.sh usb`).
2. Status tab: the firmware is `hw` and the contract is 3. The failing checks of
   the arming checklist are listed; at this point only what is really missing.
   `/arm_fault` is NONE, or says which.
3. Each encoder's angle changes when its joint is moved by hand (motor power
   off). Note each one's way against the URDF's positive way.
4. Set `tilt_warn` and `tilt_critical` (degrees; past the first the arm halts and
   arming is refused, past the second it is tipping) when the arm stands where it
   will work.
5. The console: `tools/arm_console.py` (over micro-ROS, with the agent running and
   `arm_interfaces` sourced): `help`, `help keys`, `show config`.

## 4. Zeros

The arm in the known posture of the URDF's zero. From BARC's Status tab, `Set
zero` per joint (`Fijar cero`; it asks "are you sure?"), with the arm at rest,
armed or not: armed, jog each joint to the posture and set its zero while the arm
holds it. Or hold the node's button of that joint for 2 s: the node refuses it
only with the link down or while the arm moves. The central restarts that
joint's turn count with the new zero (J4's turns too). Write the posture used
into the record.

## 5. Motor power on: directions and encoder signs

With the STOP button at hand.

1. Drivers by hand, one at a time (Status tab, Advanced, Drivers): each joint
   holds. Each is refused while a check of the arming checklist fails.
   `Energise all` holds the pose without arming.
2. Arm (the checklist, then HOME). If HOME goes the wrong way on a joint,
   press STOP: that joint's `direction` is wrong.
3. Per joint, a tiny step, recorded:
   `tools/arm_console.py --record dirN.txt "cal step N 2"`.
   - It moves against the URDF's positive way: `set direction.N -1`.
   - It moves the right way but `meas` goes the other way: `set encoder_sign.N -1`.
   - A joint that does not follow its order stops the arm silently
     (`STOP_FOLLOWING`, 5 degrees for 200 ms): expected while a sign is wrong.
     Release the stop (`Release stop`, `Liberar paro`), fix the sign, arm again.
   - `save` applies what `set` staged (refused only while the arm moves), then
     the next joint.

## 6. Reductions: J1, J2, J3, J5

`tools/arm_console.py --record redN.txt "cal reduction N 30"` moves the joint 30
degrees out and back. `tools/cal_analyze.py redN.txt` prints `set reduction.N ...`;
apply it and `save`.

J4 and J6 have their encoder on the motor (`ARM_ENCODER_ON_MOTOR`): the test runs
there but cannot see the gearbox, only whether the motor turns what the steps
say (lost steps, `steps_per_rev`). Their reductions stay as configured.

## 7. Backlash

- J1, J2, J3, J5: `cal backlash N 5 3` (5 degrees, 3 repetitions), recorded as
  above; then `cal_analyze.py` gives `set backlash_up.N` and `set
  backlash_down.N`; apply them and `save`.
- J4, J6: the encoder is on the motor and cannot see the backlash, so the test
  waits at each dwell for a measurement of the link after the joint, taken with
  the joint's axis horizontal and the same way every time. Run `cal backlash N 5
  3` with `--record`: at each dwell the recorder asks for the link's level from
  an inclinometer, in degrees, positive the joint's positive way, or `mm
  <offset> <lever>` (a point's displacement and its distance to the axis, in
  millimetres). A test that waits more than 5 minutes for a measurement gives
  up. `cal_analyze.py file [--expected DEG]`.

## 8. The PID, then the closed loop

Per joint, in open loop first: `cal step N 5` and `cal sweep N 2 0.2 3 20` (2
degrees, 0.2 to 3 Hz, over 20 s). `cal_analyze.py` reports the step's rise time,
overshoot, settling time and steady error, and the sweep's gain and phase lag,
with hints for the gains, not computed gains. Set `pid_kp`, `pid_ki` and
`pid_kd` (`pid_kp` is in rad/s per rad), then close the loop on that joint
(BARC's Status tab, Advanced, `Control mode`, or `set closed_loop.N 1`) and step
again. A closed joint shows `closed loop` (`lazo cerrado`) beside its encoder;
`closed (running open)` (`cerrado (en abierto)`) means its encoder does not read
or the node does not report every zero saved.

## 9. Close

Put `show config` into the record in `calibration/`, bring BARC down
(`projects/barc/scripts/stop.sh`), and note what was changed and why.

## When something is off

| Seen | Likely | Where |
|---|---|---|
| `show` prints `checks 0x20` (`CHECK_CONFIG`) | a damaged or older flash block; the boot log said `arming refused until one is saved` | `save` once |
| `CHECK_CAN` or `CHECK_NODE` | the node off, another CAN protocol version, the bus | the node's console; [can_protocol.md](can_protocol.md) |
| `CHECK_ENCODERS` | an encoder does not read: a magnet or the I2C bus | the node's console; `/arm_fault` names the joint |
| `CHECK_TILT` | the base not level, `tilt_warn` too low, or the MPU6050 not reading | `tilt_warn` |
| `cal ... refused` | the answer says which: `every driver must be on, the arm at rest and no stop`, `J<n>'s encoder does not read`, a parameter out of range, or the usage line | the answer |

Everything the board can be asked is in [central.md](central.md).
