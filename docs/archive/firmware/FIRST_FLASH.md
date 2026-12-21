# First flash and calibration

The procedure for whoever flashes the arm's two boards for the first time
and calibrates it (PLAN.md, "Calibration", rows 1–4). Written 2026-12-01,
when nothing had been flashed yet: firmware `central-v0.1.0` /
`node-v0.1.0`, contract 3, CAN protocol 1, configuration layout 2, branch
`firmware`.

**The owner is present for every step that powers a motor, and says go
before each motion.** Keep the STOP button at hand. Start every motion
small (2–5°) and on one joint.

## Rules that still hold

- **One BARC at a time.** Check with
  `ps -eo args | grep "[l]aunch_barc" | grep -v -- --none` (in a script,
  never a pkill/pgrep pattern on an ssh line) and bring it down with
  `projects/barc/scripts/stop.sh` before flashing: BARC's micro-ROS agent
  holds `/dev/ttyACM0` while connected over USB. Bring it down after each
  change; never restart nodes one by one.
- **Master-slave** (the owner): BARC decides, the board obeys and refuses
  only for physical reasons, saying why (moving, a stop, CAN down, an
  encoder not reading, the flash). With no master (host or CAN silent 3 s)
  the board decides: a silent stop.
- **Energised is not armed**, in BARC: drivers by hand (Status → Advanced),
  even all six, leave the arm DISABLED; only "Armar"/"Rearmar" (checklist,
  HOME) arms. To the board every driver on looks the same.
- Nothing is published (USACH). Commits on `firmware`, ending with the
  Co-Authored-By line; merge to `main` only when the owner asks.
- Write what was measured into `firmware/calibration/<date>.md` (create
  the folder): each value, how it was measured, and the console's
  `show config` at the end. The board's flash is the configuration;
  the file is the record.

## 0. Build

```
. ~/esp/esp-idf/export.sh          # ESP-IDF v5.3.5 (toolchains.env)
projects/barc/firmware/central/build.sh hw
projects/barc/firmware/node/build.sh
bash projects/barc/firmware/test/run.sh      # 16 host tests
```

## 1. The node (RP2040)

1. The arm disarmed. A node already running this firmware needs nothing:
   `flash.sh` reboots it into BOOTSEL (its port at 1200 baud). The first
   time, or a node that does not answer: hold its BOOTSEL, plug its USB,
   release.
2. `projects/barc/firmware/node/flash.sh` (copies the UF2 onto the RPI-RP2
   drive; picotool only if built with USB support).
3. Its USB console (`/dev/ttyACM*` of the Pico, 115200) prints the boot:
   the six AS5600 through the TCA9548A, the MPU6050, the zeros read from
   flash (nodo_brazo's layout: calibrated zeros carry over), the MCP2515.
   Without the central it reports the link down and the tool in its CAN-loss
   state: expected.

## 2. The central (ESP32-P4), MOTOR POWER OFF

The drivers' supply disconnected (logic only). The 74HC595 powers up
random: the firmware loads "all disabled" first; this is what is checked.

1. `projects/barc/firmware/central/flash.sh hw` (port `/dev/ttyACM0` by
   default; the CH343, 1a86:55d3).
2. The logs are on the chip's own USB (USB-Serial-JTAG). Check:
   `configuration: the defaults (nothing saved yet)`, the control task
   started, `stop button released` — **the STOP button is wired by its
   normally closed contact** (pressed or a broken wire = GPIO27 high =
   stop): press it and see `STOP button pressed`; if it reads pressed with
   the button released, the wiring is not NC: stop and tell the owner.
3. The drivers' ENABLE LEDs all red (disabled) right after boot.
4. `CAN link with the node up` within a second or two of both being on.

## 3. BARC on the real arm (still no motor power)

1. `projects/barc/scripts/launch_barc.sh --port usb` (or the GUI's port
   selector). It looks for the agent on USB for the board's 10 s window;
   reset the board (`scripts/reset_p4.sh usb`) if it went to WiFi.
2. Status tab: the firmware is `hw`, contract 3; the arming checklist's
   failing checks are listed (expected now: none but what is really
   missing). `/arm_fault` NONE, or which.
3. The encoders' angles move when each joint is moved by hand (motor power
   off). Note each one's way against the URDF's positive way.
4. The tilt: `tools/arm_console.py show`; set `tilt_warn` / `tilt_critical`
   when the arm stands where it will work (they were not measured).
5. The console: `tools/arm_console.py` (micro-ROS) — `help`, `help keys`,
   `show config`.

## 4. Zeros (calibration row 1)

The arm in the known posture of the URDF's zero. From BARC's Status tab,
"Fijar cero" per joint (asks "are you sure?"), at rest armed or not (the
owner, 2026-12-08): armed, jog each joint to the posture and set its zero
while the arm holds it. Or the node's button of that joint held 2 s (only
disarmed). J4's zero also resets its motor-turn count. Write the
posture used into the record.

## 5. Motor power on, directions and encoder signs

With the owner, STOP at hand.

1. Drivers by hand, one at a time (Status → Advanced): each joint holds.
   "Energizar todos" holds the pose without arming.
2. Arm ("Armar": checklist, HOME). If HOME goes the wrong way on a joint,
   STOP: its `direction` is wrong.
3. Per joint, a tiny step: `tools/arm_console.py --record dirN.txt "cal step N 2"`.
   - It moves the wrong way (against the URDF's positive): `set direction.N -1`.
     t2_lazo_abierto inverted J3 and J6: those two are the likely ones.
   - It moves the right way but `meas` goes the other way: `set encoder_sign.N -1`.
   - A joint that does not follow stops the arm silently (`STOP_FOLLOWING`,
     5° for 200 ms): expected while a sign is wrong. Release ("Liberar paro"),
     fix, rearm.
   - `save` (refused only while moving), then the next joint.

## 6. Reductions (row 2) — J1, J2, J3, J5

`arm_console.py --record redN.txt "cal reduction N 30"` (30° out and back),
then `tools/cal_analyze.py redN.txt` prints `set reduction.N …`; apply,
`save`. J4 and J6 have their encoder on the motor: the test runs there but
cannot see the gearbox, only whether the motor turns what the steps say
(lost steps); their reductions stay as configured (J4's PG27 is exactly
26 + 103/121).

## 7. Backlash (row 3)

- J1, J2, J3, J5: `cal backlash N 5 3`, then `cal_analyze.py` →
  `set backlash_up.N`, `set backlash_down.N`, `save`.
- J4, J6 (the owner's method): their axis horizontal (J4: forearm level,
  measure the wrist; J6: the flange or the tool). `cal backlash N 5 3` with
  `--record`: at each dwell the recorder asks for the link's level from an
  inclinometer, in degrees, positive the joint's positive way — or
  `mm <offset> <lever>` (a point's displacement and its measured distance to
  the axis). `cal_analyze.py file [--expected DEG]`.

## 8. The PID (row 4), then the closed loop

Per joint, open loop first: `cal step N 5` and `cal sweep N 2 0.2 3 20`;
`cal_analyze.py` gives rise, overshoot, settling, steady error, gain and lag
— and hints, not computed gains. Set `pid_kp`/`pid_ki`/`pid_kd` (kp is
rad/s per rad), then close the loop on that joint (BARC → Status → Advanced
→ "Modo de control", or `set closed_loop.N 1`), and step again. A joint
closed shows "lazo cerrado" beside its encoder; "cerrado (en abierto)" means
its encoder does not read or it has no zero.

## 9. Close

`show config` into the record, commit it, bring BARC down (`stop.sh`), and
report in `~/claudio_ws/desarrollo_barc_asincrono/COMMON.md`.

## When something is off

| Seen | Likely | Where |
|---|---|---|
| `checks` shows CHECK_CONFIG | a damaged or older flash block | `save` once |
| CHECK_CAN / CHECK_NODE | the node off, another CAN protocol, the bus | node console; `common/CAN_PROTOCOL.md` |
| CHECK_ENCODERS | a magnet or the I2C bus | node console, `/arm_fault` joint |
| CHECK_TILT | the base not level, or the limits | `tilt_warn` |
| a joint vibrates or buzzes | steps too fast, or a wrong reduction | `max_vel`, `reduction` |
| `cal ... refused` | not armed with every driver on, moving, a stop, the encoder | the refusal says which |

Everything the board can be asked is in `central/README.md` ("The hw
variant", "Master and slave", "The configuration and the console", "The
closed loop and the calibration").
