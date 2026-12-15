# The probe tower on the bench: firmware and real measurements

A guide for the agent (on arthos-IX) who brings the real probe tower into
service once it is printed and assembled. Each step gives the method, the
design value, and the file the measured value goes into. Until these are
done the package runs on the **CAD's numbers** (`config/probe.yaml`,
`probe_tower/tower.py`, `make_tip_tool`'s `TIP_LEN_MM`), in the simulator
as well.

Read first: this project's `README.md` (topics, protocol, parameters, how it
is built and put into BARC) and the async channel's `COMMON.md` (who uses
which branch, one BARC at a time). Paths here are from `projects/probe_tower/`;
`config/probe.yaml` and `probe_tower/tower.py` are in the package,
`ros2_ws/src/probe_tower/`.

## Who does what

| | The owner (Ignacio) | The agent |
|---|---|---|
| Flashing a board | **yes** | **never**, not even when it looks harmless |
| Opening a serial port (`/dev/ttyACM*`, `/dev/ttyUSB*`, `/dev/serial/by-id/*`): a monitor, `cat`, `stty`, `screen`, or `probe_node` in `serial` mode | **yes** | **never** |
| Compiling the sketch (it touches no port) | yes | yes |
| `ros2 topic echo`/`hz`, reading `/probe/status`, `ls /dev/serial/by-id/` | yes | yes |
| Pressing the discs, holding the gauge, reading the caliper | yes | asks, and writes down what the owner reads |
| Editing `probe.yaml`, `tower.py`, running `make_tip_tool`, tests, commits on a branch | | yes |

So the agent says what to do, the owner does the physical part and starts
the node, and the agent reads the topics and records. The arm stays off
for everything here except the last section, and the last section moves the
arm only through BARC, with the owner at the controls.

## 1. The firmware

One sketch for every board: `firmware/probe_tower/probe_tower.ino`. The board
is chosen when compiling; nothing in it is edited to change board.

| | Arduino Uno | ESP32-S3 | ESP32 (classic) |
|---|---|---|---|
| FQBN | `arduino:avr:uno` | `esp32:esp32:esp32s3:CDCOnBoot=cdc` | `esp32:esp32:esp32` (PlatformIO: `board = esp32dev`) |
| X / Y / Z | D2 / D3 / D4 | GPIO4 / GPIO5 / GPIO6 | GPIO18 / GPIO19 / GPIO21 |
| modules' VCC | 5 V | **3V3**: the S3's pins are not 5 V tolerant | 3V3, or 5 V only if SIG measures ≤ 3.3 V released |
| USB | its USB-serial chip, 115200 baud | native USB; in the IDE **Tools > USB CDC On Boot: Enabled** | its USB-serial chip, 115200 baud |

**The tower's board, 2026-12-11** (flashed and tested by the agent at the
owner's request): a classic ESP32 (ESP32-D0WD-V3) with a CP2102, on a
carrier board giving the modules 5 V and 3.3 V signals. arduino-cli is not
on arthos-IX; PlatformIO is (`/usr/local/bin/pio`, platform `espressif32`
installed), with a throw-away project outside the repo:

```ini
[platformio]
src_dir = <repo>/projects/probe_tower/firmware/probe_tower
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
upload_port = /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
upload_speed = 115200
```

`upload_speed = 115200`: at PlatformIO's default 460800 the upload failed
("Unable to verify flash chip connection"); one 115200 upload also stopped
halfway and went through on the second try. Measured on this board:

- `active_level` **low** on X, Y and Z (each switch only moves its own bit,
  one clean edge per press and per release, no bounce counted).
- Every few minutes an 84-byte burst of `0xFF` arrives on the link: line
  noise, not a reset (the board's clock and edge counter carry on). The
  checksum drops it. Keep the USB cable short and away from the motor
  cables.
- After the board is plugged in, the first open of the port can bring up to
  ~35 kB of duplicated lines in the first 0.5 s (the tty starts with echo
  on); then the link is steady at 20 states/s. The node discards the bad
  lines and trusts nothing before a good hello.

Each switch module's connector carries VCC, GND and SIG; SIG goes to the
pin, which has the internal pull-up (an unplugged switch reads high). Which
switch is which: X is the disc that faces the arm (pressed towards +x), Y
the one on the left side (pressed towards -y), Z the top one (pressed
down). Label the cables before closing the tower.

**Compiling** (the agent may, to check the sketch). arduino-cli is not
installed on arthos-IX (2026-12-04): it is on the owner's Windows PC, inside
the Arduino IDE. With arduino-cli, from the package's folder:

```bash
arduino-cli compile --fqbn arduino:avr:uno firmware/probe_tower
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc firmware/probe_tower
```

Both compiled with no warnings on 2026-12-04 (the Arduino IDE's arduino-cli on Windows).
Installing arduino-cli on arthos-IX is the owner's call: ask, do not install.

**Flashing: the owner.** Arduino IDE: open `probe_tower.ino`, pick the board
(and for the S3 set USB CDC On Boot: Enabled), pick its port, Upload. Or
`arduino-cli upload -p <port> --fqbn <fqbn> firmware/probe_tower`. Then, in
the IDE's Serial Monitor at 115200, the board answers `?` with
`BARC-PROBE 1 uno 3*HH` (or `esp32s3`, `esp32`) and sends `S ...` lines every
50 ms. **Close the monitor** before starting the node: only one program
can hold the port.

If the board is flashed with a new version of the sketch, the protocol's
version must still be the node's (`VERSION = 1` in both; a test reads the
sketch). The node refuses a different one and says so in `/probe/status`.

## 2. The node on the real board (the owner starts it)

```bash
ls /dev/serial/by-id/                       # the agent may list it
ros2 launch probe_tower probe.launch.py port:=/dev/serial/by-id/usb-...   # the owner
```

The agent then reads:

```bash
ros2 topic echo --once /probe/status        # the board and protocol it is connected to
ros2 topic hz /probe/ok                     # ~20 Hz
ros2 topic echo /probe/x                    # and y, z
```

**`active_level`** (design: `high`; measured on the tower 2026-12-11: `low`, now the default). With nothing pressed, `/probe/x`, `y`
and `z` must read false. If they read true, the modules are wired the other
way: the launch gets `active_level:=low`, and that goes into
`config/probe.yaml`. Then the owner presses each disc by hand, one at a
time: only its own topic turns true, and `/probe/contact` with it. A
swapped cable shows here: fix the cable, not the names.

**The link.** The owner pulls the USB cable: `/probe/ok` false within
0.5 s, the switches stop publishing, `/probe/status` says why. Plugged back
in, it reconnects on its own.

## 3. The printed tower against the CAD

With a caliper. Design values from `generar_palpador.py` (in the owner's
`Impresiones 3d/Palpador` folder; a copy on arthos-IX in
`~/Documents/Impresiones_3d/Palpador/`). Tolerance: ±0.3 mm is printing as
usual; more than that on a value marked * changes the faces (step 4).

| What | Design |
|---|---|
| Head, x and y | 70.0 × 70.0 |
| * Table to the head's top face (the tower standing, foot on the table) | 120.0 |
| Foot | 90 × 90 × 6 (ears apart) |
| Column | 40 × 40 |
| Disc diameter, thickness | 18.0, 3.0 |
| Tip: total length (block's bottom to the ball's end) | 44.1 |
| Tip: block (along the tip) × across × deep | 20 × 10 × 12 |
| Tip: ball diameter | 3.0 |

## 4. The discs' faces at rest (the preload)

What the simulated probe and the calibration analysis use: where each
released disc's contact face is. The lever presses each plunger out with a
designed preload of 0.4 mm, and the switch's lever position at rest is the
part the CAD could only take from the module's STEP: measure it.

For each disc, at rest (nothing pressing):

- **Protrusion**: from the head's face to the disc's face, the caliper's
  depth rod. Design **4.8 mm** for X (from the -x face), Y (from the +y
  face) and Z (from the top face).
- **Centre**: the disc's centre from two edges of the head. Design, in the
  tower's frame (origin at the foot's centre on the table, x away from the
  arm, z up; the head spans ±35 in x and y and z 60 to 120):
  X at y = -21.0, z = 100.0; Y at x = -5.0, z = 100.0; Z at x = -21.0,
  y = -5.0.

Into `config/probe.yaml` (`face_x`, `face_y`, `face_z`: x, y, z of the face's
centre, then the press direction, which does not change) **and** the same
numbers in `probe_tower/tower.py` (`FACES`): `test_tower.py` keeps both
equal. Example, X protruding 5.1 instead of 4.8: `face_x: [-40.1, -21.0,
100.0, 1.0, 0.0, 0.0]`.

## 5. Trip, release and overtravel

How far a disc goes in before its switch trips, where it releases, and where
it stops on the head's flange. Design: trip 0.5, release 0.3, overtravel
1.8 mm. The method, per disc, with the node running (step 2):

1. The tower clamped to the bench. A dial gauge on a stand (or the caliper's
   depth rod) on the disc's face, zeroed at rest.
2. The owner pushes the disc in slowly, by the gauge's stem or a screw,
   reading the gauge aloud or in the chat; the agent watches
   `ros2 topic echo /probe/x` and says the moment it turns true: that
   reading is **trip**.
3. Pushed on to the stop: **overtravel** (the gauge where it no longer
   moves).
4. Back out slowly: where the topic turns false is **release**.
5. Ten times per disc. Write down every reading: the mean goes into the
   yaml, the spread (max - min) is the switch's repeatability, which bounds
   what the calibration can resolve. A spread over 0.05 mm is worth
   reporting to the owner before going on.

Into `config/probe.yaml`: `trip_mm`, `release_mm`, `overtravel_mm` (one set
for the three: take the worst, the largest trip and the smallest
overtravel). If one disc is very different from the others, tell the owner:
it is a mounting problem, not a number to average.

## 6. The tip in the gripper

The tool `ar4_gripper_tip` is the gripper with its TCP at the end of the
tip's ball: the gripper's TCP (the pads' centre, x = 56.2 mm on the
flange) plus `tip_mm`, from the centre of the tip's block to the ball's
end. Design **34.1 mm** (made with it on 2026-12-04).

- Measure the printed tip: total length L (block's bottom to the ball's
  end) and the block's length B along the tip. `tip_mm = L - B/2`.
- The jaws hold the block **pushed against the bar at the bottom of the
  jaws**, the tip along +x (straight out of the flange): a stop, so it is the
  same every time (until 2026-12-14 it was "centred on the pads", by eye; it
  ended up against the bar anyway, 2.4 mm from where the tool said). A block
  held 2 mm off moves the TCP 2 mm, and nothing else in this method sees it.
- With the tip in the jaws, measure from the flange's face to the ball's
  end, along the tip: that length minus the gripper's TCP (56.2) is
  `tip_mm`. It holds the gripper's own TCP and how the block sits, which the
  tip's length alone does not.
- Make the tool again with the measured value (a `.bak` of the old one is
  kept):

```bash
ros2 run probe_tower make_tip_tool --tip-mm 33.9
```

It is made from the library's `ar4_gripper` as it is then: if the gripper
is recalibrated, run it again. Then put the measured value in
`TIP_LEN_MM` (`probe_tower/tip_tool.py`), so a library made from scratch
gets it too.

The touch calibration itself will refine where the tip really is (that is
part of its analysis): this measurement only has to be good to a few tenths
so the first touches are where they are expected.

## 7. The template and the tower on it

- The template printed at 100 %: its 100 mm bar measures 100.0 (±0.5).
  Otherwise reprint it; do not correct numbers for a wrong print.
- The sheet butts against the arm base's front face, centred on it (the
  "esquina de la base" marks at the base's corners). J1's axis is 81.4 mm
  behind that face.
- Between the printed centres: C to I and C to D 126.5 mm, I to D 240.0 mm.
- The tower's foot in its outline at the position used, clamped by its ears.
- The table is the plane the arm's base stands on: `table_z_mm: 0`. If the
  template is on something else (a board), its thickness is `table_z_mm`.

Positions go into `position_C`, `position_I`, `position_D` (yaml) and
`POSITIONS` (`tower.py`) only if the template turned out to be somewhere
else than drawn; normally they stay.

## 8. Writing it down

- The numbers in `config/probe.yaml` and `probe_tower/tower.py`, with a
  comment: `# measured 20YY-MM-DD (REAL_MEASUREMENTS.md)`.
- The readings themselves (all ten per disc, the caliper values) in a table
  at the end of this file, under "Measured", dated.
- `colcon test` in `ros2_ws` (with `ROS_DOMAIN_ID` of your
  own if another session has the simulator up), then a commit on the branch
  the async channel gives you, and an entry in your channel file.
- The simulator then uses the real numbers too (`mode:=simulated` reads the
  same yaml), so a routine tried in Gazebo touches where the real tower is.

## 9. First touch with the arm (the owner at the controls)

Only after 1 to 8, with `barc_data/` installed into BARC
(`scripts/install_into_barc.sh`), the tool `ar4_gripper_tip` fitted, and the
tip in the jaws. BARC is the master: the agent does not move the arm from
outside it.

- First in the simulator: world `probe_calibration.sdf` (the tower at C),
  the node with `mode:=simulated position:=C`, the routine's guarded
  approach watching `/probe/ok` (README, "A guarded approach must also
  watch `ok`").
- The routine is `probe_tower_z` (`barc_data/routines/`, README,
  "Touches"), in BARC's library once installed. It already fails on its own when Z trips
  more than 2 mm from where it should. In Gazebo the slow touch came out
  +0.09 to +0.16 mm (the simulated pipeline's latency).
- Then on the real arm, the same routine at a slow speed, the owner with the
  stop at hand. If the switch does not trip where expected (more than 2 mm
  off), stop and go back over steps 4 and 6 before anything else.
- The node writes every touch to `~/.local/share/barc/probe/touches_*.csv`
  (the arm's TCP and joints against the disc's trip plane);
  `ros2 run probe_tower probe_touch_report` sums them up. Keep the files of
  the first real session: they are the data the corrections are made from.
  Put the file's name and the report under "Measured".
- Reading `error_mm`: it has a sign. Negative, the disc tripped before
  where the arm thought (the arm says the tip was higher); positive, after
  (the arm says it went deeper). In Gazebo it is always positive because
  arm and tower share one perfect model and only the signal's latency is
  left. On the real arm it adds up: the arm's and the tower's own errors
  (either sign), the latency (always +, larger when faster), the switch's
  spring bending arm, tool and tower (the tip stops short of where the arm
  thinks: -), and the trip point's own spread (step 5). The slow touch keeps
  the latency small; fast against slow gives an estimate of it.
- The routine's window is not symmetric: a trip up to 2 mm early is
  accepted, but the descent stops 1.5 mm below the free disc (overtravel is
  1.8), which leaves only about +1.0 mm past the trip point. A touch later
  than that is recorded as a miss and the routine stops; it never presses
  the disc against its stop. If misses show up, move the tower or the
  approach height, do not lengthen the descent.

## Measured

### 2026-12-11 — the owner, caliper; recorded by the agent (arthos-IX)

Board and `active_level`: section 1 (classic ESP32, low).

| Step | What | Design | Reading(s) | Used |
|---|---|---|---|---|
| 3 | Table to the head's top face | 120.0 | 120.73, then 120.47 | 120.47 (±0.26 between readings) |
| 4 | X protrusion (from the −x face) | 4.8 | 4.66 | 4.66 → `face_x` x = −39.66 |
| 4 | Y protrusion (from the +y face) | 4.8 | 4.46 | 4.46 → `face_y` y = 39.46 |
| 4 | Z protrusion (from the top face) | 4.8 | 4.10, then 4.73 after pressing and releasing it | 4.73 → `face_z` z = 120.47 + 4.73 = 125.20 |
| 6 | Tip: total length L | 44.1 | 44.28 | |
| 6 | Tip: block length B | 20.0 | 20.18 | `tip_mm` = 44.28 − 20.18 / 2 = 34.19 |

Not measured yet: the discs' centres (CAD's kept), whether the extra height
is in the foot (then X and Y sit higher too; z = 100 kept), step 7 (the
template). Step 5: below.

Z's first reading (4.10) recovered to 4.73 once the disc was pressed and
released: it did not always come fully back. The owner checked the three
discs move freely; step 5's ten pushes per disc will show whether Z still
sticks. Until step 5 is done, **overtravel is not known**: with the routine
going 1.5 mm past the released disc against a design overtravel of 1.8, a
disc resting deeper than measured eats that margin.

Applied: `config/probe.yaml` and `tower.py` (`face_*`), `tip_tool.py`
(`TIP_LEN_MM` 34.19), and the routine `barc_data/routines/probe_tower_z.yaml`
(its Z was the CAD's 124.8: approach 137.2 mm, trip 124.7, the fast touch now
`move_by -0.0135`, so it still stops at most 1.5 mm past the measured disc;
with the old numbers it would have gone 1.9 mm past it, beyond the 1.8 mm
overtravel, had the switch not fired). The tests now take the faces from the
configuration instead of the CAD's numbers. Still to do before a touch: put
the routine into BARC again (`scripts/install_into_barc.sh`) and remake the
tool (`make_tip_tool`, which now defaults to 34.19).

Done the same day: the routine reinstalled into BARC and the tool remade
(TCP 90.39 mm), the old ones kept as `.20261211.bak`.

### 2026-12-11 — step 5: trip, release and overtravel (dial gauge 0.01 mm, caliper)

The owner pushed each disc with the dial gauge's stem (it is stronger than
the switch's spring, so the stem drives the disc) and read it when the node
said so: a voice on the PC, "dispara" when the switch closed and "suelta"
when it opened, from `/probe/<disc>`, not the click. Overtravel: the
protrusion at rest minus at the stop, by caliper (X and Y also by gauge).
All in mm from the released disc.

| | Z | X | Y |
|---|---|---|---|
| Trip (pushing in) | 0.71 0.70 0.68 0.69 0.69 → **0.69** | 0.95 0.95 0.94 0.95 → **0.95** | 1.05 0.97 1.02 1.02 1.02 1.03 1.02 → **1.02** |
| Release (coming back) | 0.70 0.70 0.71 0.71 0.70 → **0.70** | 0.55 0.56 0.54 0.55 0.55 → **0.55** | 0.51 0.52 0.53 0.54 0.52 0.52 → **0.52** |
| Stop (caliper) | 4.73 − 3.32 = **1.41** | 4.66 − 3.47 / 3.50 = **1.18** | 4.46 − 3.33 = 1.13; gauge **1.15** |
| Trip to stop | **0.72** | 0.23 | 0.13 |
| Hysteresis | none within 0.01 | 0.40 | 0.50 |

Y was zeroed at its stop and read as the height above it (rest 1.15, trip
0.10–0.18, release 0.61–0.64): the row above is 1.15 minus those. X's
gauge rested at 1.00 (read from there); its stop is the caliper's, twice
(3.47, 3.50). X also chattered: several close/open pairs 50 ms apart near
the switching point, which Z never did.

**Z is good**: it trips halfway, without hysteresis, within 0.03. **X and Y
trip almost at their stop**, with a large hysteresis: their switches are to
be moved closer to the discs (X ~0.4 mm, Y ~0.5 mm, to trip near 0.5 as
designed) and the levers' alignment checked before any routine uses them.

Applied: `switch_x|y|z: [trip, release, overtravel]` in `config/probe.yaml`
(new: each switch its own numbers, in the simulated probe and in the touch
comparison; Z's release written 0.68, as release has to be below trip). The
routine `probe_tower_z`: trip 124.51; never below `floor_z` 124.0 (1.2 mm
in, 0.21 short of the stop) in either touch (`move_by: {z: floor_z -
tcp.z}`; before, the slow touch went 3 mm down from 2 mm above wherever the
fast one stopped); the fast touch at 1 % instead of 2 %, since at 2 % it
stopped up to 0.46 mm past the trip in Gazebo, which from 0.69 would have
been 1.15, past the floor.

In Gazebo (same day, `probe_tower_z`, 3 passes over 5 places): with the
floor at 1.1, 21 touches, then a slow one arrived at the floor without the
trip (the arm ends a move a little short of its target and the simulated
trip arrives a little late: 0.41 mm between trip and floor was not enough),
so the floor went to 1.2. With 1.2: 30 touches, all on Z, the deepest 1.02
mm in; error fast +0.04 to +0.33 (mean +0.19), slow +0.01 to +0.27 (mean
+0.17), the simulator's own lag as on 2026-12-04. The watch on `/probe/ok`
also stopped the routine at its start (ok unknown before its first
message): it now guards from the first ok on.

### 2026-12-14 — the tip in the jaws, and the first touches on the real arm

**The tip.** First run: the routine went down to its floor (the arm said
123.84) and the ball had not reached the released disc (125.2). Measured on
the arm with the tip in the jaws (the owner, caliper): flange face to the
ball's end **88.0** (the tool said 90.39); flange to the jaws' tips 64.0
(CAD 63.7); the jaws' grip, from their tips to the bar at their bottom,
20.74; the tip 44.29 long. So the block sat against the bar (0.45 mm off
it) and flush with the jaws' tips, not centred. Applied: the tool made
again with `--tip-mm 31.8` (88.0 − 56.2), `TIP_LEN_MM` 31.8, and section 6
says to put the block against the bar and measure flange to ball.

**A retreat that could not be planned.** Second run: the first touch was
good (Z tripped, −1.05 mm), then the 2 mm `move_by` back up failed: `segment
failed (99999)`, in move_group's log Pilz's `Joint deceleration limit of
joint_2 violated` (−0.361 against −0.35) at the routine's 20 %. Both
retreats of `probe_tower_z` now run at 5 % (velocity and acceleration); the
limit is written down in BARC's ROUTINES_GUIDE, section 12.

**The touches.** Third run (17:31–17:33, BARC 0.6.3 with the zeros set
that day, tool `ar4_gripper_tip` at 88.0, tower at C on the template, all
on the table): `probe_tower_z` complete, 3 passes × 5 places, 30 touches,
all on Z, no misses. File `~/.local/share/barc/probe/touches_20261214_165726.csv`
(its first 3 rows are earlier runs: a miss with the tool at 90.39; the
good touch of the second run; and a miss at 17:29:05, the run before this
one, at the centre: the descent ended with the arm at 124.61, 0.10 above
where Z trips by the arm, and Z did not trip; with the ball 1.4 mm lower
than the arm says it should have. Not explained yet: did anything change
between 17:29 and 17:31?).

| Place | first (mean) | slow (mean) |
|---|---|---|
| centre | −1.43 (4, one of an earlier run) | −1.33 |
| +x4 | −1.31 | −1.19 |
| −x4 | −1.02 | −1.46 |
| +y4 | −1.29 | −1.53 |
| −y4 | −1.58 | −1.59 |
| all 15 | −1.35, σ 0.29 | −1.42, σ 0.23 |

- **Z: the disc trips 1.39 mm (σ 0.26) before where the arm thinks**: the
  ball is that much lower than the arm says. A steady offset, what this
  calibration is for: the zeros of J2, J3, J5, or what is left of the tool's
  length (the 88.0 is good to a few tenths).
- **The spread is the encoders' resolution**, not the probe's: the heights
  repeat to the micrometre (126.3152, 125.5279, 126.0413 several times) and
  the joints move in steps of 0.0879° (4096 counts a turn), 0.3–0.5 mm at
  the tip here. Nothing below that can be seen this way.
- Fast and slow agree (−1.35 against −1.42): the signal's latency does not
  show at 1 % and 0.5 %.
- **J1 does not make the small moves.** ±x were made (the arm reported 243
  and 235); ±y were not: the arm reported y ≈ −4 for +y4 and −y4 alike
  (asked −1 and −9), J1 at −0.9668° at the centre, +y4 and −y4 of a pass,
  where each should have turned ~1°. Over the run J1 crept −0.26°, −0.97°,
  −1.14°, −1.23° towards the ~−1.2° the point asks: the 2.8 mm sideways the
  owner saw on the first run. Not the closed loop's deadband (0.13° on J1).
  So the "y4" rows are not 4 mm off the centre (`across_mm` says where they
  really were) and **X and Y must not be calibrated until J1 is understood**:
  next, steps of ±0.5° on J1 alone, commanded against the encoder (backlash,
  if it loses on reversing; else the control).


**Fourth and fifth runs (17:48, 17:51–17:54).** With the encoder recorder
on J1 (BARC's `firmware/calibration/2026-12-14.md`): the PTP over the disc
is called done 0.6 s after it starts, J1 having made 0.09° of 1.45°, and
the `move_by` after it is planned from where J1 is, so the lag is kept.
17:48: one miss, then a first touch at **+0.30** (the steady −1.4 of 17:33
did not hold) and the slow touch arriving as the descent ended (counted a
miss, the disc left pressed). With a 2 s `dwell_time` over the disc
(17:51): 25 touches, ±y now partly made (y −1.1 to −7.3 for −1 to −9),
errors −0.17 to −1.17; then a descent called done 0.9 mm above its floor,
Z tripping just after: a miss. The dwell does not fix it: the next move
still starts from the joints' actual place.

`cal backlash 1 1|2 3` (same file): at ±2 the output moves 1.4° of the
motor's 4°, two to five times the gap of 2026-12-08, and it ratchets +0.9°
per test: a pulley or the belt slipping is suspected.

### 2026-12-15 — J1 tuned; what is left to finish the calibration

J1's belt tightened by the owner; backlash and PID retuned in closed loop
(BARC's `firmware/calibration/2026-12-15.md`): bu -0.5, bd +0.4, ki 2 left
on the board, but the last round did not reproduce the good one. The cal
test no longer moves the other joints (central 556c0fb), and a lost link no
longer drops the arm (mode_manager 8f77650).

**The goal, the owner (2026-12-15):** no more time for J1's backlash. J1
stays as it is (bu -0.5, bd +0.4, ki 2), within the arm's precision. What is
wanted is to finish the probe's touches and correct the arm's errors against
its work space: not high precision nor repeatability, enough to stack cubes
one on another.

**Pending to finish the probe's calibration, in order:**
1. **The link losses / micro resets** (5 on 2026-12-15): the fan the owner
   suspects; check whether the board reboots (its firmware info at each
   reconnect), its supply and grounding. A touch run cannot survive them.
2. **Z touches again** (`probe_tower_z`, 3 passes x 5 places, with its 2 s
   `dwell_time`): does the -1.39 mm offset of 2026-12-14 hold run to run?
   Then decide what it is (the zeros of J2, J3, J5, or the tool's length).
3. **X and Y**: move their switches closer (section 5), write the touch
   routines for X's and Y's discs, and at I and D (the work space's spread).
4. **The fit**: turn the touches into the arm's corrections (joint offsets,
   link lengths, or the work space's frame) and apply them.
5. **The check**: stack the cubes (the USACH demo routine) on the real arm.

If J1's lag spoils the touches (a point not reached, as on 2026-12-14), and
only then: BARC waiting until the joints arrive before planning the next
move, or a longer `dwell_time`. J1 tuning beyond this, `arm_console.py`'s
discovery time and the 17:29 miss of 2026-12-14 are left out.

**Pending of 2026-12-14, in order (kept for the record):**
1. J1's drive by hand (pulley set screws with a pen mark, belt, play), then
   its backlash again (BARC's calibration file, "Pending").
2. BARC: a move to wait until the joints arrive (or say they did not)
   before the next one is planned; then remove the `dwell_time` here if it
   is no longer needed.
3. Only then the touches again: Z first (does the offset hold run to run?),
   then X and Y (their switches to be moved closer first, section 5).
4. Unexplained: the 17:29 miss (nothing was touched between it and the good
   run, the owner says).
