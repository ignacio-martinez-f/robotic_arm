# Probe tower

The probe tower for the arm's physical calibration: three limit switches in a
head on a column, each behind a plunger whose disc the arm's printed tip
presses (Z from above, X from the arm's side, Y from the left). The tower
stands on an A3 template at one of three positions (C, I, D). Its CAD, its
generator and the template are outside the repository (the owner's
`Impresiones 3d/Palpador` folder, `generar_palpador.py`).

**A project of its own, outside BARC.** BARC does not build it, start it or
know it exists. The tower meets BARC only where any outside program does:

- its **topics**: BARC's routines read the switches through their `signals:`
  header (`stop_when`, `capture`, `watch`), and the node listens to the
  captures they publish on `/routine_capture` and writes each one down as a
  touch (see "Touches");
- BARC's **data folder** (`~/.local/share/barc/`): its Gazebo world and
  model, its routine and its tool are copied there, like any operator's own
  (`scripts/install_into_barc.sh`, `make_tip_tool`).

It is a **signal producer**: nothing here can arm the arm, release a stop or
bypass a mode.

```
projects/probe_tower/
  firmware/probe_tower/        the board's sketch: Arduino Uno, ESP32-S3 or ESP32
  ros2_ws/src/probe_tower/     the ROS 2 package (below)
  barc_data/                   what goes into BARC's data folder, as laid out there
    worlds/probe_calibration.sdf   the tower at C on the table
    models/probe_tower/            the tower (the CAD's meshes)
    routines/probe_tower_z.yaml    a touch routine: Z's disc at C, five places, three passes
  scripts/install_into_barc.sh copies barc_data/ into ~/.local/share/barc/
  REAL_MEASUREMENTS.md         flashing the board and measuring the real tower
```

| In the package | What |
|---|---|
| `probe_node` | the board's lines → topics (`mode: serial`), or the switches computed from the tip's TF against the tower (`mode: simulated`) |
| `fake_probe` | a stand-in board on a pseudo-terminal, for trying the node with no hardware |
| `probe_touch_report` | the touches the node wrote down, summed up per position, disc and label |
| `make_tip_tool` | the tool `ar4_gripper_tip` in BARC's tool library: the gripper holding the tower's tip |
| `config/probe.yaml` | every parameter, the tower's geometry included |

## Building it and putting it into BARC

Its own workspace, on top of BARC's: the node needs one of BARC's messages
(`barc_interfaces/RoutineCapture`), so BARC is sourced first. Without it the
node still runs, but records no touches (it says so).

```bash
source projects/barc/ros2_ws/install/setup.bash
cd projects/probe_tower/ros2_ws && colcon build && source install/setup.bash
../scripts/install_into_barc.sh     # world, model and routine into ~/.local/share/barc
ros2 run probe_tower make_tip_tool  # the tool ar4_gripper_tip
```

`install_into_barc.sh` keeps a file already there that differs as
`<file>.<date>.bak` first, so run it again after changing anything in
`barc_data/`.

## Topics

| Topic | Type | |
|---|---|---|
| `/probe/x`, `/probe/y`, `/probe/z` | `std_msgs/Bool` | true = pressed (the names are `inputs`) |
| `/probe/contact` | `std_msgs/Bool` | any of them pressed |
| `/probe/ok` | `std_msgs/Bool` | the link is alive and its data fresh |
| `/probe/status` | `std_msgs/String`, latched | what it is connected to, or why not |
| `/probe/label` | `std_msgs/String`, **subscribed** | a routine names what it is touching; written in each touch's row |
| `/routine_capture` | `barc_interfaces/RoutineCapture`, **subscribed** | a guarded move's capture: a touch to record (`record`) |
| `/probe/touch` | `std_msgs/String`, latched | the last touch, in words |
| `/probe/touch_error` | `std_msgs/Float32` | the last touch's error along its disc's press direction, mm |

Published on every change at once (that is the latency a capture pays) and
all of them at `publish_rate` (20 Hz), so a routine's `stale` notices a dead
node. When the link is lost (no good line for `link_timeout`) `ok` turns
false and the switches **stop being published**: they go stale, and in a
routine an unknown signal makes its comparison false.

**A guarded approach must also watch `ok`.** `stop_when: probe_x` alone never
fires if the board is unplugged halfway: the arm would drive into the tower.
Declare `probe_ok: {sub: /probe/ok, type: std_msgs/msg/Bool, stale: 0.3}`
and `watch: [{when: not probe_ok, do: [stop]}]` around the approach (the
watch fires on a lost or stale `ok` as well, since `not` of an unknown is
true). And approach slowly: a lost signal costs at most the distance moved
in `stale`.

## The board

One sketch for every board, chosen when compiling (Arduino IDE,
`arduino-cli` or PlatformIO; board `arduino:avr:uno`, `esp32:esp32:esp32s3`
or `esp32:esp32:esp32`).

| | Arduino Uno | ESP32-S3 | ESP32 (classic) |
|---|---|---|---|
| X / Y / Z | D2 / D3 / D4 | GPIO4 / GPIO5 / GPIO6 | GPIO18 / GPIO19 / GPIO21 |
| modules' VCC | 5 V | **3V3** (the S3's pins are not 5 V tolerant) | 3V3, or 5 V on a carrier board whose SIG measures ≤ 3.3 V released (not 5 V tolerant either) |
| USB | the Uno's USB-serial, 115200 baud | native USB: **Tools > USB CDC On Boot: Enabled** | its USB-serial chip (CP2102 on the tower's board), 115200 baud |

**The tower's board (2026-12-11):** a classic ESP32 (ESP32-D0WD-V3, CP2102)
on a carrier board that feeds the modules 5 V with 3.3 V signals (SIG
measured ≤ 3.3 V released). Pressed reads **low** on all three switches:
`active_level: low` is the default in `config/probe.yaml` and the launch.

Each switch module (its XH connector) brings VCC, GND and SIG; SIG goes to the
pin. The pins have the internal pull-up, so an unplugged switch reads high.
The sketch reports **levels**, not "pressed": which level means pressed
depends on the module (its switch wired NO or NC) and is the node's
`active_level`. **To check at the first test:** `ros2 topic echo /probe/x`,
press X by hand, and set `active_level` to whatever makes it read true.

Debounce: the first change of an input is reported at once (the instant the
capture uses), then the input is ignored for 5 ms, so the contact's bounces
are not counted.

## Protocol

Version 1; the sketch and `probe_tower/protocol.py` must agree (a test reads
the sketch's format strings). ASCII lines ended by `\n`, each closed by the
XOR of its body's bytes in two upper-case hex digits: `<body>*<HH>`.

| Line (board → host) | When |
|---|---|
| `BARC-PROBE <version> <board> <inputs>` | at boot, and when asked |
| `E <seq> <mask> <t_us>` | an input changed (debounced) |
| `S <seq> <mask> <t_us>` | the state, every 50 ms |

`mask`: bit *i* = the level of input *i* (X = 0, Y = 1, Z = 2; 1 = high).
`seq` counts the `E` lines (0..65535, then round again): a jump means lines
were lost, and the node says how many. `t_us` is the board's clock, for
intervals only. Host → board: `?` asks for the hello line again. The node
trusts nothing before a hello of its protocol version, and drops (and logs)
any line with a bad checksum or shape.

## Running it

```bash
ls /dev/serial/by-id/          # the board's stable name
ros2 launch probe_tower probe.launch.py port:=/dev/serial/by-id/usb-...
ros2 launch probe_tower probe.launch.py mode:=simulated position:=I
```

The port must be under `/dev/serial/by-id/`: a `ttyACMn` name depends on the
order things were plugged in, and one of them is the arm's own board
(`allow_any_port: true` exists only for a pseudo-terminal).

Without hardware: `ros2 run probe_tower fake_probe` prints a pty's path and
takes `x 1`, `z 0`, `garbage`, `quit` on its input; run the node on that path
with `-p allow_any_port:=true`.

## Simulated mode

The switches from the position of the tip (TF `base_frame` → `tip_frame`,
read at `sim_rate`) against each disc's released contact face: a switch trips
when the tip has pushed its disc `trip_mm` in, inside the disc's radius, and
releases below `release_mm` (hysteresis, as the lever has). Past
`overtravel_mm` the real disc would hit the head's flange: the node logs an
error (the arm must never get there). The table is z = 0 of `base_link` (the
base's bottom face).

`tip_frame` is the mounted tool's TCP, which for this has to be the **end of
the tip held by the gripper**: the gripper's TCP plus the tip's length
(34.1 mm from the centre of the block the jaws hold to the end of its
sphere): the tool `ar4_gripper_tip`, below.

## In Gazebo

- **The tower**: the model `barc_data/models/probe_tower` (the CAD's meshes,
  exported by `exportar_gazebo.py` in the owner's folder) and the world
  `barc_data/worlds/probe_calibration.sdf`, the tower at position C, both in
  BARC's data folder once installed: `launch_barc.sh --port
  sim:probe_calibration.sdf`. Static, and its discs do not collide: the
  switches are this node's, from the TF. For I or D edit the include's pose
  and start the node with the same `position`.
- **The tip in the gripper**: a tool of its own, `ar4_gripper_tip`, made in
  the tool library from the library's `ar4_gripper`:

  ```bash
  ros2 run probe_tower make_tip_tool              # the CAD's 34.1 mm
  ros2 run probe_tower make_tip_tool --tip-mm 33.9  # measured
  ```

  It writes `ar4_gripper_tip.yaml` (the gripper's sheet, its comments kept,
  with the TCP at the ball's end, the tip's mass added, `grip` defaulting to
  the block's 10 mm and no `initial` action, which would open the jaws and
  drop the tip) and `ar4_gripper_tip/` (the gripper's URDF with its meshes
  read from `../ar4_gripper/`, plus the tip fixed at the jaws' centre). The
  old files are kept as `.bak`. Fit it like any tool; in the simulator the
  arm is spawned with it.

Then: `mode:=simulated position:=C` and the routine's touches trip
`/probe/x|y|z` where the real tower would.

## Touches: what the arm said against where the disc trips

The calibration's raw data. A routine's guarded move (`stop_when` on
`/probe/x|y|z` with `capture`) publishes the TCP pose and joints at the
instant the switch fired on `/routine_capture`. With `record: true` (the
default) the node takes each capture:

1. **Which disc**: the one pressed now, or the one that rose in the last
   second (the switch may have released by the time the capture arrives).
   None or several at once: the row is written with `face` `?` and no error.
2. **The comparison** (`touch_log.py`): the disc's trip point is its
   released face's centre moved `trip_mm` along the press direction (from
   `face_*`, `position` and `trip_mm`, the same numbers the simulated probe
   uses). `error_mm` = the TCP's coordinate along the press direction minus
   the trip point's: positive, the arm says it went **deeper** than where
   the disc fires. `across_mm`: how far from the disc's axis it landed.
3. **A row** in `record_dir/touches_<date>_<time>.csv` (one file per run of
   the node; its header comments say the tower it was compared with):
   time, routine, capture name, the label last received on `/probe/label`,
   hit, face, position, the TCP (x, y, z mm and quaternion), expected,
   measured, error, across, the joint names and the joints in degrees. A
   capture without contact (`hit` false) is written too, without a face.
4. `/probe/touch` (in words) and `/probe/touch_error` (mm), which a routine
   can read.

In the simulator the error is the pipeline's own: the simulated probe
samples the TF at 200 Hz, its message travels to the routine, the routine
looks at it every 20 ms, and the capture takes the joints when the message
arrived, so the arm is a little past the trip. Measured in Gazebo
(2026-12-04, `probe_tower_z`, 3 passes over 5 places, 30 captures): the slow
touch (0.5 % speed) **+0.09 to +0.16 mm** on average per place, spread
under 0.15; the fast one (2 %) +0.2 to +0.46. That is why the second,
slow touch is the one measured, at the same speed every time: its bias is
then a constant, to be taken off (or measured on the real probe) rather
than read as the arm's error. On the real arm the error is that bias plus
the arm's error along the direction plus where the tower really is; the
corrections come from many touches at several postures and positions.
Summed up per position, disc, place (the label without `pass N`) and
capture (fast and slow apart):

```bash
ros2 run probe_tower probe_touch_report            # the newest file
ros2 run probe_tower probe_touch_report ~/.local/share/barc/probe/touches_*.csv
```

The routine `barc_data/routines/probe_tower_z.yaml` (in BARC's routine
library once installed) does it on
Z's disc at C: five places on the disc, a double touch on each (the second,
slow, is the one measured), three passes, each labelled (`C z +x4 pass 2`).
It needs the tool `ar4_gripper_tip`, stops on a silent probe (`watch` on
`ok`), never goes deeper than 1.5 mm past the released disc, and fails if the
disc trips more than 2 mm from where the CAD puts it.

## Parameters

All in the package's `config/probe.yaml`:

| Parameter | Default | |
|---|---|---|
| `mode` | `serial` | `serial` or `simulated` |
| `topic_prefix` | `/probe` | |
| `inputs` | `[x, y, z]` | the names of the mask's bits 0, 1, 2 (1 to 8) |
| `publish_rate` | 20.0 | Hz, the heartbeat |
| `link_timeout` | 0.5 | s without good data → `ok` false, switches stale |
| `port` | — | `/dev/serial/by-id/...` |
| `allow_any_port` | false | only for a pty |
| `baud` | 115200 | the Uno's (the S3's native USB ignores it) |
| `active_level` | `low` | the level that means pressed: `high` or `low` (low measured on the tower) |
| `base_frame`, `tip_frame` | `base_link`, `tcp` | simulated |
| `sim_rate` | 200.0 | Hz |
| `position` | `C` | the template's position: `C`, `I` or `D` |
| `tower_xy_mm` | `[0.0]` (unset) | `[x, y]` of the tower's centre, instead of `position` |
| `table_z_mm` | 0.0 | the table's height in `base_frame` |
| `disc_radius_mm` | 9.0 | |
| `trip_mm`, `release_mm`, `overtravel_mm` | 0.5, 0.3, 1.8 | |
| `position_C`, `position_I`, `position_D` | (260, 0), (220, 120), (220, −120) | the tower's centre at each, mm in the arm's frame |
| `face_x`, `face_y`, `face_z` | from the generator | each released disc's face (x, y, z from the tower's centre on the table) and its press direction |
| `record` | true | write each `/routine_capture` as a touch (both modes) |
| `record_dir` | `~/.local/share/barc/probe` | where the touches files go |
| `capture_topic` | `/routine_capture` | |

A different tower is a different set of `face_*` (and positions), from its
generator's `contact_faces()`; nothing in the code changes.

## Tests

`colcon test` in `ros2_ws` (CI: `.github/workflows/probe_tower.yml`, which
builds BARC's `barc_interfaces` beside it): the protocol (and that the
sketch writes the same lines), the tower's geometry and hysteresis, and the
node end to end against the fake board on a pty (connect, edges, both active
levels, garbage dropped, a hung board → `ok` false and the switches stale)
and in simulated mode against a TF; a capture recorded against Z's trip
plane, and the touches file and its summary. No test opens a real serial port.

## Not here yet

- The real tower's numbers: the discs' faces at rest, trip, release and
  overtravel, the tip's length. Until then all are the CAD's
  (`active_level` is measured: low). How to measure each and where it goes, and how the board is
  flashed: `REAL_MEASUREMENTS.md`.
- Touch routines for X's and Y's discs, and at I and D (only Z at C now).
- The analysis that turns the touches into the arm's corrections (joint
  offsets, link lengths): the touches are recorded and summed up; the fit
  is still to come.
- The sketch compiled in CI (`arduino-cli`), like the arm's firmware.
