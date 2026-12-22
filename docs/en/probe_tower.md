> Spanish version: [../es/probe_tower.md](../es/probe_tower.md)
> Both files have the same structure; change them together.

# Probe tower

The probe tower is a physical calibration aid for the arm: three limit
switches in a head on a column, each behind a plunger whose disc the arm's
printed tip presses. Z's disc is pressed from above (towards -z), X's from the
arm's side (towards +x) and Y's from the left (towards -y). The tower stands at
one of three positions of a template, called C, I and D. Its CAD and its
generator (`generar_palpador.py`) are outside this repository.

This page is the manual of the project in `projects/probe_tower/`. The
measured numbers of the real tower and the procedures that produced them are in
[REAL_MEASUREMENTS.md](../../projects/probe_tower/REAL_MEASUREMENTS.md); this
page does not repeat them.

Contents: [How it meets BARC](#how-it-meets-barc) ·
[Hardware](#hardware) · [Serial protocol](#serial-protocol) ·
[The node](#the-node) · [Parameters](#parameters) · [Touches](#touches) ·
[The tip tool](#the-tip-tool) · [Simulation](#simulation) ·
[The routine](#the-routine-probe_tower_z) ·
[Installing into BARC](#installing-into-barc) ·
[Tests and CI](#tests-and-ci) · [Console scripts](#console-scripts) ·
[Limits](#limits)

## How it meets BARC

The probe tower is a project of its own. BARC's workflows do not build it
(`.github/workflows/probe_tower.yml` does). It meets BARC in two places only:

- **Topics.** A BARC routine reads the switches through the `signals:` header
  (`stop_when`, `capture`, `watch`). The probe node listens to the captures a
  routine publishes on `/routine_capture` (message `barc_interfaces/RoutineCapture`)
  and writes each one down as a touch.
- **BARC's data folder** (`$BARC_DATA_DIR`, else `$XDG_DATA_HOME/barc`, else
  `~/.local/share/barc`). The Gazebo world and model, the routine and the tool
  are copied there, as any operator's own files are
  (`scripts/install_into_barc.sh`, `make_tip_tool`).

The node is a signal producer. It publishes only topics under `topic_prefix`
(`/probe` by default) and subscribes to two inputs: the label topic and the
capture topic. It has no service client, action client or service server
(`probe_node.py`, `touches.py`), so nothing it does can arm the arm, release a
stop or change a mode. A stop on a lost signal is the routine's `watch`
(see [The routine](#the-routine-probe_tower_z)), not the node's.

Layout of `projects/probe_tower/`:

| Path | What |
|---|---|
| `firmware/probe_tower/probe_tower.ino` | the board's sketch (Arduino Uno, ESP32-S3, classic ESP32) |
| `ros2_ws/src/probe_tower/` | the ROS 2 package `probe_tower` (ament_python) |
| `barc_data/` | what goes into BARC's data folder, laid out as it is there: `worlds/probe_calibration.sdf`, `models/probe_tower/`, `routines/probe_tower_z.yaml` |
| `scripts/install_into_barc.sh` | copies `barc_data/` into BARC's data folder |
| `REAL_MEASUREMENTS.md` | flashing the board and measuring the real tower, with the measurement record |

Package modules (`ros2_ws/src/probe_tower/probe_tower/`):

| File | Responsibility |
|---|---|
| `probe_node.py` | the node: parameters, publishers, shared state, heartbeat, simulated probe loop, `main` |
| `serial_link.py` | `SerialLinkMixin`: open and reopen the port, hello, line parsing, lost-edge count, mask to switch state |
| `touches.py` | `TouchesMixin`: subscriptions, compare each capture with the pressed disc, write the row, publish the result |
| `protocol.py` | the serial protocol: framing, checksum, `parse`, `lost_between` |
| `tower.py` | the tower's geometry (`faces`, `press`) and the simulated switches (`SimProbe`) |
| `touch_log.py` | the touches CSV, the comparison (`compare`), the summary and `probe_touch_report` |
| `tip_tool.py` | `make_tip_tool`: the tool `ar4_gripper_tip` |
| `fake_device.py` | `fake_probe`: a stand-in board on a pseudo-terminal |

## Hardware

One sketch serves every board, chosen when it is compiled
(`firmware/probe_tower/probe_tower.ino`). It defines `BOARD` as `uno`,
`esp32s3` or `esp32`, and stops the build with `#error` on any other board.

| | Arduino Uno | ESP32-S3 | ESP32 (classic) |
|---|---|---|---|
| X / Y / Z pin | D2 / D3 / D4 | GPIO4 / GPIO5 / GPIO6 | GPIO18 / GPIO19 / GPIO21 |
| Switch modules' VCC | 5 V | 3V3 (its pins are not 5 V tolerant) | 3V3, or 5 V only on a carrier board whose SIG line measures 3.3 V or less released (its pins are not 5 V tolerant either) |
| USB | the board's USB-serial, 115200 baud | native USB: set Tools > USB CDC On Boot: Enabled | its USB-serial chip, 115200 baud |

Compile commands and the flashing procedure are in
[REAL_MEASUREMENTS.md](../../projects/probe_tower/REAL_MEASUREMENTS.md)
(section 1). The sketch is not compiled in CI.

Wiring and behaviour, from the sketch:

- Each switch module has an XH connector with VCC, GND and SIG. SIG goes to the
  pin.
- Every pin is `INPUT_PULLUP`, so an unplugged switch reads high.
- The sketch reports levels, never "pressed". Which level means pressed
  depends on the module (switch wired NO or NC) and is the node's
  `active_level` parameter, so a different wiring needs no new sketch.
- Debounce is on the leading edge: the first change of an input is reported at
  once (the instant a routine's capture uses), then that input is ignored for
  `DEBOUNCE_US` (5000 us, 5 ms).
- The baud rate is 115200 (`BAUD`). The ESP32-S3's native USB ignores it.

The tower's own board is a classic ESP32 on a carrier board that feeds the
modules 5 V with 3.3 V signals; pressed reads low on all three switches
(measured 2026-12-11, `REAL_MEASUREMENTS.md`). This is why `config/probe.yaml`
and the launch file use `active_level: low`.

To check a new tower: run `ros2 topic echo /probe/x`, press X by hand, and set
`active_level` to whatever makes it read true.

## Serial protocol

The protocol is version 1 (`VERSION` in `protocol.py` and in the sketch;
`test_protocol.py` reads the sketch's format strings and the version). It is
defined in `protocol.py` and implemented by the sketch. Lines are ASCII, end in
`\n`, and each carries the XOR of its body's bytes as two upper-case hex digits:
`<body>*<HH>`.

| Line, board to host | When |
|---|---|
| `BARC-PROBE <version> <board> <inputs>` | at boot, and each time the board receives `?` |
| `E <seq> <mask> <t_us>` | an input changed (after debounce) |
| `S <seq> <mask> <t_us>` | the state, every `HEARTBEAT_MS` (50 ms) |

- `mask`: bit i is the raw level of input i (X = 0, Y = 1, Z = 2; 1 = high).
- `seq`: counts the `E` lines, 0 to 65535 and round again. A jump between two
  `E` lines means lines were lost; the node logs how many (`lost_between`).
- `t_us`: the board's `micros()`, meant for intervals only.
- Host to board: the byte `?` asks for the hello line again.
- `protocol.parse` raises `ValueError` for an empty line, a missing or wrong
  checksum, an unknown kind, a wrong field count or a field out of range
  (`seq` 0..65535, `mask` 0..255, `t_us` >= 0). The node drops such a line and
  logs a warning.

## The node

The node is `probe_node` (ROS node name `probe`). It has two modes.

**`mode: serial`.** It reads the board on `port` with `pyserial`.

- `port` must be given, and must start with `/dev/serial/by-id/` unless
  `allow_any_port` is true; otherwise the node exits at start
  (`ProbeNode.__init__`, `BY_ID`). A `ttyACMn` name depends on the order in which
  things were plugged in, and one of them can be the arm's own board.
  `allow_any_port` exists for a pseudo-terminal (`fake_probe`, tests).
- The serial thread (`SerialLinkMixin._serial_loop`) opens the port, and if that
  fails it publishes a status "waiting for ..." and retries every second. On
  connect it sends `?`, and repeats it every second until a hello arrives.
- Nothing is trusted before a hello of the node's protocol version. A hello of a
  different version is reported in `/probe/status` and ignored. If the board's
  `<inputs>` count is lower than the number of `inputs` names, the node logs an
  error.
- Every good `E` or `S` line sets the switch states (mask bit == `active_level`
  means pressed) and refreshes the data's age.
- If no valid line arrives for three times `link_timeout`, the connection is
  closed, the state becomes unknown, and the node reconnects by itself.

**`mode: simulated`.** The switches are computed from the tip's pose in TF
against the tower's discs (see [Simulation](#simulation)). No board.

### Topics

All names use `topic_prefix` (default `/probe`) and the `inputs` names (default
`x`, `y`, `z`).

| Topic | Type | QoS | Direction |
|---|---|---|---|
| `/probe/<name>` (one per input) | `std_msgs/Bool` | depth 10, reliable | published; true = pressed |
| `/probe/contact` | `std_msgs/Bool` | depth 10, reliable | published; any input pressed |
| `/probe/ok` | `std_msgs/Bool` | depth 10, reliable | published; the link is alive and its data fresh |
| `/probe/status` | `std_msgs/String` | latched (transient local, depth 1) | published; what it is connected to, or why not |
| `/probe/label` | `std_msgs/String` | depth 10 | subscribed; what the routine is touching |
| `capture_topic` (`/routine_capture`) | `barc_interfaces/RoutineCapture` | depth 10 | subscribed; a guarded move's capture |
| `/probe/touch` | `std_msgs/String` | latched (transient local, depth 1) | published; the last touch, in words |
| `/probe/touch_error` | `std_msgs/Float32` | depth 10, reliable | published; the last touch's error in mm |

The last four exist only when recording is on and working (see
[Touches](#touches)).

### Rates, `ok` and stale switches

- On every change of state the node publishes the switches, `contact` and
  `ok = true` at once.
- A heartbeat timer at `publish_rate` (20 Hz) repeats them while the data is
  fresh, so a routine's `stale` timeout sees a dead node.
- Data is fresh when the last good state line (or, in simulated mode, the last
  successful TF lookup) is not older than `link_timeout` (0.5 s).
- Otherwise the heartbeat publishes only `ok = false`. The switches and
  `contact` stop being published, so they go stale. In a routine a stale signal
  is unknown, and a comparison with an unknown is false.
- `ok` is therefore true only while there is a known state that is fresh. It
  is false before the first good data, after a lost link, and while a hello has
  not been accepted.

A guarded approach must therefore also watch `ok`: `stop_when` on a switch
alone never fires if the board is unplugged halfway, because the switch simply
stops arriving. The routine `probe_tower_z` declares `ok` with a `stale` of
0.3 s and a `watch` that stops on it.

## Parameters

All parameters are declared in `ProbeNode.__init__` and set in
`ros2_ws/src/probe_tower/config/probe.yaml`. The launch file
`launch/probe.launch.py` loads that file, then overrides four of them with
launch arguments (`mode`, `port`, `position`, `active_level`), whose defaults are
`serial`, empty, `C` and `low`.

| Parameter | `probe.yaml` | Code fallback | Meaning |
|---|---|---|---|
| `mode` | `serial` | `serial` | `serial` or `simulated`; anything else exits |
| `topic_prefix` | `/probe` | `/probe` | prefix of every topic; a trailing `/` is removed |
| `inputs` | `["x", "y", "z"]` | same | names of mask bits 0, 1, 2 ...; 1 to 8 names (quoted: rcl reads a bare `y` as a boolean) |
| `publish_rate` | 20.0 | same | heartbeat [Hz] |
| `link_timeout` | 0.5 | same | [s] without good data: `ok` false, switches stale |
| `port` | `""` | `""` | the board's path; empty in serial mode exits |
| `allow_any_port` | false | false | accept a port outside `/dev/serial/by-id/` (pty only) |
| `baud` | 115200 | same | serial speed |
| `active_level` | `low` | `low` | the level that means pressed: `high` or `low` (measured on the tower: `low`). The code, the config and the launch file all say `low`. Anything other than `high` counts as `low`. |
| `base_frame` | `base_link` | same | simulated: reference frame; the table is z = `table_z_mm` in it |
| `tip_frame` | `tcp` | same | simulated: the frame of the tip's end |
| `sim_rate` | 200.0 | same | simulated: TF sampling [Hz] |
| `position` | `C` | `C` | the template's position: `C`, `I` or `D` |
| `tower_xy_mm` | `[0.0]` | `[0.0]` | exactly two numbers `[x, y]` set the tower's centre and override `position`; any other length means unset |
| `table_z_mm` | 0.0 | same | height of the table in `base_frame` [mm] |
| `disc_radius_mm` | 9.0 | same | radius of each disc [mm] |
| `trip_mm`, `release_mm`, `overtravel_mm` | 0.5, 0.3, 1.8 | same | common trip, release and overtravel [mm], used by every switch that has no `switch_<name>` |
| `switch_x`, `switch_y`, `switch_z` | `[0.95, 0.55, 1.18]`, `[1.02, 0.52, 1.15]`, `[0.69, 0.68, 1.41]` | `[0.0]` (unset) | `[trip, release, overtravel]` [mm] of one switch; a list of anything but three numbers means the common values. One parameter per name in `inputs`. |
| `position_C`, `position_I`, `position_D` | `[260.0, 0.0]`, `[220.0, 120.0]`, `[220.0, -120.0]` | the same (`tower.POSITIONS`) | the tower's centre at each position, [mm] in the arm's frame |
| `face_x`, `face_y`, `face_z` | see below | the same (`tower.FACES`) | each released disc's face |
| `record` | true | true | write each capture as a touch (both modes) |
| `record_dir` | `~/.local/share/barc/probe` | same | folder of the touches files; it does not follow `BARC_DATA_DIR` |
| `capture_topic` | `/routine_capture` | same | topic of the captures |

`face_<name>` is `[x, y, z, dx, dy, dz]`: the centre of the released disc's
contact face in mm from the tower's centre (z from the table), then the
direction in which the disc is pressed (normalised by the code). The shipped
values are `face_x: [-39.66, -21.0, 100.0, 1, 0, 0]`,
`face_y: [-5.0, 39.46, 100.0, 0, -1, 0]` and
`face_z: [-21.0, -5.0, 125.2, 0, 0, -1]`. Axes are the arm's: x away from the
arm, y to its left, z up. `tower.py` repeats the shipped faces and positions as
code defaults, and `test_tower.py` keeps both equal. A different tower is a
different set of `face_*` and positions, with no code change.

`SimProbe` requires `0 <= release < trip < overtravel` for every switch and
raises `ValueError` otherwise (this is why Z's release is 0.68 against a trip of
0.69). The measured values behind `switch_*` and `face_*` are in
`REAL_MEASUREMENTS.md`.

## Touches

A touch is one capture of a routine's guarded move (`stop_when` on a probe
topic with `capture`), compared with where the disc trips. The routine
publishes the TCP pose and joints at the instant the switch fired on
`/routine_capture`. With `record: true` the node handles each capture in
`TouchesMixin._on_capture`:

1. **Which disc.** `touch_log.pressed_face`: if exactly one switch is pressed
   now, that one. If none is pressed now, the disc that rose within the last
   second, provided all rises in that second were the same disc. Several
   pressed at once, or none known, gives no disc; the row gets `face` set to `?`
   and no error. A capture with `hit` false gets no face.
2. **The comparison.** `touch_log.compare`: the disc's trip point is the released
   face's centre moved `trip` along the press direction (the switch's own trip,
   from `switch_<name>` or `trip_mm`). `expected_mm` and `measured_mm` are the
   trip point's and the TCP's coordinate along the press direction.
   `error_mm = measured - expected`: positive means the arm says it went deeper
   than where the disc fires. `across_mm` is the TCP's distance from the disc's
   axis.
3. **A row** in `record_dir/touches_<YYYYMMDD>_<HHMMSS>.csv` (a `_<n>` suffix if
   the name exists). One file per run of the node. The file starts with `#`
   comment lines that say the mode, the tower's position and centre, the table's
   z, each switch's trip, release and overtravel, each face, and the definition
   of the error. Then the header and one row per capture.
4. **The result is published**: `/probe/touch` (a sentence) and, for a touch on a
   disc, `/probe/touch_error` (mm).

Recording needs `barc_interfaces` with `RoutineCapture`. Without it the node
runs and logs "not recording". It also logs an error and does not record when
`record_dir` cannot be written.

CSV columns (`touch_log.COLUMNS`): `time`, `routine`, `capture`, `label` (the
last text received on `/probe/label` when the capture arrived), `hit`, `face`,
`position` (`C`, `I`, `D` or `xy` when `tower_xy_mm` is used), `x_mm`, `y_mm`,
`z_mm`, `qx`, `qy`, `qz`, `qw` (the TCP pose in `base_frame`), `expected_mm`,
`measured_mm`, `error_mm`, `across_mm`, `joint_names`, `joints_deg`. Floats are
written with 4 decimals, booleans as `true` or `false`.

In simulation the error is the pipeline's own bias, because arm and tower share
one model. On the real arm it adds the arm's error along the direction and where
the tower really stands. See `REAL_MEASUREMENTS.md` for recorded values.

### `probe_touch_report`

```bash
ros2 run probe_tower probe_touch_report                     # the newest file in --dir
ros2 run probe_tower probe_touch_report FILE.csv [FILE2.csv ...]
ros2 run probe_tower probe_touch_report --dir ~/.local/share/barc/probe
```

It prints the file names, the number of captures and how many had no contact,
then a table of `error_mm` per (position, disc, place, capture) with `n`,
`mean`, `spread` (max minus min) and `std` (sample standard deviation). The
place is the label without its trailing `pass N` (`touch_log.place`), so the
passes over one place are summed together; a double touch's fast and slow
captures stay apart because the capture name is in the key. Only captures with a
hit and an error are counted. With no file it prints `no touches file` and exits
with 1.

## The tip tool

`make_tip_tool` (`tip_tool.py`) makes the tool `ar4_gripper_tip` in BARC's tool
library: the library's `ar4_gripper` holding the probe tower's tip, with the TCP
at the end of the tip's ball.

```bash
ros2 run probe_tower make_tip_tool                    # TIP_LEN_MM
ros2 run probe_tower make_tip_tool --tip-mm 31.8      # a measured value
```

Options: `--tip-mm` (default `TIP_LEN_MM`), `--library` (default
`$BARC_TOOL_LIBRARY`, else `~/.local/share/barc/tools`), `--gripper`
(`ar4_gripper`), `--name` (`ar4_gripper_tip`). It prints the paths written and
exits with 1 and a message on a problem.

It needs the library's gripper sheet `<gripper>.yaml` (with a `model.urdf`) and
that URDF. It writes, in the library:

- `ar4_gripper_tip.yaml`: the gripper's sheet with its comments, the TCP's x
  moved by `tip_mm`, the tip's mass (`TIP_MASS_KG`, 0.004 kg) added, the model
  path changed, the first `description` replaced, the default of the sheet's `arg`
  entry set to 10 (the tip's block is 10 mm) and `initial` commented out (opening on fitting would drop
  the tip). It refuses a gripper whose `mount.rpy_deg` is not zero.
- `ar4_gripper_tip/ar4_gripper_tip.urdf`: the gripper's URDF with its relative
  meshes pointing at `../ar4_gripper/`, plus the tip fixed at the gripper's TCP,
  along +x.
- `ar4_gripper_tip/meshes/probe_tip.stl`: copied from the package's
  `meshes/probe_tip.stl`.

A sheet or URDF already there is first copied to `<file>.<YYYYMMDD>.bak`
(`_<n>` added if that exists); the mesh is overwritten without a backup. The
tip's length must be between 10 and 80 mm.

`TIP_LEN_MM` is 31.8 mm: the flange face to the ball's end, 88.0 mm measured on
the arm on 2026-12-14, minus the gripper's TCP, 56.2 mm (`tcp_mm` in the
library's `ar4_gripper.yaml`). The method and the record are in
`REAL_MEASUREMENTS.md`, section 6. If the gripper is recalibrated, run the tool
again, and fit it like any tool.

## Simulation

**The switches.** In `mode: simulated` the node reads the transform
`base_frame` to `tip_frame` at `sim_rate` and feeds the tip's point to
`tower.SimProbe`. For each disc:

- A disc is pressed when the tip is inside its radius (`disc_radius_mm`, measured
  from the disc's axis) and has pushed it at least `trip` in along its press
  direction.
- It releases when the depth falls to `release` or less, or the tip leaves the
  disc (hysteresis, as the real lever has).
- Past `overtravel` (inside the radius) the real disc would hit the head's
  flange: the node logs an error once per entry. The arm must never go there.

`tip_frame` must be the end of the tip held by the gripper, which is what the
tool `ar4_gripper_tip` provides. If the transform cannot be looked up, nothing
is updated, and `ok` goes false once `link_timeout` passes.

**In Gazebo.**

- The model `barc_data/models/probe_tower/` has the CAD's meshes (scaled from mm
  to m). It is static. The foot, column and head collide as boxes; the discs are
  visual only, because a disc with a collision would push back on the tip the
  fraction of a millimetre it goes past the face to trip the switch.
- The world `barc_data/worlds/probe_calibration.sdf` is the arm's world with
  the tower included at position C (pose x 0.26 m, y 0).
- Once both are installed, start BARC with
  `projects/barc/scripts/launch_barc.sh --port sim:probe_calibration.sdf`, with
  the node in `mode:=simulated position:=C`.
- The switches are the node's, computed from the TF, not Gazebo's. The node tests
  the tip against the faces where it is told the tower is, not where Gazebo has
  it. For I or D, edit the include's pose and start the node with the same
  `position`.

## The routine `probe_tower_z`

`barc_data/routines/probe_tower_z.yaml` is a BARC routine (in BARC's routine
library once installed). It touches Z's disc with the tower at C, at five places
on the disc, a double touch on each, three passes. It needs the tool
`ar4_gripper_tip` fitted with the tip in the jaws, and the probe node running.
How a BARC routine is written: [`barc/routines_guide.md`](barc/routines_guide.md).

Signals (each subscription with `stale: 0.3` s): `ok` (`/probe/ok`), `contact`
(`/probe/contact`), `disc_z` (`/probe/z`); `label` is published on
`/probe/label`. The routine's own speed and acceleration scaling are 0.2.

**Start.** The routine waits up to 3 s for a known `ok` that is true, and fails
with "no /probe/ok" otherwise. It then sets `heard` to true and goes to the
`ready` joint position `[0.0, 0.3, 0.3, 0.0, -1.3, 0.0]`.

**Per place** (the subroutine `touch_z`, called for the centre and for +x, -x,
+y, -y at 4 mm, with labels such as `C z centre pass 1` and `C z +x4 pass 2`):

1. A PTP move to `approach` (z 137.2 mm, 12 mm above the released disc) over
   the place, with a 2 s `dwell_time`.
2. Wait up to 2 s for `ok` true and `contact` known and false; fail with "the
   probe is silent, or a disc is pressed before touching" otherwise.
3. Publish the label.
4. The first (fast) touch: `move_by` down to `floor_z` at velocity scaling 0.01,
   `stop_when: disc_z`, `capture: first`. It fails if it did not hit, and fails
   if the capture's z differs from `trip_z` by more than 2 mm.
5. Retreat 2 mm up at scaling 0.05 (velocity and acceleration).
6. The second (slow) touch, the one that is measured: the same descent at
   velocity scaling 0.005, `capture: touch`. It fails if it did not hit.
7. Retreat 10 mm up at 0.05 and return the touch's z.

Then it goes to the same joint position as `ready`.

**Safety bounds, as written in the routine:**

- **Floor.** Both touches descend by `floor_z - tcp.z`, so they end at `floor_z`
  at the lowest: 124.0 mm, which is 1.2 mm below Z's released disc (125.2 mm)
  and short of Z's overtravel (`switch_z` overtravel 1.41 mm). Z's trip is at
  `trip_z` 124.51 mm (0.69 mm in). `test_the_configured_switches_leave_room`
  checks that the floor depth, 1.2 mm, lies between Z's trip and overtravel.
- **Watch on `ok`.** The routine's `watch` is `heard and not ok` with `do:
  [stop]`. `heard` is false until the first `ok` arrives, because before that
  every signal is unknown and `not ok` of an unknown is true, which would stop
  the routine at its start.
- **The 2 mm check.** After the first touch, if the captured z is more than 2 mm
  from `trip_z`, the routine fails ("Z tripped more than 2 mm from where it
  should"): the tower is not where the routine thinks.
- **Misses fail.** A first or second touch that does not hit fails the routine.

With the tower at I or D, or measured elsewhere, change `cx` and `cy` (and the
`C` in the labels).

The recorded results of this routine on the real arm and in Gazebo are in
`REAL_MEASUREMENTS.md`.

## Installing into BARC

Build the package on top of BARC's workspace, because the node needs
`barc_interfaces/RoutineCapture`:

```bash
source projects/barc/ros2_ws/install/setup.bash
cd projects/probe_tower/ros2_ws && colcon build && source install/setup.bash
../scripts/install_into_barc.sh           # world, model and routine
ros2 run probe_tower make_tip_tool        # the tool ar4_gripper_tip
```

`scripts/install_into_barc.sh [--dry-run]` copies every file under
`barc_data/worlds`, `barc_data/models` and `barc_data/routines` to the same
relative path in the data folder (`$BARC_DATA_DIR`, else
`${XDG_DATA_HOME:-$HOME/.local/share}/barc`). A file that is the same is
reported as `same` and left alone; a file that differs is first kept as
`<file>.<YYYYMMDD>.bak`. `--dry-run` only prints what it would copy. Run it again
after changing anything in `barc_data/`.

Run the node (the config file is loaded by the launch file, not by
`ros2 run`):

```bash
ls /dev/serial/by-id/                      # the board's stable name
ros2 launch probe_tower probe.launch.py port:=/dev/serial/by-id/usb-...
ros2 launch probe_tower probe.launch.py mode:=simulated position:=I
```

Without hardware:

```bash
ros2 run probe_tower fake_probe            # prints a pty's path
ros2 run probe_tower probe_node --ros-args -p port:=<that path> -p allow_any_port:=true
```

The fake board takes `x 1`, `z 0`, `garbage` (a line with a bad checksum, which
the node must drop) and `quit` on its input. Its inputs start high. Started this
way the node uses its code defaults (`active_level` `low`), so `x 0` presses X, as
with the launch file.

## Tests and CI

`colcon test` in `ros2_ws` runs `test/`:

| File | What |
|---|---|
| `test_protocol.py` | framing and checksum, bad lines, the `seq` wrap, and that the sketch's format strings and version agree with `protocol.py` |
| `test_tower.py` | the faces match the template, press depth, trip/release hysteresis, bad settings, `probe.yaml` repeats the code defaults, rcl reads the yaml, per-switch numbers, the configured floor depth lies between Z's trip and overtravel |
| `test_touch_log.py` | the comparison along the press direction, `pressed_face`, `place`, the file and its summary |
| `test_tip_tool.py` | the sheet and model made, a backup on the second run, refusals |
| `test_node.py` | the node end to end: a `ttyACM` or empty port is refused; serial mode against the fake board on a pty (connect, edges, garbage dropped, a silent board makes `ok` false); active low; simulated mode against a TF; a capture recorded to a file; threads end |
| `test_flake8.py` | flake8 with `--select F,E9` over the package |

The node tests use a pseudo-terminal and never open a real serial port.

CI is `.github/workflows/probe_tower.yml`: on push and pull request that touch
`projects/probe_tower/**`, `barc_interfaces` or the workflow, and on manual
dispatch. It runs in `ros:jazzy-ros-base` on Ubuntu 24.04, installs dependencies
with `rosdep`, builds `barc_interfaces` and `probe_tower` with `colcon build`,
and runs `colcon test` for `probe_tower`. The sketch is not compiled in CI.

## Console scripts

Four entry points in `setup.py`, installed so that `ros2 run probe_tower <name>`
finds them:

| Name | Function | What |
|---|---|---|
| `probe_node` | `probe_node:main` | the node |
| `fake_probe` | `fake_device:main` | a stand-in board on a pty |
| `make_tip_tool` | `tip_tool:main` | the tool `ar4_gripper_tip` |
| `probe_touch_report` | `touch_log:report_main` | the touches summed up |

## Limits

- The only touch routine is `probe_tower_z` (Z's disc, tower at C).
- This package records and summarises touches. It does not fit them into
  corrections of the arm. The study the tower was built for is paused, not
  finished: the touches taken on the real arm are in
  `projects/probe_tower/REAL_MEASUREMENTS.md` as they were recorded.
- The simulated switches use the tower's geometry from `config/probe.yaml`; they
  are as good as those numbers.
