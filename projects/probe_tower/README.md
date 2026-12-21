# Probe tower

A physical calibration aid for the arm: three limit switches in a head on a
column, each behind a plunger whose disc the arm's printed tip presses (Z from
above, X from the arm's side, Y from the left). A ROS 2 node publishes the
switches as topics, so a BARC routine can stop a guarded move on a touch, and it
writes each touch down against where the disc should trip. It is a project of
its own: it meets BARC only through topics and BARC's data folder.

## What you need

- For the real tower: the tower with its board flashed with
  `firmware/probe_tower/probe_tower.ino` (Arduino Uno, ESP32-S3 or ESP32).
- For simulation: nothing but BARC's simulator.
- A ROS 2 workspace built with `barc_interfaces` (from
  `../barc/ros2_ws/src/barc_interfaces`) and this package.

## Run a measurement

```bash
source projects/barc/ros2_ws/install/setup.bash
cd projects/probe_tower/ros2_ws && colcon build && source install/setup.bash
../scripts/install_into_barc.sh        # world, model and routine into BARC's data folder
ros2 run probe_tower make_tip_tool     # the tool ar4_gripper_tip

ros2 launch probe_tower probe.launch.py port:=/dev/serial/by-id/usb-...   # real board
ros2 launch probe_tower probe.launch.py mode:=simulated position:=C       # simulation
```

Then run the routine `probe_tower_z` from BARC (see
[routines_guide.md](../../docs/en/barc/routines_guide.md)) with the tool `ar4_gripper_tip`
fitted and the tip in the jaws, and read the result:

```bash
ros2 run probe_tower probe_touch_report
```

## Folder map

| Path | What |
|---|---|
| `firmware/probe_tower/` | the board's sketch |
| `ros2_ws/src/probe_tower/` | the ROS 2 package: node, tip tool, touches report, fake board, config, launch, tests |
| `barc_data/` | what goes into BARC's data folder: Gazebo world and model, the routine `probe_tower_z` |
| `scripts/install_into_barc.sh` | copies `barc_data/` into BARC's data folder |
| `REAL_MEASUREMENTS.md` | flashing the board and measuring the real tower, with the record |

## More

- Manual: [docs/en/probe_tower.md](../../docs/en/probe_tower.md) (English) and
  [docs/es/probe_tower.md](../../docs/es/probe_tower.md) (Spanish).
- Measurements and procedures: [REAL_MEASUREMENTS.md](REAL_MEASUREMENTS.md).
