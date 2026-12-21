# Test bench (NEMA digital twin)

A single-axis bench that tests the control loop between ROS 2 and a
microcontroller. A NEMA23 stepper is driven by an ESP32-P4 that talks to ROS 2
through micro-ROS; an AS5600 magnetic encoder, read by an RP2040, closes the
loop over CAN. On the PC, a Qt panel, a gamepad router, a motion controller, a
watchdog and a configuration service run on ROS 2 Jazzy, with an RViz2 twin of
the motor. The bench stands on its own and does not need the rest of the
repository.

## What you need

- The hardware: an ESP32-P4 board, a NEMA23 with a TB6600 driver, an RP2040
  board with an AS5600 and an MCP2515 CAN module, and a gamepad (see the
  [overview](../../docs/en/test_bench/index.md)).
- A PC with ROS 2 Jazzy, ESP-IDF, the Pico SDK and the micro-ROS agent. The
  full list is in [`dependencies.md`](dependencies.md).

## How to start it

1. Run `scripts/bootstrap.sh` once to create the out-of-git folders.
2. Set your paths and network in `config/` (see [`config/README.md`](config/README.md)),
   then run `bash config/apply_config.sh` to push the network values into the
   firmware.
3. Build the firmware ([firmware page](../../docs/en/test_bench/firmware.md)) and
   the workspace: `cd ros2_ws && colcon build`.
4. Run `scripts/launch_nema_bench.sh`. `scripts/desktop/install.sh` adds a
   desktop icon for it.

## What is where

| Folder | What |
|--------|------|
| `config/` | Paths, network values, `apply_config.sh` and a reference of the runtime `config.yaml` |
| `firmware/motor_controller_esp32p4/` | The motor controller and micro-ROS bridge (ESP-IDF) |
| `firmware/sensor_node_rp2040/` | The encoder node (Pico SDK), with its vendored MCP2515 driver |
| `ros2_ws/src/nema_bench/` | The ROS 2 nodes, the launch file, the URDF and the RViz layout |
| `ros2_ws/src/nema_bench_interfaces/` | The messages, services and action |
| `scripts/` | The launcher, the agent tools, the firmware reset and the desktop entry |

## Documentation

The manual is in [`docs/en/test_bench/index.md`](../../docs/en/test_bench/index.md),
with a page for the [ROS 2 workspace](../../docs/en/test_bench/ros.md) and one for the
[firmware](../../docs/en/test_bench/firmware.md). The Spanish version, which does not
exist yet, will be in [`docs/es/test_bench/`](../../docs/es/test_bench/index.md).
