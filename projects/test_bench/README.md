# Test bench (NEMA digital twin)

Single NEMA motor bench: a simplification of the arm used to validate the
ROS2 <-> microcontroller control loop with AS5600 encoder feedback.

## Components
- `firmware/motor_controller_esp32p4/` — motor controller + micro-ROS bridge (MCU: ESP32-P4, ESP-IDF).
- `firmware/sensor_node_rp2040/`       — sensor node: AS5600 encoder + MPU6050 (MCU: RP2040 / Pico SDK).
- `ros2_ws/src/`                       — ROS2 control nodes.

Launchers live in the repo-wide `scripts/` tree: `scripts/test_bench/` (bench
launcher + desktop entry) and `scripts/common/` (micro-ROS agent, firmware reset).

## How to run

1. Configure your setup once in `config/` (see `config/README.md`):
   `config/common/paths.env` (paths) and `config/test_bench/network.env` (SoftAP),
   then `bash config/test_bench/apply_config.sh` to push the network values into
   the firmware.
2. Build the workspace: `cd ros2_ws && colcon build`.
3. Launch the bench: `scripts/test_bench/launch_nema_bench.sh` (or the
   "NEMA Bench" desktop icon installed via
   `scripts/test_bench/desktop/install.sh`). It starts the micro-ROS agent,
   resets the firmware, and brings up the control nodes + GUI.
