# Test bench (NEMA digital twin)

Single NEMA motor bench: a simplification of the arm used to validate the
ROS2 <-> microcontroller control loop with AS5600 encoder feedback.

## Components
- `firmware/motor_controller_esp32p4/` — motor controller + micro-ROS bridge (MCU: ESP32-P4, ESP-IDF).
- `firmware/sensor_node_rp2040/`       — sensor node: AS5600 encoder + MPU6050 (MCU: RP2040 / Pico SDK).
- `ros2_ws/src/`                       — ROS2 control nodes.

Launchers live in `projects/test_bench/scripts/`: the bench launcher, its desktop entry,
the micro-ROS agent tools and the firmware reset. The bench carries its own copy
of everything it needs, so it can be checked out without BARC.

## How to run

The bench is meant to be started from its launcher,
`projects/test_bench/scripts/launch_nema_bench.sh` (or the "NEMA Bench" desktop icon) —
that is the supported entry point. The launcher picks the transport, starts the
micro-ROS agent, resets the firmware, and runs `ros2 launch`. Calling
`ros2 launch nema_bench nema_twin.launch.py` directly is possible for debugging
but does NOT start the agent and leaves watchdog auto-recovery disabled.

1. Configure your setup once in `config/` (see `config/README.md`):
   `projects/test_bench/config/paths.env` (paths) and `projects/test_bench/config/network.env` (SoftAP),
   then `bash projects/test_bench/config/apply_config.sh` to push the network values into
   the firmware.
2. Build the workspace: `cd ros2_ws && colcon build`.
3. Run `projects/test_bench/scripts/launch_nema_bench.sh` (install the desktop icon with
   `projects/test_bench/scripts/desktop/install.sh`).

### micro-ROS agent

The agent is the ROS2 <-> microcontroller bridge. It is third-party and NOT
vendored here — install it once into an external workspace (see
`dependencies.md`). The repo only needs to know where it lives: the path
is set in `projects/test_bench/config/paths.env` as `MICROROS_WS`, and the launcher sources
`$MICROROS_WS/install/local_setup.bash` before `ros2 run micro_ros_agent`.
Moving the agent elsewhere is a one-line edit there.
