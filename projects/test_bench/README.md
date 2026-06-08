# Test bench (NEMA digital twin)

Single NEMA motor bench: a simplification of the arm used to validate the
ROS2 <-> microcontroller control loop with AS5600 encoder feedback.

## Components
- `firmware/motor_controller_esp32p4/` — motor controller + micro-ROS bridge (MCU: ESP32-P4, ESP-IDF).
- `firmware/sensor_node_rp2040/`       — sensor node: AS5600 encoder + MPU6050 (MCU: RP2040 / Pico SDK).
- `ros2_ws/src/`                       — ROS2 control nodes.
- `scripts/`                           — bench launchers.

## How to run
(to be documented after migration)
