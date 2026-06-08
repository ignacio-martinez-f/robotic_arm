# Test bench (NEMA digital twin)

Single NEMA motor bench: a simplification of the arm used to validate the
ROS2 <-> microcontroller control loop with AS5600 encoder feedback.

## Components
- `firmware/esp32/` — main microcontroller firmware (ESP-IDF).
- `firmware/pico/`  — AS5600 encoder firmware (Raspberry Pi Pico).
- `ros2_ws/src/`    — ROS2 control nodes.
- `scripts/`        — bench launchers.

## How to run
(to be documented after migration)
