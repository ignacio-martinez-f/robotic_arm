# Banco de pruebas (NEMA digital twin)

Banco de 1 motor NEMA: simplificacion del brazo para validar el lazo de control
ROS2 <-> microcontrolador con realimentacion de encoder AS5600.

## Componentes
- `firmware/esp32/` — firmware del microcontrolador principal (ESP-IDF).
- `firmware/pico/`  — firmware del encoder AS5600 (Raspberry Pi Pico).
- `ros2_ws/src/`    — nodos de control ROS2.
- `scripts/`        — lanzadores del banco.

## Como correr
(pendiente de documentar tras la migracion)
