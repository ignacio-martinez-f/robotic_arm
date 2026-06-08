// ═══════════════════════════════════════════════════════════════════════════════
// uros.h — Comunicación micro-ROS via serial USB (UART0)
// ═══════════════════════════════════════════════════════════════════════════════
//
// Suscriptores:
//   /cmd_pos_target (Float32, rad)  → g_target_steps; bloqueado si g_motor_moving=1
//   /cmd_vel_target (Float32, RPM)  → g_vel_target_rpm con signo (+ CW, - CCW)
//   /cmd_request    (Int32)         → acciones internas:
//       3 = REQ_STATUS       — fuerza re-publicación de /control_status
//       4 = CMD_ZERO         — CMD_ZERO al Pico (resetea acumulador físico)
//       5 = CMD_HOME         — ir a posición 0 con prioridad (bypass mutual exclusión)
//       6 = CMD_ESTOP        — freno de seguridad: para en seco y bloquea g_estop=1
//       7 = CMD_ESTOP_RELEASE— libera bloqueo ESTOP (requiere 2.ª pulsación del operario)
//
// Publicadores:
//   /joint_states   (JointState)    → posición actual a 100 Hz
//   /control_status (String, TL)    → estado encoder/imán (transient_local)
//
// Transporte: custom transport UART0 (esp32_serial_transport.c)
// El agente micro-ROS corre en el host (Arthos-IX) sobre /dev/ttyUSB0.
// ═══════════════════════════════════════════════════════════════════════════════

#pragma once

// Configura el transporte serial (UART0 / USB) para micro-ROS.
// Llamar desde app_main antes de crear la tarea.
void uros_init_transport(void);

// Tarea micro-ROS (Core 0): espera al agente, crea nodo y topics,
// publica /joint_states a 100 Hz y procesa callbacks entrantes.
void uros_task(void *pvParameters);
