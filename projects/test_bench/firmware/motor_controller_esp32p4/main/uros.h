// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// ═══════════════════════════════════════════════════════════════════════════════
// uros.h — micro-ROS communication (UDP transport)
// ═══════════════════════════════════════════════════════════════════════════════
//
// Subscriptions:
//   /cmd_vel_target      (Float32, RPM)  → signed g_vel_target_rpm (+ CW, - CCW, 0 stop)
//   /esp32/link_ping_req (UInt32)        → echoed back on /esp32/link_ping_resp
//
// Publishers:
//   /joint_states         (JointState)   → current joint position
//   /control_status       (ControlStatus, transient_local) → encoder/magnet status
//   /esp32/link_ping_resp (UInt32)       → link-ping echo
//
// Services:
//   /esp32/refresh_status      (Empty)    → fresh AS5600 read + republish status
//   /esp32/zero_encoder        (Trigger)  → CMD_ZERO to the Pico
//   /esp32/set_estop           (SetBool)  → engage/release the safety brake
//   /esp32/set_position_target (Esp32SetPositionTarget) → set position with feedback
//   /esp32/soft_reset          (Trigger)  → deferred esp_restart()
//
// Transport: micro-ROS over UDP (agent IP/port from CONFIG_UROS_AGENT_IP/PORT).
// The micro-ROS agent runs on the host.
// ═══════════════════════════════════════════════════════════════════════════════

#pragma once

// Set up the micro-ROS transport. Call from app_main before creating the task.
void uros_init_transport(void);

// micro-ROS task (Core 0): waits for the agent, creates the node and topics,
// publishes /joint_states periodically and processes incoming callbacks.
void uros_task(void *pvParameters);
