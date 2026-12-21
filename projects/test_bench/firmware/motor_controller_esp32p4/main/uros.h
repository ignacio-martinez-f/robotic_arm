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
// The micro-ROS agent runs on the host (the PC).
// ═══════════════════════════════════════════════════════════════════════════════

#pragma once

// NOT WIRED IN. Nothing calls this: main.c never does, because the UDP socket
// is opened inside uros_task (rclc_support_init_with_options). It was meant as
// the one place that sets up the transport before the task starts, as a serial
// transport would need. Today it only logs the agent address. Missing: a
// transport that needs a setup step before uros_task, and the call in app_main.
void uros_init_transport(void);

// micro-ROS task (Core 0). Waits for the agent, creates the node, topics and
// services, then publishes /joint_states every 40 ms and runs the executor.
// If the agent or the session is lost it destroys the entities and starts
// again. Started once by app_main; never returns.
void uros_task(void *pvParameters);
