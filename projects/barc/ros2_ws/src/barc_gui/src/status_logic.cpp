// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The decisions of the status panels as free functions (declared in
// status_logic.hpp), so tests can pin them without a display.

#include "barc_gui/status_logic.hpp"

#include <QStringList>

namespace barc_gui
{

using StateMsg = barc_interfaces::msg::SystemState;

// ------------------------------------------------------------ the decisions
bool stopReleasable(const StateMsg & s)
{
  return s.estop_latched && !s.estop_hw &&
         (s.mode != StateMsg::MODE_ALARM ||
          s.alarm_cause == StateMsg::ALARM_ENCODER_MISMATCH);
}

DrivesLook drivesLook(bool has_state, const StateMsg & s)
{
  DrivesLook look {"drives_disarmed", "#6c757d", false, DrivesLook::NONE, "drives_tip"};
  if (!has_state) {
    return look;
  }
  const bool connected = s.mode != StateMsg::MODE_NO_PORT &&
    s.mode != StateMsg::MODE_DISCONNECTED;
  if (!connected) {
    // grey, and nothing to press: there is no arm to arm
    return look;
  }
  if (s.estop_latched) {
    // Stopped. The stop can be released once the button is up and no alarm
    // blocks (stopReleasable); releasing it leaves the arm disarmed.
    const bool releasable = stopReleasable(s);
    look.key = releasable ? "drives_release" : "drives_stopped";
    look.colour = releasable ? "#c2570c" : "#6a040f";
    look.can = releasable;
    look.action = DrivesLook::REARM;
    return look;
  }
  if (!s.drives_enabled) {
    // Disarmed. After a stop of an armed arm, or drivers set by hand, its
    // arming is called the rearm: the same order (mode_manager's enable),
    // the same check, every driver on, HOME first.
    const bool rearm = s.rearm_due || s.drivers_by_hand;
    look.key = rearm ? "drives_rearm" : "drives_disarmed";
    look.colour = rearm ? "#c2570c" : "#a4161a";
    look.can = s.mode == StateMsg::MODE_DISABLED;
    look.action = DrivesLook::ENABLE;
    if (s.drivers_by_hand) {
      look.tip = "drives_hand_tip";
    }
    return look;
  }
  // Armed: amber until the first HOME is done, green after.
  look.key = "drives_armed";
  look.colour = s.homed ? "#2d6a4f" : "#a06000";
  look.can = s.mode == StateMsg::MODE_IDLE;
  look.action = DrivesLook::DISABLE;
  return look;
}

bool realArm(const PortState & port)
{
  return port.port == PortState::USB || port.port == PortState::WIFI;
}

QString driversBlocked(bool has_state, const StateMsg & s, const PortState & port)
{
  if (!realArm(port) || port.phase != PortState::CONNECTED || !has_state) {
    return QStringLiteral("real_arm_only");
  }
  if (s.estop_latched) {
    return QStringLiteral("drv_block_stop");
  }
  if (s.motion_active) {
    return QStringLiteral("drv_block_moving");
  }
  return QString();
}

const char * allDriversToggle(const ReadinessReading & readiness, bool * on)
{
  if (readiness.received && (readiness.drives & 0b111111u) == 0b111111u) {
    *on = false;
    return "drv_all_off";
  }
  *on = true;
  return "drv_all_on";
}

QString zeroBlocked(
  bool has_state, const StateMsg & s, const PortState & port, bool encoder_valid, bool pending)
{
  if (!realArm(port) || port.phase != PortState::CONNECTED || !has_state) {
    return QStringLiteral("real_arm_only");
  }
  if (pending) {
    return QStringLiteral("zero_block_pending");
  }
  // At rest, armed or not: the arm holds the posture it was jogged to while
  // each zero is set.
  if (s.motion_active) {
    return QStringLiteral("drv_block_moving");
  }
  if (!encoder_valid) {
    return QStringLiteral("zero_block_invalid");
  }
  return QString();
}

const char * controlModeKey(bool closed_loop, bool closed_active)
{
  if (!closed_loop) {
    return "ctl_open";
  }
  return closed_active ? "ctl_closed" : "ctl_closed_open";
}

QString controlModeBlocked(
  bool has_state, const StateMsg & s, const PortState & port,
  const ReadinessReading & readiness, bool encoders_known, bool pending)
{
  if (!realArm(port) || port.phase != PortState::CONNECTED || !has_state) {
    return QStringLiteral("real_arm_only");
  }
  if (readiness.received && readiness.firmware_known && !readiness.contract_ok) {
    return QStringLiteral("ctl_block_contract");
  }
  if (!encoders_known) {
    return QStringLiteral("ctl_block_no_data");
  }
  if (pending) {
    return QStringLiteral("ctl_block_pending");
  }
  // Armed is BARC's state (energised is not armed): all six on by hand,
  // disarmed, may change it.
  if (s.drives_enabled) {
    return QStringLiteral("zero_block_armed");
  }
  if (s.motion_active) {
    return QStringLiteral("drv_block_moving");
  }
  return QString();
}

const char * controlModeToggle(int board_mask, unsigned * target)
{
  if (board_mask == 0b111111) {
    *target = 0;
    return "ctl_all_open_button";
  }
  *target = 0b111111u;
  return "ctl_all_closed_button";
}

QString controlModeArgument(unsigned closed_mask)
{
  closed_mask &= 0b111111u;
  if (closed_mask == 0) {
    return QStringLiteral("closed:none");
  }
  if (closed_mask == 0b111111u) {
    return QStringLiteral("closed:all");
  }
  QStringList joints;
  for (int j = 0; j < 6; ++j) {
    if (closed_mask & (1u << j)) {
      joints << QStringLiteral("j%1").arg(j + 1);
    }
  }
  return QStringLiteral("closed:") + joints.join(QLatin1Char(','));
}

QString checkKey(const QString & name)
{
  // Written out, not composed: the key-sweep test looks for every key as a
  // literal, and the names are arm_control's (readiness.py CHECKS).
  static const char * const kKeys[][2] = {
    {"can", "check_can"}, {"node", "check_node"}, {"encoders", "check_encoders"},
    {"drivers", "check_drivers"}, {"tilt", "check_tilt"}, {"config", "check_config"},
    {"stop", "check_stop"}};
  for (const auto & k : kKeys) {
    if (name == QLatin1String(k[0])) {
      return QString::fromLatin1(k[1]);
    }
  }
  return QString();
}

}  // namespace barc_gui
