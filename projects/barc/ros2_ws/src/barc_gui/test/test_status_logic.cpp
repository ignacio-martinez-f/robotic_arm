// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What the Status tab lets the operator press, decided from what is published.
//
// WHAT IT GUARDS
//   The drives strip, the driver toggles, "Set zero" and the Control mode box
//   each decide from /system_state and /link_state alone (drivesLook,
//   driversBlocked, zeroBlocked, controlModeBlocked in status_panels.hpp; the
//   last one also from /arm_readiness and whether /arm_encoders arrives). These are the rules the backend
//   enforces as well -- mode_manager's enable and set_driver, the firmware's
//   zero and control mode, arm_control's set_control_mode -- and a button lit where the backend says no is a button that only
//   produces refusals. No display is needed: they are plain functions.

#include <gtest/gtest.h>

#include <QCoreApplication>

#include "barc_gui/status_panels.hpp"
#include "barc_gui/texts.hpp"

using barc_gui::DrivesLook;
using barc_gui::PortState;
using State = barc_interfaces::msg::SystemState;

namespace
{

State armedIdle()
{
  State s;
  s.mode = State::MODE_IDLE;
  s.drives_enabled = true;
  s.drives = 63;
  s.homed = true;
  return s;
}

PortState port(uint8_t which, uint8_t phase = PortState::CONNECTED)
{
  PortState p;
  p.port = which;
  p.phase = phase;
  return p;
}

}  // namespace

TEST(DrivesStrip, nothing_known_is_grey_and_dim)
{
  const DrivesLook look = barc_gui::drivesLook(false, State());
  EXPECT_FALSE(look.can);
  EXPECT_EQ(look.action, DrivesLook::NONE);
}

TEST(DrivesStrip, disarmed_arms_armed_disarms)
{
  State s;
  s.mode = State::MODE_DISABLED;
  DrivesLook look = barc_gui::drivesLook(true, s);
  EXPECT_STREQ(look.key, "drives_disarmed");
  EXPECT_TRUE(look.can);
  EXPECT_EQ(look.action, DrivesLook::ENABLE);

  look = barc_gui::drivesLook(true, armedIdle());
  EXPECT_STREQ(look.key, "drives_armed");
  EXPECT_TRUE(look.can);
  EXPECT_EQ(look.action, DrivesLook::DISABLE);
}

TEST(DrivesStrip, a_driver_by_hand_leaves_it_disarmed_and_invites_the_rearm)
{
  State s;
  s.mode = State::MODE_DISABLED;
  s.drivers_by_hand = true;
  s.drives = 63 & ~(1 << 2);
  const DrivesLook look = barc_gui::drivesLook(true, s);
  EXPECT_STREQ(look.key, "drives_rearm");
  EXPECT_STREQ(look.tip, "drives_hand_tip");
  EXPECT_TRUE(look.can);
  // The same order as arming: mode_manager's enable is the rearm.
  EXPECT_EQ(look.action, DrivesLook::ENABLE);
}

TEST(DrivesStrip, the_stop_is_released_first_then_rearmed)
{
  State s = armedIdle();
  s.estop_latched = true;
  DrivesLook look = barc_gui::drivesLook(true, s);
  EXPECT_STREQ(look.key, "drives_release");
  EXPECT_EQ(look.action, DrivesLook::REARM);
  s.estop_hw = true;
  EXPECT_STREQ(barc_gui::drivesLook(true, s).key, "drives_stopped");
  EXPECT_FALSE(barc_gui::drivesLook(true, s).can);
  // Released: disarmed, and its arming is the rearm.
  State released;
  released.mode = State::MODE_DISABLED;
  released.rearm_due = true;
  look = barc_gui::drivesLook(true, released);
  EXPECT_STREQ(look.key, "drives_rearm");
  EXPECT_EQ(look.action, DrivesLook::ENABLE);
}

TEST(Drivers, only_on_the_real_arm_still_and_unstopped_armed_or_not)
{
  const State s = armedIdle();
  EXPECT_TRUE(barc_gui::driversBlocked(true, s, port(PortState::USB)).isEmpty());
  EXPECT_TRUE(barc_gui::driversBlocked(true, s, port(PortState::WIFI)).isEmpty());
  EXPECT_EQ(barc_gui::driversBlocked(true, s, port(PortState::SIM)), "real_arm_only");
  EXPECT_EQ(barc_gui::driversBlocked(true, s, port(PortState::USB, PortState::LINK_LOST)),
    "real_arm_only");
  EXPECT_EQ(barc_gui::driversBlocked(false, s, port(PortState::USB)), "real_arm_only");

  State stopped = s;
  stopped.estop_latched = true;
  EXPECT_EQ(barc_gui::driversBlocked(true, stopped, port(PortState::USB)), "drv_block_stop");
  State disarmed = s;
  disarmed.drives_enabled = false;
  EXPECT_TRUE(barc_gui::driversBlocked(true, disarmed, port(PortState::USB)).isEmpty());
  State moving = s;
  moving.motion_active = true;
  EXPECT_EQ(barc_gui::driversBlocked(true, moving, port(PortState::USB)), "drv_block_moving");
}

TEST(Zero, at_rest_armed_or_not_with_the_encoder_reading_and_one_at_a_time)
{
  State disarmed;
  disarmed.mode = State::MODE_DISABLED;
  const PortState usb = port(PortState::USB);
  EXPECT_TRUE(barc_gui::zeroBlocked(true, disarmed, usb, true, false).isEmpty());
  EXPECT_EQ(barc_gui::zeroBlocked(true, disarmed, usb, false, false), "zero_block_invalid");
  EXPECT_EQ(barc_gui::zeroBlocked(true, disarmed, usb, true, true), "zero_block_pending");
  EXPECT_TRUE(barc_gui::zeroBlocked(true, armedIdle(), usb, true, false).isEmpty());
  State moving = armedIdle();
  moving.motion_active = true;
  EXPECT_EQ(barc_gui::zeroBlocked(true, moving, usb, true, false), "drv_block_moving");
  EXPECT_EQ(barc_gui::zeroBlocked(true, disarmed, port(PortState::SIM), true, false),
    "real_arm_only");
}

TEST(ControlMode, disarmed_still_known_and_of_this_contract)
{
  State disarmed;
  disarmed.mode = State::MODE_DISABLED;
  const PortState usb = port(PortState::USB);
  barc_gui::ReadinessReading r;
  r.received = true;
  r.firmware_known = true;
  r.contract_ok = true;
  EXPECT_TRUE(barc_gui::controlModeBlocked(true, disarmed, usb, r, true, false).isEmpty());
  EXPECT_EQ(barc_gui::controlModeBlocked(true, disarmed, port(PortState::SIM), r, true, false),
    "real_arm_only");
  EXPECT_EQ(barc_gui::controlModeBlocked(false, disarmed, usb, r, true, false), "real_arm_only");
  EXPECT_EQ(barc_gui::controlModeBlocked(true, disarmed, usb, r, false, false),
    "ctl_block_no_data");
  EXPECT_EQ(barc_gui::controlModeBlocked(true, disarmed, usb, r, true, true),
    "ctl_block_pending");
  EXPECT_EQ(barc_gui::controlModeBlocked(true, armedIdle(), usb, r, true, false),
    "zero_block_armed");
  // J2 and J3 holding after a stop, or drivers by hand: not armed, as the
  // firmware counts it.
  State holding = disarmed;
  holding.drives = 0b000110;
  EXPECT_TRUE(barc_gui::controlModeBlocked(true, holding, usb, r, true, false).isEmpty());
  State moving = disarmed;
  moving.motion_active = true;
  EXPECT_EQ(barc_gui::controlModeBlocked(true, moving, usb, r, true, false), "drv_block_moving");
  // A firmware of another contract has no control mode.
  barc_gui::ReadinessReading old = r;
  old.contract_ok = false;
  EXPECT_EQ(barc_gui::controlModeBlocked(true, disarmed, usb, old, true, false),
    "ctl_block_contract");
}

TEST(ControlMode, the_joints_label_and_the_doors_argument)
{
  EXPECT_STREQ(barc_gui::controlModeKey(false, false), "ctl_open");
  EXPECT_STREQ(barc_gui::controlModeKey(true, true), "ctl_closed");
  EXPECT_STREQ(barc_gui::controlModeKey(true, false), "ctl_closed_open");
  EXPECT_EQ(barc_gui::controlModeArgument(0), "closed:none");
  EXPECT_EQ(barc_gui::controlModeArgument(0b111111), "closed:all");
  EXPECT_EQ(barc_gui::controlModeArgument(0b010111), "closed:j1,j2,j3,j5");
  EXPECT_EQ(barc_gui::controlModeArgument(0b100000), "closed:j6");
}

TEST(Drivers, one_button_for_all_six_rotates_with_the_firmwares_drivers)
{
  barc_gui::ReadinessReading r;
  bool on = false;
  EXPECT_STREQ(barc_gui::allDriversToggle(r, &on), "drv_all_on");   // nothing known
  EXPECT_TRUE(on);
  r.received = true;
  r.drives = 0;
  EXPECT_STREQ(barc_gui::allDriversToggle(r, &on), "drv_all_on");
  EXPECT_TRUE(on);
  r.drives = 0b000110;                   // J2 and J3 holding: some off
  EXPECT_STREQ(barc_gui::allDriversToggle(r, &on), "drv_all_on");
  EXPECT_TRUE(on);
  r.drives = 63;                         // armed, or all six by hand
  EXPECT_STREQ(barc_gui::allDriversToggle(r, &on), "drv_all_off");
  EXPECT_FALSE(on);
}

TEST(Zero, every_driver_on_by_hand_is_disarmed_and_allowed)
{
  State by_hand;
  by_hand.mode = State::MODE_DISABLED;
  by_hand.drivers_by_hand = true;
  by_hand.drives = 63;
  const PortState usb = port(PortState::USB);
  // Energised is not armed: BARC decides, the board obeys.
  EXPECT_TRUE(barc_gui::zeroBlocked(true, by_hand, usb, true, false).isEmpty());
  barc_gui::ReadinessReading r;
  r.received = true;
  r.firmware_known = true;
  r.contract_ok = true;
  EXPECT_TRUE(barc_gui::controlModeBlocked(true, by_hand, usb, r, true, false).isEmpty());
  // Armed: the zero at rest goes (2026-12-08); the control mode is refused.
  EXPECT_TRUE(barc_gui::zeroBlocked(true, armedIdle(), usb, true, false).isEmpty());
  EXPECT_EQ(barc_gui::controlModeBlocked(true, armedIdle(), usb, r, true, false),
    "zero_block_armed");
}

TEST(ControlMode, one_button_turns_everything_over)
{
  unsigned target = 99;
  EXPECT_STREQ(barc_gui::controlModeToggle(0b111111, &target), "ctl_all_open_button");
  EXPECT_EQ(target, 0u);
  EXPECT_STREQ(barc_gui::controlModeToggle(0, &target), "ctl_all_closed_button");
  EXPECT_EQ(target, 63u);
  EXPECT_STREQ(barc_gui::controlModeToggle(0b010111, &target), "ctl_all_closed_button");
  EXPECT_EQ(target, 63u);
  EXPECT_STREQ(barc_gui::controlModeToggle(-1, &target), "ctl_all_closed_button");
}

TEST(Checks, every_named_check_has_a_text_and_an_unknown_one_none)
{
  for (const char * name : {"can", "node", "encoders", "drivers", "tilt", "config", "stop"}) {
    const QString key = barc_gui::checkKey(QString::fromLatin1(name));
    ASSERT_FALSE(key.isEmpty()) << name;
    EXPECT_EQ(barc_gui::table().count(key.toStdString()), 1u) << name;
  }
  EXPECT_TRUE(barc_gui::checkKey(QStringLiteral("check 128")).isEmpty());
}

TEST(Keys, every_key_these_decisions_return_is_in_the_table)
{
  for (const char * key : {"real_arm_only", "drv_block_stop", "drives_release",
      "drv_block_moving", "zero_block_armed", "zero_block_invalid", "zero_block_pending",
      "drives_rearm", "drives_stopped", "drives_armed", "drives_disarmed", "drives_tip",
      "drives_hand_tip", "ctl_open", "ctl_closed", "ctl_closed_open", "ctl_block_contract",
      "ctl_block_no_data", "ctl_block_pending", "drv_all_on", "drv_all_off", "ctl_all_open_button",
      "ctl_all_closed_button"})
  {
    EXPECT_EQ(barc_gui::table().count(key), 1u) << key;
  }
}

int main(int argc, char ** argv)
{
  QCoreApplication app(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

TEST(DrivesStrip, a_joint_that_did_not_follow_does_not_block_the_release)
{
  // The owner, 2026-12-07: that alarm comes from the stop itself and the
  // release clears it, so both the strip and the big button offer the release.
  State s = armedIdle();
  s.estop_latched = true;
  s.mode = State::MODE_ALARM;
  s.alarm_cause = State::ALARM_ENCODER_MISMATCH;
  EXPECT_TRUE(barc_gui::stopReleasable(s));
  DrivesLook look = barc_gui::drivesLook(true, s);
  EXPECT_STREQ(look.key, "drives_release");
  EXPECT_TRUE(look.can);
  // Any other alarm still blocks it, and so does the button on the arm.
  s.alarm_cause = State::ALARM_TILT;
  EXPECT_FALSE(barc_gui::stopReleasable(s));
  EXPECT_STREQ(barc_gui::drivesLook(true, s).key, "drives_stopped");
  s.alarm_cause = State::ALARM_ENCODER_MISMATCH;
  s.estop_hw = true;
  EXPECT_FALSE(barc_gui::stopReleasable(s));
}
