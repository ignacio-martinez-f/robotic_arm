// What the Status tab lets the operator press, decided from what is published.
//
// WHAT IT GUARDS
//   The drives strip, the driver toggles and "Set zero" each decide from
//   /system_state and /link_state alone (drivesLook, driversBlocked,
//   zeroBlocked in status_panels.hpp). These are the rules the backend
//   enforces as well -- mode_manager's enable and set_driver, the firmware's
//   zero -- and a button lit where the backend says no is a button that only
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

TEST(Zero, only_disarmed_with_the_encoder_reading_and_one_at_a_time)
{
  State disarmed;
  disarmed.mode = State::MODE_DISABLED;
  const PortState usb = port(PortState::USB);
  EXPECT_TRUE(barc_gui::zeroBlocked(true, disarmed, usb, true, false).isEmpty());
  EXPECT_EQ(barc_gui::zeroBlocked(true, disarmed, usb, false, false), "zero_block_invalid");
  EXPECT_EQ(barc_gui::zeroBlocked(true, disarmed, usb, true, true), "zero_block_pending");
  EXPECT_EQ(barc_gui::zeroBlocked(true, armedIdle(), usb, true, false), "zero_block_armed");
  EXPECT_EQ(barc_gui::zeroBlocked(true, disarmed, port(PortState::SIM), true, false),
    "real_arm_only");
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
      "drives_hand_tip"})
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
