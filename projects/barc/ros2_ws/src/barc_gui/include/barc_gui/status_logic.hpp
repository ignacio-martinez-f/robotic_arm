// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#ifndef BARC_GUI__STATUS_LOGIC_HPP_
#define BARC_GUI__STATUS_LOGIC_HPP_

#include <QString>

#include <barc_interfaces/msg/system_state.hpp>

#include "barc_gui/readings.hpp"

namespace barc_gui
{

// What the drives strip, the driver toggles and "Set zero" may do, decided
// from what is published and nothing else. Free functions, so the tests can
// pin them without a display.

/// The drives strip at the bottom of the link panel: what it says, its colour,
/// whether it can be pressed and what pressing it asks for.
struct DrivesLook
{
  enum Action {NONE, ENABLE, DISABLE, REARM};
  const char * key;      ///< its word: drives_disarmed, _armed, _stopped, _rearm
  const char * colour;
  bool can;
  Action action;
  const char * tip;      ///< its tooltip's key
};

/// The strip from /system_state alone. `has_state` false: nothing known.
/**
 *   grey       no arm: nothing to press
 *   red        Desarmado: press to arm (ENABLE)
 *   amber      Armado, the first HOME not done yet
 *   green      Armado: press, in IDLE, to disarm (DISABLE, after a question)
 *   dark red   En paro: the stop latched with the button down or an alarm
 *              that blocks: nothing to press
 *   orange     Rearmar after a stop (REARM, the door's `estop`), or after a
 *              driver was changed by hand (drivers_by_hand): ENABLE again,
 *              which turns every driver on and sends the arm HOME first
 */
DrivesLook drivesLook(bool has_state, const barc_interfaces::msg::SystemState & state);

/// Whether a latched stop can be released from the screen: the button on the
/// arm is up and no alarm blocks it. A joint that did not follow its order
/// (ALARM_ENCODER_MISMATCH) does not block it: that alarm comes from the stop
/// itself, and releasing the stop is what clears it.
/// The big stop button and the drives strip ask the same question here.
bool stopReleasable(const barc_interfaces::msg::SystemState & state);

/// Whether the port is the real arm's: USB or WiFi. The firmware's readiness,
/// the encoders and the drivers exist only there.
bool realArm(const PortState & port);

/// Why the driver toggles cannot be used now, as a text key; empty when they
/// can: the real arm, connected, state known, no stop latched and nothing
/// moving. Armed or not does not matter here.
QString driversBlocked(
  bool has_state, const barc_interfaces::msg::SystemState & state, const PortState & port);

/// The drivers panel's one button for all six: its text key and what it
/// asks for, from the drivers energised as the firmware reports them
/// (ArmReadiness.drives). Any off (or nothing known): `drv_all_on`, every
/// driver on; all six on: `drv_all_off`, every driver off. Either way by
/// hand: the arm stays DISABLED (energised is not armed). It can be pressed
/// when the boxes can (driversBlocked).
const char * allDriversToggle(const ReadinessReading & readiness, bool * on);

/// Why one encoder's "Set zero" cannot be used now, as a text key; empty when
/// it can: the real arm, connected, state known, no other zero waiting for its
/// answer, nothing moving and that encoder reading. Armed or not does not
/// matter: the arm holds its posture while each zero is set.
QString zeroBlocked(
  bool has_state, const barc_interfaces::msg::SystemState & state, const PortState & port,
  bool encoder_valid, bool pending);

/// The text key of one joint's control mode in the Joints box (contract 3):
/// `ctl_open`, `ctl_closed`, or `ctl_closed_open` when it is configured
/// closed loop and runs open loop (its encoder not reading, or no zero saved).
const char * controlModeKey(bool closed_loop, bool closed_active);

/// Why the Control mode box cannot be used now, as a text key; empty when it
/// can: the real arm connected, a firmware of this BARC's contract (version
/// 3 has the control mode; one of another version does not), its encoders
/// reported, no other change waiting for its answer, not armed (BARC's
/// state, SystemState.drives_enabled; all six on by hand is not armed) and
/// nothing moving. arm_control
/// asks the same before it sends it, and the firmware has the last word.
QString controlModeBlocked(
  bool has_state, const barc_interfaces::msg::SystemState & state, const PortState & port,
  const ReadinessReading & readiness, bool encoders_known, bool pending);

/// The Control mode box's one button that turns everything over: its text
/// key and the mask it asks for. Every joint closed loop on the board:
/// `ctl_all_open_button`, mask 0; anything else (none known included):
/// `ctl_all_closed_button`, mask 63.
const char * controlModeToggle(int board_mask, unsigned * target);

/// The door's argument for a closed-loop mask: `closed:j1,j2,j5`,
/// `closed:all` or `closed:none` (input_router's `control_mode`).
QString controlModeArgument(unsigned closed_mask);

/// The text key of one of the arming checklist's checks (ArmReadiness.
/// checks_failed: can, node, encoders, drivers, tilt, config, stop); empty for
/// a name this window does not know, which is then shown as it came.
QString checkKey(const QString & name);

}  // namespace barc_gui

#endif  // BARC_GUI__STATUS_LOGIC_HPP_
