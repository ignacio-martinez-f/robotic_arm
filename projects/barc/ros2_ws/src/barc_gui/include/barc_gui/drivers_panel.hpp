// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The drivers box of the status column. Implemented in drivers_panel.cpp.

#ifndef BARC_GUI__DRIVERS_PANEL_HPP_
#define BARC_GUI__DRIVERS_PANEL_HPP_

#include <QCheckBox>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>

#include <barc_interfaces/msg/system_state.hpp>

#include "barc_gui/readings.hpp"

namespace barc_gui
{

/// One toggle per driver, behind the Advanced switch: the real arm only.
/**
 * Each box says whether that joint's driver is ENERGISED as the firmware
 * reports it (ArmReadiness.drives), armed or not: after a stop some drivers
 * keep holding the disarmed arm. A click does
 * not change the box: the window warns first, and mode_manager's set_driver
 * is called only on yes. From then on the arm stays still and refuses every
 * motion (SystemState.drivers_by_hand) until it is armed again with every
 * driver on: the drives strip says "Rearmar" for it.
 */
class DriversPanel : public QGroupBox
{
  Q_OBJECT

public:
  /// Builds the six boxes and the "all" button, all unchecked.
  DriversPanel();
  /// The last /system_state: whether the boxes may be used and whether a driver
  /// was changed by hand. Called with every state message.
  void refreshState(const barc_interfaces::msg::SystemState & state);
  /// The port in use: the boxes work only on the real arm. Called when the
  /// port state changes.
  void refreshPort(const PortState & port);
  /// The last /arm_readiness: which drivers are energised. Called with every
  /// readiness message.
  void refreshReadiness(const ReadinessReading & readiness);
  /// Without /system_state nothing is known: the boxes go dim.
  void markDisconnected();
  /// Sets the texts in the language in use. Called by the window when the
  /// language changes.
  void retranslate();

signals:
  /// A box clicked: turn joint `joint`'s driver on or off. Nothing changed yet.
  void driverRequested(int joint, bool on);
  /// "Energizar todos" (true) or "Desenergizar todos" (false) pressed.
  /// Nothing changed yet: the window warns.
  void allDriversRequested(bool on);

private:
  /// Paints the boxes, the button and the reason from the last data.
  void draw();

  QLabel * note_ {nullptr};
  QCheckBox * boxes_[6] {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  QPushButton * all_ {nullptr};
  QLabel * why_ {nullptr};
  barc_interfaces::msg::SystemState state_;
  bool has_state_ {false};
  PortState port_;
  ReadinessReading readiness_;
};

}  // namespace barc_gui

#endif  // BARC_GUI__DRIVERS_PANEL_HPP_
