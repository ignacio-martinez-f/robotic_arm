// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The coordinates block of the motion tab: the tip's six numbers, the joint
// angles and the work space selector. Implemented in coordinates_panel.cpp.

#ifndef BARC_GUI__COORDINATES_PANEL_HPP_
#define BARC_GUI__COORDINATES_PANEL_HPP_

#include <QGroupBox>
#include <QLabel>

#include "barc_gui/bridge.hpp"
#include "barc_gui/readings.hpp"

namespace barc_gui
{

class NoWheelCombo;   // in no_wheel_combo.hpp

/// Where the tip is, drawn instead of written.
/**
 * Six numbers with their axis in front, in two blocks -- position and
 * orientation -- and each letter in the colour that axis has in the 3D view.
 * A line of running text fits in less space and reads worse: commas have to
 * be counted to find the Y, and there is no room left for the orientation.
 *
 * And the work space is chosen HERE, because this is where its numbers show.
 * Choosing it somewhere else would mean going back and forth to check that
 * the change did what was expected.
 */
class CoordinatesPanel : public QGroupBox
{
  Q_OBJECT

public:
  /// Builds the panel. `bridge` must outlive it; the selector sends
  /// `set_work_space` through it.
  explicit CoordinatesPanel(Bridge * bridge);

  /// The latest tip reading, drawn in the active space [mm and the set angle
  /// unit]. Called on every reading.
  void setTcp(const TcpReading & tcp);
  /// The joint angles, on one line. It does not replace the panel in the
  /// status tab: there each one has its encoder and its backlash, here only
  /// the number, because while moving it helps to know where they are without
  /// switching tabs.
  void setJoints(const JointReadings & joints);
  /// The active space and its origin, as the system states them.
  void refresh(const barc_interfaces::msg::SystemState & state);
  /// Rewrites the texts, the unit labels and the space list in the language
  /// and angle unit that are set. Called when either changes.
  void retranslate();

private:
  /// Paints the six numbers, or dashes and the notice when there is nothing
  /// valid to show.
  void draw();

  Bridge * bridge_ {nullptr};
  QLabel * e_position_ {nullptr};
  QLabel * e_orientation_ {nullptr};
  QLabel * value_[6] {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  /// The three angle ones change with the unit; the mm ones, never.
  QLabel * unit_[6] {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  QLabel * e_space_ {nullptr};
  NoWheelCombo * space_ {nullptr};
  QLabel * notice_ {nullptr};
  QLabel * joints_ {nullptr};
  JointReadings last_joints_;

  TcpReading tcp_;
  double origin_[3] {0.0, 0.0, 0.0};
  bool origin_set_ {false};
  int active_space_ {0};
  /// So as not to resend `set_work_space` when the combo changes because the
  /// system moved it: that would be asking it to do what it already did.
  bool setting_space_ {false};
};

}  // namespace barc_gui

#endif  // BARC_GUI__COORDINATES_PANEL_HPP_
