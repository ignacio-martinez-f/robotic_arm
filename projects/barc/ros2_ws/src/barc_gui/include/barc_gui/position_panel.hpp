// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The panel of the tip's position in the status column. Implemented in
// position_panel.cpp.

#ifndef BARC_GUI__POSITION_PANEL_HPP_
#define BARC_GUI__POSITION_PANEL_HPP_

#include <QGroupBox>
#include <QLabel>
#include <QString>

#include "barc_gui/readings.hpp"

namespace barc_gui
{

/// The coordinate system the numbers are written in: Cartesian, cylindrical or
/// spherical.
/**
 * NOT WIRED IN. Nothing outside position_panel uses it: only setMode takes it.
 * It was meant to follow the system chosen in the motion menu, so the screen
 * and the arm talk about the same point. Missing: a caller that passes it the
 * motion menu's choice.
 */
enum class CoordSystem {Cartesian, Cylindrical, Spherical};

/// Where the tip is: four lines of numbers (WPos, TCP origin, MPos, BPos) and
/// the frame and system label. Filled by present() from the TCP reading.
/**
 * Compact on purpose: in this menu what matters is knowing WHERE it is, not
 * working with it. Choosing the frame and the coordinate system belongs to the
 * motion menu, which is the one that uses them -- having them here invites
 * changing them by accident and leaves the numbers meaning something else
 * without anything saying so.
 */
class PositionPanel : public QGroupBox
{
  Q_OBJECT

public:
  /// Builds the four rows and the labels, with no reading yet.
  PositionPanel();
  /// Returns the WPos line it paints, so the corner does not compute it again.
  QString present(const TcpReading & tcp);
  /// Under which frame and in which system the numbers are being read.
  /**
   * NOT WIRED IN. Nothing calls this. It was meant to be called by the window
   * with the motion menu's frame and system, so the label follows them.
   * Missing: the window passing it the motion menu's frame and system.
   *
   * It is NOT chosen here: it is shown. Choosing belongs to the motion menu,
   * which is the one that uses them. A drop-down in this tab invites changing
   * it by accident and leaves the numbers beside it meaning something else
   * without anything saying so. Showing it does matter: without the label,
   * three bare numbers do not say what they are measured against.
   */
  void setMode(bool relative, CoordSystem coord_system);
  /// Sets the texts of the group in the language in use. Called by the window
  /// when the language changes.
  void retranslate();

private:
  /// The three numbers (mm) as text in the system shown; degrees for angles.
  QString compose(double x, double y, double z) const;

  QLabel * e_machine_ {nullptr};
  QLabel * line_ {nullptr};
  QLabel * e_work0_ {nullptr};
  QLabel * work0_ {nullptr};
  QLabel * e_work_ {nullptr};
  QLabel * work_ {nullptr};
  QLabel * e_base_ {nullptr};
  QLabel * base_ {nullptr};
  QLabel * note_ {nullptr};
  QLabel * mode_ {nullptr};
  TcpReading last_reading_;
  bool relative_ {false};
  CoordSystem coord_system_ {CoordSystem::Cartesian};
};

}  // namespace barc_gui

#endif  // BARC_GUI__POSITION_PANEL_HPP_
