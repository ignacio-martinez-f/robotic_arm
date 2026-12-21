// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A combo box that leaves the mouse wheel to the scrolling area around it. It
// is used by the selectors of the motion, routines, tool and status tabs
// (coordinates_panel.hpp, motion_tab.hpp, routines_tab.hpp, tool_tab.hpp,
// link_panel.hpp). It is a header of its own so each tab includes only this
// and not the window.

#ifndef BARC_GUI__NO_WHEEL_COMBO_HPP_
#define BARC_GUI__NO_WHEEL_COMBO_HPP_

#include <QComboBox>

namespace barc_gui
{

/// A combo box whose value the mouse wheel does not change.
/**
 * Inside a scrolling area, the wheel over a combo box changes ITS value
 * instead of moving the panel. That changes the reference frame by accident,
 * and with it the meaning of every number beside it. The event is IGNORED,
 * not consumed, so it goes up to the area and the panel moves, which is what
 * was being asked for.
 *
 * The jog's step selectors (step_mm_ and step_deg_ in motion_tab.cpp) are
 * NoWheelCombo for the same reason.
 */
class NoWheelCombo : public QComboBox
{
  Q_OBJECT

public:
  using QComboBox::QComboBox;

protected:
  /// Ignores the wheel event so it travels up to the enclosing scroll area.
  void wheelEvent(QWheelEvent * event) override;
};

}  // namespace barc_gui

#endif  // BARC_GUI__NO_WHEEL_COMBO_HPP_
