// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The unit angles are read and typed in.
//
// ONE UNIT for the whole window, which is why it lives here and not in the
// panel that switches it. A panel showing degrees next to another in radians
// is the kind of screen where a number copied from one line to the next sends
// the arm somewhere else.
//
// UNDERNEATH IT IS ALWAYS DEGREES. input_router speaks degrees -- `jog +rx:5`,
// `set_jog_step deg:5`, `joint j3:45` -- and this only changes how values are
// shown and how what the operator types is read. Converting only at the edge
// means the event log, the rejection messages and what one would type by hand
// on the command line say the same whatever the unit.
//
// Changing it is like changing the language: the whole window is repainted.
// That is why the switch repaints nothing on its own -- it signals, and
// whoever owns the window asks everybody for their text again.

#ifndef BARC_GUI__UNITS_HPP_
#define BARC_GUI__UNITS_HPP_

#include <QString>

namespace barc_gui
{

/// The two units an angle can be shown in.
enum class AngleUnit
{
  Degrees,
  Radians,
};

/// The angle unit of the whole window.
class Units
{
public:
  /// The one instance. Called through `units()`.
  static Units & instance();

  /// The unit in use now.
  AngleUnit angle() const {return angle_;}
  /// Returns true only if it really changed, so nothing is repainted for nothing.
  bool change(AngleUnit a);
  /// Switches between degrees and radians. Called by the unit button.
  void toggle() {change(angle_ == AngleUnit::Degrees ? AngleUnit::Radians : AngleUnit::Degrees);}

  /// From degrees -- what is stored and what travels -- to what is shown.
  double present(double degrees) const;
  /// And back: from what the operator types to degrees.
  double toDegrees(double value) const;

  /// The suffix that goes with a number, with its leading space.
  QString suffix() const;
  /// The unit's name, for the button that switches it.
  QString name() const;
  /// How many decimals are SHOWN. It does not round the number: only the display.
  int decimals() const;
  /// A value in degrees, written in the current unit and without a suffix.
  /**
   * It exists so that the step list, the joints line and the coordinates do
   * not each pick their own format: left to themselves, radians would show
   * 0.004363 and 0.0044 for the same step. Fixed decimals, two in degrees and
   * three in radians, so the decimal point falls in the same place down a
   * whole column.
   */
  QString format(double degrees) const;

private:
  Units() = default;
  /// The unit in use. Degrees at start.
  AngleUnit angle_ {AngleUnit::Degrees};
};

/// Shortcut for `Units::instance()`.
inline Units & units() {return Units::instance();}

}  // namespace barc_gui

#endif  // BARC_GUI__UNITS_HPP_
