// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Implements units.hpp: the angle unit of the window and the conversions to and
// from degrees.

#include "barc_gui/units.hpp"

#include <cmath>

namespace barc_gui
{

namespace
{
// Radians in one degree [rad/deg].
constexpr double kRadPerDeg = 0.017453292519943295;
}

Units & Units::instance()
{
  static Units u;
  return u;
}

bool Units::change(AngleUnit a)
{
  if (a == angle_) {
    return false;
  }
  angle_ = a;
  return true;
}

double Units::present(double degrees) const
{
  return angle_ == AngleUnit::Radians ? degrees * kRadPerDeg : degrees;
}

double Units::toDegrees(double value) const
{
  return angle_ == AngleUnit::Radians ? value / kRadPerDeg : value;
}

// "grad" and not the degree sign. The sign reads well on its own, but next to
// "rad" it does not contrast: two labels meant to be compared at a glance are
// easier to compare when they are the same kind of thing. It also keeps every
// string that crosses the interface in plain ASCII.
QString Units::suffix() const
{
  return angle_ == AngleUnit::Radians
         ? QStringLiteral(" rad") : QStringLiteral(" grad");
}

QString Units::name() const
{
  return angle_ == AngleUnit::Radians
         ? QStringLiteral("rad") : QStringLiteral("grad");
}

int Units::decimals() const
{
  // Three in radians. With one or two, a one-degree step -- 0.017 -- would show
  // as 0.0 and the operator would think it was not stored; with four, the
  // numbers grow so long that six joints do not fit on one line. With three,
  // the finest step on offer (0.25 degrees = 0.004 rad) is still visible.
  return angle_ == AngleUnit::Radians ? 3 : 2;
}

QString Units::format(double degrees) const
{
  // FIXED decimals in both units, even if degrees carry spare zeros: two
  // numbers read down a column compare at a glance when they have the same
  // shape, and with significant figures the decimal point would wander from
  // line to line. The extra digit costs one character; hunting for the point
  // costs the whole reading.
  return QString::number(present(degrees), 'f', decimals());
}

}  // namespace barc_gui
