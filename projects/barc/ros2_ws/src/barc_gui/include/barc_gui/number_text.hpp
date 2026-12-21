// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Numbers as the text the Tool tab shows: one value, and a three-vector.

#ifndef BARC_GUI__NUMBER_TEXT_HPP_
#define BARC_GUI__NUMBER_TEXT_HPP_

#include <QString>

namespace barc_gui
{

/// `v` in fixed notation with `decimals` digits after the point.
QString num(double v, int decimals = 1);
/// Three numbers as `x, y, z`, each with `decimals` digits (see `num`).
QString vec(double x, double y, double z, int decimals = 1);

}  // namespace barc_gui

#endif  // BARC_GUI__NUMBER_TEXT_HPP_
