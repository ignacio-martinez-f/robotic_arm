// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The faces the window draws with: the monospaced face of the numbers. It is
// used by the status panels, the motion tab, the command line and the log. It
// is a header of its own so a panel that only needs a font does not have to
// include the window.

#ifndef BARC_GUI__FONTS_HPP_
#define BARC_GUI__FONTS_HPP_

#include <QFont>

namespace barc_gui
{

/// The typeface of the numbers that are read at a glance. `point` is the size
/// in points; called whenever a panel sets the font of a value.
/**
 * Monospaced so the columns do not dance: with a proportional one, a -100.0
 * and a 99.9 do not end in the same column and the eye has to reread each
 * line instead of sweeping over them.
 */
QFont mono(int point = 9);

}  // namespace barc_gui

#endif  // BARC_GUI__FONTS_HPP_
