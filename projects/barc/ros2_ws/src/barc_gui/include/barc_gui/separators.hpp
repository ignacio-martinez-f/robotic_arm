// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Thin lines that separate groups of widgets in the motion tab. Defined in
// separators.cpp.

#ifndef BARC_GUI__SEPARATORS_HPP_
#define BARC_GUI__SEPARATORS_HPP_

#include <QFrame>

namespace barc_gui
{

/// A vertical rule to separate two groups on the same row.
QFrame * vRule();

/// A horizontal rule, to split a group into its two halves.
QFrame * hRule();

}  // namespace barc_gui

#endif  // BARC_GUI__SEPARATORS_HPP_
