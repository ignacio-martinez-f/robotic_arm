// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The tooltip wrapper shared by the routines, teach and tool tabs.

#ifndef BARC_GUI__WRAPPED_TIP_HPP_
#define BARC_GUI__WRAPPED_TIP_HPP_

#include <QString>

namespace barc_gui
{

/// Tooltip text that wraps instead of running across the screen: `text` is
/// escaped and put in a wrapping paragraph. The single copy used by the
/// routines, teach and tool tabs.
QString wrapped(const QString & text);

}  // namespace barc_gui

#endif  // BARC_GUI__WRAPPED_TIP_HPP_
