// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The read-only table shared by the routines tab (steps and signal values).
// Defined in routine_table.cpp.

#ifndef BARC_GUI__ROUTINE_TABLE_HPP_
#define BARC_GUI__ROUTINE_TABLE_HPP_

#include <QString>
#include <QTableWidget>

namespace barc_gui
{

/// A read-only table of whole rows, one at a time, with no grid.
QTableWidget * table(int columns);

}  // namespace barc_gui

#endif  // BARC_GUI__ROUTINE_TABLE_HPP_
