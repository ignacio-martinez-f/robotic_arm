// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What the teaching page's table and fields share: a read-only table cell and
// the speed limits. Defined in teach_cells.cpp; used by teach_tab.cpp and
// teach_tab_steps.cpp.

#ifndef BARC_GUI__TEACH_CELLS_HPP_
#define BARC_GUI__TEACH_CELLS_HPP_

#include <QString>
#include <QTableWidget>

namespace barc_gui
{

/// A table cell that can be selected but not edited, text aligned by `align`
/// and centred vertically; the table owns it once set.
QTableWidgetItem * cell(const QString & text, Qt::Alignment align = Qt::AlignLeft);

/// The speeds a point may ask for, in per cent: the same floor as the
/// library's run speed, below which the arm barely moves.
/// The lowest speed a point may ask for [%].
constexpr int kMinSpeed = 5;
/// The speed a new point asks for [%].
constexpr int kDefaultSpeed = 50;

}  // namespace barc_gui

#endif  // BARC_GUI__TEACH_CELLS_HPP_
