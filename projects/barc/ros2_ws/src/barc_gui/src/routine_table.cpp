// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Definition of table(), declared in routine_table.hpp.

#include "barc_gui/routine_table.hpp"

#include <QAbstractItemView>
#include <QHeaderView>

namespace barc_gui
{

/// See routine_table.hpp.
QTableWidget * table(int columns)
{
  auto * t = new QTableWidget(0, columns);
  t->setSelectionBehavior(QAbstractItemView::SelectRows);
  t->setSelectionMode(QAbstractItemView::SingleSelection);
  t->setEditTriggers(QAbstractItemView::NoEditTriggers);
  t->setShowGrid(false);
  t->setWordWrap(false);
  t->setAlternatingRowColors(false);
  t->verticalHeader()->hide();
  t->verticalHeader()->setDefaultSectionSize(20);
  t->horizontalHeader()->setHighlightSections(false);
  t->horizontalHeader()->setStretchLastSection(true);
  t->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  return t;
}

}  // namespace barc_gui
