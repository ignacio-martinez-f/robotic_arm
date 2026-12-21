// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// cell(), declared in teach_cells.hpp.

#include <QString>
#include <QTableWidget>

#include "barc_gui/teach_cells.hpp"

namespace barc_gui
{

QTableWidgetItem * cell(const QString & text, Qt::Alignment align)
{
  auto * item = new QTableWidgetItem(text);
  item->setFlags(Qt::ItemIsSelectable | Qt::ItemIsEnabled);
  item->setTextAlignment(align | Qt::AlignVCenter);
  return item;
}

}  // namespace barc_gui
