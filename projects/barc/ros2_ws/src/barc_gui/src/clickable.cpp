// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Implements clickable.hpp.

#include "barc_gui/clickable.hpp"

namespace barc_gui
{

void Clickable::mousePressEvent(QMouseEvent * event)
{
  emit pressed();
  QLabel::mousePressEvent(event);
}

}  // namespace barc_gui
