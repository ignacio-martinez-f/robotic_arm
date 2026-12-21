// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Implements no_wheel_combo.hpp.

#include "barc_gui/no_wheel_combo.hpp"

#include <QWheelEvent>

namespace barc_gui
{

void NoWheelCombo::wheelEvent(QWheelEvent * event)
{
  event->ignore();
}

}  // namespace barc_gui
