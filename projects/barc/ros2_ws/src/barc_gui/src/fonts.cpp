// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Implements fonts.hpp.

#include "barc_gui/fonts.hpp"

namespace barc_gui
{

QFont mono(int point)
{
  QFont f(QStringLiteral("monospace"), point);
  f.setStyleHint(QFont::TypeWriter);
  return f;
}

}  // namespace barc_gui
