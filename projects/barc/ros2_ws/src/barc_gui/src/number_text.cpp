// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The definitions of number_text.hpp, used by the Tool tab's files.

#include "barc_gui/number_text.hpp"

namespace barc_gui
{

QString num(double v, int decimals)
{
  return QString::number(v, 'f', decimals);
}

QString vec(double x, double y, double z, int decimals)
{
  return QStringLiteral("%1, %2, %3").arg(num(x, decimals), num(y, decimals), num(z, decimals));
}

}  // namespace barc_gui
