// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The colour helpers shared by the status panels (see status_look.hpp).

#include "barc_gui/status_look.hpp"

#include <QString>

#include <barc_interfaces/msg/system_state.hpp>

namespace barc_gui
{

using StateMsg = barc_interfaces::msg::SystemState;

// See status_look.hpp.
void severity(uint8_t sev, QString * key, QString * color)
{
  switch (sev) {
    case StateMsg::SEVERITY_NOTICE:
      *key = QStringLiteral("sev_notice"); *color = QStringLiteral("#d9a520"); return;
    case StateMsg::SEVERITY_BLOCK:
      *key = QStringLiteral("sev_blocking"); *color = QStringLiteral("#a4161a"); return;
    case StateMsg::SEVERITY_HALT:
      *key = QStringLiteral("sev_halt"); *color = QStringLiteral("#a4161a"); return;
    case StateMsg::SEVERITY_DEENERGISE:
      *key = QStringLiteral("sev_cut"); *color = QStringLiteral("#6a040f"); return;
    default:
      *key = QStringLiteral("sev_blocking"); *color = QStringLiteral("#a4161a"); return;
  }
}

// See status_look.hpp.
QString escapeHtml(const QString & text)
{
  return text.toHtmlEscaped();
}

}  // namespace barc_gui
