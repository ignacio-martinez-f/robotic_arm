// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// AlarmsPanel: the count of active alarms, coloured by the worst.

#include "barc_gui/alarms_panel.hpp"

#include <vector>

#include <QFont>
#include <QLabel>
#include <QString>
#include <QVBoxLayout>

#include <barc_interfaces/msg/system_state.hpp>

#include "barc_gui/clickable.hpp"
#include "barc_gui/status_look.hpp"
#include "barc_gui/texts.hpp"

namespace barc_gui
{

using StateMsg = barc_interfaces::msg::SystemState;
using AlarmMsg = barc_interfaces::msg::Alarm;

// ------------------------------------------------------------------ alarms
AlarmsPanel::AlarmsPanel()
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(2);

  count_ = new Clickable();
  count_->setAlignment(Qt::AlignCenter);
  count_->setMinimumHeight(30);
  count_->setCursor(Qt::PointingHandCursor);
  connect(count_, &Clickable::pressed, this, &AlarmsPanel::pressed);
  QFont f;
  f.setBold(true);
  count_->setFont(f);
  col->addWidget(count_);

  hint_ = new QLabel();
  hint_->setStyleSheet(QLatin1String(kGreySmall));
  hint_->setAlignment(Qt::AlignCenter);
  col->addWidget(hint_);

  retranslate();
}

void AlarmsPanel::refresh(const std::vector<AlarmMsg> & alarms)
{
  alarms_ = alarms;
  draw();
}

void AlarmsPanel::draw()
{
  if (alarms_.empty()) {
    count_->setText(T("alarms_none"));
    count_->setStyleSheet(QLatin1String(kGrey));
    hint_->setText(QString());
    return;
  }
  // The WORST one sets the colour: a list with a notice and a block is not
  // yellow, because something is preventing the arm from moving.
  bool has_cut = false;
  bool all_notice = true;
  for (const auto & a : alarms_) {
    if (a.severity == StateMsg::SEVERITY_DEENERGISE) {
      has_cut = true;
    }
    if (a.severity != StateMsg::SEVERITY_NOTICE) {
      all_notice = false;
    }
  }
  const QString background = has_cut ? QStringLiteral("#6a040f")
    : (all_notice ? QStringLiteral("#d9a520") : QStringLiteral("#a4161a"));
  const QString letter = all_notice && !has_cut
    ? QStringLiteral("#000000") : QStringLiteral("#ffffff");

  count_->setText(T("alarms_present").arg(static_cast<int>(alarms_.size())));
  count_->setStyleSheet(
    QStringLiteral("background: %1; color: %2; border-radius: 3px;")
    .arg(background, letter));
  hint_->setText(T("alarms_view"));
}

void AlarmsPanel::retranslate()
{
  setTitle(T("group_alarms"));
  draw();
}

}  // namespace barc_gui
