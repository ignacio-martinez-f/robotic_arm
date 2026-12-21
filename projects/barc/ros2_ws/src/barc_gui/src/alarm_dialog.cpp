// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// AlarmDialog: the bubble that lists the active alarms with cause and remedy.

#include "barc_gui/alarm_dialog.hpp"

#include <vector>

#include <QDialog>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QString>
#include <QStringList>
#include <QVBoxLayout>
#include <QWidget>

#include "barc_gui/status_look.hpp"
#include "barc_gui/texts.hpp"

namespace barc_gui
{

using StateMsg = barc_interfaces::msg::SystemState;
using AlarmMsg = barc_interfaces::msg::Alarm;

namespace
{

/// The cause of an alarm and its text key.
QString alarmKey(uint8_t cause)
{
  switch (cause) {
    case StateMsg::ALARM_TILT: return QStringLiteral("al_tilt");
    case StateMsg::ALARM_JOINT_LIMIT: return QStringLiteral("al_limit");
    case StateMsg::ALARM_ENCODER_MISMATCH: return QStringLiteral("al_encoder");
    case StateMsg::ALARM_HOMING_FAILED: return QStringLiteral("al_homing");
    case StateMsg::ALARM_ROUTINE_INVALID: return QStringLiteral("al_routine");
    case StateMsg::ALARM_ENCODER_LOST: return QStringLiteral("al_enc_lost");
    case StateMsg::ALARM_ENCODER_BUS: return QStringLiteral("al_enc_bus");
    case StateMsg::ALARM_DRIVER_FAULT: return QStringLiteral("al_driver");
    case StateMsg::ALARM_ROUTINE_FAILED: return QStringLiteral("al_routine_failed");
    default: return QStringLiteral("al_other");
  }
}

}  // namespace

// ------------------------------------------------------------------ bubble
AlarmDialog::AlarmDialog(QWidget * parent, Bridge * bridge, bool has_restart)
: QDialog(parent), bridge_(bridge)
{
  setWindowFlags(Qt::Tool | Qt::WindowTitleHint | Qt::WindowCloseButtonHint);
  setModal(false);
  resize(420, 320);

  auto * col = new QVBoxLayout(this);

  auto * scroll = new QScrollArea();
  scroll->setWidgetResizable(true);
  body_ = new QLabel();
  body_->setWordWrap(true);
  body_->setTextFormat(Qt::RichText);
  body_->setAlignment(Qt::AlignTop);
  body_->setMargin(6);
  scroll->setWidget(body_);
  col->addWidget(scroll, 1);

  auto * row = new QHBoxLayout();
  clear_ = new QPushButton();
  connect(clear_, &QPushButton::clicked, this, &AlarmDialog::clearRequested);
  row->addWidget(clear_);

  restart_ = new QPushButton();
  connect(restart_, &QPushButton::clicked, this, &AlarmDialog::restartRequested);
  // With no restart command configured it is not offered: an installation
  // that has not said how it restarts must not be guessed at.
  restart_->setVisible(has_restart);
  row->addWidget(restart_);

  row->addStretch(1);
  close_ = new QPushButton();
  connect(close_, &QPushButton::clicked, this, &QDialog::hide);
  row->addWidget(close_);
  col->addLayout(row);

  retranslate();
}

void AlarmDialog::present(const std::vector<AlarmMsg> & alarms)
{
  alarms_ = alarms;
  draw();
}

void AlarmDialog::draw()
{
  if (alarms_.empty()) {
    body_->setText(QStringLiteral("<i>%1</i>").arg(T("alarms_none")));
    return;
  }
  QStringList pieces;
  for (const auto & a : alarms_) {
    QString severity_key, color;
    severity(a.severity, &severity_key, &color);
    QStringList block;
    block << QStringLiteral("<b>%1</b> &mdash; %2 <span style='color:%3'>[%4]</span>")
      .arg(T("alarm_header").arg(static_cast<int>(a.cause)), T(alarmKey(a.cause)),
      color, T(severity_key));
    // The detail and the action are written by whoever raised the alarm; the
    // system translator translates them, not the text table.
    if (!a.detail.empty()) {
      block << escapeHtml(bridge_->text(QString::fromStdString(a.detail)));
    }
    if (!a.action.empty()) {
      block << QStringLiteral("<i>%1</i>")
        .arg(escapeHtml(bridge_->text(QString::fromStdString(a.action))));
    }
    pieces << block.join(QStringLiteral("<br>"));
  }
  body_->setText(pieces.join(QStringLiteral("<hr>")));
}

void AlarmDialog::retranslate()
{
  setWindowTitle(T("alarms_dialog"));
  clear_->setText(T("alarm_clear"));
  restart_->setText(T("alarm_restart"));
  close_->setText(T("button_close"));
  draw();
}

}  // namespace barc_gui
