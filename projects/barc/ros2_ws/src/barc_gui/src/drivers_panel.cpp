// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// DriversPanel: one toggle per driver, for the real arm.

#include "barc_gui/drivers_panel.hpp"

#include <QCheckBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QString>
#include <QVBoxLayout>

#include "barc_gui/status_look.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/status_logic.hpp"

namespace barc_gui
{

using StateMsg = barc_interfaces::msg::SystemState;

// ----------------------------------------------------------------- drivers
DriversPanel::DriversPanel()
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(3);

  note_ = new QLabel();
  note_->setWordWrap(true);
  note_->setStyleSheet(QLatin1String(kGreySmall));
  col->addWidget(note_);

  auto * row = new QHBoxLayout();
  row->setSpacing(8);
  for (int j = 0; j < 6; ++j) {
    auto * box = new QCheckBox(QStringLiteral("J%1").arg(j + 1));
    // A click is a REQUEST: the box goes back to what the firmware says at
    // once, and changes only when /arm_readiness does.
    connect(box, &QCheckBox::clicked, this, [this, j](bool checked) {
        draw();
        emit driverRequested(j + 1, checked);
      });
    boxes_[j] = box;
    row->addWidget(box);
  }
  row->addStretch(1);
  all_ = new QPushButton();
  connect(all_, &QPushButton::clicked, this, [this]() {
      bool on = true;
      allDriversToggle(readiness_, &on);
      emit allDriversRequested(on);
    });
  row->addWidget(all_);
  col->addLayout(row);

  why_ = new QLabel();
  why_->setWordWrap(true);
  col->addWidget(why_);

  retranslate();
}

void DriversPanel::refreshState(const StateMsg & state)
{
  state_ = state;
  has_state_ = true;
  draw();
}

void DriversPanel::refreshPort(const PortState & port)
{
  port_ = port;
  draw();
}

void DriversPanel::refreshReadiness(const ReadinessReading & readiness)
{
  readiness_ = readiness;
  draw();
}

void DriversPanel::markDisconnected()
{
  has_state_ = false;
  draw();
}

void DriversPanel::draw()
{
  const QString blocked = driversBlocked(has_state_, state_, port_);
  // Energised as the FIRMWARE reports it, armed or not: after a stop J2 and
  // J3 keep holding the disarmed arm, and the box says so.
  const bool known = has_state_ && realArm(port_) && readiness_.received;
  for (int j = 0; j < 6; ++j) {
    const bool on = known && (readiness_.drives & (1u << j));
    const bool before = boxes_[j]->blockSignals(true);
    boxes_[j]->setChecked(on);
    boxes_[j]->blockSignals(before);
    boxes_[j]->setEnabled(blocked.isEmpty());
    boxes_[j]->setToolTip(blocked.isEmpty() ? T("drv_box_help") : T(blocked));
  }
  // One button for all six, its label following the firmware's drivers.
  bool all_on = true;
  all_->setText(T(allDriversToggle(readiness_, &all_on)));
  all_->setEnabled(blocked.isEmpty());
  all_->setToolTip(blocked.isEmpty() ? T("drv_all_help")
    : T("drv_all_help") + QStringLiteral("\n\n") + T(blocked));
  // What matters most first: a driver changed by hand stops everything.
  if (has_state_ && state_.drivers_by_hand && realArm(port_)) {
    why_->setText(T("drv_by_hand"));
    why_->setStyleSheet(QLatin1String(kAmber));
    why_->setVisible(true);
  } else if (!blocked.isEmpty()) {
    why_->setText(T(blocked));
    why_->setStyleSheet(QLatin1String(kGreySmall));
    why_->setVisible(true);
  } else {
    why_->setVisible(false);
  }
}

void DriversPanel::retranslate()
{
  setTitle(T("group_drivers"));
  note_->setText(T("drv_note"));
  draw();
}

}  // namespace barc_gui
