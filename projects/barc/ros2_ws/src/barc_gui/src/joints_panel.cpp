// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// JointsPanel: the angle of each joint, its encoder and its "Set zero".

#include "barc_gui/joints_panel.hpp"

#include <QGridLayout>
#include <QLabel>
#include <QString>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <arm_interfaces/msg/arm_fault.hpp>

#include "barc_gui/fonts.hpp"
#include "barc_gui/status_look.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/units.hpp"
#include "barc_gui/status_logic.hpp"

namespace barc_gui
{

using StateMsg = barc_interfaces::msg::SystemState;

namespace
{

/// What the arm says about the encoder of a joint.
/**
 * With no fault it shows "ok" in GREY, not in green: grey is "no news", and
 * green would claim a check that does not exist.
 */
void encoder(bool known, uint8_t fault, QString * key, QString * color)
{
  using FaultMsg = arm_interfaces::msg::ArmFault;
  if (known && fault == FaultMsg::FAULT_ENCODER_LOST) {
    *key = QStringLiteral("enc_lost"); *color = QStringLiteral("#a4161a");
  } else if (known && fault == FaultMsg::FAULT_ENCODER_BUS) {
    *key = QStringLiteral("enc_bus"); *color = QStringLiteral("#a4161a");
  } else if (known && fault == FaultMsg::FAULT_DRIVER) {
    *key = QStringLiteral("enc_driver"); *color = QStringLiteral("#a06000");
  } else {
    *key = QStringLiteral("enc_ok"); *color = QStringLiteral("#888888");
  }
}

}  // namespace

// ------------------------------------------------------------------ joints
JointsPanel::JointsPanel()
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(2);

  grid_ = new QGridLayout();
  grid_->setHorizontalSpacing(6);
  grid_->setVerticalSpacing(1);
  col->addLayout(grid_);

  note_ = new QLabel();
  note_->setStyleSheet(QLatin1String(kGreySmall));
  note_->setWordWrap(true);
  col->addWidget(note_);

  // A zero whose answer never comes (arm_control gone) does not leave the
  // buttons dim for good: arm_control answers within about 3 s.
  pending_timer_ = new QTimer(this);
  pending_timer_->setSingleShot(true);
  connect(pending_timer_, &QTimer::timeout, this, [this]() {zeroAnswered(pending_);});

  retranslate();
}

JointsPanel::Row & JointsPanel::row(const QString & name)
{
  for (size_t i = 0; i < order_.size(); ++i) {
    if (order_[i] == name) {
      return rows_[i];
    }
  }
  // Rows are created as joints arrive: /joint_states sets the names, not this.
  const int i = static_cast<int>(order_.size());
  QString short_name = name;
  short_name.replace(QLatin1String("joint_"), QLatin1String("J"));

  auto * label = new QLabel(short_name);
  label->setStyleSheet(QStringLiteral("color: #666;"));
  label->setFont(mono());
  auto * value = new QLabel();
  value->setFont(mono(10));
  value->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  auto * degrees = new QLabel(units().name());
  degrees->setStyleSheet(QStringLiteral("color: #666;"));
  degrees->setFont(mono());
  auto * state = new QLabel();
  state->setFont(mono(8));
  // The real arm's encoder, its control mode and its zero: three more
  // columns, hidden off the real arm (drawEncoders).
  auto * enc = new QLabel();
  enc->setFont(mono(8));
  enc->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  auto * mode = new QLabel();
  mode->setFont(mono(8));
  auto * zero = new QToolButton();
  zero->setAutoRaise(false);
  const int index = i;
  connect(zero, &QToolButton::clicked, this, [this, index]() {
      const Row & r = rows_[static_cast<size_t>(index)];
      if (r.number > 0) {
        emit zeroRequested(r.number);
      }
    });

  grid_->addWidget(label, i, 0);
  grid_->addWidget(value, i, 1);
  grid_->addWidget(degrees, i, 2);
  grid_->addWidget(state, i, 3);
  grid_->addWidget(enc, i, 4);
  grid_->addWidget(mode, i, 5);
  grid_->addWidget(zero, i, 6);
  grid_->setColumnStretch(1, 1);
  grid_->setColumnStretch(3, 1);

  order_.push_back(name);
  rows_.push_back(Row{value, state, degrees, enc, mode, zero, 0, false});
  retranslateRow(rows_.back());
  return rows_.back();
}

void JointsPanel::retranslateRow(Row & r)
{
  r.encoder->setToolTip(T("enc_help"));
  r.zero->setText(T("zero_button"));
}

void JointsPanel::refreshEncoders(const EncoderReadings & encoders)
{
  encoders_ = encoders;
  drawEncoders();
}

void JointsPanel::refreshState(const StateMsg & state)
{
  state_ = state;
  has_state_ = true;
  drawEncoders();
}

void JointsPanel::refreshPort(const PortState & port)
{
  port_ = port;
  drawEncoders();
}

void JointsPanel::markDisconnected()
{
  has_state_ = false;
  drawEncoders();
}

void JointsPanel::zeroAnswered(int joint)
{
  if (pending_ == 0 || (joint != 0 && joint != pending_)) {
    return;
  }
  pending_ = 0;
  pending_timer_->stop();
  drawEncoders();
}

void JointsPanel::drawEncoders()
{
  // Off the real arm there are no encoders to show: the three columns go.
  const bool real = realArm(port_);
  for (int i = 0; i < encoders_.size(); ++i) {
    Row & r = row(encoders_[i].name);
    r.number = i + 1;
  }
  for (size_t i = 0; i < rows_.size(); ++i) {
    Row & r = rows_[i];
    r.encoder->setVisible(real);
    r.mode->setVisible(real);
    r.zero->setVisible(real);
    if (!real) {
      continue;
    }
    // The reading of THIS joint's encoder, by name; none is dashes.
    const EncoderReading * e = nullptr;
    for (const auto & candidate : encoders_) {
      if (candidate.name == order_[i]) {
        e = &candidate;
      }
    }
    r.valid = e != nullptr && e->valid;
    if (r.valid) {
      r.encoder->setText(T("enc_value")
        .arg(units().present(e->degrees), 7, 'f', units().decimals()));
      r.encoder->setStyleSheet(QStringLiteral("color: #333;"));
    } else {
      r.encoder->setText(T("enc_value").arg(T("no_data"), 7));
      r.encoder->setStyleSheet(QLatin1String(kGrey));
    }
    // Its control mode as the board reports it (contract 3), whether or not
    // the encoder reads: configured closed and running open is the case to
    // see, and it says so in amber.
    if (e != nullptr) {
      const char * key = controlModeKey(e->closed_loop, e->closed_active);
      r.mode->setText(T(key));
      const bool degraded = e->closed_loop && !e->closed_active;
      r.mode->setStyleSheet(QLatin1String(degraded ? kAmber
        : e->closed_loop ? kGreen : kGrey));
      r.mode->setToolTip(degraded ? T("ctl_closed_open_help") + QStringLiteral("\n\n") +
        T("ctl_help") : T("ctl_help"));
    } else {
      r.mode->setText(QString());
      r.mode->setToolTip(T("ctl_help"));
    }
    const QString why = zeroBlocked(has_state_, state_, port_, r.valid && r.number > 0,
        pending_ != 0);
    r.zero->setEnabled(why.isEmpty());
    r.zero->setToolTip(why.isEmpty() ? T("enc_zero_help")
      : T("enc_zero_help") + QStringLiteral("\n\n") + T(why));
  }
}

void JointsPanel::startZero(int joint)
{
  pending_ = joint;
  pending_timer_->start(6000);
  drawEncoders();
}

void JointsPanel::refresh(const JointReadings & joints)
{
  last_joints_read_ = joints;
  if (joints.isEmpty()) {
    note_->setText(T("no_joints"));
    for (auto & f : rows_) {
      f.value->setText(T("no_data"));
      f.state->setText(QString());
    }
    return;
  }
  note_->setText(T("joints_note"));
  for (const auto & j : joints) {
    Row & f = row(j.name);
    f.value->setText(QStringLiteral("%1")
      .arg(units().present(j.degrees), 7, 'f', units().decimals()));
    f.unit->setText(units().name());
    QString key, color;
    encoder(j.has_fault, j.fault, &key, &color);
    f.state->setText(T(key));
    f.state->setStyleSheet(QStringLiteral("color: %1;").arg(color));
  }
}

void JointsPanel::retranslate()
{
  setTitle(T("group_joints"));
  for (auto & r : rows_) {
    retranslateRow(r);
  }
  refresh(last_joints_read_);
  drawEncoders();
}

}  // namespace barc_gui
