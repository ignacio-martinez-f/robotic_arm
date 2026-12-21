// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// ControlModePanel: each joint's open/closed loop mode, for the real arm.

#include "barc_gui/control_mode_panel.hpp"

#include <QCheckBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QString>
#include <QStringList>
#include <QTimer>
#include <QVBoxLayout>

#include "barc_gui/status_look.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/status_logic.hpp"

namespace barc_gui
{

using StateMsg = barc_interfaces::msg::SystemState;

// ------------------------------------------------------------ control mode
ControlModePanel::ControlModePanel()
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
    // A click is the operator's choice, not an order: nothing goes out
    // until Apply.
    connect(box, &QCheckBox::clicked, this, [this]() {
        edited_ = static_cast<int>(boxesMask());
        draw();
      });
    boxes_[j] = box;
    row->addWidget(box);
  }
  row->addStretch(1);
  apply_ = new QPushButton();
  connect(apply_, &QPushButton::clicked, this, [this]() {
      if (edited_ >= 0) {
        emit modeRequested(static_cast<unsigned>(edited_));
      }
    });
  row->addWidget(apply_);
  col->addLayout(row);

  // One button that turns everything over, its label following the board.
  all_ = new QPushButton();
  connect(all_, &QPushButton::clicked, this, [this]() {
      unsigned target = 0;
      controlModeToggle(boardMask(), &target);
      emit modeRequested(target);
    });
  auto * all_row = new QHBoxLayout();
  all_row->addWidget(all_);
  all_row->addStretch(1);
  col->addLayout(all_row);

  board_ = new QLabel();
  board_->setWordWrap(true);
  col->addWidget(board_);

  why_ = new QLabel();
  why_->setWordWrap(true);
  col->addWidget(why_);

  // An answer that never comes (arm_control gone, a firmware that ignored
  // it) does not leave the box dim for good: arm_control answers within
  // about 3 s.
  pending_timer_ = new QTimer(this);
  pending_timer_->setSingleShot(true);
  connect(pending_timer_, &QTimer::timeout, this, [this]() {
      pending_ = -1;
      edited_ = -1;
      draw();
    });

  retranslate();
}

unsigned ControlModePanel::boxesMask() const
{
  unsigned mask = 0;
  for (int j = 0; j < 6; ++j) {
    if (boxes_[j]->isChecked()) {
      mask |= 1u << j;
    }
  }
  return mask;
}

int ControlModePanel::boardMask() const
{
  if (encoders_.isEmpty()) {
    return -1;
  }
  int mask = 0;
  for (int j = 0; j < encoders_.size() && j < 6; ++j) {
    if (encoders_[j].closed_loop) {
      mask |= 1 << j;
    }
  }
  return mask;
}

void ControlModePanel::refreshEncoders(const EncoderReadings & encoders)
{
  encoders_ = encoders;
  // The board reports what was sent: the wait is over, and the boxes
  // follow the board again.
  if (pending_ >= 0 && boardMask() == pending_) {
    pending_ = -1;
    edited_ = -1;
    pending_timer_->stop();
  }
  draw();
}

void ControlModePanel::refreshState(const StateMsg & state)
{
  state_ = state;
  has_state_ = true;
  draw();
}

void ControlModePanel::refreshPort(const PortState & port)
{
  port_ = port;
  draw();
}

void ControlModePanel::refreshReadiness(const ReadinessReading & readiness)
{
  readiness_ = readiness;
  draw();
}

void ControlModePanel::markDisconnected()
{
  has_state_ = false;
  draw();
}

void ControlModePanel::startApply(unsigned closed_mask)
{
  pending_ = static_cast<int>(closed_mask & 0b111111u);
  pending_timer_->start(6000);
  draw();
}

void ControlModePanel::applyAnswered(bool answered, bool success)
{
  if (pending_ < 0 || (answered && success)) {
    // Sent: the board's answer comes in /arm_encoders.
    return;
  }
  // Refused at the door, or no door: nothing was sent. The choice stays in
  // the boxes, to apply again.
  pending_ = -1;
  pending_timer_->stop();
  draw();
}

void ControlModePanel::draw()
{
  const int board = boardMask();
  const QString blocked = controlModeBlocked(has_state_, state_, port_, readiness_,
      board >= 0, pending_ >= 0);
  // While it cannot be used the boxes show the board, not a choice that
  // could not be applied anyway.
  if (!blocked.isEmpty() && pending_ < 0) {
    edited_ = -1;
  }
  const int shown = pending_ >= 0 ? pending_ : edited_ >= 0 ? edited_ : board;
  for (int j = 0; j < 6; ++j) {
    const bool before = boxes_[j]->blockSignals(true);
    boxes_[j]->setChecked(shown >= 0 && (shown & (1 << j)));
    boxes_[j]->blockSignals(before);
    boxes_[j]->setEnabled(blocked.isEmpty());
    boxes_[j]->setToolTip(blocked.isEmpty() ? T("ctl_box_help") : T(blocked));
  }
  apply_->setEnabled(blocked.isEmpty() && edited_ >= 0 && edited_ != board);
  apply_->setToolTip(blocked.isEmpty() ? T("ctl_apply_help") : T(blocked));
  unsigned target = 0;
  all_->setText(T(controlModeToggle(board, &target)));
  all_->setEnabled(blocked.isEmpty());
  all_->setToolTip(blocked.isEmpty() ? T("ctl_all_help")
    : T("ctl_all_help") + QStringLiteral("\n\n") + T(blocked));

  // What the board has, and the joints running open loop though set closed.
  if (board < 0 || !realArm(port_)) {
    board_->setText(T("ctl_board").arg(T("ctl_board_unknown")));
    board_->setStyleSheet(QLatin1String(kGreySmall));
  } else {
    QString words;
    if (board == 0) {
      words = T("ctl_all_open");
    } else if (board == 0b111111) {
      words = T("ctl_all_closed");
    } else {
      QStringList closed, open;
      for (int j = 0; j < 6; ++j) {
        ((board & (1 << j)) ? closed : open) << QStringLiteral("J%1").arg(j + 1);
      }
      words = T("ctl_lists").arg(closed.join(QStringLiteral(", ")),
          open.join(QStringLiteral(", ")));
    }
    QStringList degraded;
    for (int j = 0; j < encoders_.size() && j < 6; ++j) {
      if (encoders_[j].closed_loop && !encoders_[j].closed_active) {
        degraded << QStringLiteral("J%1").arg(j + 1);
      }
    }
    QString text = T("ctl_board").arg(words);
    if (!degraded.isEmpty()) {
      text += QStringLiteral("\n") + T("ctl_running_open").arg(
        degraded.join(QStringLiteral(", ")));
    }
    board_->setText(text);
    board_->setStyleSheet(degraded.isEmpty() ? QString() : QLatin1String(kAmber));
  }

  if (!blocked.isEmpty()) {
    why_->setText(T(blocked));
    why_->setStyleSheet(QLatin1String(kGreySmall));
    why_->setVisible(true);
  } else {
    why_->setVisible(false);
  }
}

void ControlModePanel::retranslate()
{
  setTitle(T("group_control_mode"));
  note_->setText(T("ctl_note"));
  apply_->setText(T("ctl_apply"));
  draw();
}

}  // namespace barc_gui
