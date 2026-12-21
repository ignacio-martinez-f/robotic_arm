// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The control mode box of the status column. Implemented in
// control_mode_panel.cpp.

#ifndef BARC_GUI__CONTROL_MODE_PANEL_HPP_
#define BARC_GUI__CONTROL_MODE_PANEL_HPP_

#include <QCheckBox>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QTimer>

#include <barc_interfaces/msg/system_state.hpp>

#include "barc_gui/readings.hpp"

namespace barc_gui
{

/// Each joint's control mode, behind the Advanced switch: the real arm only.
/**
 * One box per joint, ticked for closed loop (a PID on its encoder corrects the
 * steps), clear for open loop (the steps alone), and Apply. The boxes show the
 * mode configured on the board (EncoderState.closed_loop) until one is
 * clicked; then they show the choice, and Apply sends the whole set after a
 * question. The board saves it in its flash and takes it only with the arm
 * disarmed and still; what it did comes back in /arm_encoders, and the boxes
 * follow the board again once it says so (or 6 s later).
 */
class ControlModePanel : public QGroupBox
{
  Q_OBJECT

public:
  /// Builds the six boxes, Apply and the all-open/all-closed button.
  ControlModePanel();
  /// The last /arm_encoders: the mode configured on the board. Called with every
  /// encoder message; it ends the wait when the board reports what was sent.
  void refreshEncoders(const EncoderReadings & encoders);
  /// The last /system_state: whether the box may be used. Called with every
  /// state message.
  void refreshState(const barc_interfaces::msg::SystemState & state);
  /// The port in use: the box works only on the real arm. Called when the port
  /// state changes.
  void refreshPort(const PortState & port);
  /// The last /arm_readiness: the firmware's contract. Called with every
  /// readiness message.
  void refreshReadiness(const ReadinessReading & readiness);
  /// Without /system_state nothing is known: the box goes dim.
  void markDisconnected();
  /// The mask was sent: everything dim until the board reports it, the door
  /// refuses it, or 6 s pass.
  void startApply(unsigned closed_mask);
  /// The door's answer: a refusal ends the wait at once.
  void applyAnswered(bool answered, bool success);
  /// Sets the texts in the language in use. Called by the window when the
  /// language changes.
  void retranslate();

signals:
  /// Apply pressed with this mask (bit j: joint j+1 closed). Nothing sent yet:
  /// the window asks first.
  void modeRequested(unsigned closed_mask);

private:
  /// Paints the boxes, the buttons and the reason from the last data.
  void draw();
  /// The boxes as a mask (bit j: joint j+1 ticked).
  unsigned boxesMask() const;
  /// The board's configured mask; -1 with no encoders data.
  int boardMask() const;

  QLabel * note_ {nullptr};
  QCheckBox * boxes_[6] {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  QPushButton * apply_ {nullptr};
  /// Every joint closed, or every joint open: the label follows the board.
  QPushButton * all_ {nullptr};
  QLabel * board_ {nullptr};
  QLabel * why_ {nullptr};
  EncoderReadings encoders_;
  barc_interfaces::msg::SystemState state_;
  bool has_state_ {false};
  PortState port_;
  ReadinessReading readiness_;
  /// The operator's choice, -1 while the boxes follow the board.
  int edited_ {-1};
  /// The mask sent and not yet reported by the board, -1 for none.
  int pending_ {-1};
  QTimer * pending_timer_ {nullptr};
};

}  // namespace barc_gui

#endif  // BARC_GUI__CONTROL_MODE_PANEL_HPP_
