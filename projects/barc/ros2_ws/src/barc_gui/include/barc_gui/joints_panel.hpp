// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The joints box of the status column. Implemented in joints_panel.cpp.

#ifndef BARC_GUI__JOINTS_PANEL_HPP_
#define BARC_GUI__JOINTS_PANEL_HPP_

#include <vector>

#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QString>
#include <QTimer>
#include <QToolButton>

#include <barc_interfaces/msg/system_state.hpp>

#include "barc_gui/readings.hpp"

namespace barc_gui
{

/// Where each joint is, and what the arm says about its encoder.
/**
 * POSITION, NOT VELOCITY OR EFFORT. Gazebo publishes all three and the real
 * arm can only report the first; a panel that fills in simulation and empties
 * on the bench is designed against the wrong machine.
 *
 * "ok" MEANS NOBODY HAS SAID ANYTHING, not that it was checked -- that is why
 * it shows in grey and not in green.
 */
class JointsPanel : public QGroupBox
{
  Q_OBJECT

public:
  /// Builds the grid and the note, with no joint yet.
  JointsPanel();
  /// Paints the angle of each joint (in the unit in use) and what the arm says
  /// about its encoder. Called with every /joint_states reading.
  void refresh(const JointReadings & joints);
  /// The real arm's encoders (/arm_encoders): each one's own angle beside its
  /// joint, and its "Set zero" button. Both columns exist only on USB and
  /// WiFi.
  void refreshEncoders(const EncoderReadings & encoders);
  /// The last /system_state: decides whether "Set zero" can be pressed. Called
  /// with every state message.
  void refreshState(const barc_interfaces::msg::SystemState & state);
  /// The port in use: the encoder columns show only on the real arm. Called
  /// when the port state changes.
  void refreshPort(const PortState & port);
  /// Without /system_state the buttons go dim: nothing is known.
  void markDisconnected();
  /// A zero of `joint` was sent: every "Set zero" goes dim until its answer.
  void startZero(int joint);
  /// The answer to a zero arrived (or never will): the buttons light again.
  void zeroAnswered(int joint);
  /// Sets the texts in the language in use. Called by the window when the
  /// language changes.
  void retranslate();

signals:
  /// "Set zero" pressed for joint `joint` (1..6). The window asks first.
  void zeroRequested(int joint);

private:
  struct Row
  {
    QLabel * value; QLabel * state; QLabel * unit;
    QLabel * encoder; QLabel * mode; QToolButton * zero;
    int number;   ///< 1..6 once the encoders said which one it is; 0 before
    bool valid;   ///< its encoder's valid bit, last read
  };
  /// The row of the joint called `name`; created if it did not exist.
  Row & row(const QString & name);
  /// Sets the texts of one row in the language in use.
  void retranslateRow(Row & r);
  /// Paints the encoder, control mode and "Set zero" columns from the last
  /// readings, state and port.
  void drawEncoders();

  QGridLayout * grid_ {nullptr};
  QLabel * note_ {nullptr};
  std::vector<QString> order_;
  std::vector<Row> rows_;
  JointReadings last_joints_read_;
  EncoderReadings encoders_;
  barc_interfaces::msg::SystemState state_;
  bool has_state_ {false};
  PortState port_;
  /// The joint whose zero is waiting for its answer, 0 for none. A second
  /// zero is not sent over the first; a timer gives up on an answer that
  /// never comes (arm_control answers within about 3 s).
  int pending_ {0};
  QTimer * pending_timer_ {nullptr};
};

}  // namespace barc_gui

#endif  // BARC_GUI__JOINTS_PANEL_HPP_
