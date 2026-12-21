// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The alarm dialog. Implemented in alarm_dialog.cpp.

#ifndef BARC_GUI__ALARM_DIALOG_HPP_
#define BARC_GUI__ALARM_DIALOG_HPP_

#include <vector>

#include <QDialog>
#include <QLabel>
#include <QPushButton>

#include <barc_interfaces/msg/alarm.hpp>

#include "barc_gui/bridge.hpp"

namespace barc_gui
{

/// The bubble: what is raised, with code, cause and remedy.
/**
 * IT IS NOT MODAL, and not for convenience. A modal dialog -- or one with
 * `Qt::Popup`, which grabs the mouse -- swallows the first click it gets: the
 * operator would press the stop and only manage to close this window. A stop
 * two clicks away is not a stop. So this one stays open, can be moved, and
 * takes the first click from nobody.
 */
class AlarmDialog : public QDialog
{
  Q_OBJECT

public:
  /// `bridge` translates the detail and action each alarm carries;
  /// `has_restart` says whether the restart button is offered.
  AlarmDialog(QWidget * parent, Bridge * bridge, bool has_restart);
  /// The active alarms, to show. Called with every /active_alarms message.
  void present(const std::vector<barc_interfaces::msg::Alarm> & alarms);
  /// Sets the texts in the language in use. Called by the window when the
  /// language changes.
  void retranslate();

signals:
  /// The clear button was pressed: the window asks the system to clear the
  /// alarms.
  void clearRequested();
  /// The restart button was pressed: the window runs the restart command.
  void restartRequested();

private:
  /// Paints one block per alarm: code, cause, severity, detail and action.
  void draw();

  Bridge * bridge_ {nullptr};
  QLabel * body_ {nullptr};
  QPushButton * clear_ {nullptr};
  QPushButton * restart_ {nullptr};
  QPushButton * close_ {nullptr};
  std::vector<barc_interfaces::msg::Alarm> alarms_;
};

}  // namespace barc_gui

#endif  // BARC_GUI__ALARM_DIALOG_HPP_
