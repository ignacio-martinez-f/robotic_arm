// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The alarms box of the status column. Implemented in alarms_panel.cpp.

#ifndef BARC_GUI__ALARMS_PANEL_HPP_
#define BARC_GUI__ALARMS_PANEL_HPP_

#include <vector>

#include <QGroupBox>
#include <QLabel>

#include <barc_interfaces/msg/alarm.hpp>

namespace barc_gui
{

class Clickable;   // in clickable.hpp

/// How many alarms there are and how severe. The detail, on click.
/**
 * It ALWAYS takes the same space, whether it has something to say or not. A
 * block that appears and disappears grows the window off the screen just when
 * something goes wrong, which is when chasing edges is least welcome.
 */
class AlarmsPanel : public QGroupBox
{
  Q_OBJECT

public:
  /// Builds the count button and the hint line.
  AlarmsPanel();
  /// The active alarms: sets the count and its colour. Called with every
  /// /active_alarms message.
  void refresh(const std::vector<barc_interfaces::msg::Alarm> & alarms);
  /// Sets the texts in the language in use. Called by the window when the
  /// language changes.
  void retranslate();

signals:
  /// The count was clicked: the window shows the alarm dialog.
  void pressed();

private:
  /// Paints the count, its colour (the worst severity sets it) and the hint.
  void draw();

  Clickable * count_ {nullptr};
  QLabel * hint_ {nullptr};
  std::vector<barc_interfaces::msg::Alarm> alarms_;
};

}  // namespace barc_gui

#endif  // BARC_GUI__ALARMS_PANEL_HPP_
