// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The nodes box of the status column. Implemented in nodes_panel.cpp.

#ifndef BARC_GUI__NODES_PANEL_HPP_
#define BARC_GUI__NODES_PANEL_HPP_

#include <functional>

#include <QGroupBox>
#include <QLabel>
#include <QString>

#include "barc_gui/readings.hpp"

namespace barc_gui
{

/// Who is alive. Behind the advanced switch.
/**
 * Listening to the heartbeats does NOT make this a second watchdog: nothing is
 * judged or alarmed here, only shown. Who decides whether an absent node is a
 * problem -- and how severe -- is system_watchdog, and this window learns it
 * from the alarm like everyone else.
 */
class NodesPanel : public QGroupBox
{
  Q_OBJECT

public:
  /// `foreign` translates the heartbeat detail each node writes in English.
  explicit NodesPanel(std::function<QString(const QString &)> foreign);
  /// Keeps the node list and paints it. Called with every heartbeat summary.
  void refresh(const NodeReadings & nodes);
  /// The last thing known, for whoever needs the list and not another copy.
  const NodeReadings & latest() const {return latest_;}
  /// Sets the texts in the language in use. Called by the window when the
  /// language changes.
  void retranslate();

private:
  /// Paints the nodes in four groups: running, starting, down, inactive.
  void draw();

  std::function<QString(const QString &)> foreign_;
  QLabel * lines_ {nullptr};
  NodeReadings latest_;
};

}  // namespace barc_gui

#endif  // BARC_GUI__NODES_PANEL_HPP_
