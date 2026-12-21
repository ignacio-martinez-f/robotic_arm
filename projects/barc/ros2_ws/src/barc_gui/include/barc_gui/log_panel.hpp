// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The event log of the permanent block: every line the system and the window
// itself have written, in the current language. The window owns one (window.hpp)
// and feeds it from /ui/event_log (addEvent) and from its own messages (addOwn).
// It is a header of its own so the window can hold it by pointer and the log's
// storage and rendering rules stay in one place.

#ifndef BARC_GUI__LOG_PANEL_HPP_
#define BARC_GUI__LOG_PANEL_HPP_

#include <functional>
#include <vector>

#include <QString>
#include <QTextEdit>
#include <QWidget>

#include "barc_gui/bridge.hpp"

namespace barc_gui
{

/// What the system has been saying.
/**
 * EVERYTHING IS SHOWN, ALWAYS. No filter: eight lines fit easily in anyone's
 * memory, the rest scrolls, and a selector left on "errors only" hides
 * precisely the line that explained the error.
 *
 * Two kinds of line, kept apart on purpose: a line from another node arrives
 * already written and THE ORIGINAL is stored; an own line is stored as key
 * and arguments. Storing what was shown would leave half the panel in the
 * previous language after a switch.
 *
 * A line from another node is shown through `foreign`, the bridge's translation
 * cache: the nodes write in English and the operator may be reading Spanish.
 * The first paint shows the original; when the translation arrives the window
 * calls `retranslate()` and the panel is painted again.
 */
class LogPanel : public QWidget
{
  Q_OBJECT

public:
  /// `foreign` translates what other nodes write (the bridge's translation
  /// cache, passed as a function so the panel cannot talk to ROS).
  explicit LogPanel(std::function<QString(const QString &)> foreign);
  /// Stores and shows a line another node published. Called by the window for
  /// each /event_log message.
  void addEvent(const Bridge::EventMsg & event);
  /// Stores and shows a line of the window's own, from the text table key
  /// `key` with arguments `a1` and `a2` (null when unused). `level` is 0 info,
  /// 1 warning, 2 error; any other value is drawn as info.
  void addOwn(int level, const QString & key,
    const QString & a1, const QString & a2);
  /// Empties the log. Called by the `/clear` command.
  void wipe();
  /// Paints every stored line again in the current language. Called when the
  /// language changes or a translation arrives.
  void retranslate();

private:
  /// One stored line: `text` is set for a line from another node, `key`, `a1`
  /// and `a2` for an own one.
  struct LogLine
  {
    int level;
    QString source;
    QString text;     // from another node: the original
    QString key;      // own: the text table key
    QString a1, a2;   // own: its arguments
  };

  /// Appends `line` to the view, translated, and follows the end only if the
  /// view was already at the end.
  void writeLine(const LogLine & line);
  /// Clears the view and writes every stored line again, keeping the scroll
  /// position unless it was at the end.
  void redraw();

  std::function<QString(const QString &)> foreign_;
  QTextEdit * view_ {nullptr};   // the text area, read-only
  /// What is stored, oldest first; at most 500 lines (the oldest are dropped).
  std::vector<LogLine> lines_;
};

}  // namespace barc_gui

#endif  // BARC_GUI__LOG_PANEL_HPP_
