// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The command box of the permanent block: a line edit with history and a
// search list of the commands in commands.hpp. The window owns one
// (window.hpp), reads its text and fills its history when a command is sent.
// It is a header of its own so the input rules stay apart from the window's
// layout and from the command catalogue it queries.

#ifndef BARC_GUI__COMMAND_LINE_HPP_
#define BARC_GUI__COMMAND_LINE_HPP_

#include <QCompleter>
#include <QLineEdit>
#include <QModelIndex>
#include <QStandardItemModel>
#include <QString>
#include <QStringList>

namespace barc_gui
{

/// The number of lines the command history keeps.
constexpr int kMaxHistory = 100;

/// The text box for commands, with history on the arrow keys and, as one
/// types, a list under it of the commands the text finds.
/**
 * The list is a search, not a prefix match (CommandCatalog::completions()):
 * `zero` offers `set_zero` and `clear_zero`, `pinza` the tool's commands, by
 * name, keyword or summary, in either language. One command per row, read
 * downwards, with its summary. `/help ` offers the topics.
 *
 * Up and down walk the list while it is open and the history when it is
 * not; Enter or a click takes the highlighted row (Enter with none
 * highlighted sends what is written, as always); Tab takes the highlighted
 * row or the first; a command that takes an argument comes with a space after
 * it. Esc closes the list. Once the first word is a command the list stays
 * closed: what follows is its argument.
 */
class CommandLine : public QLineEdit
{
  Q_OBJECT

public:
  /// Builds the box and its completion list; the list opens as the operator
  /// types.
  CommandLine();

protected:
  /// Makes Tab complete instead of moving the focus: it takes the first row of
  /// the list when one is offered.
  bool event(QEvent * event) override;
  /// Up and down walk the history; any other key goes to QLineEdit and resets
  /// the walk.
  void keyPressEvent(QKeyEvent * event) override;

private:
  /// Refills the list with the commands that match `text` and opens it, or
  /// closes it when nothing matches. Called on every edit by the operator.
  void refreshList(const QString & text);
  /// Writes the chosen `row` into the box (a space after it if the command
  /// takes an argument) and closes the list.
  void take(const QModelIndex & row);

  /// What was sent, oldest first; Window::sendCommand appends and caps it.
  QStringList history_;
  /// The history entry shown, or -1 when the box is not walking the history.
  int index_ {-1};
  QCompleter * completer_ {nullptr};       // the pop-up list under the box
  QStandardItemModel * rows_ {nullptr};    // its rows, rebuilt on every edit
  /// The window reads and writes `history_` and `index_` from sendCommand().
  friend class Window;
};

}  // namespace barc_gui

#endif  // BARC_GUI__COMMAND_LINE_HPP_
