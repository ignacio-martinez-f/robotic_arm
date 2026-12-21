// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Implements command_line.hpp.

#include "barc_gui/command_line.hpp"

#include "barc_gui/commands.hpp"
#include "barc_gui/fonts.hpp"

#include <QAbstractItemView>
#include <QKeyEvent>

namespace barc_gui
{

namespace
{

// NOT WIRED IN. Nothing reads this. It was meant to cap the command history;
// Window::sendCommand caps it with a literal 100 (window_commands.cpp). Missing: the
// constant in command_line.hpp, where window.cpp can reach it.
constexpr int kMaxHistory = 100;

// The roles of a row of the command list: what goes into the box, and
// whether a space follows it. Its DisplayRole is what the list shows.
constexpr int kInsertRole = Qt::UserRole + 1;
constexpr int kTakesArgumentRole = Qt::UserRole + 2;
}  // namespace

CommandLine::CommandLine()
{
  setFont(mono());
  rows_ = new QStandardItemModel(this);
  completer_ = new QCompleter(rows_, this);
  // Unfiltered: the rows are already the search's answer, in its order. And
  // setWidget, not QLineEdit::setCompleter, which would filter them again by
  // prefix and write into the box on its own.
  completer_->setCompletionMode(QCompleter::UnfilteredPopupCompletion);
  completer_->setModelSorting(QCompleter::UnsortedModel);
  completer_->setMaxVisibleItems(10);
  completer_->setWidget(this);
  completer_->popup()->setFont(mono());
  connect(completer_, QOverload<const QModelIndex &>::of(&QCompleter::activated),
    this, &CommandLine::take);
  // Only what the operator types: a line put back from the history or
  // cleared after sending opens nothing.
  connect(this, &QLineEdit::textEdited, this, &CommandLine::refreshList);
}

void CommandLine::refreshList(const QString & text)
{
  rows_->clear();
  for (const auto & c : commands().completions(text)) {
    auto * item = new QStandardItem(c.display);
    item->setData(c.insert, kInsertRole);
    item->setData(c.takes_argument, kTakesArgumentRole);
    item->setEditable(false);
    rows_->appendRow(item);
  }
  if (rows_->rowCount() == 0) {
    completer_->popup()->hide();
    return;
  }
  completer_->setCompletionPrefix(QString());
  completer_->complete();
}

void CommandLine::take(const QModelIndex & row)
{
  if (!row.isValid()) {
    return;
  }
  const QString text = row.data(kInsertRole).toString();
  const bool argument = row.data(kTakesArgumentRole).toBool();
  completer_->popup()->hide();
  // The rows were for the text that is now replaced: a second Tab must not
  // take one of them again.
  rows_->clear();
  setText(argument ? text + QLatin1Char(' ') : text);
}

bool CommandLine::event(QEvent * event)
{
  // Tab would move the focus to the next widget; here it completes. With the
  // list open the completer takes Tab itself (the highlighted row); this is
  // the list closed, or open with nothing highlighted: the first row.
  if (event->type() == QEvent::KeyPress &&
    static_cast<QKeyEvent *>(event)->key() == Qt::Key_Tab)
  {
    if (rows_->rowCount() > 0 && !text().trimmed().isEmpty()) {
      take(rows_->index(0, 0));
    }
    return true;
  }
  return QLineEdit::event(event);
}

void CommandLine::keyPressEvent(QKeyEvent * event)
{
  if (event->key() == Qt::Key_Up && !history_.isEmpty()) {
    index_ = (index_ < 0) ? history_.size() - 1 : qMax(0, index_ - 1);
    setText(history_.at(index_));
    return;
  }
  if (event->key() == Qt::Key_Down && !history_.isEmpty()) {
    if (index_ < 0) {
      return;
    }
    ++index_;
    if (index_ >= history_.size()) {
      index_ = -1;
      clear();
    } else {
      setText(history_.at(index_));
    }
    return;
  }
  index_ = -1;
  QLineEdit::keyPressEvent(event);
}

}  // namespace barc_gui
