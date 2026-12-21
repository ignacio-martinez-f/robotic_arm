// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Implements log_panel.hpp.

#include "barc_gui/log_panel.hpp"

#include "barc_gui/commands.hpp"
#include "barc_gui/fonts.hpp"
#include "barc_gui/texts.hpp"

#include <map>

#include <QFontMetrics>
#include <QScrollBar>
#include <QVBoxLayout>

namespace barc_gui
{

namespace
{

// The log is measured in LINES, not pixels: eight lines are still eight on
// another screen or at another DPI.
constexpr int kLogLines = 8;
// Enough to follow what happened, few enough for the widget to stay fast:
// several nodes publish there and some repeat for as long as a condition lasts.
constexpr std::size_t kMaxLines = 500;

// The text key and the colour of each level (0 info, 1 warning, 2 error).
const std::map<int, std::pair<const char *, const char *>> & levels()
{
  static const std::map<int, std::pair<const char *, const char *>> N = {
    {0, {"lvl_info", "#444444"}},
    {1, {"lvl_warn", "#a06000"}},
    {2, {"lvl_error", "#a4161a"}},
  };
  return N;
}

}  // namespace

LogPanel::LogPanel(std::function<QString(const QString &)> foreign)
: foreign_(std::move(foreign))
{
  auto * col = new QVBoxLayout(this);
  col->setContentsMargins(0, 0, 0, 0);
  col->setSpacing(2);

  view_ = new QTextEdit();
  view_->setReadOnly(true);
  // Wraps instead of scrolling sideways: in a narrow column, a log that has to
  // be dragged sideways does not get read.
  view_->setLineWrapMode(QTextEdit::WidgetWidth);
  const QFont f = mono(8);
  view_->setFont(f);
  const int frame = 2 * (view_->frameWidth() +
    static_cast<int>(view_->document()->documentMargin()));
  view_->setFixedHeight(QFontMetrics(f).lineSpacing() * kLogLines + frame);
  col->addWidget(view_);
}

void LogPanel::addEvent(const Bridge::EventMsg & event)
{
  LogLine l;
  l.level = event.level;
  l.source = QString::fromStdString(event.source);
  l.text = QString::fromStdString(event.text);
  lines_.push_back(l);
  if (lines_.size() > kMaxLines) {
    lines_.erase(lines_.begin(), lines_.begin() + (lines_.size() - kMaxLines));
  }
  writeLine(l);
}

void LogPanel::addOwn(int level, const QString & key,
  const QString & a1, const QString & a2)
{
  LogLine l;
  l.level = level;
  l.source = QStringLiteral("gui");
  l.key = key;
  l.a1 = a1;
  l.a2 = a2;
  lines_.push_back(l);
  if (lines_.size() > kMaxLines) {
    lines_.erase(lines_.begin(), lines_.begin() + (lines_.size() - kMaxLines));
  }
  writeLine(l);
}

void LogPanel::writeLine(const LogLine & line)
{
  auto it = levels().find(line.level);
  const char * level_key = (it != levels().end()) ? it->second.first : "lvl_info";
  const char * color = (it != levels().end()) ? it->second.second : "#444444";

  QString body = foreign_(line.text);
  if (!line.key.isEmpty()) {
    // The help lines (/help) carry ids, not texts: a group id, or a command
    // as "section:name". They are looked up in the command catalogue each time
    // the line is painted, so they come out in the current language.
    QString a1 = line.a1;
    QString a2 = line.a2;
    if (line.key == QLatin1String("cmd_help_group")) {
      a1 = commands().groupTitle(a1);
    } else if (line.key == QLatin1String("cmd_help_topic")) {
      a2 = commands().groupTitle(a1) + QStringLiteral(" (") + a2 + QLatin1Char(')');
    } else if (line.key == QLatin1String("cmd_help_line")) {
      a2 = commands().summary(a2);
    } else if (line.key == QLatin1String("cmd_help_usage")) {
      a2 = commands().groupTitle(a2);
    } else if (line.key == QLatin1String("cmd_help_summary")) {
      a1 = commands().summary(a1);
    }
    body = T(line.key.toStdString());
    if (!a1.isNull()) {body = body.arg(a1);}
    if (!a2.isNull()) {
      // A rejection carries input_router's reason, written in English by that
      // node; the action name in a1 is machine vocabulary and stays as it is.
      const bool is_foreign = line.key == QLatin1String("log_rejected");
      body = body.arg(is_foreign ? foreign_(a2) : a2);
    }
  }

  // The level is only written on warnings and errors: info is the common case
  // and labelling it spends width this column does not have; but leaving the
  // distinction ONLY to colour loses it at a glance.
  const QString mark = (line.level == 0)
    ? QString()
    : QStringLiteral(" ") + T(level_key);

  auto * bar = view_->verticalScrollBar();
  const bool pinned = bar->value() >= bar->maximum() - 4;
  view_->append(
    QStringLiteral("<span style=\"color:#888\">%1</span>"
      "<span style=\"color:%2\"><b>%3</b>  %4</span>")
    .arg(line.source, QString::fromLatin1(color), mark,
    // A text with line breaks (/help console) is a list: one item per line.
    body.toHtmlEscaped().replace(QLatin1Char('\n'), QStringLiteral("<br>&nbsp;&nbsp;"))));
  // Only follow the end if it was already at the end: if the operator is
  // reading further up, dragging away takes what they were looking at.
  if (pinned) {
    bar->setValue(bar->maximum());
  }
}

void LogPanel::redraw()
{
  // A repaint happens every time a translation arrives, so it keeps the
  // operator's place: jumping to the end would take away the line being read.
  auto * bar = view_->verticalScrollBar();
  const bool pinned = bar->value() >= bar->maximum() - 4;
  const int where = bar->value();
  view_->clear();
  for (const auto & l : lines_) {
    writeLine(l);
  }
  bar->setValue(pinned ? bar->maximum() : where);
}

void LogPanel::wipe()
{
  // Emptying it is a command (`/clear`), not a button: a button up there gets
  // pressed by accident and takes away what just happened.
  lines_.clear();
  view_->clear();
}

void LogPanel::retranslate()
{
  redraw();
}

}  // namespace barc_gui
