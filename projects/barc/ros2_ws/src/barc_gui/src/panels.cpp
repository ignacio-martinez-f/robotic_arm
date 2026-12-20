// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#include "barc_gui/window.hpp"

#include "barc_gui/commands.hpp"

#include <map>

#include <QActionGroup>
#include <QAbstractItemView>
#include <QApplication>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QFont>
#include <QFontMetrics>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QIcon>
#include <QKeyEvent>
#include <QMenuBar>
#include <QMessageBox>
#include <QProcess>
#include <QScrollArea>
#include <QScrollBar>
#include <QSplitter>
#include <QStatusBar>
#include <QVBoxLayout>
#include <QWheelEvent>

namespace barc_gui
{

namespace
{

constexpr int kColumnWidth = 340;
constexpr int kMenuIconHeight = 18;
// The log is measured in LINES, not pixels: eight lines are still eight on
// another screen or at another DPI.
constexpr int kLogLines = 8;
// Enough to follow what happened, few enough for the widget to stay fast: six
// nodes publish there and some repeat for as long as a condition lasts.
constexpr std::size_t kMaxLines = 500;
constexpr int kMaxHistory = 100;

// The mode and its colour. The text comes from the translator; colour is not
// language.
const std::map<uint8_t, std::pair<const char *, const char *>> & modes()
{
  using E = barc_interfaces::msg::SystemState;
  static const std::map<uint8_t, std::pair<const char *, const char *>> M = {
    {E::MODE_IDLE, {"mode_idle", "#2d6a4f"}},
    {E::MODE_JOG, {"mode_jog", "#1d4e89"}},
    // OCHRE while moving: it says "careful" without reaching yellow, which
    // would force the text to black. The banner reads better if the weight of
    // the text is the same whatever happens.
    {E::MODE_MOVE, {"mode_move", "#a06000"}},
    // And BLUE on arrival, for a couple of seconds. It is not decoration: for
    // that while the system authorises nothing, so the banner says something
    // true about what can be done, not only about what happened.
    {E::MODE_ARRIVED, {"mode_arrived", "#1d4e89"}},
    // Red, and it is not an alarm. The red says the request could NOT be
    // fulfilled, not that something broke: the arm is fine, nothing is blocked
    // and the alarms stay in their own box. It is the only way for a warning
    // to reach whoever is watching the arm and not the screen.
    {E::MODE_UNREACHABLE, {"mode_unreachable", "#b02a37"}},
    {E::MODE_AUTO, {"mode_auto", "#1d4e89"}},
    {E::MODE_TEACH, {"mode_teach", "#9c6f19"}},
    {E::MODE_ESTOP, {"mode_estop", "#a4161a"}},
    {E::MODE_ALARM, {"mode_alarm", "#a4161a"}},
    // No port is neutral grey: nobody has chosen, nothing is missing.
    // Disconnected has an indigo of its own: it is neither an alarm nor a stop,
    // it is a chosen port that does not answer.
    {E::MODE_NO_PORT, {"mode_no_port", "#6c757d"}},
    {E::MODE_DISCONNECTED, {"mode_disconnected", "#5c4b8a"}},
    // Teal: the arm is fine and waiting, like ARRIVED, but for longer and
    // for a reason of its own -- the planner is being given the new tool.
    {E::MODE_TOOL_CHANGE, {"mode_tool_change", "#16697a"}},
    // Dark slate: connected and fine, the drives off. Not red: nothing is
    // wrong and nothing was stopped; the strip under the port selector is the
    // red/green switch, and this is the banner of the arm at rest unpowered.
    {E::MODE_DISABLED, {"mode_disabled", "#495057"}},
  };
  return M;
}

// The alarm cause, short, for the banner. It is a different table from the
// alarm bubble's (alarmKey, in status_panels.cpp) on purpose: the strip is
// narrow and stands alone in the motion menu, so "encoder not reading" fits
// here and "encoder mismatch on joint such-and-such" does not. The long form
// stays in the bubble and the detail in the line under the banner.
//
// A cause missing here (a new SystemState.msg value this window does not know
// yet) does NOT get an invented name: it falls back to the numbered text.
const std::map<uint8_t, const char *> & causes()
{
  using E = barc_interfaces::msg::SystemState;
  static const std::map<uint8_t, const char *> C = {
    {E::ALARM_TILT, "cause_tilt"},
    {E::ALARM_JOINT_LIMIT, "cause_limit"},
    {E::ALARM_ENCODER_MISMATCH, "cause_encoder"},
    {E::ALARM_HOMING_FAILED, "cause_homing"},
    {E::ALARM_ROUTINE_INVALID, "cause_routine"},
    {E::ALARM_OTHER, "cause_other"},
    {E::ALARM_ENCODER_LOST, "cause_enc_lost"},
    {E::ALARM_ENCODER_BUS, "cause_enc_bus"},
    {E::ALARM_DRIVER_FAULT, "cause_driver"},
    {E::ALARM_ROUTINE_FAILED, "cause_routine_failed"},
  };
  return C;
}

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

QString modeWord(uint8_t mode)
{
  auto it = modes().find(mode);
  return it != modes().end() ? T(it->second.first) : QString::number(mode);
}

QFont mono(int point)
{
  QFont f(QStringLiteral("monospace"), point);
  f.setStyleHint(QFont::TypeWriter);
  return f;
}

// ---------------------------------------------------------------- Clickable
void Clickable::mousePressEvent(QMouseEvent * event)
{
  emit pressed();
  QLabel::mousePressEvent(event);
}

// ---------------------------------------------------------------- NoWheelCombo
void NoWheelCombo::wheelEvent(QWheelEvent * event)
{
  event->ignore();
}

// ------------------------------------------------------------ CommandLine
namespace
{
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

// --------------------------------------------------------------- ModePanel
ModePanel::ModePanel(std::function<QString(const QString &)> foreign, bool compact)
: foreign_(std::move(foreign)), compact_(compact)
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(4);

  banner_ = new Clickable();
  banner_->setAlignment(Qt::AlignCenter);
  QFont f;
  f.setPointSize(11);
  f.setBold(true);
  banner_->setFont(f);
  banner_->setMinimumHeight(32);
  // THE BAND IN TWO: the mode, and at its right end the recording mark, the
  // red dot everybody reads as "this is being recorded". Hidden with no
  // teaching session, so the band is whole as it always was.
  rec_ = new Clickable();
  rec_->setAlignment(Qt::AlignCenter);
  rec_->setTextFormat(Qt::RichText);
  rec_->setFont(f);
  rec_->setMinimumHeight(32);
  rec_->setContentsMargins(10, 0, 10, 0);
  rec_->setStyleSheet(QStringLiteral(
      "background: #2f2f33; color: white; border-radius: 3px;"));
  rec_->hide();
  connect(rec_, &Clickable::pressed, this, [this]() {emit recordingPressed();});
  auto * band = new QHBoxLayout();
  band->setSpacing(3);
  band->addWidget(banner_, 1);
  band->addWidget(rec_);
  col->addLayout(band);

  detail_ = new QLabel();
  detail_->setWordWrap(true);
  col->addWidget(detail_);

  permissions_ = new QLabel();
  permissions_->setStyleSheet(QStringLiteral("color: #666;"));
  permissions_->setWordWrap(true);
  col->addWidget(permissions_);

  if (compact_) {
    // Only the strip. They are hidden rather than never created so that the
    // rest of the panel does not have to ask whether they exist before writing
    // to them.
    detail_->hide();
    permissions_->hide();
    setTitle(QString());
    setFlat(true);
    col->setContentsMargins(0, 0, 0, 0);
  }

  retranslate();
}

void ModePanel::draw(const QString & text, const QString & color)
{
  // Text ALWAYS white. The banner colours are chosen dark on purpose for that:
  // one that forced black text would change the weight of the banner when the
  // state changes, and the banner has to look equally strong whatever it says.
  banner_->setText(text);
  banner_->setStyleSheet(
    QStringLiteral("background: %1; color: white; border-radius: 3px;").arg(color));
}

void ModePanel::setRecording(bool active, int steps)
{
  recording_ = active;
  recorded_ = steps;
  drawRecording();
}

void ModePanel::drawRecording()
{
  rec_->setVisible(recording_);
  if (!recording_) {
    return;
  }
  // A full dot while the session takes points, a hollow one while it waits:
  // the system left TEACH under it -- a stop -- and it has to be resumed.
  using E = barc_interfaces::msg::SystemState;
  const bool paused = !has_state_ || last_state_.base_mode != E::MODE_TEACH;
  rec_->setText(QStringLiteral("<span style='color:#ff453a'>%1</span> REC&nbsp;&nbsp;%2")
    .arg(paused ? QStringLiteral("\u25cb") : QStringLiteral("\u25cf")).arg(recorded_));
  rec_->setToolTip(paused ? T("rec_paused_help") : T("rec_help"));
}

void ModePanel::markDisconnected()
{
  has_state_ = false;
  retranslate();
}

void ModePanel::refresh(const Bridge::StateMsg & state)
{
  using E = barc_interfaces::msg::SystemState;
  last_state_ = state;
  has_state_ = true;

  QString name;
  QString color = QStringLiteral("#6c757d");
  auto it = modes().find(state.mode);
  if (it != modes().end()) {
    name = T(it->second.first);
    color = QString::fromLatin1(it->second.second);
  } else {
    name = T("mode_unknown").arg(state.mode);
  }
  // TEACHING AT REST READS AS REST, with the session beside it. "TEACHING"
  // alone, in its own colour, reads as a state the arm is held in; it is not:
  // the arm is idle and takes a jog like in IDLE, and a session happens to be
  // open. It is written the way a jog during a session already is.
  if (state.mode == E::MODE_TEACH) {
    auto idle = modes().find(E::MODE_IDLE);
    if (idle != modes().end()) {
      name = QStringLiteral("%1  ·  %2").arg(T(idle->second.first), T("teaching_suffix"));
      color = QString::fromLatin1(idle->second.second);
    }
  }
  // The tooltip only says something in ALARM; outside it is emptied so that
  // the number of a cleared alarm does not linger.
  QString help;
  if (state.mode == E::MODE_ALARM) {
    // In ALARM the question stops being "what is it doing" and becomes
    // "which one". It is said by name; the number goes to the tooltip, where
    // whoever needs it looks for it, and not to the banner, where whoever is in
    // a hurry reads it.
    auto c = causes().find(state.alarm_cause);
    if (c != causes().end()) {
      name = T("mode_alarm_cause").arg(T(c->second));
    } else {
      name = T("mode_alarm_code").arg(state.alarm_cause);
    }
    help = T("mode_alarm_help").arg(static_cast<int>(state.alarm_cause));
  }
  banner_->setToolTip(help);
  // TEACH survives a jog: the state says JOG and the session is still open,
  // so both are shown instead of hiding one.
  if (state.base_mode == E::MODE_TEACH && state.mode != E::MODE_TEACH) {
    name = QStringLiteral("%1  ·  %2").arg(name, T("teaching_suffix"));
  }
  draw(name, color);
  drawRecording();

  // status_message is written by mode_manager, in its language. The system
  // translator translates it, not the text table: that one only knows what
  // this window writes.
  detail_->setText(foreign_(QString::fromStdString(state.status_message)));

  QStringList allowed;
  if (state.allow_jog) {allowed << T("perm_jog");}
  if (state.allow_goal) {allowed << T("perm_goals");}
  if (state.allow_routine) {allowed << T("perm_routines");}
  permissions_->setText(
    T("allowed").arg(allowed.isEmpty() ? T("allowed_nothing") : allowed.join(", ")));
}

void ModePanel::retranslate()
{
  // Compact has no title to set: the strip explains itself by its colour and
  // the word inside it.
  if (!compact_) {
    setTitle(T("group_mode"));
  }
  if (has_state_) {
    refresh(last_state_);
    return;
  }
  draw(T("no_system"), QStringLiteral("#6c757d"));
  banner_->setToolTip(QString());
  detail_->setText(T("no_system_detail"));
  permissions_->setText(T("allowed").arg(T("allowed_unknown")));
}

// ----------------------------------------------------------- LogPanel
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
    // as "section:name". They are looked up in the command catalogue now, in
    // the language of now.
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
