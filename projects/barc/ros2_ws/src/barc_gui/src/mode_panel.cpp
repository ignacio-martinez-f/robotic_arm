// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Implements mode_panel.hpp.

#include "barc_gui/mode_panel.hpp"

#include "barc_gui/texts.hpp"

#include <map>

#include <QHBoxLayout>
#include <QVBoxLayout>
#include "barc_gui/clickable.hpp"

namespace barc_gui
{

namespace
{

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
    // And BLUE on arrival, for a couple of seconds. It is not decoration:
    // during that time the system authorises nothing, so the banner says
    // something true about what can be done, not only about what happened.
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
// alarm bubble's (alarmKey, in alarm_dialog.cpp) on purpose: the strip is
// narrow and stands alone in the motion menu, so "encoder not reading" fits
// here and "encoder mismatch on joint such-and-such" does not. The long form
// stays in the bubble and the detail in the line under the banner.
//
// A SystemState.msg cause missing from this table does NOT get an invented
// name: it falls back to the numbered text.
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

}  // namespace

QString modeWord(uint8_t mode)
{
  auto it = modes().find(mode);
  return it != modes().end() ? T(it->second.first) : QString::number(mode);
}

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
  // teaching session open, so the band is whole.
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

}  // namespace barc_gui
