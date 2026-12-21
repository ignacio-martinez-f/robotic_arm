// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// RoutinesTab: the lit rows, the run buttons, the progress panel and the
// keys that pause or stop. The constructor is in routines_tab.cpp; the list
// and the steps are in routines_tab_list.cpp.

#include "barc_gui/routines_tab.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <QAbstractItemView>
#include <QBrush>
#include <QColor>
#include <QLabel>
#include <QProgressBar>
#include <QString>
#include <QTableWidget>

#include "barc_gui/routine_table.hpp"
#include "barc_gui/wrapped_tip.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/mode_panel.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/teach_tab.hpp"

namespace barc_gui
{

namespace
{
// Backgrounds of a row. Red for a step that cannot be flown; green for the run
// in progress and amber for one on hold, light tints of the run panel's
// colours.
const QColor kInvalid(0xf8, 0xd7, 0xda);
const QColor kPlaying(0xd4, 0xf4, 0xdd);
const QColor kPaused(0xff, 0xf3, 0xcd);
}  // namespace

// --------------------------------------------------------------- progress
// Colours the rows and follows the run; see the declaration.
void RoutinesTab::paintProgress()
{
  auto it = loaded_.find(selected());
  const bool have = it != loaded_.end() && it->second;
  std::vector<bool> bad(steps_->rowCount(), false);
  if (have) {
    for (auto i : it->second->invalid_indices) {
      if (static_cast<int>(i) < steps_->rowCount()) {
        bad[i] = true;
      }
    }
  }

  // The action in progress, if it is this routine: the rows motion_controller
  // says it spans (see the header).
  int from = -1;
  int to = -1;
  const bool on_show = playback_ && playback_->state != Playback::STATE_IDLE &&
    QString::fromStdString(playback_->routine_name) == selected() &&
    playback_->action_count > 0;
  if (on_show && static_cast<int>(playback_->action_last_step) < steps_->rowCount()) {
    from = static_cast<int>(playback_->action_first_step);
    to = static_cast<int>(playback_->action_last_step);
  }
  const QColor lit = (on_show && playback_->state == Playback::STATE_PAUSED) ?
    kPaused : kPlaying;

  for (int r = 0; r < steps_->rowCount(); ++r) {
    QColor bg = bad[r] ? kInvalid : QColor();
    if (r >= from && r <= to && from >= 0) {
      bg = lit;
    }
    for (int c = 0; c < steps_->columnCount(); ++c) {
      steps_->item(r, c)->setBackground(bg.isValid() ? QBrush(bg) : QBrush());
    }
  }

  // The lit stretch is kept in view in a routine longer than the table. Its
  // last row first and then its first, so that a stretch taller than the
  // table shows where it starts.
  if (from >= 0 && from != followed_row_) {
    steps_->scrollToItem(steps_->item(to, 0), QAbstractItemView::EnsureVisible);
    steps_->scrollToItem(steps_->item(from, 0), QAbstractItemView::EnsureVisible);
  }
  followed_row_ = from;
}

// ---------------------------------------------------------------- buttons
int RoutinesTab::pickedStep() const
{
  const auto rows = steps_->selectionModel()->selectedRows();
  return rows.isEmpty() ? -1 : rows.first().row();
}

// The reason the run is refused, first match wins; see the declaration.
QString RoutinesTab::runBlocked() const
{
  const QString name = selected();
  if (name.isEmpty()) {
    return T("run_blocked_none");
  }
  const auto * s = summary(name);
  auto it = loaded_.find(name);
  if ((s && !s->problem.empty()) || it == loaded_.end() || !it->second ||
    !it->second->success)
  {
    return T("run_blocked_unread");
  }
  if (s && !s->tool_problem.empty()) {
    return T("run_blocked_tool");
  }
  if (!it->second->invalid_indices.empty()) {
    return T("run_blocked_invalid");
  }
  if (it->second->steps.empty()) {
    return T("run_blocked_empty");
  }
  if (playback_ && playback_->state != Playback::STATE_IDLE) {
    return T("run_blocked_running");
  }
  if (!has_state_) {
    return T("run_blocked_mode");
  }
  if (state_.base_mode == barc_interfaces::msg::SystemState::MODE_TEACH) {
    return T("run_blocked_teach");
  }
  if (!state_.allow_routine) {
    return T("run_blocked_mode");
  }
  return QString();
}

// Enables the buttons; see the declaration.
void RoutinesTab::updateButtons()
{
  // ENABLED FROM WHAT THE SYSTEM PUBLISHES, and nothing more: input_router
  // decides, and a refusal still reaches the log. Disabled buttons say why on
  // hover, so a grey button is never a mystery.
  const QString blocked = runBlocked();
  const uint8_t play = playback_ ? playback_->state : Playback::STATE_IDLE;

  if (play == Playback::STATE_PAUSED) {
    play_->setEnabled(true);
    play_->setToolTip(wrapped(T("play_resume_help")));
  } else {
    play_->setEnabled(blocked.isEmpty());
    play_->setToolTip(wrapped(blocked.isEmpty() ? T("run_help") : blocked));
  }
  pause_->setEnabled(play == Playback::STATE_PLAYING);
  pause_->setToolTip(wrapped(
      play == Playback::STATE_PLAYING ? T("play_pause_help") :
      play == Playback::STATE_PAUSED ? T("play_blocked_paused") : T("play_blocked_idle")));
  stop_->setEnabled(play != Playback::STATE_IDLE);
  stop_->setToolTip(wrapped(
      play != Playback::STATE_IDLE ? T("play_stop_help") : T("play_blocked_idle")));

  const int step = pickedStep();
  run_from_->setText(step >= 0 ? T("run_from").arg(step + 1) : T("run_from_none"));
  const QString from_blocked = !blocked.isEmpty() ? blocked :
    (step < 0 ? T("pick_step_first") : QString());
  run_from_->setEnabled(from_blocked.isEmpty());
  run_from_->setToolTip(wrapped(from_blocked.isEmpty() ? T("run_from_help") : from_blocked));

  // Taught points only: motion_controller resolves `goto` for those, and a
  // programmed one is a pose against a frame it will not guess.
  bool taught = false;
  auto it = loaded_.find(selected());
  if (step >= 0 && it != loaded_.end() && it->second &&
    step < static_cast<int>(it->second->steps.size()))
  {
    const auto & st = it->second->steps[step];
    taught = st.kind == Step::KIND_MOVE &&
      st.point.target_kind == barc_interfaces::msg::Waypoint::TARGET_JOINTS;
  }
  QString goto_blocked;
  if (step < 0) {
    goto_blocked = T("pick_step_first");
  } else if (!taught) {
    goto_blocked = T("goto_only_taught");
  } else if (play != Playback::STATE_IDLE) {
    goto_blocked = T("goto_blocked_running");
  } else if (!has_state_ || !state_.allow_goal) {
    goto_blocked = T("goto_blocked_mode");
  }
  goto_->setEnabled(goto_blocked.isEmpty());
  goto_->setToolTip(wrapped(goto_blocked.isEmpty() ? T("goto_help") : goto_blocked));

  // Stepping needs steps and an arm that takes a goal; which step it lands on
  // is its own business (stepBy).
  QString step_blocked;
  if (it == loaded_.end() || !it->second || it->second->steps.empty()) {
    step_blocked = T("pick_step_first");
  } else if (play != Playback::STATE_IDLE) {
    step_blocked = T("goto_blocked_running");
  } else if (!has_state_ || !state_.allow_goal) {
    step_blocked = T("goto_blocked_mode");
  }
  step_prev_->setEnabled(step_blocked.isEmpty());
  step_next_->setEnabled(step_blocked.isEmpty());
  step_prev_->setToolTip(wrapped(step_blocked.isEmpty() ? T("teach_prev_help") : step_blocked));
  step_next_->setToolTip(wrapped(step_blocked.isEmpty() ? T("teach_next_help") : step_blocked));
}

// Walks one step by hand; see the declaration.
void RoutinesTab::stepBy(int by)
{
  auto it = loaded_.find(selected());
  if (it == loaded_.end() || !it->second || it->second->steps.empty()) {
    return;
  }
  const auto & steps = it->second->steps;
  const int count = static_cast<int>(steps.size());
  const int row = pickedStep();
  // From no step picked, on is the first and back the last.
  const int target = row < 0 ? (by > 0 ? 0 : count - 1) : (row + by + count) % count;
  steps_->selectRow(target);
  const auto & st = steps[target];
  if (st.kind == Step::KIND_LOGIC) {
    // Walked past: a logic step decides while a routine runs, not by hand.
    return;
  }
  if (st.kind == Step::KIND_TOOL) {
    // Forwards the tool does what the step says. Backwards it is only
    // walked past: what undoes "close" is not for this to guess.
    if (by > 0) {
      bridge_->request(QStringLiteral("tool"), QString::fromStdString(st.action));
    }
    return;
  }
  if (st.point.target_kind != barc_interfaces::msg::Waypoint::TARGET_JOINTS) {
    // A programmed point is a pose against a frame `goto` will not guess.
    emit notice(1, QStringLiteral("routine_step_programmed"), QString::number(target + 1),
      QString());
    return;
  }
  bridge_->request(QStringLiteral("goto"),
    selected() + QStringLiteral("/") + QString::fromStdString(st.point.name));
}

// Repaints the run panel; see the declaration.
void RoutinesTab::updatePanel()
{
  const bool idle = !playback_ || playback_->state == Playback::STATE_IDLE;
  const bool paused = !idle && playback_->state == Playback::STATE_PAUSED;
  // Green running, amber on hold, grey idle; white text on all of them, so
  // the panel weighs the same whatever it says.
  const QString color = idle ? QStringLiteral("#6c757d") :
    paused ? QStringLiteral("#a06000") : QStringLiteral("#2d6a4f");
  panel_->setStyleSheet(QStringLiteral(
      "#runPanel { border: 2px solid %1; border-radius: 4px; }"
      " #runBand { background: %1; border-radius: 2px; }"
      " #runBand QLabel { color: white; }"
      " QProgressBar { border: 1px solid #bbb; border-radius: 3px; background: #eee; }"
      " QProgressBar::chunk { background: %1; }").arg(color));

  if (idle || playback_->action_count == 0) {
    // With nothing running, the chosen routine's number of actions: the same
    // line the run will fill, so the panel does not change shape when it
    // starts.
    int actions = 0;
    auto it = loaded_.find(selected());
    if (it != loaded_.end() && it->second) {
      actions = actionCount(it->second->steps);
    }
    band_state_->setText(T(idle ? "panel_idle" : paused ? "panel_paused" : "panel_running"));
    band_routine_->clear();
    show_running_->setVisible(false);
    panel_step_->setText(T("panel_action").arg(QStringLiteral("–")).arg(actions));
    panel_step_->setStyleSheet(QStringLiteral("color: #999;"));
    panel_name_->clear();
    panel_type_->clear();
    panel_done_->clear();
    panel_bar_->setRange(0, 1000);
    panel_bar_->setValue(0);
    return;
  }

  const QString name = QString::fromStdString(playback_->routine_name);
  band_state_->setText(T(paused ? "panel_paused" : "panel_running"));
  // Counted from 1, the action and the lap: "lap 0" reads as none.
  band_routine_->setText(T("panel_routine").arg(name).arg(playback_->laps_completed + 1));
  show_running_->setVisible(name != selected());
  show_running_->setToolTip(wrapped(T("play_show_help").arg(name)));
  panel_step_->setText(T("panel_action")
    .arg(playback_->action_index + 1).arg(playback_->action_count));
  panel_step_->setStyleSheet(QString());

  // What the action is, by the steps it spans: a run from its first point to
  // its last, or the tool action by name.
  const bool tool = playback_->action_kind == Playback::ACTION_TOOL;
  const bool logic = playback_->action_kind == Playback::ACTION_LOGIC;
  QString what;
  auto it = loaded_.find(name);
  if (it != loaded_.end() && it->second &&
    playback_->action_last_step < it->second->steps.size())
  {
    const auto & st = it->second->steps;
    const auto & first = st[playback_->action_first_step];
    const auto & last = st[playback_->action_last_step];
    const QString a = QString::fromStdString(
      logic ? first.label : tool ? first.action : first.point.name);
    const QString b = QString::fromStdString(last.point.name);
    what = (tool || playback_->action_first_step == playback_->action_last_step) ?
      a : a + QStringLiteral(" → ") + b;
  }
  // What it holds still for, while a logic step waits.
  if (!playback_->waiting_for.empty()) {
    what = T("panel_waiting").arg(QString::fromStdString(playback_->waiting_for));
  }
  panel_name_->setText(what);
  panel_type_->setText(T(logic ? "panel_logic" : tool ? "panel_tool" : "panel_move"));

  // How far along: a percentage where it can be known, the time always. A
  // tool action reports only when it ends, so its bar runs without a value.
  const QString elapsed = QStringLiteral("%1 s").arg(playback_->action_elapsed, 0, 'f', 1);
  if (playback_->action_progress < 0.0) {
    panel_done_->setText(elapsed);
    panel_bar_->setRange(0, 0);
  } else {
    const int permille = static_cast<int>(std::lround(
        std::min(1.0, playback_->action_progress) * 1000.0));
    panel_done_->setText(QStringLiteral("%1 %  ·  %2").arg(permille / 10).arg(elapsed));
    panel_bar_->setRange(0, 1000);
    panel_bar_->setValue(permille);
  }
}

// ---------------------------------------------------------------- keys
void RoutinesTab::togglePlayback()
{
  if (!playback_) {
    return;
  }
  if (playback_->state == Playback::STATE_PLAYING) {
    bridge_->request(QStringLiteral("pause"));
  } else if (playback_->state == Playback::STATE_PAUSED) {
    bridge_->request(QStringLiteral("play"));
  }
}

QString RoutinesTab::runningSummary() const
{
  if (!playback_ || playback_->state == Playback::STATE_IDLE) {
    return QString();
  }
  QString line = QStringLiteral("%1 · %2").arg(
    QString::fromStdString(playback_->routine_name),
    T(playback_->state == Playback::STATE_PAUSED ? "panel_paused" : "panel_running"));
  if (playback_->action_count > 0) {
    line += QStringLiteral(" · ") + T("panel_action")
      .arg(playback_->action_index + 1).arg(playback_->action_count);
  }
  return line;
}

void RoutinesTab::stopPlayback()
{
  if (playback_ && playback_->state != Playback::STATE_IDLE) {
    bridge_->request(QStringLiteral("stop"));
  }
}

}  // namespace barc_gui
