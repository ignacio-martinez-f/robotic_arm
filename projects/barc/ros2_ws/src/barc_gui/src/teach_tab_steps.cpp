// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The table and the step box of TeachTab: corner figures, filling, picking and
// applying. The rest of the class is in teach_tab.cpp.

#include "barc_gui/teach_tab.hpp"
#include "barc_gui/teach_ask.hpp"
#include "barc_gui/teach_cells.hpp"
#include "barc_gui/wrapped_tip.hpp"

#include <algorithm>
#include <cmath>

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QItemSelectionModel>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QTableWidget>

#include "barc_gui/texts.hpp"
#include "barc_gui/no_wheel_combo.hpp"

namespace barc_gui
{

namespace
{

using Step = barc_interfaces::msg::RoutineStep;

QString stepType(const Step & s)
{
  if (s.kind == Step::KIND_TOOL) {
    return T("step_type_tool");
  }
  switch (s.motion_type) {
    case Step::MOTION_LIN: return QStringLiteral("LIN");
    case Step::MOTION_CIRC: return QStringLiteral("CIRC");
    default: return QStringLiteral("PTP");
  }
}

}  // namespace

double TeachTab::cornerMm(int row, double percent) const
{
  // THE SAME SUM motion_controller does when the routine runs (_blend_radii):
  // the percentage, of the way to the nearer of the two points on either
  // side. Shown here so the figure can be judged before the routine is flown.
  // The points on either side are the rows on either side: a joined point
  // is always between two points, never beside a tool step.
  if (row < 1 || row + 1 >= where_.size() ||
    !where_[row - 1].known || !where_[row].known || !where_[row + 1].known)
  {
    return -1.0;
  }
  auto apart = [this](int a, int b) {
      return std::sqrt(std::pow(where_[a].x - where_[b].x, 2) +
               std::pow(where_[a].y - where_[b].y, 2) +
               std::pow(where_[a].z - where_[b].z, 2));
    };
  const double top = Step::BLEND_MAX_PERCENT;
  return std::min(percent, top) / 100.0 * std::min(apart(row - 1, row), apart(row, row + 1)) *
         1000.0;
}

void TeachTab::fillSteps()
{
  // The rows picked survive the table being filled again, as long as the
  // cursor is still one of them: picking several is done by clicks, and each
  // click moves the cursor and brings a new state. With the cursor moved
  // away -- from the pad, from the box over the view -- the picking is over.
  const QVector<int> picked = pickedRows();
  {
    const QSignalBlocker block(steps_);
    steps_->setRowCount(0);
    if (teach_ && teach_->active) {
      const auto & steps = teach_->steps;
      const int count = static_cast<int>(steps.size());
      // A point with a blend is passed without stopping: it is in the MIDDLE
      // of points joined into one movement, and the points on either side of
      // such a run are its ends.
      auto mid = [&](int i) {
          return i >= 0 && i < count && steps[i].kind == Step::KIND_MOVE &&
                 (steps[i].blend_radius > 0.0 || steps[i].blend_percent > 0.0);
        };
      for (int r = 0; r < count; ++r) {
        const auto & st = steps[r];
        steps_->insertRow(r);
        steps_->setItem(r, 0, cell(QString::number(r + 1), Qt::AlignRight));
        QString mark, mark_tip;
        if (mid(r)) {
          mark = QString::fromUtf8("│");
          // HOW FAR FROM THIS POINT THE ARM PASSES, in mm, beside the
          // bracket: a percentage says how round, and mm is what is checked
          // against the part. Worked out here from where the points are;
          // while they are not known, the bracket alone.
          const double mm = st.blend_percent > 0.0 ? cornerMm(r, st.blend_percent) : -1.0;
          if (st.blend_percent <= 0.0) {
            mark += QStringLiteral(" %1 mm").arg(st.blend_radius * 1000.0, 0, 'f', 0);
            mark_tip = T("teach_mark_mid").arg(st.blend_radius * 1000.0, 0, 'f', 0);
          } else if (mm >= 0.0) {
            mark += QStringLiteral(" %1 mm").arg(mm, 0, 'f', 0);
            mark_tip = T("teach_mark_mid_mm").arg(st.blend_percent, 0, 'f', 0).arg(mm, 0, 'f', 1);
          } else {
            mark_tip = T("teach_mark_mid_pct").arg(st.blend_percent, 0, 'f', 0);
          }
        } else if (st.kind == Step::KIND_MOVE && (mid(r - 1) || mid(r + 1))) {
          mark = QString::fromUtf8(mid(r - 1) && mid(r + 1) ? "├" : (mid(r + 1) ? "┌" : "└"));
          mark_tip = T("teach_mark_end");
        }
        steps_->setItem(r, 1, cell(mark));
        steps_->item(r, 1)->setToolTip(mark_tip);
        steps_->setItem(r, 2, cell(stepName(st)));
        steps_->setItem(r, 3, cell(stepType(st)));
        const QString about = QString::fromStdString(st.point.description);
        for (int c : {0, 2, 3}) {
          steps_->item(r, c)->setToolTip(about);
        }
      }
      const int cursor = teach_->cursor;
      if (cursor >= 0 && cursor < count) {
        if (picked.size() > 1 && picked.contains(cursor) && picked.last() < count) {
          for (int r : picked) {
            steps_->selectionModel()->select(steps_->model()->index(r, 0),
              QItemSelectionModel::Select | QItemSelectionModel::Rows);
          }
        } else {
          steps_->selectRow(cursor);
        }
        steps_->scrollToItem(steps_->item(cursor, 0), QAbstractItemView::EnsureVisible);
      }
    }
  }
  syncJoin();
}

QVector<int> TeachTab::pickedRows() const
{
  QVector<int> rows;
  for (const auto & index : steps_->selectionModel()->selectedRows()) {
    rows.push_back(index.row());
  }
  std::sort(rows.begin(), rows.end());
  return rows;
}

void TeachTab::syncJoin()
{
  const bool active = teach_ && teach_->active;
  const QVector<int> rows = pickedRows();
  if (!active || rows.size() < 2 || rows.last() >= static_cast<int>(teach_->steps.size())) {
    g_join_->hide();
    return;
  }
  const auto & steps = teach_->steps;
  const bool teaching = !TeachAsk::paused(teach_.get(), has_state_, state_);
  // WHY NOT, in the order an operator would fix it: rows apart, a tool step
  // among them, too few, a point that waits in the middle.
  QString why;
  bool moves = true, joined = false;
  for (int r : rows) {
    moves = moves && steps[r].kind == Step::KIND_MOVE;
    joined = joined || steps[r].blend_radius > 0.0 || steps[r].blend_percent > 0.0;
  }
  const bool together = rows.last() - rows.first() == rows.size() - 1;
  if (!together) {
    why = T("teach_join_gap");
  } else if (!moves) {
    why = T("teach_join_tool");
  } else if (rows.size() < 3) {
    why = T("teach_join_few");
  } else {
    for (int i = 1; i + 1 < rows.size() && why.isEmpty(); ++i) {
      if (steps[rows[i]].point.dwell_time > 0.0) {
        why = T("teach_join_dwell").arg(stepName(steps[rows[i]]));
      }
    }
  }
  const QString first = stepName(steps[rows.first()]);
  const QString last = stepName(steps[rows.last()]);
  g_join_->setTitle(T("teach_join_title").arg(rows.size()));
  QString note = why.isEmpty() ? T("teach_join_ok").arg(first, last) : why;
  if (why.isEmpty()) {
    // What the percentage in the box would come to at each point in between.
    QStringList each;
    for (int i = 1; i + 1 < rows.size(); ++i) {
      const double mm = cornerMm(rows[i], join_pct_->value());
      if (mm < 0.0) {
        each.clear();
        break;
      }
      each << QStringLiteral("%1 %2 mm").arg(stepName(steps[rows[i]])).arg(mm, 0, 'f', 0);
    }
    if (!each.isEmpty()) {
      note += QStringLiteral("\n") + T("teach_join_mm").arg(each.join(QStringLiteral(" · ")));
    }
  }
  join_note_->setText(note);
  join_note_->setStyleSheet(why.isEmpty() ? QString() : QStringLiteral("color: #8a6d3b;"));
  join_pct_->setEnabled(why.isEmpty() && teaching);
  join_->setEnabled(why.isEmpty() && teaching);
  // Splitting is offered for anything joined among the rows picked, valid
  // range or not: it is how a wrong join is undone.
  split_->setEnabled(together && moves && joined && teaching);
  // The percentage they already have, if they are joined, so "join" on a
  // joined range reads as changing it. A routine written by hand may carry a
  // radius in mm instead: that is not a percentage, and the box is left.
  for (int i = 1; i + 1 < rows.size() && !join_pct_->hasFocus(); ++i) {
    const auto & st = steps[rows[i]];
    if (st.blend_percent > 0.0) {
      const QSignalBlocker block(join_pct_);
      join_pct_->setValue(std::min(st.blend_percent, Step::BLEND_MAX_PERCENT));
      break;
    }
  }
  g_join_->show();
}

void TeachTab::fillStep()
{
  const bool active = teach_ && teach_->active;
  const bool on_point = active && TeachAsk::cursorOnPoint(*teach_);
  // What the box shows, as one text: filled again only if THAT changed, so
  // saving another point, or the cursor's message arriving twice, does not
  // wipe a description half typed.
  QString now;
  if (on_point) {
    const auto & s = teach_->steps[teach_->cursor];
    now = QStringLiteral("%1|%2|%3|%4|%5|%6|%7").arg(teach_->cursor)
      .arg(QString::fromStdString(s.point.name)).arg(static_cast<int>(s.motion_type))
      .arg(s.point.velocity_scaling).arg(s.point.dwell_time)
      .arg(s.blend_radius + s.blend_percent)
      .arg(QString::fromStdString(s.point.description));
  }
  if (now == filled_) {
    return;
  }
  filled_ = now;
  if (!on_point) {
    name_->clear();
    desc_->clear();
    routine_speed_->setChecked(true);
    dwell_->setValue(0.0);
    dwell_->setEnabled(true);
    ptp_->setChecked(true);
    return;
  }
  const auto & s = teach_->steps[teach_->cursor];
  name_->setText(QString::fromStdString(s.point.name));
  desc_->setText(QString::fromStdString(s.point.description));
  // No speed of its own is the tick, and the box keeps the number it had: it
  // is where the point's speed starts from if the tick is taken off.
  const int percent = static_cast<int>(s.point.velocity_scaling * 100.0 + 0.5);
  routine_speed_->setChecked(percent <= 0);
  if (percent > 0) {
    speed_->setValue(std::max(kMinSpeed, percent));
  }
  dwell_->setValue(s.point.dwell_time);
  // A point passed without stopping cannot wait: its dwell is greyed until
  // it is taken out of the points it is joined with.
  const bool joined = s.blend_radius > 0.0 || s.blend_percent > 0.0;
  dwell_->setEnabled(!joined);
  const QString dwell_help = wrapped(joined ?
    T("teach_step_dwell_joined") : T("teach_step_dwell_help"));
  e_dwell_->setToolTip(dwell_help);
  dwell_->setToolTip(dwell_help);
  (s.motion_type == Step::MOTION_LIN ? lin_ : ptp_)->setChecked(true);
}

void TeachTab::applyStep()
{
  // The whole box, as `teach_update` reads it. The description goes last: it
  // takes the rest of the line, whatever it holds.
  // No blend: that is not the point's to set, it comes from the points it
  // is joined with (syncJoin), and what is left out stays as it is.
  const QString arg = QStringLiteral("motion=%1;speed=%2;dwell=%3;name=%4;desc=%5")
    .arg(lin_->isChecked() ? QStringLiteral("LIN") : QStringLiteral("PTP"))
    .arg(routine_speed_->isChecked() ? 0.0 : speed_->value() / 100.0, 0, 'f', 2)
    .arg(dwell_->value(), 0, 'f', 1)
    .arg(name_->text().trimmed(), desc_->text().trimmed());
  bridge_->request(QStringLiteral("teach_update"), arg);
}

}  // namespace barc_gui
