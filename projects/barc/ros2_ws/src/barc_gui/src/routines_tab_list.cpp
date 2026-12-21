// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// RoutinesTab: the routine drop-down and the steps table with its problems.
// The constructor is in routines_tab.cpp; progress and run controls are in
// routines_tab_run.cpp.

#include "barc_gui/routines_tab.hpp"

#include <cmath>

#include <QColor>
#include <QDateTime>
#include <QDesktopServices>
#include <QInputDialog>
#include <QSignalBlocker>
#include <QString>
#include <QStringList>
#include <QTableWidget>
#include <QTimer>
#include <QUrl>
#include <QVariant>

#include "barc_gui/clamped_label.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/routine_table.hpp"
#include "barc_gui/wrapped_tip.hpp"
#include "barc_gui/units.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/mode_panel.hpp"
#include "barc_gui/teach_tab.hpp"

namespace barc_gui
{

namespace
{
constexpr double kDegrees = 180.0 / M_PI;

/// A read-only cell. The table does not edit, and a cell that takes a double
/// click and then throws the text away would say otherwise.
QTableWidgetItem * cell(const QString & text, Qt::Alignment align = Qt::AlignLeft)
{
  auto * item = new QTableWidgetItem(text);
  item->setFlags(Qt::ItemIsSelectable | Qt::ItemIsEnabled);
  item->setTextAlignment(align | Qt::AlignVCenter);
  return item;
}
}  // namespace

// --------------------------------------------------------------- the list
QString RoutinesTab::selected() const
{
  return routines_->currentData().toString();
}

void RoutinesTab::select(const QString & name)
{
  const int i = routines_->findData(name);
  if (i >= 0) {
    routines_->setCurrentIndex(i);
  }
}

const barc_interfaces::msg::RoutineSummary * RoutinesTab::summary(const QString & name) const
{
  if (!catalogue_) {
    return nullptr;
  }
  for (const auto & s : catalogue_->routines) {
    if (QString::fromStdString(s.name) == name) {
      return &s;
    }
  }
  return nullptr;
}

// Writes one drop-down item; see the declaration.
void RoutinesTab::describeRoutine(int index, const barc_interfaces::msg::RoutineSummary & s)
{
  const QString name = QString::fromStdString(s.name);
  QStringList tip;
  bool warn = false;
  if (!s.problem.empty()) {
    warn = true;
    tip << T("routines_broken").arg(bridge_->text(QString::fromStdString(s.problem)));
  } else {
    auto it = loaded_.find(name);
    if (it != loaded_.end() && it->second && !it->second->invalid_indices.empty()) {
      warn = true;
      tip << T("routines_invalid_count").arg(it->second->invalid_indices.size());
    }
    if (!s.tool_problem.empty()) {
      warn = true;
      tip << bridge_->text(QString::fromStdString(s.tool_problem));
    }
    if (!s.description.empty()) {
      tip << QString::fromStdString(s.description);
    }
    tip << T("routines_item_steps").arg(s.point_count);
  }
  // recorded_at zero is "nobody wrote it down": no date rather than 1970.
  if (s.recorded_at.sec != 0) {
    tip << T("routines_item_date").arg(QDateTime::fromSecsSinceEpoch(s.recorded_at.sec)
      .toString(QStringLiteral("yyyy-MM-dd")));
  }
  // The sign in front of the name and the reason on hover. The steps table
  // says the rest once the routine is chosen.
  routines_->setItemText(index, warn ? QStringLiteral("⚠ ") + name : name);
  routines_->setItemData(index, warn ? QVariant(QColor(0x9b, 0x1c, 0x1c)) : QVariant(),
    Qt::ForegroundRole);
  routines_->setItemData(index, wrapped(tip.join(QStringLiteral("\n"))), Qt::ToolTipRole);
}

// Redraws the drop-down; see the declaration.
void RoutinesTab::fillRoutines()
{
  const bool have = catalogue_ && !catalogue_->routines.empty();
  QStringList names;
  if (catalogue_) {
    for (const auto & s : catalogue_->routines) {
      names << QString::fromStdString(s.name);
    }
  }
  QStringList shown;
  for (int i = 0; i < routines_->count(); ++i) {
    shown << routines_->itemData(i).toString();
  }

  const QString keep = selected();
  {
    const QSignalBlocker block(routines_);
    // Rebuilt only when the names change. Every answer of the library passes
    // through here, and clearing the list would close it under the mouse of
    // whoever has it open.
    if (!have || names != shown) {
      routines_->clear();
      for (const auto & name : names) {
        routines_->addItem(name, name);
      }
      if (!have) {
        // A single row saying why the list is empty, with no routine behind it.
        routines_->addItem(catalogue_ ? T("routines_empty") : T("routines_library_none"));
      }
    }
    if (catalogue_) {
      for (int i = 0; i < static_cast<int>(catalogue_->routines.size()); ++i) {
        describeRoutine(i, catalogue_->routines[i]);
      }
    }
    // The choice is put back BY NAME: a routine that appears before it must not
    // move the choice onto another one. With nothing to put back, the first.
    const int i = routines_->findData(keep);
    routines_->setCurrentIndex(i >= 0 ? i : 0);
  }
  routines_->setToolTip(routines_->currentData(Qt::ToolTipRole).toString());
  if (selected() != keep && !selected().isEmpty()) {
    bridge_->loadRoutine(selected());
  }

  if (catalogue_) {
    const QString path = QString::fromStdString(catalogue_->library_path);
    folder_->setEnabled(!path.isEmpty());
    folder_->setToolTip(wrapped(T("routines_folder_help").arg(path)));
  } else {
    folder_->setEnabled(false);
    folder_->setToolTip(wrapped(T("routines_library_none")));
  }
  fillSteps();
}

bool RoutinesTab::openFolder()
{
  if (!catalogue_ || catalogue_->library_path.empty()) {
    return false;
  }
  const QString path = QString::fromStdString(catalogue_->library_path);
  if (!QDesktopServices::openUrl(QUrl::fromLocalFile(path))) {
    RCLCPP_WARN(bridge_->node()->get_logger(),
      "could not open %s in the file manager", qUtf8Printable(path));
  }
  return true;
}

// -------------------------------------------------------------- the steps
QString RoutinesTab::stepType(const Step & s) const
{
  if (s.kind == Step::KIND_TOOL) {
    return T("step_type_tool");
  }
  if (s.kind == Step::KIND_LOGIC) {
    return T("step_type_logic");
  }
  switch (s.motion_type) {
    case Step::MOTION_LIN: return QStringLiteral("LIN");
    case Step::MOTION_CIRC: return QStringLiteral("CIRC");
    default: return QStringLiteral("PTP");
  }
}

QString RoutinesTab::stepTarget(const Step & s) const
{
  if (s.kind == Step::KIND_TOOL) {
    return s.wait_for_completion ? T("step_tool_wait") : T("step_tool_nowait");
  }
  if (s.kind == Step::KIND_LOGIC) {
    // Its own words, as routine_manager wrote them ("wait_until deadman").
    return QString::fromStdString(s.label);
  }
  const auto & w = s.point;
  if (!s.names.empty()) {
    // A computed point: its numbers are expressions, worked out when its
    // segment is planned, so what it holds here is not where it goes.
    QStringList names;
    for (const auto & n : s.names) {
      names << QString::fromStdString(n);
    }
    return T("step_target_computed").arg(names.join(QStringLiteral(", ")));
  }
  if (w.target_kind == barc_interfaces::msg::Waypoint::TARGET_JOINTS) {
    return T("step_target_joints");
  }
  if (w.has_position && w.has_orientation) {
    return T("step_target_pose");
  }
  return w.has_position ? T("step_target_position") : T("step_target_rotation");
}

// The step's tooltip; see the declaration.
QString RoutinesTab::stepTip(const Step & s) const
{
  QStringList lines;
  if (s.kind == Step::KIND_LOGIC) {
    return QString::fromStdString(s.label);
  }
  if (s.kind == Step::KIND_TOOL) {
    lines << T("step_tip_tool").arg(QString::fromStdString(s.action));
    if (s.value != 0.0) {
      lines << T("step_tip_value").arg(s.value);
    }
    lines << stepTarget(s);
    return lines.join(QStringLiteral("\n"));
  }
  const auto & w = s.point;
  if (!w.description.empty()) {
    lines << QString::fromStdString(w.description);
  }
  lines << T("step_tip_target").arg(stepTarget(s));
  const QString unit = units().suffix();
  if (w.target_kind == barc_interfaces::msg::Waypoint::TARGET_JOINTS) {
    QStringList joints;
    for (size_t i = 0; i < w.joint_positions.size(); ++i) {
      joints << QStringLiteral("J%1 %2").arg(i + 1)
        .arg(units().format(w.joint_positions[i] * kDegrees));
    }
    lines << joints.join(QStringLiteral("  ")) + unit;
  } else {
    if (w.has_position) {
      lines << T("step_tip_position")
        .arg(w.position.x * 1000.0, 0, 'f', 1)
        .arg(w.position.y * 1000.0, 0, 'f', 1)
        .arg(w.position.z * 1000.0, 0, 'f', 1);
    } else {
      lines << T("step_tip_position_inherited");
    }
    if (w.has_orientation) {
      lines << T("step_tip_rotation")
        .arg(units().format(w.orientation_rpy.x * kDegrees))
        .arg(units().format(w.orientation_rpy.y * kDegrees))
        .arg(units().format(w.orientation_rpy.z * kDegrees)) + unit;
    } else {
      lines << T("step_tip_rotation_inherited");
    }
    if (!w.work_frame.empty()) {
      lines << T("relative_to").arg(QString::fromStdString(w.work_frame));
    }
  }
  if (s.motion_type == Step::MOTION_CIRC) {
    lines << T("step_tip_arc")
      .arg(s.aux_position.x * 1000.0, 0, 'f', 1)
      .arg(s.aux_position.y * 1000.0, 0, 'f', 1)
      .arg(s.aux_position.z * 1000.0, 0, 'f', 1);
  }
  // Only what the step sets: a blend or a dwell of zero is none, and says
  // nothing. A speed of zero is not "stand still" but "not given", and that
  // one is said, since which speed applies then is not obvious.
  if (s.blend_radius != 0.0) {
    lines << T("step_tip_blend").arg(s.blend_radius * 1000.0, 0, 'f', 0);
  }
  if (w.dwell_time != 0.0) {
    lines << T("step_tip_dwell").arg(w.dwell_time, 0, 'f', 1);
  }
  lines << (w.velocity_scaling != 0.0 ?
    T("step_tip_speed").arg(w.velocity_scaling * 100.0, 0, 'f', 0) :
    T("step_speed_default"));
  return lines.join(QStringLiteral("\n"));
}

// Redraws the steps table; see the declaration.
void RoutinesTab::fillSteps()
{
  const QString name = selected();
  g_steps_->setTitle(name.isEmpty() ? T("steps_title_none") : T("steps_title").arg(name));
  // The description of the last read of the routine, which is the file as it
  // is; the catalogue's is only republished when the list changes, and a
  // description edited by hand does not change it.
  const auto * s = summary(name);
  auto read = loaded_.find(name);
  const QString description = (read != loaded_.end() && read->second) ?
    QString::fromStdString(read->second->summary.description) :
    s ? QString::fromStdString(s->description) : QString();
  static_cast<ClampedLabel *>(description_)->setFullText(description);
  description_->setVisible(!description.isEmpty());
  if (s && s->problem.empty()) {
    const QString tool = QString::fromStdString(s->tool);
    tool_->setText(!s->tool_declared ? T("routine_tool_undeclared") :
      T("routine_tool").arg(tool.isEmpty() ? T("routine_tool_none") : tool));
  }
  tool_->setVisible(s && s->problem.empty());

  const int keep = pickedStep();
  // A rebuilt table is scrolled to nothing, so the followed row is forgotten
  // and the run in progress, if any, is brought into view again.
  followed_row_ = -1;
  {
    const QSignalBlocker block(steps_);
    steps_->setRowCount(0);
    auto it = loaded_.find(name);
    if (!name.isEmpty() && it != loaded_.end() && it->second) {
      const auto & res = *it->second;
      for (size_t i = 0; i < res.steps.size(); ++i) {
        const auto & st = res.steps[i];
        const int r = steps_->rowCount();
        steps_->insertRow(r);
        const bool tool = st.kind == Step::KIND_TOOL;
        const bool logic = st.kind == Step::KIND_LOGIC;
        steps_->setItem(r, 0, cell(QString::number(r + 1), Qt::AlignRight));
        // A logic step by its own words; every step indented by how deep in
        // blocks (or in a subroutine) it is.
        const QString label = QString(2 * st.depth, QLatin1Char(' ')) + (logic ?
          QString::fromStdString(st.label) :
          QString::fromStdString(tool ? st.action : st.point.name));
        steps_->setItem(r, 1, cell(label));
        steps_->setItem(r, 2, cell(stepType(st)));
        const QString tip = wrapped(stepTip(st));
        for (int c = 0; c < steps_->columnCount(); ++c) {
          steps_->item(r, c)->setToolTip(tip);
        }
      }
    }
    if (keep >= 0 && keep < steps_->rowCount()) {
      steps_->selectRow(keep);
    }
  }
  fillProblems();
  paintProgress();
  updateButtons();
  updatePanel();
}

// Says why the routine cannot run; see the declaration.
void RoutinesTab::fillProblems()
{
  const QString name = selected();
  QStringList lines;
  const auto * s = summary(name);
  auto it = loaded_.find(name);
  if (s && !s->problem.empty()) {
    lines << T("routines_broken").arg(bridge_->text(QString::fromStdString(s->problem)));
  } else if (!name.isEmpty() && it != loaded_.end()) {
    if (s && !s->tool_problem.empty()) {
      lines << bridge_->text(QString::fromStdString(s->tool_problem));
    }
    if (!it->second) {
      lines << T("routines_no_answer");
    } else if (!it->second->success) {
      lines << bridge_->text(QString::fromStdString(it->second->message));
    } else if (!it->second->invalid_indices.empty()) {
      lines << T("routines_cannot_run");
      for (const auto & reason : it->second->invalid_reasons) {
        lines << QStringLiteral("  • ") + bridge_->text(QString::fromStdString(reason));
      }
    }
  }
  problems_->setText(lines.join(QStringLiteral("\n")));
  problems_->setVisible(!lines.isEmpty());
  declare_->setVisible(s && s->problem.empty() && !s->tool_declared);
}

// Asks for the tool and declares it; see the declaration.
void RoutinesTab::declareTool()
{
  const QString name = selected();
  if (name.isEmpty()) {
    return;
  }
  QStringList items;
  if (library_) {
    for (const auto & e : library_->tools) {
      if (e.valid) {
        items << QString::fromStdString(e.name);
      }
    }
  }
  const QString none = T("declare_none");
  items << none;
  bool ok = false;
  const QString pick = QInputDialog::getItem(this, T("declare_title"),
      T("declare_text").arg(name), items, 0, false, &ok);
  if (!ok) {
    return;
  }
  bridge_->request(QStringLiteral("routine_edit"),
    QStringLiteral("declare_tool:%1:%2").arg(name, pick == none ? QStringLiteral("none") : pick));
  // The steps change with it (the poses move to the TCP): read again once
  // the file is written.
  QTimer::singleShot(800, this, [this, name]() {bridge_->loadRoutine(name);});
}

void RoutinesTab::repaintForeign()
{
  fillProblems();
  fillRoutines();
}

}  // namespace barc_gui
