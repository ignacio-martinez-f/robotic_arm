// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// ToolTab (tool_tab.hpp): what may be pressed (the rules) and the orders sent
// through the door. The rest of the class is in tool_tab.cpp,
// tool_tab_build.cpp and tool_tab_library.cpp.

#include "barc_gui/tool_tab.hpp"

#include <algorithm>

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QObject>
#include <QProgressBar>
#include <QPushButton>
#include <QString>
#include <QStringList>
#include <QToolButton>
#include <QWidget>

#include "barc_gui/number_text.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/mode_panel.hpp"
#include "barc_gui/no_wheel_combo.hpp"

namespace barc_gui
{

namespace
{

/// Asks before something that changes what is on the arm or in the library.
bool confirm(QWidget * parent, const QString & title, const QString & text,
  const QString & yes)
{
  QMessageBox box(parent);
  box.setWindowTitle(title);
  box.setIcon(QMessageBox::Question);
  box.setText(text);
  auto * go = box.addButton(yes, QMessageBox::AcceptRole);
  auto * cancel = box.addButton(T("quit_cancel"), QMessageBox::RejectRole);
  box.setDefaultButton(qobject_cast<QPushButton *>(cancel));
  box.exec();
  return box.clickedButton() == go;
}

}  // namespace

// -------------------------------------------------------------------- rules
bool ToolTab::handsAllowed() const
{
  if (!tool_ || tool_->name.empty() || tool_->busy) {
    return false;
  }
  if (!has_state_) {
    return true;
  }
  // With the stop latched too: the stop stops the tool, each output's
  // on_estop, but does not lock it -- the gripper may be opened from here. Changing the tool stays refused (changeAllowed).
  return state_.mode != barc_interfaces::msg::SystemState::MODE_AUTO;
}

bool ToolTab::changeAllowed() const
{
  if (tool_ && tool_->busy) {
    return false;
  }
  if (!has_state_) {
    return true;
  }
  // IDLE or DISABLED, whatever drivers are on by hand: in manual work the
  // tool is changed disarmed. Not with the stop latched: release it first.
  using S = barc_interfaces::msg::SystemState;
  return (state_.mode == S::MODE_IDLE || state_.mode == S::MODE_DISABLED) &&
         !state_.estop_latched;
}

void ToolTab::sync()
{
  const bool hands = handsAllowed();
  for (auto & r : rows_) {
    for (QWidget * w : {static_cast<QWidget *>(r.number), static_cast<QWidget *>(r.ends),
        static_cast<QWidget *>(r.toggle), static_cast<QWidget *>(r.apply)})
    {
      if (w != nullptr) {
        w->setEnabled(hands);
      }
    }
  }
  for (auto * b : action_buttons_) {
    b->setEnabled(hands);
  }
  for (auto * v : action_values_) {
    v->setEnabled(hands);
  }
  // An action from the outputs needs outputs to take it from.
  const bool any_output = std::any_of(rows_.begin(), rows_.end(),
      [](const Row & r) {return r.direction == Channel::OUTPUT;});
  save_action_->setEnabled(hands && any_output);
  const bool fitted = tool_ && !tool_->name.empty();
  // An external tool has no pins: no channels, nothing to save as an action,
  // and its actions only while its node is ready.
  const bool external = fitted && tool_->external;
  g_out_->setVisible(fitted && !external);
  g_in_->setVisible(fitted && !external);
  g_act_->setVisible(fitted);
  save_action_->setVisible(!external);
  if (external && !tool_->node_ready) {
    for (auto * b : action_buttons_) {
      b->setEnabled(false);
    }
    for (auto * v : action_values_) {
      v->setEnabled(false);
    }
  }

  const auto * e = selected();
  const bool is_fitted = e != nullptr && fitted && e->name == tool_->name;
  mount_->setEnabled(e != nullptr && e->valid && !is_fitted && changeAllowed());
  remove_->setEnabled(fitted && changeAllowed());
}

QString ToolTab::startList(const barc_interfaces::msg::ToolEntry & e) const
{
  QStringList lines;
  for (const auto & s : e.start) {
    lines << QStringLiteral("• ") + QString::fromStdString(s);
  }
  return lines.join(QLatin1Char('\n'));
}

// ------------------------------------------------------------------- orders
void ToolTab::setChannel(const QString & name, double value)
{
  bridge_->request(QStringLiteral("tool_set"),
    QStringLiteral("%1=%2").arg(name, QString::number(value, 'g', 10)));
}

void ToolTab::mountSelected()
{
  const auto * e = selected();
  if (e == nullptr) {
    return;
  }
  const QString name = QString::fromStdString(e->name);
  QString from = T("tool_flange");
  if (tool_ && !tool_->name.empty()) {
    from = QStringLiteral("[%1]").arg(vec(tool_->tcp_offset.x * 1000.0,
        tool_->tcp_offset.y * 1000.0, tool_->tcp_offset.z * 1000.0));
  }
  QString to = QStringLiteral("—");
  if (e->tcp_mm.size() == 3) {
    to = QStringLiteral("[%1]").arg(vec(e->tcp_mm[0], e->tcp_mm[1], e->tcp_mm[2]));
  }
  const double left = library_ ? library_->payload_kg - e->mass : 0.0;
  QString text = T("tool_mount_text").arg(name, from, to, num(e->mass, 3), num(left, 3));
  if (e->external && !e->start.empty()) {
    // What fitting it will start on this machine, programs included: said
    // before, not discovered after.
    text += QStringLiteral("\n\n") + T("tool_mount_starts").arg(startList(*e));
  }
  if (!confirm(this, T("tool_mount_title"), text, T("tool_mount")))
  {
    return;
  }
  bridge_->request(QStringLiteral("set_tool"), name);
}

void ToolTab::removeFitted()
{
  if (!tool_ || tool_->name.empty()) {
    return;
  }
  if (!confirm(this, T("tool_remove_title"),
    T("tool_remove_text").arg(QString::fromStdString(tool_->name)), T("tool_remove")))
  {
    return;
  }
  bridge_->request(QStringLiteral("set_tool"), QString());
}

void ToolTab::saveAction()
{
  bool ok = false;
  const QString name = QInputDialog::getText(this, T("tool_save_action_title"),
      T("tool_save_action_prompt"), QLineEdit::Normal, QString(), &ok).trimmed();
  if (!ok || name.isEmpty()) {
    return;
  }
  bridge_->request(QStringLiteral("tool_save_action"), name);
}

}  // namespace barc_gui
