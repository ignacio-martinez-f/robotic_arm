// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Tool tab (class ToolTab, tool_tab.hpp): constructor, refresh, retranslate
// and the painting of the fitted tool. The rest of the class is in
// tool_tab_build.cpp, tool_tab_library.cpp and tool_tab_orders.cpp.

#include "barc_gui/tool_tab.hpp"

#include <cmath>
#include <vector>

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QString>
#include <QStringList>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWidget>

#include "barc_gui/mode_panel.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/number_text.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/wrapped_tip.hpp"

namespace barc_gui
{

namespace
{

/// Named values (an external tool's readings or results): `torque 1.2 N·m, turns 5`.
QString valuesText(const std::vector<barc_interfaces::msg::NamedValue> & values)
{
  QStringList parts;
  for (const auto & v : values) {
    QString shown = v.text.empty() ? QString::number(v.value, 'g', 6) :
      QString::fromStdString(v.text);
    QString part = QString::fromStdString(v.name) + QStringLiteral(" ") + shown;
    if (!v.unit.empty()) {
      part += QStringLiteral(" ") + QString::fromStdString(v.unit);
    }
    parts << part;
  }
  return parts.join(QStringLiteral(", "));
}

}  // namespace

// =================================================================== ToolTab
ToolTab::ToolTab(Bridge * bridge)
: bridge_(bridge)
{
  auto * out = new QVBoxLayout(this);
  out->setContentsMargins(4, 4, 4, 4);
  out->setSpacing(6);

  // ANCHORED, like the motion and routines tabs: whether the tool can be
  // worked now is first a question of the mode.
  mode_ = new ModePanel([this](const QString & s) {return bridge_->text(s);}, true);
  out->addWidget(mode_);

  auto * page = new QWidget();
  auto * col = new QVBoxLayout(page);
  col->setContentsMargins(0, 0, 0, 0);
  col->setSpacing(6);
  auto * scroll = new QScrollArea();
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setWidget(page);
  out->addWidget(scroll, 1);

  // --------------------------------------------------------------- library
  // The Routines tab's row: pick from a drop-down, open the folder it comes
  // from. Writing, copying and deleting a tool is done there, on its file;
  // tool_manager reads the folder again by itself.
  g_lib_ = new QGroupBox();
  auto * l = new QVBoxLayout(g_lib_);
  auto * top = new QHBoxLayout();
  top->setSpacing(4);
  e_tool_ = new QLabel();
  top->addWidget(e_tool_);
  tools_ = new NoWheelCombo();
  tools_->setFocusPolicy(Qt::StrongFocus);
  // Six in sight and the rest by scrolling, like the routines.
  tools_->setStyleSheet(QStringLiteral("QComboBox { combobox-popup: 0; }"));
  tools_->setMaxVisibleItems(6);
  connect(tools_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this]() {
      // The closed box does not show an item's tooltip: it carries the
      // chosen one's itself.
      tools_->setToolTip(tools_->currentData(Qt::ToolTipRole).toString());
      paintSelection();
      sync();
    });
  top->addWidget(tools_, 1);
  // Opening a folder is a desktop matter, not an arm one: it does not go
  // through the door. The path is the one tool_manager publishes.
  folder_ = new QToolButton();
  folder_->setAutoRaise(true);
  connect(folder_, &QToolButton::clicked, this, [this]() {openFolder();});
  top->addWidget(folder_);
  l->addLayout(top);
  detail_ = new QLabel();
  detail_->setWordWrap(true);
  l->addWidget(detail_);
  auto * buttons = new QHBoxLayout();
  mount_ = new QPushButton();
  connect(mount_, &QPushButton::clicked, this, &ToolTab::mountSelected);
  buttons->addWidget(mount_);
  remove_ = new QPushButton();
  connect(remove_, &QPushButton::clicked, this, &ToolTab::removeFitted);
  buttons->addWidget(remove_);
  l->addLayout(buttons);

  // ------------------------------------------- the fitted: how it is now
  // A frame without a title, first on the page: which tool and how it is
  // (ready, busy, the last action, simulated; an external tool's node,
  // readings and progress) is what the action buttons below it act on.
  now_ = new QFrame();
  now_->setFrameShape(QFrame::StyledPanel);
  auto * n = new QVBoxLayout(now_);
  n->setSpacing(3);
  name_ = new QLabel();
  name_->setStyleSheet(QStringLiteral("font-weight: bold; font-size: 11pt;"));
  n->addWidget(name_);
  status_ = new QLabel();
  status_->setWordWrap(true);
  n->addWidget(status_);
  simulated_ = new QLabel();
  simulated_->setWordWrap(true);
  simulated_->setStyleSheet(QStringLiteral("color: #888;"));
  n->addWidget(simulated_);
  // An external tool: its node, what it reads, how far the action is.
  node_ = new QLabel();
  node_->setWordWrap(true);
  n->addWidget(node_);
  values_ = new QLabel();
  values_->setWordWrap(true);
  n->addWidget(values_);
  progress_ = new QProgressBar();
  progress_->setRange(0, 100);
  progress_->setTextVisible(true);
  n->addWidget(progress_);

  // ------------------------------------- the fitted: what it is (its sheet)
  g_fitted_ = new QGroupBox();
  auto * f = new QVBoxLayout(g_fitted_);
  f->setSpacing(3);
  desc_ = new QLabel();
  desc_->setWordWrap(true);
  f->addWidget(desc_);
  mount_line_ = new QLabel();
  mount_line_->setWordWrap(true);
  f->addWidget(mount_line_);
  mass_ = new QLabel();
  mass_->setWordWrap(true);
  f->addWidget(mass_);

  // ------------------------------------------------------- outputs, inputs
  g_out_ = new QGroupBox();
  out_grid_ = new QGridLayout(g_out_);
  out_grid_->setHorizontalSpacing(6);
  g_in_ = new QGroupBox();
  in_grid_ = new QGridLayout(g_in_);
  in_grid_->setHorizontalSpacing(6);

  // --------------------------------------------------------------- actions
  g_act_ = new QGroupBox();
  auto * a = new QVBoxLayout(g_act_);
  act_grid_ = new QGridLayout();
  act_grid_->setSpacing(4);
  a->addLayout(act_grid_);
  toggle_ = new QLabel();
  toggle_->setStyleSheet(QStringLiteral("color: #555;"));
  a->addWidget(toggle_);
  save_action_ = new QPushButton();
  connect(save_action_, &QPushButton::clicked, this, &ToolTab::saveAction);
  a->addWidget(save_action_);

  // The page in the order of daily use: changing tools is rare in manual
  // work, working the fitted one is not.
  // How it is, its actions, its outputs and inputs, what it is, and last the
  // library, where a tool is changed.
  col->addWidget(now_);
  col->addWidget(g_act_);
  col->addWidget(g_out_);
  col->addWidget(g_in_);
  col->addWidget(g_fitted_);
  col->addWidget(g_lib_);
  col->addStretch(1);

  connect(bridge_, &Bridge::toolChanged, this, &ToolTab::onTool);
  connect(bridge_, &Bridge::toolLibraryChanged, this, &ToolTab::onLibrary);
  retranslate();
}

void ToolTab::refresh(const barc_interfaces::msg::SystemState & state)
{
  state_ = state;
  has_state_ = true;
  mode_->refresh(state);
  sync();
}

void ToolTab::retranslate()
{
  mode_->retranslate();
  g_lib_->setTitle(T("tool_group_library"));
  e_tool_->setText(T("tool_pick"));
  folder_->setText(T("tool_folder_open"));
  mount_->setText(T("tool_mount"));
  mount_->setToolTip(wrapped(T("tool_mount_help")));
  remove_->setText(T("tool_remove"));
  remove_->setToolTip(wrapped(T("tool_remove_help")));
  g_fitted_->setTitle(T("tool_group_fitted"));
  g_out_->setTitle(T("tool_group_outputs"));
  g_in_->setTitle(T("tool_group_inputs"));
  g_act_->setTitle(T("tool_group_actions"));
  save_action_->setText(T("tool_save_action"));
  save_action_->setToolTip(wrapped(T("tool_save_action_help")));
  built_for_.clear();     // the rows carry words too
  buildChannels();
  paintFitted();
  fillLibrary();
  sync();
}

void ToolTab::repaintForeign()
{
  paintFitted();
  paintSelection();
}

// ------------------------------------------------------------------ painting
void ToolTab::onTool(State::ConstSharedPtr tool)
{
  tool_ = tool;
  buildChannels();
  paintChannels();
  paintFitted();
  fillLibrary();     // the fitted mark
  sync();
}

void ToolTab::onLibrary(Library::ConstSharedPtr library)
{
  library_ = library;
  fillLibrary();
  sync();
}

void ToolTab::paintFitted()
{
  if (!tool_ || tool_->name.empty()) {
    name_->setText(T("tool_none"));
    desc_->setText(T("tool_none_help"));
    mount_line_->clear();
    mass_->clear();
    status_->clear();
    simulated_->clear();
    node_->hide();
    values_->hide();
    progress_->hide();
    return;
  }
  const auto & t = *tool_;
  name_->setText(QString::fromStdString(t.name));
  desc_->setText(bridge_->text(QString::fromStdString(t.description)));
  const double deg = 180.0 / M_PI;
  mount_line_->setText(T("tool_mount_line")
    .arg(vec(t.tcp_offset.x * 1000.0, t.tcp_offset.y * 1000.0, t.tcp_offset.z * 1000.0),
    vec(t.tcp_rotation_rpy.x * deg, t.tcp_rotation_rpy.y * deg, t.tcp_rotation_rpy.z * deg),
    vec(t.com.x * 1000.0, t.com.y * 1000.0, t.com.z * 1000.0)));
  mass_->setText(T("tool_mass_line")
    .arg(num(t.supply_v), num(t.mass, 3), num(t.payload_left, 3)));
  if (t.busy) {
    status_->setStyleSheet(QStringLiteral("color: #2b6cb0;"));
    status_->setText(T("tool_status_busy"));
  } else if (t.last_action.empty()) {
    status_->setStyleSheet(QString());
    status_->setText(T("tool_status_ready"));
  } else if (t.last_action_ok) {
    status_->setStyleSheet(QStringLiteral("color: #27823b;"));
    if (t.last_values.empty()) {
      status_->setText(T("tool_status_ok").arg(QString::fromStdString(t.last_action)));
    } else {
      status_->setText(T("tool_status_ok_values").arg(QString::fromStdString(t.last_action),
        valuesText(t.last_values)));
    }
  } else {
    status_->setStyleSheet(QStringLiteral("color: #c0392b;"));
    status_->setText(T("tool_status_fail").arg(QString::fromStdString(t.last_action),
      bridge_->text(QString::fromStdString(t.last_action_message))));
  }
  if (!t.external) {
    simulated_->setText(t.simulated ? T("tool_simulated") : T("tool_real_pending"));
    node_->hide();
    values_->hide();
    progress_->hide();
    return;
  }
  // An external tool: its own node does the work, and says how it is.
  simulated_->setText(t.simulated ? T("tool_external_simulated") : T("tool_external_real"));
  node_->show();
  node_->setStyleSheet(t.node_ready ? QStringLiteral("color: #27823b;") :
    QStringLiteral("color: #c0392b;"));
  node_->setText(T("tool_node").arg(bridge_->text(QString::fromStdString(t.node_status))));
  values_->setVisible(!t.values.empty());
  values_->setText(T("tool_node_values").arg(valuesText(t.values)));
  const bool going = t.busy && t.progress >= 0.0F;
  progress_->setVisible(going);
  if (going) {
    progress_->setValue(static_cast<int>(t.progress * 100.0F + 0.5F));
    const QString what = QString::fromStdString(t.progress_status);
    progress_->setFormat(what.isEmpty() ? QStringLiteral("%p%") :
      QStringLiteral("%p% · ") + bridge_->text(what));
  }
}

QString ToolTab::channelText(const Channel & c) const
{
  if (c.direction == Channel::STREAM) {
    return T("tool_stream_line").arg(QString::fromStdString(c.topic),
             QString::fromStdString(c.type));
  }
  if (!c.known) {
    return QStringLiteral("—");
  }
  QString text;
  if (c.signal == "digital") {
    const bool on = c.value > 0.5;
    const auto & label = on ? c.when_active : c.when_inactive;
    text = label.empty() ? (on ? T("tool_active") : T("tool_inactive")) :
      QString::fromStdString(label);
  } else if (c.moving) {
    // On its way: where it is, and where it was sent.
    text = QStringLiteral("%1 → %2 %3").arg(num(c.value, 1), num(c.target, 1),
        QString::fromStdString(c.unit));
  } else {
    text = QStringLiteral("%1 %2").arg(num(c.value, 2), QString::fromStdString(c.unit));
  }
  // What the sheet says there (`if`), once it is there.
  if (!c.moving && !c.value_says.empty()) {
    text += QStringLiteral(" — ") + QString::fromStdString(c.value_says);
  }
  if (c.forced) {
    text += QStringLiteral(" ") + T("tool_forced");
  }
  return text;
}

QString ToolTab::targetText(const Channel & c) const
{
  if (!c.known) {
    return QStringLiteral("—");
  }
  if (c.signal == "digital") {
    const bool on = c.target > 0.5;
    const auto & label = on ? c.when_active : c.when_inactive;
    return label.empty() ? (on ? T("tool_active") : T("tool_inactive")) :
           QString::fromStdString(label);
  }
  QString text = QStringLiteral("%1 %2").arg(num(c.target, 2), QString::fromStdString(c.unit));
  if (!c.target_says.empty()) {
    text += QStringLiteral(" — ") + QString::fromStdString(c.target_says);
  }
  return text;
}

}  // namespace barc_gui
