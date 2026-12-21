// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#include "barc_gui/tool_tab.hpp"

#include <algorithm>
#include <cmath>

#include <QCheckBox>
#include <QDesktopServices>
#include <QColor>
#include <QDoubleSpinBox>
#include <QFrame>
#include <QFont>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QStringList>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>

#include "barc_gui/mode_panel.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/texts.hpp"

namespace barc_gui
{

namespace
{

QString num(double v, int decimals = 1)
{
  return QString::number(v, 'f', decimals);
}

QString vec(double x, double y, double z, int decimals = 1)
{
  return QStringLiteral("%1, %2, %3").arg(num(x, decimals), num(y, decimals), num(z, decimals));
}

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

/// A tooltip that wraps instead of running across the screen.
QString wrapped(const QString & text)
{
  return QStringLiteral("<p style='white-space:pre-wrap'>%1</p>").arg(text.toHtmlEscaped());
}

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

  // The page in the order of daily use (the user's choice, 2026-11-26):
  // changing tools is rare in manual work, working the fitted one is not.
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

void ToolTab::buildChannels()
{
  // Built again only when the tool, or the shape of its channels, changes:
  // painting values never recreates a widget under the operator's hand.
  QString key;
  if (tool_ && !tool_->name.empty()) {
    key = QString::fromStdString(tool_->name) +
      (tool_->simulated ? QStringLiteral("|sim") : QStringLiteral("|real"));
    for (const auto & c : tool_->channels) {
      key += QStringLiteral("|%1:%2:%3:%4:%5").arg(QString::fromStdString(c.name))
        .arg(c.direction).arg(QString::fromStdString(c.signal))
        .arg(c.range_min).arg(c.range_max);
    }
    for (const auto & a : tool_->actions) {
      key += QStringLiteral("|a:") + QString::fromStdString(a);
    }
    for (const auto & g : tool_->action_args) {
      key += QStringLiteral("|g:%1:%2:%3:%4").arg(g.has_arg).arg(QString::fromStdString(g.unit))
        .arg(g.min).arg(g.max);
    }
  }
  if (key == built_for_ && !key.isEmpty()) {
    return;
  }
  built_for_ = key;

  for (auto * grid : {out_grid_, in_grid_}) {
    while (auto * item = grid->takeAt(0)) {
      delete item->widget();
      delete item;
    }
  }
  rows_.clear();

  int out_row = 0;
  int in_row = 0;
  if (tool_) {
    for (const auto & c : tool_->channels) {
      Row r;
      r.name = QString::fromStdString(c.name);
      r.direction = c.direction;
      r.signal = QString::fromStdString(c.signal);
      r.range_min = c.range_min;
      r.range_max = c.range_max;
      r.unit = QString::fromStdString(c.unit);
      r.label = new QLabel(c.port.empty() ? r.name :
          QStringLiteral("%1 <span style='color:#888'>(%2)</span>")
          .arg(r.name, QString::fromStdString(c.port)));
      if (!c.description.empty()) {
        r.label->setToolTip(wrapped(QString::fromStdString(c.description)));
      }
      r.value = new QLabel();
      r.value->setMinimumWidth(90);
      const bool proportional = c.signal != "digital" && c.direction != Channel::STREAM;
      const QString name = r.name;
      if (c.direction == Channel::OUTPUT || c.direction == Channel::INPUT) {
        if (proportional) {
          const double span = std::max(1e-9, c.range_max - c.range_min);
          r.scale = span <= 2.0 ? 1000.0 : span <= 20.0 ? 100.0 : span <= 200.0 ? 10.0 : 1.0;
          r.number = new QDoubleSpinBox();
          r.number->setRange(c.range_min, c.range_max);
          r.number->setDecimals(r.scale >= 100.0 ? 2 : 1);
          r.number->setSingleStep(span / 50.0);
          r.number->setSuffix(c.unit.empty() ? QString() :
            QStringLiteral(" ") + QString::fromStdString(c.unit));
          r.number->setKeyboardTracking(false);
          r.apply = new QPushButton(c.direction == Channel::OUTPUT ? T("tool_apply") :
              T("tool_force"));
          r.apply->setToolTip(wrapped(c.direction == Channel::OUTPUT ?
            T("tool_apply_help") : T("tool_force_help")));
          auto * spin = r.number;
          const std::size_t index = rows_.size();
          connect(r.apply, &QPushButton::clicked, this, [this, name, spin, index]() {
              if (index < rows_.size()) {
                rows_[index].pending = false;
              }
              setChannel(name, spin->value());
            });
          // Typing a number prepares it; Go sends it.
          connect(spin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            [this, index]() {
              if (index < rows_.size()) {
                rows_[index].pending = true;
              }
            });
          if (c.direction == Channel::OUTPUT) {
            // Min/max: the two ends of its range, one click each way. With
            // two servos, each finger goes on its own; a position in between
            // is typed and sent with Go.
            r.ends = new QPushButton();
            r.ends->setCheckable(true);
            r.ends->setToolTip(wrapped(T("tool_ends_help").arg(
                QStringLiteral("%1 %2").arg(num(c.range_min, 1), QString::fromStdString(c.unit)),
                QStringLiteral("%1 %2").arg(num(c.range_max, 1), QString::fromStdString(c.unit)))));
            const double lo = c.range_min;
            const double hi = c.range_max;
            connect(r.ends, &QPushButton::clicked, this, [this, name, lo, hi, index](bool max) {
                if (index < rows_.size()) {
                  rows_[index].pending = false;
                }
                setChannel(name, max ? hi : lo);
              });
          }
        } else if (c.direction == Channel::OUTPUT || tool_->simulated) {
          r.toggle = new QCheckBox(c.direction == Channel::OUTPUT ? T("tool_switch") :
              T("tool_force_active"));
          r.toggle->setToolTip(wrapped(c.direction == Channel::OUTPUT ?
            T("tool_switch_help") : T("tool_force_help")));
          auto * box = r.toggle;
          connect(box, &QCheckBox::clicked, this,
            [this, name](bool on) {setChannel(name, on ? 1.0 : 0.0);});
        }
      }

      auto * grid = c.direction == Channel::OUTPUT ? out_grid_ : in_grid_;
      int & row = c.direction == Channel::OUTPUT ? out_row : in_row;
      grid->addWidget(r.label, row, 0);
      // label | number | Go | on/off | where it is
      if (r.number != nullptr && c.direction == Channel::OUTPUT) {
        grid->addWidget(r.number, row, 1);
        grid->addWidget(r.apply, row, 2);
        grid->addWidget(r.ends, row, 3);
      } else if (r.number != nullptr) {
        // An input proportional: forcing it is the simulator's only.
        if (tool_->simulated) {
          grid->addWidget(r.number, row, 1);
          grid->addWidget(r.apply, row, 2);
        } else {
          delete r.number;
          delete r.apply;
          r.number = nullptr;
          r.apply = nullptr;
        }
      } else if (r.toggle != nullptr && c.direction == Channel::OUTPUT) {
        grid->addWidget(r.toggle, row, 3);       // under the other switches
      } else if (r.toggle != nullptr) {
        grid->addWidget(r.toggle, row, 1, 1, 3);
      }
      grid->addWidget(r.value, row, 4);
      grid->setColumnStretch(4, 1);
      ++row;
      rows_.push_back(r);

      // A servo does not say where it is: its position is a READING, so it
      // goes with the inputs, worked out from where it was sent and its
      // speed (tool_manager's linear model) and marked as estimated.
      if (c.direction == Channel::OUTPUT && c.signal == "servo") {
        Row e;
        e.name = r.name;
        e.direction = c.direction;
        e.signal = r.signal;
        e.estimate = true;
        e.label = new QLabel(QStringLiteral("%1 <span style='color:#888'>%2</span>")
            .arg(r.name, T("tool_estimated")));
        e.label->setToolTip(wrapped(T("tool_estimated_help")));
        e.value = new QLabel();
        e.value->setMinimumWidth(90);
        in_grid_->addWidget(e.label, in_row, 0);
        in_grid_->addWidget(e.value, in_row, 4);
        in_grid_->setColumnStretch(4, 1);
        ++in_row;
        rows_.push_back(e);
      }
    }
  }
  if (out_row == 0) {
    auto * none = new QLabel(T("tool_no_outputs"));
    none->setStyleSheet(QStringLiteral("color: #888;"));
    out_grid_->addWidget(none, 0, 0, 1, 5);
  }
  if (in_row == 0) {
    auto * none = new QLabel(T("tool_no_inputs"));
    none->setStyleSheet(QStringLiteral("color: #888;"));
    in_grid_->addWidget(none, 0, 0, 1, 5);
  }
  buildActions();
  paintChannels();
}

void ToolTab::buildActions()
{
  while (auto * item = act_grid_->takeAt(0)) {
    delete item->widget();
    delete item;
  }
  action_buttons_.clear();
  action_values_.clear();
  if (!tool_ || tool_->actions.empty()) {
    auto * none = new QLabel(T("tool_no_actions"));
    none->setStyleSheet(QStringLiteral("color: #888;"));
    act_grid_->addWidget(none, 0, 0);
    return;
  }
  // Two blocks (the user's choice, 2026-12-01). On top, the sheet's own
  // actions, the ones it was designed with: taller, bold buttons. Below,
  // under "Saved", the ones added later with Save as action (`saved: true`):
  // more specific, so plain buttons. Each block is three columns of the same
  // width, every button filling its cell. In the sheet's block the tool key's
  // pair (`toggle`) comes first; otherwise each keeps the sheet's order. An
  // action that takes a value goes last in its block, on a row of its own:
  // its button across two columns and the value in the third, so the box
  // never makes one column wider than the others.
  const int columns = 3;
  for (int c = 0; c < columns; ++c) {
    act_grid_->setColumnStretch(c, 1);
  }
  const auto saved = [this](std::size_t i) {
      return i < tool_->action_saved.size() && tool_->action_saved[i];
    };
  const auto takes = [this](std::size_t i) {
      return i < tool_->action_args.size() && tool_->action_args[i].has_arg;
    };
  std::vector<std::size_t> own;
  std::vector<std::size_t> later;
  for (const auto & first : tool_->toggle_pair) {
    for (std::size_t i = 0; i < tool_->actions.size(); ++i) {
      if (tool_->actions[i] == first && !saved(i) &&
        std::find(own.begin(), own.end(), i) == own.end())
      {
        own.push_back(i);
      }
    }
  }
  for (std::size_t i = 0; i < tool_->actions.size(); ++i) {
    if (saved(i)) {
      later.push_back(i);
    } else if (std::find(own.begin(), own.end(), i) == own.end()) {
      own.push_back(i);
    }
  }
  const auto button = [this](std::size_t i, bool strong) {
      auto * b = new QPushButton(QString::fromStdString(tool_->actions[i]));
      b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
      if (strong) {
        QFont font = b->font();
        font.setBold(true);
        b->setFont(font);
        b->setMinimumHeight(b->sizeHint().height() + 10);
      }
      if (i < tool_->action_descriptions.size() && !tool_->action_descriptions[i].empty()) {
        b->setToolTip(wrapped(QString::fromStdString(tool_->action_descriptions[i])));
      }
      action_buttons_.push_back(b);
      return b;
    };
  int row = 0;
  const auto block = [&](const std::vector<std::size_t> & which, bool strong) {
      int cell = 0;
      for (const std::size_t i : which) {
        if (takes(i)) {
          continue;
        }
        const QString action = QString::fromStdString(tool_->actions[i]);
        auto * b = button(i, strong);
        connect(b, &QPushButton::clicked, this,
          [this, action]() {bridge_->request(QStringLiteral("tool"), action);});
        act_grid_->addWidget(b, row + cell / columns, cell % columns);
        ++cell;
      }
      row += (cell + columns - 1) / columns;
      for (const std::size_t i : which) {
        if (!takes(i)) {
          continue;
        }
        // The button sends the value in the box, `action:value` in the
        // action's unit. The box opens at its default.
        const QString action = QString::fromStdString(tool_->actions[i]);
        const auto & g = tool_->action_args[i];
        auto * b = button(i, strong);
        auto * box = new QDoubleSpinBox();
        box->setRange(g.min, g.max);
        box->setDecimals(1);
        box->setSingleStep(g.unit == "%" ? 5.0 : 1.0);
        box->setSuffix(QStringLiteral(" ") + QString::fromStdString(g.unit));
        box->setValue(g.has_default ? g.default_value : g.min);
        box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        box->setMinimumHeight(b->minimumHeight());
        connect(b, &QPushButton::clicked, this, [this, action, box]() {
            bridge_->request(QStringLiteral("tool"),
            action + QStringLiteral(":") + QString::number(box->value(), 'g', 6));
          });
        act_grid_->addWidget(b, row, 0, 1, columns - 1);
        act_grid_->addWidget(box, row, columns - 1);
        action_values_.push_back(box);
        ++row;
      }
    };
  block(own, true);
  if (!later.empty()) {
    auto * title = new QLabel(T("tool_saved_actions"));
    title->setStyleSheet(QStringLiteral("color: #555; margin-top: 6px;"));
    act_grid_->addWidget(title, row++, 0, 1, columns);
    block(later, false);
  }
}

void ToolTab::paintChannels()
{
  if (!tool_) {
    return;
  }
  for (auto & r : rows_) {
    const Channel * c = nullptr;
    for (const auto & ch : tool_->channels) {
      if (QString::fromStdString(ch.name) == r.name && ch.direction == r.direction) {
        c = &ch;
        break;
      }
    }
    if (c == nullptr) {
      continue;
    }
    // An output's own row says where it was sent; where it is, is the
    // estimated reading under the inputs.
    r.value->setText(r.estimate || c->direction != Channel::OUTPUT ? channelText(*c) :
      targetText(*c));
    if (r.estimate) {
      continue;
    }
    if (r.ends != nullptr) {
      // At max when it was sent to the upper half of its range (at min when
      // it was never sent): the next click goes to the other end. The
      // button says which end it is at.
      const bool max = c->known && c->target > (r.range_min + r.range_max) / 2.0;
      QSignalBlocker b(r.ends);
      r.ends->setChecked(max);
      r.ends->setText((max ? T("tool_end_max") : T("tool_end_min"))
        .arg(num(max ? r.range_max : r.range_min, 1), r.unit).trimmed());
    }
    if (!c->known) {
      continue;
    }
    if (r.toggle != nullptr) {
      QSignalBlocker b(r.toggle);
      r.toggle->setChecked(c->value > 0.5);
    }
    // The number follows the real position, except while the operator has
    // a value of their own in it that Go has not sent yet.
    if (r.number != nullptr && !r.pending && !r.number->hasFocus()) {
      QSignalBlocker b(r.number);
      r.number->setValue(c->value);
    }
  }
  if (tool_->toggle_next.empty()) {
    toggle_->setText(T("tool_toggle_none"));
  } else {
    toggle_->setText(T("tool_toggle_line").arg(QString::fromStdString(tool_->toggle_next)));
  }
}

void ToolTab::fillLibrary()
{
  const QString keep = tools_->currentData().toString();
  const QString fitted = tool_ ? QString::fromStdString(tool_->name) : QString();
  QSignalBlocker b(tools_);
  tools_->clear();
  int pick = -1;
  if (library_) {
    for (const auto & e : library_->tools) {
      const QString name = QString::fromStdString(e.name);
      QString text = name;
      if (name == fitted) {
        text = T("tool_item_fitted").arg(name);
      } else if (!e.valid) {
        text = T("tool_item_invalid").arg(name);
      }
      tools_->addItem(text, name);
      const int i = tools_->count() - 1;
      tools_->setItemData(i, bridge_->text(QString::fromStdString(e.description)),
        Qt::ToolTipRole);
      if (!e.valid) {
        tools_->setItemData(i, QColor(QStringLiteral("#c0392b")), Qt::ForegroundRole);
      }
      if (name == keep || (keep.isEmpty() && name == fitted)) {
        pick = i;
      }
    }
    const QString path = QString::fromStdString(library_->folder);
    folder_->setEnabled(!path.isEmpty());
    folder_->setToolTip(wrapped(T("tool_folder_help").arg(path)));
  } else {
    folder_->setEnabled(false);
    folder_->setToolTip(wrapped(T("tool_no_library")));
  }
  tools_->setCurrentIndex(pick >= 0 ? pick : (tools_->count() > 0 ? 0 : -1));
  tools_->setToolTip(tools_->currentData(Qt::ToolTipRole).toString());
  paintSelection();
}

bool ToolTab::openFolder()
{
  if (!library_ || library_->folder.empty()) {
    return false;
  }
  const QString path = QString::fromStdString(library_->folder);
  if (!QDesktopServices::openUrl(QUrl::fromLocalFile(path))) {
    RCLCPP_WARN(bridge_->node()->get_logger(),
      "could not open %s in the file manager", qUtf8Printable(path));
  }
  return true;
}

const barc_interfaces::msg::ToolEntry * ToolTab::selected() const
{
  if (!library_ || tools_->currentIndex() < 0) {
    return nullptr;
  }
  const QString name = tools_->currentData().toString();
  for (const auto & e : library_->tools) {
    if (QString::fromStdString(e.name) == name) {
      return &e;
    }
  }
  return nullptr;
}

void ToolTab::paintSelection()
{
  const auto * e = selected();
  if (e == nullptr) {
    detail_->setStyleSheet(QStringLiteral("color: #888;"));
    detail_->setText(library_ ? T("tool_library_empty") : T("tool_no_library"));
    return;
  }
  if (e->valid) {
    detail_->setStyleSheet(QStringLiteral("color: #555;"));
    QString text = T("tool_detail").arg(bridge_->text(QString::fromStdString(e->description)),
      num(e->mass, 3));
    if (e->external) {
      text += QStringLiteral("\n") + (e->start.empty() ? T("tool_detail_external_nothing") :
        T("tool_detail_external").arg(startList(*e)));
    }
    detail_->setText(text);
    return;
  }
  QStringList lines;
  for (const auto & err : e->errors) {
    lines << QStringLiteral("• ") + bridge_->text(QString::fromStdString(err));
  }
  detail_->setStyleSheet(QStringLiteral("color: #c0392b;"));
  detail_->setText(T("tool_detail_errors") + QStringLiteral("\n") + lines.join(QLatin1Char('\n')));
}

// -------------------------------------------------------------------- rules
bool ToolTab::handsAllowed() const
{
  if (!tool_ || tool_->name.empty() || tool_->busy) {
    return false;
  }
  if (!has_state_) {
    return true;
  }
  // With the stop latched too (the owner, 2026-12-01): the stop stops the
  // tool, each output's on_estop, but does not lock it -- the gripper may be
  // opened from here. Changing the tool stays refused (changeAllowed).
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
  // IDLE or DISABLED, whatever drivers are on by hand (the owner,
  // 2026-12-01: in manual work the tool is changed disarmed). Not with the
  // stop still latched: release it first.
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
