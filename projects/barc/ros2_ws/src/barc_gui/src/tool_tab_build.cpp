// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// ToolTab (tool_tab.hpp): building the channel rows and the action buttons,
// and painting the rows. The rest of the class is in tool_tab.cpp,
// tool_tab_library.cpp and tool_tab_orders.cpp.

#include "barc_gui/tool_tab.hpp"

#include <algorithm>
#include <cstddef>
#include <vector>

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFont>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QString>
#include <QToolButton>

#include "barc_gui/mode_panel.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/number_text.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/wrapped_tip.hpp"

namespace barc_gui
{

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
  // Two blocks. On top, the sheet's own actions, the ones it was designed
  // with: taller, bold buttons. Below, under "Saved", the ones added with
  // Save as action (`saved: true`):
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

}  // namespace barc_gui
