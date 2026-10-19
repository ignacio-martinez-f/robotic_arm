#include "barc_gui/tool_tab.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <string>

#include <QCheckBox>
#include <QColor>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFont>
#include <QFontDatabase>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSlider>
#include <QTimer>
#include <QVBoxLayout>

#include "barc_gui/texts.hpp"
#include "barc_gui/window.hpp"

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

QString nameAvailable(const barc_interfaces::msg::ToolLibrary * library, const QString & base)
{
  QString name = base;
  int n = 2;
  auto taken = [library](const QString & candidate) {
      if (library == nullptr) {return false;}
      for (const auto & e : library->tools) {
        if (QString::fromStdString(e.name) == candidate) {return true;}
      }
      return false;
    };
  while (taken(name)) {
    name = QStringLiteral("%1_%2").arg(base).arg(n++);
  }
  return name;
}

/// How a template of tool_manager is offered in the editor's list. A name
/// this window does not know is offered as it comes.
QString templateLabel(const std::string & name)
{
  static const std::map<std::string, const char *> kLabels = {
    {"tool", "tool_tpl_tool"},
    {"output_servo", "tool_tpl_output_servo"},
    {"output_pwm", "tool_tpl_output_pwm"},
    {"output_digital", "tool_tpl_output_digital"},
    {"input_digital", "tool_tpl_input_digital"},
    {"input_pwm_in", "tool_tpl_input_pwm_in"},
    {"input_frequency", "tool_tpl_input_frequency"},
    {"stream", "tool_tpl_stream"},
    {"action", "tool_tpl_action"},
  };
  const auto it = kLabels.find(name);
  return it == kLabels.end() ? QString::fromStdString(name) : T(it->second);
}

}  // namespace

// ================================================================ ToolEditor
ToolEditor::ToolEditor(
  Bridge * bridge, Library::ConstSharedPtr library, const QString & previous,
  const QString & name, const QString & text, QWidget * parent)
: QDialog(parent), bridge_(bridge), library_(library), previous_(previous)
{
  setWindowTitle(previous.isEmpty() ? T("tool_editor_title_new") :
    T("tool_editor_title").arg(previous));
  resize(720, 640);
  auto * col = new QVBoxLayout(this);

  auto * top = new QHBoxLayout();
  top->addWidget(new QLabel(T("tool_editor_name")));
  name_ = new QLineEdit(name);
  name_->setToolTip(wrapped(T("tool_editor_name_help")));
  top->addWidget(name_, 1);
  top->addSpacing(12);
  blocks_ = new QComboBox();
  blocks_->setToolTip(wrapped(T("tool_editor_insert_help")));
  if (library_) {
    for (const auto & n : library_->template_names) {
      blocks_->addItem(templateLabel(n), QString::fromStdString(n));
    }
  }
  top->addWidget(blocks_);
  auto * insert = new QPushButton(T("tool_editor_insert"));
  connect(insert, &QPushButton::clicked, this, &ToolEditor::insertBlock);
  top->addWidget(insert);
  col->addLayout(top);

  text_ = new QPlainTextEdit(text);
  text_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
  text_->setLineWrapMode(QPlainTextEdit::NoWrap);
  text_->setTabChangesFocus(false);
  col->addWidget(text_, 1);

  verdict_ = new QLabel();
  verdict_->setWordWrap(true);
  verdict_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  col->addWidget(verdict_);

  auto * buttons = new QHBoxLayout();
  auto * guide = new QLabel(T("tool_editor_guide"));
  guide->setWordWrap(true);
  guide->setStyleSheet(QStringLiteral("color: #777;"));
  buttons->addWidget(guide, 1);
  save_ = new QPushButton(T("tool_editor_save"));
  save_->setDefault(true);
  connect(save_, &QPushButton::clicked, this, &ToolEditor::save);
  buttons->addWidget(save_);
  auto * cancel = new QPushButton(T("quit_cancel"));
  connect(cancel, &QPushButton::clicked, this, &QDialog::reject);
  buttons->addWidget(cancel);
  col->addLayout(buttons);

  // Checked by tool_manager itself, a moment after the typing stops: the
  // editor and the library cannot disagree about what is right.
  debounce_ = new QTimer(this);
  debounce_->setSingleShot(true);
  debounce_->setInterval(400);
  connect(debounce_, &QTimer::timeout, this, &ToolEditor::check);
  connect(text_, &QPlainTextEdit::textChanged, debounce_, qOverload<>(&QTimer::start));
  connect(name_, &QLineEdit::textChanged, debounce_, qOverload<>(&QTimer::start));
  connect(bridge_, &Bridge::toolValidated, this, &ToolEditor::onValidated);
  connect(bridge_, &Bridge::translationsReady, this, &ToolEditor::paintErrors);
  check();
}

void ToolEditor::check()
{
  valid_ = false;
  save_->setEnabled(false);
  verdict_->setStyleSheet(QStringLiteral("color: #777;"));
  verdict_->setText(T("tool_editor_checking"));
  ticket_ = bridge_->validateTool(name_->text().trimmed(), previous_, text_->toPlainText());
}

void ToolEditor::onValidated(qulonglong ticket, bool valid, QStringList errors)
{
  if (ticket != ticket_) {
    return;     // an answer to text that has changed since
  }
  valid_ = valid;
  errors_ = errors;
  save_->setEnabled(valid_);
  paintErrors();
}

void ToolEditor::paintErrors()
{
  if (valid_) {
    verdict_->setStyleSheet(QStringLiteral("color: #27823b;"));
    verdict_->setText(T("tool_editor_ok"));
    return;
  }
  if (errors_.isEmpty()) {
    return;
  }
  QStringList lines;
  for (const auto & e : errors_) {
    lines << QStringLiteral("• ") + bridge_->text(e);
  }
  verdict_->setStyleSheet(QStringLiteral("color: #c0392b;"));
  verdict_->setText(T("tool_editor_errors") + QStringLiteral("\n") + lines.join(QLatin1Char('\n')));
}

void ToolEditor::insertBlock()
{
  if (!library_) {
    return;
  }
  const QString which = blocks_->currentData().toString();
  for (std::size_t i = 0; i < library_->template_names.size(); ++i) {
    if (QString::fromStdString(library_->template_names[i]) != which) {
      continue;
    }
    const QString block = QString::fromStdString(library_->template_texts[i]);
    if (which == QLatin1String("tool")) {
      text_->setPlainText(block);
    } else {
      // At the start of the line the cursor is on: a block is a whole entry
      // of its block, indented as it goes under the block's line.
      auto cursor = text_->textCursor();
      cursor.movePosition(QTextCursor::StartOfBlock);
      cursor.insertText(block);
      text_->setTextCursor(cursor);
    }
    return;
  }
}

void ToolEditor::save()
{
  if (!valid_) {
    return;
  }
  QString head = name_->text().trimmed();
  if (!previous_.isEmpty()) {
    head += QStringLiteral("|") + previous_;
  }
  QString text = text_->toPlainText();
  if (!text.endsWith(QLatin1Char('\n'))) {
    text += QLatin1Char('\n');
  }
  bridge_->request(QStringLiteral("tool_save"), head + QStringLiteral("\n") + text);
  accept();
}

// =================================================================== ToolTab
ToolTab::ToolTab(Bridge * bridge)
: bridge_(bridge)
{
  auto * out = new QVBoxLayout(this);
  out->setContentsMargins(4, 4, 4, 4);
  out->setSpacing(6);

  // ANCHORED, like the motion and routes tabs: whether the tool can be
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

  // ------------------------------------------------------------ the fitted
  g_fitted_ = new QGroupBox();
  auto * f = new QVBoxLayout(g_fitted_);
  f->setSpacing(3);
  auto * head = new QHBoxLayout();
  name_ = new QLabel();
  name_->setStyleSheet(QStringLiteral("font-weight: bold; font-size: 11pt;"));
  head->addWidget(name_, 1);
  remove_ = new QPushButton();
  connect(remove_, &QPushButton::clicked, this, &ToolTab::removeFitted);
  head->addWidget(remove_);
  f->addLayout(head);
  desc_ = new QLabel();
  desc_->setWordWrap(true);
  f->addWidget(desc_);
  mount_ = new QLabel();
  mount_->setWordWrap(true);
  f->addWidget(mount_);
  mass_ = new QLabel();
  mass_->setWordWrap(true);
  f->addWidget(mass_);
  status_ = new QLabel();
  status_->setWordWrap(true);
  f->addWidget(status_);
  simulated_ = new QLabel();
  simulated_->setWordWrap(true);
  simulated_->setStyleSheet(QStringLiteral("color: #888;"));
  f->addWidget(simulated_);
  col->addWidget(g_fitted_);

  // ------------------------------------------------------- outputs, inputs
  g_out_ = new QGroupBox();
  out_grid_ = new QGridLayout(g_out_);
  out_grid_->setHorizontalSpacing(6);
  col->addWidget(g_out_);
  g_in_ = new QGroupBox();
  in_grid_ = new QGridLayout(g_in_);
  in_grid_->setHorizontalSpacing(6);
  col->addWidget(g_in_);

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
  col->addWidget(g_act_);

  // --------------------------------------------------------------- library
  g_lib_ = new QGroupBox();
  auto * l = new QVBoxLayout(g_lib_);
  list_ = new QListWidget();
  list_->setMinimumHeight(110);
  list_->setMaximumHeight(170);
  connect(list_, &QListWidget::currentRowChanged, this, [this]() {
      paintSelection();
      sync();
    });
  connect(list_, &QListWidget::itemDoubleClicked, this, [this]() {editSheet();});
  l->addWidget(list_);
  detail_ = new QLabel();
  detail_->setWordWrap(true);
  l->addWidget(detail_);
  auto * row1 = new QHBoxLayout();
  mount_btn_ = new QPushButton();
  connect(mount_btn_, &QPushButton::clicked, this, &ToolTab::mountSelected);
  row1->addWidget(mount_btn_);
  edit_ = new QPushButton();
  connect(edit_, &QPushButton::clicked, this, &ToolTab::editSheet);
  row1->addWidget(edit_);
  l->addLayout(row1);
  auto * row2 = new QHBoxLayout();
  new_ = new QPushButton();
  connect(new_, &QPushButton::clicked, this, &ToolTab::newSheet);
  row2->addWidget(new_);
  duplicate_ = new QPushButton();
  connect(duplicate_, &QPushButton::clicked, this, &ToolTab::duplicateSheet);
  row2->addWidget(duplicate_);
  delete_ = new QPushButton();
  connect(delete_, &QPushButton::clicked, this, &ToolTab::deleteSheet);
  row2->addWidget(delete_);
  l->addLayout(row2);
  folder_ = new QLabel();
  folder_->setWordWrap(true);
  folder_->setStyleSheet(QStringLiteral("color: #888;"));
  folder_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  l->addWidget(folder_);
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
  g_fitted_->setTitle(T("tool_group_fitted"));
  remove_->setText(T("tool_remove"));
  remove_->setToolTip(wrapped(T("tool_remove_help")));
  g_out_->setTitle(T("tool_group_outputs"));
  g_in_->setTitle(T("tool_group_inputs"));
  g_act_->setTitle(T("tool_group_actions"));
  save_action_->setText(T("tool_save_action"));
  save_action_->setToolTip(wrapped(T("tool_save_action_help")));
  g_lib_->setTitle(T("tool_group_library"));
  list_->setToolTip(wrapped(T("tool_list_help")));
  mount_btn_->setText(T("tool_mount"));
  mount_btn_->setToolTip(wrapped(T("tool_mount_help")));
  edit_->setText(T("tool_edit"));
  edit_->setToolTip(wrapped(T("tool_edit_help")));
  new_->setText(T("tool_new"));
  new_->setToolTip(wrapped(T("tool_new_help")));
  duplicate_->setText(T("tool_duplicate"));
  duplicate_->setToolTip(wrapped(T("tool_duplicate_help")));
  delete_->setText(T("tool_delete"));
  delete_->setToolTip(wrapped(T("tool_delete_help")));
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
    mount_->clear();
    mass_->clear();
    status_->clear();
    simulated_->clear();
    return;
  }
  const auto & t = *tool_;
  name_->setText(QString::fromStdString(t.name));
  desc_->setText(bridge_->text(QString::fromStdString(t.description)));
  const double deg = 180.0 / M_PI;
  mount_->setText(T("tool_mount_line")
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
    status_->setText(T("tool_status_ok").arg(QString::fromStdString(t.last_action)));
  } else {
    status_->setStyleSheet(QStringLiteral("color: #c0392b;"));
    status_->setText(T("tool_status_fail").arg(QString::fromStdString(t.last_action),
      bridge_->text(QString::fromStdString(t.last_action_message))));
  }
  simulated_->setText(t.simulated ? T("tool_simulated") : QString());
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
  } else {
    text = QStringLiteral("%1 %2").arg(num(c.value, 2), QString::fromStdString(c.unit));
  }
  if (c.forced) {
    text += QStringLiteral(" ") + T("tool_forced");
  }
  return text;
}

void ToolTab::buildChannels()
{
  // Built again only when the tool, or the shape of its channels, changes:
  // painting values never recreates a widget under the operator's hand.
  QString key;
  if (tool_ && !tool_->name.empty()) {
    key = QString::fromStdString(tool_->name);
    for (const auto & c : tool_->channels) {
      key += QStringLiteral("|%1:%2:%3:%4:%5").arg(QString::fromStdString(c.name))
        .arg(c.direction).arg(QString::fromStdString(c.signal))
        .arg(c.range_min).arg(c.range_max);
    }
    for (const auto & a : tool_->actions) {
      key += QStringLiteral("|a:") + QString::fromStdString(a);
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
          connect(r.apply, &QPushButton::clicked, this,
            [this, name, spin]() {setChannel(name, spin->value());});
          if (c.direction == Channel::OUTPUT) {
            r.slider = new QSlider(Qt::Horizontal);
            r.slider->setRange(static_cast<int>(std::lround(c.range_min * r.scale)),
              static_cast<int>(std::lround(c.range_max * r.scale)));
            r.slider->setMinimumWidth(120);
            auto * slider = r.slider;
            const double scale = r.scale;
            // The slider writes the number while it moves and sends when it
            // is let go: one order per gesture, not one per pixel.
            connect(slider, &QSlider::valueChanged, this, [spin, scale](int v) {
                QSignalBlocker b(spin);
                spin->setValue(v / scale);
              });
            connect(slider, &QSlider::sliderReleased, this,
              [this, name, slider, scale]() {setChannel(name, slider->value() / scale);});
            connect(spin, &QDoubleSpinBox::editingFinished, this, [slider, spin, scale]() {
                QSignalBlocker b(slider);
                slider->setValue(static_cast<int>(std::lround(spin->value() * scale)));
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
      if (r.slider != nullptr) {
        grid->addWidget(r.slider, row, 1);
        grid->addWidget(r.number, row, 2);
        grid->addWidget(r.apply, row, 3);
      } else if (r.number != nullptr) {
        // An input proportional: forcing it is the simulator's only.
        if (tool_->simulated) {
          grid->addWidget(r.number, row, 2);
          grid->addWidget(r.apply, row, 3);
        } else {
          delete r.number;
          delete r.apply;
          r.number = nullptr;
          r.apply = nullptr;
        }
      } else if (r.toggle != nullptr) {
        grid->addWidget(r.toggle, row, 1, 1, 3);
      }
      grid->addWidget(r.value, row, 4);
      grid->setColumnStretch(1, 1);
      ++row;
      rows_.push_back(r);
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
  if (!tool_ || tool_->actions.empty()) {
    auto * none = new QLabel(T("tool_no_actions"));
    none->setStyleSheet(QStringLiteral("color: #888;"));
    act_grid_->addWidget(none, 0, 0);
    return;
  }
  const int columns = 3;
  for (std::size_t i = 0; i < tool_->actions.size(); ++i) {
    const QString action = QString::fromStdString(tool_->actions[i]);
    auto * b = new QPushButton(action);
    if (i < tool_->action_descriptions.size() && !tool_->action_descriptions[i].empty()) {
      b->setToolTip(wrapped(QString::fromStdString(tool_->action_descriptions[i])));
    }
    connect(b, &QPushButton::clicked, this,
      [this, action]() {bridge_->request(QStringLiteral("tool"), action);});
    act_grid_->addWidget(b, static_cast<int>(i) / columns, static_cast<int>(i) % columns);
    action_buttons_.push_back(b);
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
    r.value->setText(channelText(*c));
    if (!c->known) {
      continue;
    }
    // Follow the system, except while the operator has hold of the control.
    if (r.slider != nullptr && !r.slider->isSliderDown()) {
      QSignalBlocker b(r.slider);
      r.slider->setValue(static_cast<int>(std::lround(c->value * r.scale)));
    }
    if (r.number != nullptr && !r.number->hasFocus()) {
      QSignalBlocker b(r.number);
      r.number->setValue(c->value);
    }
    if (r.toggle != nullptr) {
      QSignalBlocker b(r.toggle);
      r.toggle->setChecked(c->value > 0.5);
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
  const QString keep = list_->currentItem() != nullptr ?
    list_->currentItem()->data(Qt::UserRole).toString() : QString();
  QSignalBlocker b(list_);
  list_->clear();
  const QString fitted = tool_ ? QString::fromStdString(tool_->name) : QString();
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
      auto * item = new QListWidgetItem(text);
      item->setData(Qt::UserRole, name);
      if (!e.valid) {
        item->setForeground(QColor(QStringLiteral("#c0392b")));
      } else if (name == fitted) {
        QFont bold = item->font();
        bold.setBold(true);
        item->setFont(bold);
      }
      list_->addItem(item);
      if (name == keep || (keep.isEmpty() && name == fitted)) {
        pick = list_->count() - 1;
      }
    }
    folder_->setText(T("tool_folder").arg(QString::fromStdString(library_->folder)));
  } else {
    folder_->setText(T("tool_no_library"));
  }
  if (pick >= 0) {
    list_->setCurrentRow(pick);
  }
  paintSelection();
}

const barc_interfaces::msg::ToolEntry * ToolTab::selected() const
{
  if (!library_ || list_->currentItem() == nullptr) {
    return nullptr;
  }
  const QString name = list_->currentItem()->data(Qt::UserRole).toString();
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
    detail_->clear();
    return;
  }
  if (e->valid) {
    detail_->setStyleSheet(QString());
    detail_->setText(T("tool_detail").arg(bridge_->text(QString::fromStdString(e->description)),
      num(e->mass, 3)));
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
  return !state_.estop_latched &&
         state_.mode != barc_interfaces::msg::SystemState::MODE_AUTO;
}

bool ToolTab::changeAllowed() const
{
  if (tool_ && tool_->busy) {
    return false;
  }
  if (!has_state_) {
    return true;
  }
  using S = barc_interfaces::msg::SystemState;
  return state_.mode != S::MODE_AUTO && state_.mode != S::MODE_JOG &&
         state_.mode != S::MODE_MOVE;
}

void ToolTab::sync()
{
  const bool hands = handsAllowed();
  for (auto & r : rows_) {
    for (QWidget * w : {static_cast<QWidget *>(r.slider), static_cast<QWidget *>(r.number),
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
  // An action from the outputs needs outputs to take it from.
  const bool any_output = std::any_of(rows_.begin(), rows_.end(),
      [](const Row & r) {return r.direction == Channel::OUTPUT;});
  save_action_->setEnabled(hands && any_output);
  const bool fitted = tool_ && !tool_->name.empty();
  remove_->setVisible(fitted);
  remove_->setEnabled(fitted && changeAllowed());
  g_out_->setVisible(fitted);
  g_in_->setVisible(fitted);
  g_act_->setVisible(fitted);

  const auto * e = selected();
  const bool is_fitted = e != nullptr && fitted && e->name == tool_->name;
  mount_btn_->setEnabled(e != nullptr && e->valid && !is_fitted && changeAllowed());
  edit_->setEnabled(e != nullptr);
  duplicate_->setEnabled(e != nullptr);
  delete_->setEnabled(e != nullptr && !is_fitted);
  new_->setEnabled(static_cast<bool>(library_));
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
  if (!confirm(this, T("tool_mount_title"),
    T("tool_mount_text").arg(name, from, to, num(e->mass, 3), num(left, 3)),
    T("tool_mount")))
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

void ToolTab::newSheet()
{
  QString text;
  if (library_) {
    for (std::size_t i = 0; i < library_->template_names.size(); ++i) {
      if (library_->template_names[i] == "tool") {
        text = QString::fromStdString(library_->template_texts[i]);
      }
    }
  }
  ToolEditor editor(bridge_, library_, QString(),
    nameAvailable(library_.get(), QStringLiteral("nueva_herramienta")), text, this);
  editor.exec();
}

void ToolTab::duplicateSheet()
{
  const auto * e = selected();
  if (e == nullptr) {
    return;
  }
  const QString name = QString::fromStdString(e->name);
  ToolEditor editor(bridge_, library_, QString(),
    nameAvailable(library_.get(), name + QStringLiteral("_copia")),
    QString::fromStdString(e->text), this);
  editor.exec();
}

void ToolTab::editSheet()
{
  const auto * e = selected();
  if (e == nullptr) {
    return;
  }
  const QString name = QString::fromStdString(e->name);
  ToolEditor editor(bridge_, library_, name, name, QString::fromStdString(e->text), this);
  editor.exec();
}

void ToolTab::deleteSheet()
{
  const auto * e = selected();
  if (e == nullptr) {
    return;
  }
  const QString name = QString::fromStdString(e->name);
  if (!confirm(this, T("tool_delete_title"), T("tool_delete_text").arg(name), T("tool_delete"))) {
    return;
  }
  bridge_->request(QStringLiteral("tool_delete"), name);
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
