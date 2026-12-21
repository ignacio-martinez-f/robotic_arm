// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// RoutinesTab: constructor (the whole layout), scaling sliders, action count,
// the input from the bridge and the texts. The rest of the class is in
// routines_tab_list.cpp (library and steps) and routines_tab_run.cpp (run).

#include "barc_gui/routines_tab.hpp"

#include <vector>

#include <QCheckBox>
#include <QColor>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFont>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QRadioButton>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSlider>
#include <QSpinBox>
#include <QString>
#include <QStyle>
#include <QTabWidget>
#include <QTableWidget>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWidget>

#include "barc_gui/clamped_label.hpp"
#include "barc_gui/mode_panel.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/routine_table.hpp"
#include "barc_gui/wrapped_tip.hpp"
#include "barc_gui/teach_tab.hpp"
#include "barc_gui/texts.hpp"

namespace barc_gui
{

RoutinesTab::RoutinesTab(Bridge * bridge)
: bridge_(bridge)
{
  auto * out = new QVBoxLayout(this);
  out->setContentsMargins(4, 4, 4, 4);
  out->setSpacing(6);

  // ANCHORED, like in the motion tab: whether the system accepts a routine is
  // the first question, and the answer is the mode.
  mode_ = new ModePanel([this](const QString & s) {return bridge_->text(s);}, true);
  out->addWidget(mode_);

  // Library and Teach, each with the whole space under the mode. Both tabs
  // are always present, so the bar keeps its shape.
  pages_ = new QTabWidget();
  pages_->setDocumentMode(true);
  auto * library = new QWidget();
  teach_ = new TeachTab(bridge_);
  connect(teach_, &TeachTab::notice, this,
    [this](int level, QString key, QString a1, QString a2) {
      emit notice(level, key, a1, a2);
    });
  pages_->addTab(library, QString());
  pages_->addTab(teach_, QString());
  connect(pages_, &QTabWidget::currentChanged, this, [this]() {emit pageChanged();});
  connect(mode_, &ModePanel::recordingPressed, this, [this]() {emit recordingPressed();});
  out->addWidget(pages_, 1);

  auto * lib = new QVBoxLayout(library);
  lib->setContentsMargins(0, 4, 0, 0);
  lib->setSpacing(6);

  // ------------------------------------------------------------ the library
  // The same row as the world one in the link panel: pick from a drop-down,
  // read it again, open the folder it comes from. The steps below say what
  // the chosen routine does, so the list itself needs no more than the names.
  auto * top = new QHBoxLayout();
  top->setSpacing(4);
  e_routine_ = new QLabel();
  top->addWidget(e_routine_);
  routines_ = new NoWheelCombo();
  routines_->setFocusPolicy(Qt::StrongFocus);
  // Six in sight and the rest by scrolling: a library of thirty routines must
  // not drop a list the height of the screen. The style is what makes the
  // list obey the number: without it the desktop's own popup shows them all.
  routines_->setStyleSheet(QStringLiteral("QComboBox { combobox-popup: 0; }"));
  routines_->setMaxVisibleItems(6);
  connect(routines_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this]() {
      const QString name = selected();
      if (!name.isEmpty()) {
        // What is known is shown at once, and asked again: the file is the
        // truth and it may have changed since.
        bridge_->loadRoutine(name);
      }
      // The closed box does not show an item's tooltip: it carries the
      // chosen one's itself.
      routines_->setToolTip(routines_->currentData(Qt::ToolTipRole).toString());
      fillSteps();
    });
  top->addWidget(routines_, 1);
  reload_ = new QToolButton();
  reload_->setText(QString::fromUtf8("↻"));
  reload_->setAutoRaise(true);
  connect(reload_, &QToolButton::clicked, this, [this]() {
      if (!selected().isEmpty()) {
        bridge_->loadRoutine(selected());
      }
    });
  top->addWidget(reload_);
  // Opening a folder is a desktop matter, not an arm one: it does not go
  // through the door. The path is the one routine_manager publishes.
  folder_ = new QToolButton();
  folder_->setAutoRaise(true);
  connect(folder_, &QToolButton::clicked, this, [this]() {openFolder();});
  top->addWidget(folder_);
  lib->addLayout(top);

  // Three lines at most; the whole of it on hover.
  description_ = new ClampedLabel(3);
  description_->setStyleSheet(QStringLiteral("color: #888;"));
  description_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  lib->addWidget(description_);
  // The tool it is for: it runs with that one fitted or not at all, and its
  // tool steps are that tool's actions.
  tool_ = new QLabel();
  tool_->setStyleSheet(QStringLiteral("color: #888;"));
  lib->addWidget(tool_);
  connect(bridge_, &Bridge::toolLibraryChanged, this,
    [this](barc_interfaces::msg::ToolLibrary::ConstSharedPtr library) {library_ = library;});

  // -------------------------------------------------------------- the steps
  // What can be read at a glance: number, name, type. Where each step goes,
  // its blend, dwell and speed are numbers read one row at a time, and they
  // are in the row's tooltip.
  g_steps_ = new QGroupBox();
  auto * cs = new QVBoxLayout(g_steps_);
  cs->setSpacing(4);
  steps_ = table(3);
  auto * h = steps_->horizontalHeader();
  h->setSectionResizeMode(QHeaderView::ResizeToContents);
  h->setSectionResizeMode(1, QHeaderView::Stretch);
  h->setStretchLastSection(false);
  connect(steps_, &QTableWidget::itemSelectionChanged, this, [this]() {updateButtons();});
  cs->addWidget(steps_, 1);
  // What is wrong with the routine on show, said in words under the table: a
  // red row alone makes the operator hover over it to learn why.
  problems_ = new QLabel();
  problems_->setWordWrap(true);
  problems_->setTextFormat(Qt::PlainText);
  problems_->setStyleSheet(QStringLiteral(
      "background: #f8d7da; color: #721c24; border: 1px solid #e0a0a8;"
      " border-radius: 3px; padding: 3px;"));
  problems_->setVisible(false);
  cs->addWidget(problems_);
  // A routine whose file names no tool runs once one is declared, and this is
  // where: under the reason it cannot run.
  declare_ = new QPushButton();
  declare_->setVisible(false);
  connect(declare_, &QPushButton::clicked, this, [this]() {declareTool();});
  cs->addWidget(declare_, 0, Qt::AlignLeft);
  lib->addWidget(g_steps_, 1);

  // ---------------------------------------------------------- the run panel
  // Read from a step back, while the arm is watched: a band in the colour of
  // the state with the routine and its lap, the action in larger letters with
  // how far along it is, and a bar of that action. It is always there, grey
  // when nothing runs, so the table above does not jump when a run starts.
  // Smaller than the emergency stop below it, which is the one thing on
  // screen that must be the largest.
  panel_ = new QFrame();
  panel_->setObjectName(QStringLiteral("runPanel"));
  auto * pv = new QVBoxLayout(panel_);
  pv->setContentsMargins(0, 0, 0, 4);
  pv->setSpacing(2);

  band_ = new QFrame();
  band_->setObjectName(QStringLiteral("runBand"));
  auto * bh = new QHBoxLayout(band_);
  bh->setContentsMargins(6, 1, 4, 1);
  QFont bold;
  bold.setPointSize(9);
  bold.setBold(true);
  band_state_ = new QLabel();
  band_state_->setFont(bold);
  band_routine_ = new QLabel();
  band_routine_->setFont(bold);
  band_routine_->setTextFormat(Qt::PlainText);
  show_running_ = new QPushButton();
  show_running_->setVisible(false);
  connect(show_running_, &QPushButton::clicked, this, [this]() {
      if (playback_) {
        select(QString::fromStdString(playback_->routine_name));
      }
    });
  bh->addWidget(band_state_);
  bh->addStretch(1);
  bh->addWidget(band_routine_);
  bh->addWidget(show_running_);
  band_->setMinimumHeight(22);
  pv->addWidget(band_);

  auto * big = new QHBoxLayout();
  big->setContentsMargins(6, 0, 6, 0);
  big->setSpacing(10);
  QFont large;
  large.setPointSize(13);
  large.setBold(true);
  QFont medium;
  medium.setPointSize(11);
  panel_step_ = new QLabel();
  panel_step_->setFont(large);
  panel_name_ = new QLabel();
  panel_name_->setFont(medium);
  panel_name_->setTextFormat(Qt::PlainText);
  panel_type_ = new QLabel();
  panel_type_->setFont(medium);
  panel_type_->setStyleSheet(QStringLiteral("color: #666;"));
  // How far along the action is, and for how long it has been at it.
  panel_done_ = new QLabel();
  panel_done_->setFont(medium);
  big->addWidget(panel_step_);
  big->addWidget(panel_name_, 1);
  big->addWidget(panel_type_);
  big->addWidget(panel_done_);
  pv->addLayout(big);

  // The action in progress, not the routine: that one is the large count.
  panel_bar_ = new QProgressBar();
  panel_bar_->setTextVisible(false);
  panel_bar_->setFixedHeight(8);
  auto * bar = new QHBoxLayout();
  bar->setContentsMargins(8, 0, 8, 0);
  bar->addWidget(panel_bar_);
  pv->addLayout(bar);

  // ITS SIGNALS AND VARIABLES, as the routine sees them at this moment: a
  // pedal held, the lamp it last lit, the laps it counted. Hidden while there
  // are none, so a routine of moves alone shows only the panel above.
  values_ = table(3);
  auto * vh = values_->horizontalHeader();
  vh->setSectionResizeMode(QHeaderView::ResizeToContents);
  vh->setSectionResizeMode(2, QHeaderView::Stretch);
  values_->setSelectionMode(QAbstractItemView::NoSelection);
  values_->setFocusPolicy(Qt::NoFocus);
  values_->setMaximumHeight(140);
  values_->setVisible(false);
  auto * vals = new QHBoxLayout();
  vals->setContentsMargins(8, 2, 8, 0);
  vals->addWidget(values_);
  pv->addLayout(vals);
  lib->addWidget(panel_);

  // ------------------------------------------------------------- controls
  g_run_ = new QGroupBox();
  auto * cp = new QVBoxLayout(g_run_);
  cp->setSpacing(6);

  // `routine:loop:from:speed:acceleration`, input_router's run_routine. Both
  // scalings always travel, as fractions: neither box has a "not given".
  auto send_run = [this](int from) {
      bridge_->request(QStringLiteral("run_routine"),
      selected() + QStringLiteral(":") +
      (loop_->isChecked() ? QStringLiteral("loop") : QStringLiteral("once")) +
      QStringLiteral(":") + QString::number(from) +
      QStringLiteral(":") + QString::number(speed_->value() / 100.0, 'f', 2) +
      QStringLiteral(":") + QString::number(accel_->value() / 100.0, 'f', 2));
    };

  // The three symbols of any player, icon only. What each does is in its
  // tooltip.
  auto transport = [this](QStyle::StandardPixmap icon) {
      auto * b = new QToolButton();
      b->setIcon(style()->standardIcon(icon));
      b->setIconSize(QSize(20, 20));
      b->setMinimumSize(38, 30);
      return b;
    };
  play_ = transport(QStyle::SP_MediaPlay);
  pause_ = transport(QStyle::SP_MediaPause);
  stop_ = transport(QStyle::SP_MediaStop);
  // Play is run or resume, by the state: a routine on hold is resumed, never
  // started again over itself, and with nothing on hold the chosen one
  // starts from its first step.
  connect(play_, &QToolButton::clicked, this, [this, send_run]() {
      if (playback_ && playback_->state == Playback::STATE_PAUSED) {
        bridge_->request(QStringLiteral("play"));
      } else {
        send_run(0);
      }
    });
  connect(pause_, &QToolButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("pause"));});
  connect(stop_, &QToolButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("stop"));});

  run_from_ = new QPushButton();
  run_from_->setMinimumHeight(30);
  connect(run_from_, &QPushButton::clicked, this, [this, send_run]() {
      if (pickedStep() >= 0) {
        send_run(pickedStep());
      }
    });
  // A switch, not an order: it says how the next run will go.
  loop_ = new QPushButton();
  loop_->setCheckable(true);
  loop_->setMinimumHeight(30);
  goto_ = new QPushButton();
  goto_->setMinimumHeight(30);
  connect(goto_, &QPushButton::clicked, this, [this]() {
      const int row = pickedStep();
      auto it = loaded_.find(selected());
      if (row < 0 || it == loaded_.end() || !it->second ||
      row >= static_cast<int>(it->second->steps.size()))
      {
        return;
      }
      bridge_->request(QStringLiteral("goto"),
      selected() + QStringLiteral("/") +
      QString::fromStdString(it->second->steps[row].point.name));
    });

  // REHEARSING BY HAND, a step at a time: the pair of arrows a player has
  // beside play, on either side of "go to the point". They pick the next or
  // the previous step and do it, round the ends, so a routine meant to run in
  // a loop is walked across the join too.
  step_prev_ = transport(QStyle::SP_MediaSkipBackward);
  step_next_ = transport(QStyle::SP_MediaSkipForward);
  connect(step_prev_, &QToolButton::clicked, this, [this]() {stepBy(-1);});
  connect(step_next_, &QToolButton::clicked, this, [this]() {stepBy(+1);});

  auto * r1 = new QHBoxLayout();
  r1->setSpacing(4);
  r1->addWidget(play_);
  r1->addWidget(pause_);
  r1->addWidget(stop_);
  r1->addSpacing(16);
  r1->addWidget(run_from_);
  r1->addWidget(loop_);
  r1->addStretch(1);
  r1->addWidget(step_prev_);
  r1->addWidget(goto_);
  r1->addWidget(step_next_);
  cp->addLayout(r1);

  // Speed and acceleration, each a slider with a box beside it. Speed starts
  // at 50 % and acceleration at 20 %, motion_controller's own default for it:
  // blending adds deceleration on top of each move, and more than that makes
  // the planner refuse ordinary routines (see docs/en/packages/barc_motion_controller.md). Both
  // kept while the window is open.
  auto * grid = new QGridLayout();
  grid->setHorizontalSpacing(6);
  grid->setVerticalSpacing(2);
  e_speed_ = new QLabel();
  scale(&speed_, &speed_box_, 50);
  e_accel_ = new QLabel();
  scale(&accel_, &accel_box_, 20);
  grid->addWidget(e_speed_, 0, 0);
  grid->addWidget(speed_, 0, 1);
  grid->addWidget(speed_box_, 0, 2);
  grid->addWidget(e_accel_, 1, 0);
  grid->addWidget(accel_, 1, 1);
  grid->addWidget(accel_box_, 1, 2);
  grid->setColumnStretch(1, 1);
  cp->addLayout(grid);
  lib->addWidget(g_run_);

  connect(bridge_, &Bridge::catalogueChanged, this, &RoutinesTab::onCatalogue);
  connect(bridge_, &Bridge::playbackChanged, this, &RoutinesTab::onPlayback);
  connect(bridge_, &Bridge::routineValuesChanged, this, &RoutinesTab::onValues);
  connect(bridge_, &Bridge::routineLoaded, this, &RoutinesTab::onLoaded);

  retranslate();
}

// Builds the slider and the box of one scaling; see the declaration.
void RoutinesTab::scale(QSlider ** slider, QSpinBox ** box, int initial)
{
  // From 5 %, not from 0: at 0 the planner cannot move the arm, and
  // input_router reads a 0 as "not given". The box takes any whole number in
  // range, and a value below 5 is raised to 5 when it is left.
  auto * s = new QSlider(Qt::Horizontal);
  s->setRange(5, 100);
  s->setSingleStep(5);
  s->setPageStep(10);
  s->setValue(initial);
  auto * b = new QSpinBox();
  b->setRange(5, 100);
  b->setSuffix(QStringLiteral(" %"));
  b->setValue(initial);
  b->setKeyboardTracking(false);
  // Each follows the other. The blocker keeps the echo from coming back:
  // without it, a value typed in the box would bounce off the slider.
  connect(s, &QSlider::valueChanged, b, [b](int v) {
      const QSignalBlocker block(b);
      b->setValue(v);
    });
  connect(b, QOverload<int>::of(&QSpinBox::valueChanged), s, [s](int v) {
      const QSignalBlocker block(s);
      s->setValue(v);
    });
  *slider = s;
  *box = b;
}

// Counts the actions of a routine; see the declaration.
int RoutinesTab::actionCount(const std::vector<Step> & steps)
{
  int n = 0;
  bool in_run = false;
  for (const auto & s : steps) {
    // A tool or a logic step is an action of its own (_segments).
    if (s.kind != Step::KIND_MOVE) {
      ++n;
      in_run = false;
    } else {
      if (!in_run) {
        ++n;
        in_run = true;
      }
      // A point that waits ends its run, as a tool action does
      // (motion_controller's _segments): the next move starts another.
      if (s.point.dwell_time > 0.0) {
        in_run = false;
      }
    }
  }
  return n;
}

// ------------------------------------------------------------------- input
void RoutinesTab::refresh(const barc_interfaces::msg::SystemState & state)
{
  state_ = state;
  has_state_ = true;
  mode_->refresh(state);
  teach_->refresh(state);
  updateButtons();
}

void RoutinesTab::setRecording(bool active, int steps)
{
  mode_->setRecording(active, steps);
}

void RoutinesTab::showTeach()
{
  pages_->setCurrentWidget(teach_);
}

bool RoutinesTab::teachShown() const
{
  return pages_->currentWidget() == teach_;
}

void RoutinesTab::onCatalogue(Catalogue::ConstSharedPtr catalogue)
{
  catalogue_ = catalogue;
  // Every routine is loaded, not only the one on show: that is how the list
  // knows which ones have steps that cannot be flown before they are opened.
  // A handful of small files, one call each, queued in the bridge.
  for (const auto & s : catalogue->routines) {
    if (s.problem.empty()) {
      bridge_->loadRoutine(QString::fromStdString(s.name));
    }
  }
  fillRoutines();
}

// Fills the signals and variables table from /routine_values; empty hides it.
void RoutinesTab::onValues(Values::ConstSharedPtr values)
{
  const int n = values ? static_cast<int>(values->values.size()) : 0;
  values_->setVisible(n > 0);
  values_->setRowCount(n);
  const QString unknown_help = wrapped(T("values_unknown_help"));
  for (int r = 0; r < n; ++r) {
    const auto & v = values->values[r];
    const char * kind = v.kind == barc_interfaces::msg::RoutineValue::KIND_IN ? "values_kind_in" :
      v.kind == barc_interfaces::msg::RoutineValue::KIND_OUT ? "values_kind_out" :
      "values_kind_var";
    auto * k = new QTableWidgetItem(T(kind));
    k->setForeground(QColor(QStringLiteral("#666")));
    auto * name = new QTableWidgetItem(QString::fromStdString(v.name));
    // Unknown reads false in a condition: shown as a grey "?", and why on hover.
    auto * value = new QTableWidgetItem(
      v.known ? QString::fromStdString(v.text) : QStringLiteral("?"));
    if (!v.known) {
      value->setForeground(QColor(QStringLiteral("#999")));
      value->setToolTip(unknown_help);
    }
    values_->setItem(r, 0, k);
    values_->setItem(r, 1, name);
    values_->setItem(r, 2, value);
  }
}

void RoutinesTab::onPlayback(Playback::ConstSharedPtr playback)
{
  playback_ = playback;
  // A run that starts or ends reloads the routine on show: it may have been
  // edited, and the table must say what the NEXT run will do.
  if (playback->state != last_play_state_ &&
    (playback->state == Playback::STATE_IDLE || last_play_state_ == Playback::STATE_IDLE))
  {
    if (!selected().isEmpty()) {
      bridge_->loadRoutine(selected());
    }
  }
  last_play_state_ = playback->state;
  paintProgress();
  updateButtons();
  updatePanel();
}

void RoutinesTab::onLoaded(QString name, Loaded response)
{
  loaded_[name] = response;
  fillRoutines();
  if (name == selected()) {
    fillSteps();
  }
}

// ------------------------------------------------------------ translation
void RoutinesTab::retranslate()
{
  mode_->retranslate();
  pages_->setTabText(0, T("tab_library"));
  pages_->setTabText(1, T("tab_teach"));
  teach_->retranslate();
  e_routine_->setText(T("routines_routine"));
  reload_->setToolTip(wrapped(T("routines_reload_help")));
  folder_->setText(T("routines_folder"));
  steps_->setHorizontalHeaderLabels(
    {QStringLiteral("#"), T("step_col_name"), T("step_col_type")});
  values_->setHorizontalHeaderLabels(
    {T("values_col_kind"), T("values_col_name"), T("values_col_value")});
  g_run_->setTitle(T("run_title"));
  loop_->setText(QString::fromUtf8("⟳ ") + T("run_loop"));
  loop_->setToolTip(wrapped(T("run_loop_help")));
  e_speed_->setText(T("run_speed"));
  const QString speed_help = wrapped(T("run_speed_help"));
  e_speed_->setToolTip(speed_help);
  speed_->setToolTip(speed_help);
  speed_box_->setToolTip(speed_help);
  e_accel_->setText(T("run_accel"));
  const QString accel_help = wrapped(T("run_accel_help"));
  e_accel_->setToolTip(accel_help);
  accel_->setToolTip(accel_help);
  accel_box_->setToolTip(accel_help);
  goto_->setText(T("goto_button"));
  show_running_->setText(T("play_show"));
  declare_->setText(T("declare_button"));
  declare_->setToolTip(wrapped(T("declare_help")));
  fillRoutines();
}

}  // namespace barc_gui
