// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#include "barc_gui/routines_tab.hpp"

#include <algorithm>
#include <cmath>

#include <QDateTime>
#include <QDesktopServices>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QResizeEvent>
#include <QSignalBlocker>
#include <QStyle>
#include <QTextLayout>
#include <QTimer>
#include <QUrl>
#include <QVBoxLayout>

#include "barc_gui/mode_panel.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/tabs.hpp"
#include "barc_gui/teach.hpp"
#include "barc_gui/units.hpp"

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

/// A read-only table of whole rows, one at a time, with no grid.
QTableWidget * table(int columns)
{
  auto * t = new QTableWidget(0, columns);
  t->setSelectionBehavior(QAbstractItemView::SelectRows);
  t->setSelectionMode(QAbstractItemView::SingleSelection);
  t->setEditTriggers(QAbstractItemView::NoEditTriggers);
  t->setShowGrid(false);
  t->setWordWrap(false);
  t->setAlternatingRowColors(false);
  t->verticalHeader()->hide();
  t->verticalHeader()->setDefaultSectionSize(20);
  t->horizontalHeader()->setHighlightSections(false);
  t->horizontalHeader()->setStretchLastSection(true);
  t->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  return t;
}

/// A tooltip that wraps: Qt only wraps rich text.
QString wrapped(const QString & text)
{
  return QStringLiteral("<p style='white-space:pre-wrap'>%1</p>").arg(text.toHtmlEscaped());
}

/// A label that shows at most a few lines of its text, the last one cut with
/// an ellipsis, and the whole of it on hover.
/**
 * A routine's description is free text written by hand, and one long enough
 * would push the steps table off the tab. Laid out again on every resize,
 * since how much fits depends on the width.
 */
class ClampedLabel : public QLabel
{
public:
  explicit ClampedLabel(int lines)
  : lines_(lines) {setWordWrap(false);}

  void setFullText(const QString & text)
  {
    full_ = text;
    setToolTip(text.isEmpty() ? QString() : wrapped(text));
    relayout();
  }

protected:
  void resizeEvent(QResizeEvent * event) override
  {
    QLabel::resizeEvent(event);
    relayout();
  }

private:
  void relayout()
  {
    const int width = std::max(contentsRect().width(), 40);
    QTextLayout layout(full_, font());
    layout.beginLayout();
    QStringList shown;
    bool cut = false;
    for (;;) {
      QTextLine line = layout.createLine();
      if (!line.isValid()) {
        break;
      }
      line.setLineWidth(width);
      if (shown.size() == lines_) {
        cut = true;
        break;
      }
      shown << full_.mid(line.textStart(), line.textLength()).trimmed();
    }
    layout.endLayout();
    if (cut && !shown.isEmpty()) {
      // The rest of the text goes after the last line shown, so the ellipsis
      // lands where the text really goes on, not at a word that happened to
      // end the line.
      const int start = full_.indexOf(shown.last());
      shown.last() = fontMetrics().elidedText(
        full_.mid(start < 0 ? 0 : start).simplified(), Qt::ElideRight, width);
    }
    QLabel::setText(shown.join(QStringLiteral("\n")));
  }

  int lines_;
  QString full_;
};
}  // namespace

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

  // Library and Teach, each with the whole space under the mode. Teach is in
  // place before it has anything, so the bar does not change when it arrives.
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
  // A routine from before routines said their tool runs once it is declared,
  // and this is where: under the reason it cannot run.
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

  // ITS SIGNALS AND VARIABLES, as the routine sees them now: a pedal held,
  // the lamp it last lit, the laps it counted. Hidden while there are none,
  // so a routine of moves alone keeps the panel as it was.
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
  // the planner refuse ordinary routines (see motion_controller's README). Both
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
  // A new table has not been followed yet: the run in progress, if any, is
  // brought into view again.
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

// --------------------------------------------------------------- progress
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
