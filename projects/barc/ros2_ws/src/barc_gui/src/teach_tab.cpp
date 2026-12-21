// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Teach page: constructor, topic callbacks, sync and retranslate. The rest of
// TeachTab (the table and the step box) is in teach_tab_steps.cpp.

#include "barc_gui/teach_tab.hpp"
#include "barc_gui/teach_ask.hpp"
#include "barc_gui/teach_cells.hpp"
#include "barc_gui/wrapped_tip.hpp"

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStyle>
#include <QTableWidget>
#include <QVBoxLayout>

#include "barc_gui/texts.hpp"
#include "barc_gui/no_wheel_combo.hpp"

namespace barc_gui
{

namespace
{

using Step = barc_interfaces::msg::RoutineStep;
using Sys = barc_interfaces::msg::SystemState;

}  // namespace

// ---------------------------------------------------------------- TeachTab
TeachTab::TeachTab(Bridge * bridge)
: bridge_(bridge)
{
  auto * out = new QVBoxLayout(this);
  out->setContentsMargins(0, 4, 0, 0);
  out->setSpacing(6);

  // Where the session starts from: nothing, or a copy of a routine. Two
  // buttons, each of which starts it: a new routine needs nothing else, and an
  // existing one is picked in the routines folder -- or wherever it is kept.
  auto * starts = new QHBoxLayout();
  starts->setSpacing(4);
  QFont strong = font();
  strong.setBold(true);
  new_ = new QPushButton();
  new_->setMinimumHeight(34);
  new_->setFont(strong);
  connect(new_, &QPushButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("teach_start"));});
  starts->addWidget(new_, 1);
  open_ = new QPushButton();
  open_->setMinimumHeight(34);
  open_->setFont(strong);
  connect(open_, &QPushButton::clicked, this, [this]() {
      QString folder;
      if (teach_) {
        folder = QString::fromStdString(teach_->library_path);
      } else if (catalogue_) {
        folder = QString::fromStdString(catalogue_->library_path);
      }
      const QString file = QFileDialog::getOpenFileName(
        this, T("teach_open_title"), folder, T("teach_open_filter"));
      if (!file.isEmpty()) {
        bridge_->request(QStringLiteral("teach_start"), file);
      }
    });
  starts->addWidget(open_, 1);
  out->addLayout(starts);

  // What the session is, in a line, and how it is left.
  status_ = new QLabel();
  status_->setWordWrap(true);
  out->addWidget(status_);
  auto * ends = new QHBoxLayout();
  ends->setSpacing(4);
  resume_ = new QPushButton();
  connect(resume_, &QPushButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("teach_resume"));});
  ends->addWidget(resume_, 1);
  finish_ = new QPushButton();
  finish_->setFont(strong);
  connect(finish_, &QPushButton::clicked, this, [this]() {
      if (teach_) {
        TeachAsk::finish(this, bridge_, *teach_);
      }
    });
  ends->addWidget(finish_, 1);
  discard_ = new QPushButton();
  connect(discard_, &QPushButton::clicked, this, [this]() {
      if (teach_) {
        TeachAsk::discard(this, bridge_, *teach_);
      }
    });
  ends->addWidget(discard_, 1);
  out->addLayout(ends);

  // The draft. The row picked IS the cursor: a click asks the system to put
  // it there, and the row lit is where the system says it is.
  // SEVERAL ROWS CAN BE PICKED, with Shift or Ctrl: that is how points are
  // chosen to be joined into one movement (syncJoin). The cursor is still
  // one row, the last one clicked.
  steps_ = new QTableWidget(0, 4);
  steps_->setSelectionBehavior(QAbstractItemView::SelectRows);
  steps_->setSelectionMode(QAbstractItemView::ExtendedSelection);
  steps_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  steps_->setShowGrid(false);
  steps_->setWordWrap(false);
  steps_->verticalHeader()->hide();
  steps_->verticalHeader()->setDefaultSectionSize(20);
  steps_->horizontalHeader()->setHighlightSections(false);
  steps_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  steps_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Stretch);
  steps_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  connect(steps_, &QTableWidget::cellClicked, this, [this](int row, int) {
      bridge_->request(QStringLiteral("teach_cursor"), QString::number(row + 1));
    });
  connect(steps_, &QTableWidget::itemSelectionChanged, this, [this]() {syncJoin();});
  out->addWidget(steps_, 1);

  // ---------------------------------------------------- joining the picked
  // In sight only with two rows or more picked: what they would become, how
  // near the arm may pass, and the two buttons -- or why they cannot be
  // joined.
  g_join_ = new QGroupBox();
  auto * jl = new QHBoxLayout(g_join_);
  jl->setSpacing(4);
  join_note_ = new QLabel();
  join_note_->setWordWrap(true);
  jl->addWidget(join_note_, 1);
  // A PERCENTAGE OF THE WAY TO THE NEARER POINT, and only that. A radius in
  // mm cannot be judged while teaching -- whether it fits depends on how far
  // apart the points are, which is not on this screen -- and a figure that
  // may or may not be flown as typed is a trap. A percentage always fits, up
  // to the safe maximum.
  //
  // IT STOPS AT THE MAXIMUM, and says so. The box's range is left wider on
  // purpose: with the range at the maximum Qt refuses the keystroke that
  // passes it and the number just does not appear, which reads as a box
  // that is stuck. So the figure can be typed, it is put back to the maximum
  // at once, and a line in the log says why.
  join_pct_ = new QDoubleSpinBox();
  join_pct_->setRange(1.0, 100.0);
  join_pct_->setDecimals(0);
  join_pct_->setValue(25.0);
  join_pct_->setSuffix(QStringLiteral(" %"));
  connect(join_pct_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
    [this](double value) {
      const double top = Step::BLEND_MAX_PERCENT;
      if (value <= top) {
        // What that percentage comes to in mm, as it is typed.
        syncJoin();
        return;
      }
      const QSignalBlocker block(join_pct_);
      join_pct_->setValue(top);
      emit notice(1, QStringLiteral("teach_join_pct_max"),
        QString::number(value, 'f', 0), QString::number(top, 'f', 0));
      syncJoin();
    });
  jl->addWidget(join_pct_);
  join_ = new QPushButton();
  connect(join_, &QPushButton::clicked, this, [this]() {
      const auto rows = pickedRows();
      if (rows.size() >= 2) {
        bridge_->request(QStringLiteral("teach_blend"), QStringLiteral("%1:%2:%3")
        .arg(rows.first() + 1).arg(rows.last() + 1).arg(join_pct_->value(), 0, 'f', 0));
      }
    });
  jl->addWidget(join_);
  split_ = new QPushButton();
  connect(split_, &QPushButton::clicked, this, [this]() {
      const auto rows = pickedRows();
      if (rows.size() >= 2) {
        bridge_->request(QStringLiteral("teach_blend"), QStringLiteral("%1:%2:0")
        .arg(rows.first() + 1).arg(rows.last() + 1));
      }
    });
  jl->addWidget(split_);
  g_join_->hide();
  out->addWidget(g_join_);

  // ------------------------------------------------------- the chosen step
  // WHAT THE POINT UNDER THE CURSOR IS. Teaching says where; this says how
  // the arm gets there and what it does on arriving. Nothing is sent while
  // typing: Apply sends the box whole.
  g_step_ = new QGroupBox();
  auto * sg = new QGridLayout(g_step_);
  sg->setSpacing(4);
  e_name_ = new QLabel();
  sg->addWidget(e_name_, 0, 0);
  name_ = new QLineEdit();
  sg->addWidget(name_, 0, 1, 1, 2);
  auto * kinds = new QHBoxLayout();
  kinds->setSpacing(8);
  ptp_ = new QRadioButton(QStringLiteral("PTP"));
  lin_ = new QRadioButton(QStringLiteral("LIN"));
  circ_ = new QRadioButton(QStringLiteral("CIRC"));
  // An arc needs the point it passes through, and no arc is taught.
  circ_->setEnabled(false);
  kinds->addWidget(ptp_);
  kinds->addWidget(lin_);
  kinds->addWidget(circ_);
  kinds->addStretch(1);
  sg->addLayout(kinds, 0, 3, 1, 3);

  e_speed_ = new QLabel();
  sg->addWidget(e_speed_, 1, 0);
  // A PERCENTAGE, typed or stepped, and nothing else in the box: "the
  // routine's speed" is not a number, so it is a tick beside it, and ticked
  // the box is greyed -- the point sets no speed of its own.
  speed_ = new QSpinBox();
  speed_->setRange(kMinSpeed, 100);
  speed_->setValue(kDefaultSpeed);
  speed_->setSuffix(QStringLiteral(" %"));
  routine_speed_ = new QCheckBox();
  connect(routine_speed_, &QCheckBox::toggled, this,
    [this](bool on) {speed_->setEnabled(!on);});
  auto * speed_row = new QHBoxLayout();
  speed_row->setSpacing(6);
  speed_row->addWidget(speed_);
  speed_row->addWidget(routine_speed_);
  speed_row->addStretch(1);
  sg->addLayout(speed_row, 1, 1, 1, 5);
  e_dwell_ = new QLabel();
  sg->addWidget(e_dwell_, 2, 0);
  dwell_ = new QDoubleSpinBox();
  dwell_->setRange(0.0, 600.0);
  dwell_->setDecimals(1);
  dwell_->setSingleStep(0.5);
  dwell_->setSuffix(QStringLiteral(" s"));
  sg->addWidget(dwell_, 2, 1);

  e_desc_ = new QLabel();
  sg->addWidget(e_desc_, 3, 0);
  desc_ = new QLineEdit();
  sg->addWidget(desc_, 3, 1, 1, 4);
  apply_ = new QPushButton();
  connect(apply_, &QPushButton::clicked, this, [this]() {applyStep();});
  sg->addWidget(apply_, 3, 5);
  out->addWidget(g_step_);

  // ---------------------------------------------------------- the buttons
  // Rehearsing, on top: back, go, on -- the three a player has. Under them,
  // what changes the draft.
  auto button = [this](const char * action, const char * argument = "") {
      auto * b = new QPushButton();
      const QString a = QString::fromLatin1(action);
      const QString arg = QString::fromLatin1(argument);
      connect(b, &QPushButton::clicked, this, [this, a, arg]() {bridge_->request(a, arg);});
      return b;
    };
  auto * rehearse = new QHBoxLayout();
  rehearse->setSpacing(4);
  // The desktop's own icons, the ones the library's play, pause and stop
  // are: a glyph of the font sits wherever the font puts it, and an icon is
  // centred. The three are one height.
  step_prev_ = button("teach_step_prev");
  step_prev_->setIcon(style()->standardIcon(QStyle::SP_MediaSkipBackward));
  goto_ = button("teach_goto");
  step_next_ = button("teach_step_next");
  step_next_->setIcon(style()->standardIcon(QStyle::SP_MediaSkipForward));
  for (auto * b : {step_prev_, goto_, step_next_}) {
    b->setIconSize(QSize(20, 20));
    b->setFixedHeight(30);
  }
  rehearse->addWidget(step_prev_, 1);
  rehearse->addWidget(goto_, 2);
  rehearse->addWidget(step_next_, 1);
  out->addLayout(rehearse);

  auto * grid = new QGridLayout();
  grid->setSpacing(4);
  save_ = button("teach_save");
  tool_ = button("teach_tool");
  up_ = button("teach_move", "up");
  down_ = button("teach_move", "down");
  // The two that change what was taught ask first (TeachAsk).
  reteach_ = new QPushButton();
  connect(reteach_, &QPushButton::clicked, this, [this]() {
      if (teach_) {
        TeachAsk::reteach(this, bridge_, *teach_);
      }
    });
  delete_ = new QPushButton();
  connect(delete_, &QPushButton::clicked, this, [this]() {
      if (teach_) {
        TeachAsk::remove(this, bridge_, *teach_);
      }
    });
  grid->addWidget(save_, 0, 0);
  grid->addWidget(reteach_, 0, 1);
  grid->addWidget(tool_, 0, 2);
  grid->addWidget(delete_, 1, 0);
  grid->addWidget(up_, 1, 1);
  grid->addWidget(down_, 1, 2);
  out->addLayout(grid);

  connect(bridge_, &Bridge::teachChanged, this, &TeachTab::onTeach);
  connect(bridge_, &Bridge::teachLocated, this, &TeachTab::onLocated);
  connect(bridge_, &Bridge::catalogueChanged, this, &TeachTab::onCatalogue);
  retranslate();
}

void TeachTab::refresh(const Sys & state)
{
  state_ = state;
  has_state_ = true;
  sync();
}

void TeachTab::onTeach(State::ConstSharedPtr teach)
{
  teach_ = teach;
  fillSteps();
  fillStep();
  sync();
}

void TeachTab::onLocated(barc_gui::TeachPositions positions)
{
  where_ = positions;
  fillSteps();
}

void TeachTab::onCatalogue(Catalogue::ConstSharedPtr catalogue)
{
  // Only kept for the folder the file dialog opens in.
  catalogue_ = catalogue;
}

void TeachTab::sync()
{
  const bool active = teach_ && teach_->active;
  const bool pending = teach_ && teach_->pending && !active;
  const bool paused = TeachAsk::paused(teach_.get(), has_state_, state_);
  const bool teaching = active && !paused;
  const int count = active ? static_cast<int>(teach_->steps.size()) : 0;
  const bool on_step = active && teach_->cursor >= 0 && teach_->cursor < count;
  const bool on_point = on_step && TeachAsk::cursorOnPoint(*teach_);

  // Starting is offered with nothing open and nothing left behind.
  new_->setVisible(!active && !pending);
  open_->setVisible(!active && !pending);
  resume_->setVisible(pending || paused);
  finish_->setVisible(active);
  discard_->setVisible(active || pending);
  finish_->setEnabled(count > 0);

  QString text;
  if (pending) {
    text = T("teach_state_pending");
  } else if (!active) {
    text = T("teach_state_none");
  } else if (paused) {
    text = T("teach_state_paused");
  } else if (teach_->origin_name.empty()) {
    text = T("teach_state_new").arg(count);
  } else {
    text = T("teach_state_copy").arg(QString::fromStdString(teach_->origin_name)).arg(count);
  }
  status_->setText(text);

  steps_->setEnabled(active);
  g_step_->setEnabled(on_point);
  g_step_->setTitle(on_point ? T("teach_step_box").arg(teach_->cursor + 1) :
    (on_step ? T("teach_step_tool").arg(TeachAsk::cursorName(*teach_)) : T("teach_step_none")));
  save_->setEnabled(teaching);
  tool_->setEnabled(teaching);
  reteach_->setEnabled(teaching && on_point);
  goto_->setEnabled(teaching && on_point);
  // No end to stop at: past the last step comes the first, so a routine meant
  // to run in a loop is rehearsed round the join too.
  step_prev_->setEnabled(teaching && count > 0);
  step_next_->setEnabled(teaching && count > 0);
  delete_->setEnabled(on_step);
  up_->setEnabled(on_step && teach_->cursor > 0);
  down_->setEnabled(on_step && teach_->cursor < count - 1);
}

void TeachTab::retranslate()
{
  new_->setText(T("teach_new"));
  open_->setText(T("teach_open"));
  resume_->setText(T("teach_resume"));
  finish_->setText(T("teach_finish"));
  discard_->setText(T("teach_discard"));
  steps_->setHorizontalHeaderLabels(
    {QStringLiteral("#"), QString(), T("step_col_name"), T("step_col_type")});
  steps_->setToolTip(wrapped(T("teach_table_help")));
  join_->setText(T("teach_join"));
  split_->setText(T("teach_split"));
  join_pct_->setToolTip(wrapped(T("teach_join_pct_help")));
  e_name_->setText(T("teach_step_name"));
  e_speed_->setText(T("teach_step_speed"));
  routine_speed_->setText(T("teach_step_routine_speed"));
  e_dwell_->setText(T("teach_step_dwell"));
  // What each number does, on the word and on the box: the three are what a
  // routine written by hand sets per point, and none explains itself.
  const QString speed_help = wrapped(T("teach_step_speed_help"));
  e_speed_->setToolTip(speed_help);
  speed_->setToolTip(speed_help);
  routine_speed_->setToolTip(wrapped(T("teach_step_routine_speed_help")));
  const QString dwell_help = wrapped(T("teach_step_dwell_help"));
  e_dwell_->setToolTip(dwell_help);
  dwell_->setToolTip(dwell_help);
  // And then as the point under the cursor has it (fillStep): a point joined
  // with others says why it cannot wait. Filled again whatever it showed.
  filled_ = QStringLiteral("?");
  fillStep();
  e_desc_->setText(T("teach_step_desc"));
  apply_->setText(T("teach_step_apply"));
  ptp_->setToolTip(wrapped(T("teach_step_ptp_help")));
  lin_->setToolTip(wrapped(T("teach_step_lin_help")));
  circ_->setToolTip(wrapped(T("teach_step_circ_help")));
  step_prev_->setToolTip(wrapped(T("teach_prev_help")));
  step_next_->setToolTip(wrapped(T("teach_next_help")));
  save_->setText(T("teach_save"));
  reteach_->setText(T("teach_reteach"));
  goto_->setText(T("teach_goto"));
  tool_->setText(T("teach_tool"));
  delete_->setText(T("teach_delete"));
  up_->setText(QString::fromUtf8("▲ ") + T("teach_up"));
  down_->setText(QString::fromUtf8("▼ ") + T("teach_down"));
  fillSteps();
  sync();
}

}  // namespace barc_gui
