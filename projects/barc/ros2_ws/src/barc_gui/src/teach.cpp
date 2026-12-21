// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#include "barc_gui/teach.hpp"

#include <algorithm>
#include <cmath>

#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QItemSelectionModel>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPaintEvent>
#include <QPainter>
#include <QPushButton>
#include <QRadioButton>
#include <QRegularExpression>
#include <QShowEvent>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStyle>
#include <QTableWidget>
#include <QToolButton>
#include <QVBoxLayout>

#include "barc_gui/texts.hpp"

namespace barc_gui
{

namespace
{

using Step = barc_interfaces::msg::RoutineStep;
using Sys = barc_interfaces::msg::SystemState;

// The view's own toggles (TF tree, TCP axes) take a strip at its top: the box
// goes under it.
constexpr int kViewStrip = 34;
constexpr int kMargin = 8;
// As opaque as the pad map's box, for the same reason: the arm shows through.
constexpr double kBoxOpacity = 0.6;

QString stepName(const Step & s)
{
  return QString::fromStdString(s.kind == Step::KIND_TOOL ? s.action : s.point.name);
}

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

QTableWidgetItem * cell(const QString & text, Qt::Alignment align = Qt::AlignLeft)
{
  auto * item = new QTableWidgetItem(text);
  item->setFlags(Qt::ItemIsSelectable | Qt::ItemIsEnabled);
  item->setTextAlignment(align | Qt::AlignVCenter);
  return item;
}

/// A tooltip that wraps: Qt only wraps rich text.
QString wrapped(const QString & text)
{
  return QStringLiteral("<p style='white-space:pre-wrap'>%1</p>").arg(text.toHtmlEscaped());
}

/// The speeds a point may ask for, in per cent: the same floor as the
/// library's run speed, below which the arm barely moves.
constexpr int kMinSpeed = 5;
constexpr int kDefaultSpeed = 50;

/// A question with two answers, the cautious one by default.
bool confirm(QWidget * parent, const QString & text, const QString & yes)
{
  QMessageBox box(parent);
  box.setWindowTitle(T("teach_confirm_title"));
  box.setIcon(QMessageBox::Warning);
  box.setText(text);
  auto * go = box.addButton(yes, QMessageBox::AcceptRole);
  auto * cancel = box.addButton(T("quit_cancel"), QMessageBox::RejectRole);
  box.setDefaultButton(qobject_cast<QPushButton *>(cancel));
  box.exec();
  return box.clickedButton() == go;
}

}  // namespace

// ---------------------------------------------------------------- TeachAsk
bool TeachAsk::paused(const State * teach, bool has_state, const Sys & state)
{
  return teach != nullptr && teach->active &&
         (!has_state || state.base_mode != Sys::MODE_TEACH);
}

QString TeachAsk::cursorName(const State & teach)
{
  if (teach.cursor < 0 || teach.cursor >= static_cast<int>(teach.steps.size())) {
    return QString();
  }
  return stepName(teach.steps[teach.cursor]);
}

bool TeachAsk::cursorOnPoint(const State & teach)
{
  return teach.cursor >= 0 && teach.cursor < static_cast<int>(teach.steps.size()) &&
         teach.steps[teach.cursor].kind == Step::KIND_MOVE;
}

void TeachAsk::reteach(QWidget * parent, Bridge * bridge, const State & teach)
{
  if (confirm(parent, T("teach_confirm_reteach").arg(cursorName(teach)),
    T("teach_reteach")))
  {
    bridge->request(QStringLiteral("teach_reteach"));
  }
}

void TeachAsk::remove(QWidget * parent, Bridge * bridge, const State & teach)
{
  if (confirm(parent, T("teach_confirm_delete").arg(teach.cursor + 1).arg(cursorName(teach)),
    T("teach_delete")))
  {
    bridge->request(QStringLiteral("teach_delete"));
  }
}

void TeachAsk::discard(QWidget * parent, Bridge * bridge, const State & teach)
{
  if (confirm(parent, T("teach_confirm_discard").arg(teach.steps.size()),
    T("teach_discard")))
  {
    bridge->request(QStringLiteral("teach_discard"));
  }
}

void TeachAsk::finish(QWidget * parent, Bridge * bridge, const State & teach)
{
  // THE NAME AND THE FOLDER, ASKED NOW. The folder is the library's unless
  // the session started from a routine kept elsewhere; any other can be typed
  // or picked, and the dialog says what that costs: a routine outside the
  // library is not in the Routines list until its folder is made the library.
  const QString library = QString::fromStdString(teach.library_path);
  const QString origin = QString::fromStdString(teach.origin_name);
  const QString origin_folder = QString::fromStdString(teach.origin_folder);

  QDialog dialog(parent);
  dialog.setWindowTitle(T("teach_finish_title"));
  auto * form = new QFormLayout(&dialog);
  auto * name = new QLineEdit(origin);
  name->setMinimumWidth(320);
  form->addRow(T("teach_finish_name"), name);
  auto * folder = new QLineEdit(origin_folder.isEmpty() ? library : origin_folder);
  auto * browse = new QPushButton(T("teach_finish_browse"));
  auto * folder_row = new QHBoxLayout();
  folder_row->addWidget(folder, 1);
  folder_row->addWidget(browse);
  form->addRow(T("teach_finish_folder"), folder_row);
  // What the routine is for: what a routine written by hand says in its first
  // lines, and what the library shows under its name.
  auto * about = new QLineEdit(QString::fromStdString(teach.description));
  form->addRow(T("teach_finish_desc"), about);
  auto * note = new QLabel();
  note->setWordWrap(true);
  note->setStyleSheet(QStringLiteral("color: #8a6d3b;"));
  form->addRow(note);
  auto * buttons = new QDialogButtonBox();
  auto * save = buttons->addButton(T("teach_finish_save"), QDialogButtonBox::AcceptRole);
  buttons->addButton(T("quit_cancel"), QDialogButtonBox::RejectRole);
  form->addRow(buttons);

  static const QRegularExpression safe(QStringLiteral("^[A-Za-z0-9][A-Za-z0-9 _.-]{0,63}$"));
  auto check = [&]() {
      const bool named = safe.match(name->text().trimmed()).hasMatch();
      const QString where = QDir::cleanPath(folder->text().trimmed());
      QStringList notes;
      if (!name->text().trimmed().isEmpty() && !named) {
        notes << T("teach_finish_bad_name");
      }
      if (!where.isEmpty() && where != QDir::cleanPath(library)) {
        notes << T("teach_finish_outside");
      }
      note->setText(notes.join(QStringLiteral("\n")));
      note->setVisible(!notes.isEmpty());
      save->setEnabled(named && !where.isEmpty());
    };
  QObject::connect(name, &QLineEdit::textChanged, &dialog, check);
  QObject::connect(folder, &QLineEdit::textChanged, &dialog, check);
  QObject::connect(browse, &QPushButton::clicked, &dialog, [&]() {
      const QString picked = QFileDialog::getExistingDirectory(
        &dialog, T("teach_finish_title"), folder->text());
      if (!picked.isEmpty()) {
        folder->setText(picked);
      }
    });
  QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  check();
  name->setFocus();
  if (dialog.exec() != QDialog::Accepted) {
    return;
  }

  const QString chosen = name->text().trimmed();
  const QString where = QDir::cleanPath(folder->text().trimmed());
  // Replacing a routine is asked here, where there is somebody to ask. The one
  // the session started from is the exception: finishing over it is what
  // teaching on a copy of it was for.
  bool overwrite = false;
  const bool same = chosen == origin && where == QDir::cleanPath(origin_folder);
  if (!same && QFileInfo::exists(where + QStringLiteral("/") + chosen + QStringLiteral(".yaml"))) {
    if (!confirm(parent, T("teach_finish_exists").arg(chosen), T("teach_yes_replace"))) {
      return;
    }
    overwrite = true;
  }
  bridge->request(QStringLiteral("teach_finish"),
    QStringLiteral("%1|%2|%3|%4").arg(chosen, where,
    overwrite ? QStringLiteral("overwrite") : QString(), about->text().trimmed()));
}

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
  // An arc needs the point it passes through, and nothing teaches one yet.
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

void TeachTab::onCatalogue(Catalogue::ConstSharedPtr catalogue)
{
  // Only kept for the folder the file dialog opens in.
  catalogue_ = catalogue;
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
          // without that yet, the bracket alone.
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

// --------------------------------------------------------------- TeachMini
TeachMini::TeachMini(Bridge * bridge, QWidget * parent)
: QFrame(parent, Qt::Tool | Qt::FramelessWindowHint), bridge_(bridge)
{
  setAttribute(Qt::WA_ShowWithoutActivating);
  setAttribute(Qt::WA_TranslucentBackground);
  setFocusPolicy(Qt::NoFocus);
  setFrameShape(QFrame::NoFrame);

  auto * out = new QVBoxLayout(this);
  out->setContentsMargins(6, 6, 6, 6);
  out->setSpacing(4);

  // Where the cursor is, and the two arrows that move it.
  auto * top = new QHBoxLayout();
  top->setSpacing(2);
  dot_ = new QLabel();
  dot_->setTextFormat(Qt::RichText);
  top->addWidget(dot_);
  auto arrow = [this, top](const char * text, const char * action) {
      auto * b = new QToolButton();
      b->setText(QString::fromUtf8(text));
      b->setAutoRaise(true);
      b->setFocusPolicy(Qt::NoFocus);
      const QString a = QString::fromLatin1(action);
      connect(b, &QToolButton::clicked, this, [this, a]() {bridge_->request(a);});
      return b;
    };
  prev_ = arrow("‹", "teach_cursor_prev");
  top->addWidget(prev_);
  cursor_ = new QLabel();
  cursor_->setAlignment(Qt::AlignCenter);
  top->addWidget(cursor_, 1);
  next_ = arrow("›", "teach_cursor_next");
  top->addWidget(next_);
  out->addLayout(top);

  // One under the other: the box stays narrow, against the left column.
  auto button = [this, out]() {
      auto * b = new QPushButton();
      b->setFocusPolicy(Qt::NoFocus);
      out->addWidget(b);
      return b;
    };
  save_ = button();
  connect(save_, &QPushButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("teach_save"));});
  reteach_ = button();
  connect(reteach_, &QPushButton::clicked, this, [this]() {
      if (teach_) {
        TeachAsk::reteach(this, bridge_, *teach_);
      }
    });
  goto_ = button();
  connect(goto_, &QPushButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("teach_goto"));});
  tool_ = button();
  connect(tool_, &QPushButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("teach_tool"));});
  delete_ = button();
  connect(delete_, &QPushButton::clicked, this, [this]() {
      if (teach_) {
        TeachAsk::remove(this, bridge_, *teach_);
      }
    });

  connect(bridge_, &Bridge::teachChanged, this, &TeachMini::onTeach);
  retranslate();
}

void TeachMini::anchorTo(QWidget * view)
{
  view_ = view;
  view_->installEventFilter(this);
  view_->window()->installEventFilter(this);
  place();
}

bool TeachMini::eventFilter(QObject * watched, QEvent * event)
{
  const auto type = event->type();
  if (type == QEvent::Move || type == QEvent::Resize || type == QEvent::Show ||
    type == QEvent::WindowStateChange)
  {
    place();
  }
  return QFrame::eventFilter(watched, event);
}

void TeachMini::showEvent(QShowEvent * event)
{
  QFrame::showEvent(event);
  place();
}

void TeachMini::paintEvent(QPaintEvent *)
{
  QPainter p(this);
  QColor back = palette().color(QPalette::Window);
  back.setAlphaF(kBoxOpacity);
  p.setPen(QPen(QColor(0x88, 0x88, 0x88), 1));
  p.setBrush(back);
  p.drawRect(QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5));
}

void TeachMini::place()
{
  if (view_ == nullptr || !view_->isVisible()) {
    return;
  }
  adjustSize();
  const QPoint corner = view_->mapToGlobal(QPoint(0, 0));
  move(corner.x() + kMargin, corner.y() + kViewStrip + kMargin);
}

void TeachMini::setWanted(bool wanted)
{
  wanted_ = wanted;
  sync();
}

void TeachMini::refresh(const Sys & state)
{
  state_ = state;
  has_state_ = true;
  sync();
}

void TeachMini::onTeach(State::ConstSharedPtr teach)
{
  teach_ = teach;
  sync();
}

void TeachMini::sync()
{
  const bool active = teach_ && teach_->active;
  // In sight only with a session to go on with. Paused, it stays: it is how
  // the operator at the jog tab sees that the session is waiting.
  setVisible(wanted_ && active);
  if (!active) {
    return;
  }
  const bool paused = TeachAsk::paused(teach_.get(), has_state_, state_);
  const bool teaching = !paused;
  const int count = static_cast<int>(teach_->steps.size());
  const bool on_step = teach_->cursor >= 0 && teach_->cursor < count;

  dot_->setText(paused ? QStringLiteral("<span style='color:#c0392b'>○</span>")
                       : QStringLiteral("<span style='color:#e0201a'>●</span>"));
  cursor_->setText(on_step ?
    T("mini_cursor").arg(teach_->cursor + 1).arg(count).arg(TeachAsk::cursorName(*teach_)) :
    T("mini_empty"));
  prev_->setEnabled(on_step && teach_->cursor > 0);
  next_->setEnabled(on_step && teach_->cursor < count - 1);
  save_->setEnabled(teaching);
  tool_->setEnabled(teaching);
  reteach_->setEnabled(teaching && TeachAsk::cursorOnPoint(*teach_));
  goto_->setEnabled(teaching && TeachAsk::cursorOnPoint(*teach_));
  delete_->setEnabled(on_step);
  place();
}

void TeachMini::retranslate()
{
  save_->setText(QString::fromUtf8("＋ ") + T("teach_save"));
  reteach_->setText(QString::fromUtf8("⟳ ") + T("teach_reteach"));
  goto_->setText(QString::fromUtf8("➜ ") + T("teach_goto"));
  tool_->setText(QString::fromUtf8("⚙ ") + T("teach_tool"));
  delete_->setText(QString::fromUtf8("✕ ") + T("teach_delete"));
  sync();
}

}  // namespace barc_gui
