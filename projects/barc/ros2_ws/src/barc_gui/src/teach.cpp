#include "barc_gui/teach.hpp"

#include <algorithm>

#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QEvent>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPainter>
#include <QPushButton>
#include <QRegularExpression>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QToolButton>
#include <QVBoxLayout>

#include "barc_gui/texts.hpp"
#include "barc_gui/window.hpp"

namespace barc_gui
{

namespace
{

using Step = barc_interfaces::msg::RouteStep;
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
  // the session started from a route kept elsewhere; any other can be typed
  // or picked, and the dialog says what that costs: a route outside the
  // library is not in the Routes list until its folder is made the library.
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
  // Replacing a route is asked here, where there is somebody to ask. The one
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
    QStringLiteral("%1|%2|%3").arg(chosen, where,
    overwrite ? QStringLiteral("overwrite") : QString()));
}

// ---------------------------------------------------------------- TeachTab
TeachTab::TeachTab(Bridge * bridge)
: bridge_(bridge)
{
  auto * out = new QVBoxLayout(this);
  out->setContentsMargins(0, 4, 0, 0);
  out->setSpacing(6);

  // Where the session starts from: nothing, or a copy of a route.
  auto * top = new QHBoxLayout();
  top->setSpacing(4);
  e_from_ = new QLabel();
  top->addWidget(e_from_);
  from_ = new NoWheelCombo();
  top->addWidget(from_, 1);
  out->addLayout(top);

  start_ = new QPushButton();
  start_->setMinimumHeight(34);
  QFont strong = start_->font();
  strong.setBold(true);
  start_->setFont(strong);
  connect(start_, &QPushButton::clicked, this, [this]() {
      bridge_->request(QStringLiteral("teach_start"), from_->currentData().toString());
    });
  out->addWidget(start_);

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
  steps_ = new QTableWidget(0, 3);
  steps_->setSelectionBehavior(QAbstractItemView::SelectRows);
  steps_->setSelectionMode(QAbstractItemView::SingleSelection);
  steps_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  steps_->setShowGrid(false);
  steps_->setWordWrap(false);
  steps_->verticalHeader()->hide();
  steps_->verticalHeader()->setDefaultSectionSize(20);
  steps_->horizontalHeader()->setHighlightSections(false);
  steps_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  steps_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
  steps_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  connect(steps_, &QTableWidget::cellClicked, this, [this](int row, int) {
      bridge_->request(QStringLiteral("teach_cursor"), QString::number(row + 1));
    });
  out->addWidget(steps_, 1);

  auto * grid = new QGridLayout();
  grid->setSpacing(4);
  auto button = [this, grid](int row, int column, const char * action,
      const char * argument = "") {
      auto * b = new QPushButton();
      const QString a = QString::fromLatin1(action);
      const QString arg = QString::fromLatin1(argument);
      connect(b, &QPushButton::clicked, this, [this, a, arg]() {bridge_->request(a, arg);});
      grid->addWidget(b, row, column);
      return b;
    };
  save_ = button(0, 0, "teach_save");
  tool_ = button(1, 0, "teach_tool");
  // Across the two columns the up and down arrows share under it.
  goto_ = new QPushButton();
  connect(goto_, &QPushButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("teach_goto"));});
  grid->addWidget(goto_, 0, 2, 1, 2);
  up_ = button(1, 2, "teach_move", "up");
  down_ = button(1, 3, "teach_move", "down");
  // The two that change what was taught ask first (TeachAsk).
  reteach_ = new QPushButton();
  connect(reteach_, &QPushButton::clicked, this, [this]() {
      if (teach_) {
        TeachAsk::reteach(this, bridge_, *teach_);
      }
    });
  grid->addWidget(reteach_, 0, 1);
  delete_ = new QPushButton();
  connect(delete_, &QPushButton::clicked, this, [this]() {
      if (teach_) {
        TeachAsk::remove(this, bridge_, *teach_);
      }
    });
  grid->addWidget(delete_, 1, 1);
  out->addLayout(grid);

  hint_ = new QLabel();
  hint_->setWordWrap(true);
  hint_->setStyleSheet(QStringLiteral("color: #666;"));
  out->addWidget(hint_);

  connect(bridge_, &Bridge::teachChanged, this, &TeachTab::onTeach);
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
  sync();
}

void TeachTab::onCatalogue(Catalogue::ConstSharedPtr catalogue)
{
  catalogue_ = catalogue;
  fillFrom();
}

void TeachTab::fillFrom()
{
  const QString keep = from_->currentData().toString();
  const QSignalBlocker block(from_);
  from_->clear();
  from_->addItem(T("teach_from_new"), QString());
  if (catalogue_) {
    for (const auto & r : catalogue_->routes) {
      // A file that does not read cannot be copied from.
      if (r.problem.empty()) {
        const QString name = QString::fromStdString(r.name);
        from_->addItem(name, name);
      }
    }
  }
  from_->setCurrentIndex(std::max(0, from_->findData(keep)));
}

void TeachTab::fillSteps()
{
  const QSignalBlocker block(steps_);
  steps_->setRowCount(0);
  if (!teach_ || !teach_->active) {
    return;
  }
  for (const auto & s : teach_->steps) {
    const int r = steps_->rowCount();
    steps_->insertRow(r);
    steps_->setItem(r, 0, cell(QString::number(r + 1), Qt::AlignRight));
    steps_->setItem(r, 1, cell(stepName(s)));
    steps_->setItem(r, 2, cell(stepType(s)));
  }
  if (teach_->cursor >= 0 && teach_->cursor < steps_->rowCount()) {
    steps_->selectRow(teach_->cursor);
    steps_->scrollToItem(steps_->item(teach_->cursor, 0), QAbstractItemView::EnsureVisible);
  }
}

void TeachTab::sync()
{
  const bool active = teach_ && teach_->active;
  const bool pending = teach_ && teach_->pending && !active;
  const bool paused = TeachAsk::paused(teach_.get(), has_state_, state_);
  const bool teaching = active && !paused;
  const int count = active ? static_cast<int>(teach_->steps.size()) : 0;
  const bool on_step = active && teach_->cursor >= 0 && teach_->cursor < count;

  // Starting is offered with nothing open and nothing left behind.
  e_from_->setVisible(!active && !pending);
  from_->setVisible(!active && !pending);
  start_->setVisible(!active && !pending);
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
  save_->setEnabled(teaching);
  tool_->setEnabled(teaching);
  reteach_->setEnabled(teaching && TeachAsk::cursorOnPoint(*teach_));
  goto_->setEnabled(teaching && TeachAsk::cursorOnPoint(*teach_));
  delete_->setEnabled(on_step);
  up_->setEnabled(on_step && teach_->cursor > 0);
  down_->setEnabled(on_step && teach_->cursor < count - 1);
}

void TeachTab::retranslate()
{
  e_from_->setText(T("teach_from"));
  start_->setText(T("teach_start"));
  resume_->setText(T("teach_resume"));
  finish_->setText(T("teach_finish"));
  discard_->setText(T("teach_discard"));
  steps_->setHorizontalHeaderLabels(
    {QStringLiteral("#"), T("step_col_name"), T("step_col_type")});
  save_->setText(T("teach_save"));
  reteach_->setText(T("teach_reteach"));
  goto_->setText(T("teach_goto"));
  tool_->setText(T("teach_tool"));
  delete_->setText(T("teach_delete"));
  up_->setText(QString::fromUtf8("▲ ") + T("teach_up"));
  down_->setText(QString::fromUtf8("▼ ") + T("teach_down"));
  hint_->setText(T("teach_hint"));
  fillFrom();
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
