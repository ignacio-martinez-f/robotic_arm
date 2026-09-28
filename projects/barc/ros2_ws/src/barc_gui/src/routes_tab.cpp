#include "barc_gui/routes_tab.hpp"

#include <algorithm>
#include <cmath>

#include <QDateTime>
#include <QDesktopServices>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QSignalBlocker>
#include <QUrl>
#include <QVBoxLayout>

#include "barc_gui/tabs.hpp"
#include "barc_gui/units.hpp"
#include "barc_gui/window.hpp"

namespace barc_gui
{

namespace
{
// Backgrounds of a row. Red for a step that cannot be flown; green for the run
// in progress and amber for one on hold, the colours the mode banner uses for
// the same ideas.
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
}  // namespace

RoutesTab::RoutesTab(Bridge * bridge)
: bridge_(bridge)
{
  auto * out = new QVBoxLayout(this);
  out->setContentsMargins(4, 4, 4, 4);
  out->setSpacing(6);

  // ANCHORED, like in the motion tab: whether the system accepts a route is
  // the first question, and the answer is the mode.
  mode_ = new ModePanel([this](const QString & s) {return bridge_->text(s);}, true);
  out->addWidget(mode_);

  // Library and Teach, each with the whole space under the mode. Teach is in
  // place before it has anything, so the bar does not change when it arrives.
  pages_ = new QTabWidget();
  pages_->setDocumentMode(true);
  auto * library = new QWidget();
  teach_ = new EmptyTab("tab_teach");
  pages_->addTab(library, QString());
  pages_->addTab(teach_, QString());
  out->addWidget(pages_, 1);

  auto * lib = new QVBoxLayout(library);
  lib->setContentsMargins(0, 4, 0, 0);
  lib->setSpacing(6);

  // ------------------------------------------------------------ the library
  // The same row as the world one in the link panel: pick from a drop-down,
  // read it again, open the folder it comes from. The steps below say what
  // the chosen route does, so the list itself needs no more than the names.
  auto * top = new QHBoxLayout();
  top->setSpacing(4);
  e_route_ = new QLabel();
  top->addWidget(e_route_);
  routes_ = new NoWheelCombo();
  routes_->setFocusPolicy(Qt::StrongFocus);
  connect(routes_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this]() {
      const QString name = selected();
      if (!name.isEmpty()) {
        // What is known is shown at once, and asked again: the file is the
        // truth and it may have changed since.
        bridge_->loadRoute(name);
      }
      // The closed box does not show an item's tooltip: it carries the
      // chosen one's itself.
      routes_->setToolTip(routes_->currentData(Qt::ToolTipRole).toString());
      fillSteps();
    });
  top->addWidget(routes_, 1);
  reload_ = new QToolButton();
  reload_->setText(QString::fromUtf8("↻"));
  reload_->setAutoRaise(true);
  connect(reload_, &QToolButton::clicked, this, [this]() {
      if (!selected().isEmpty()) {
        bridge_->loadRoute(selected());
      }
    });
  top->addWidget(reload_);
  // Opening a folder is a desktop matter, not an arm one: it does not go
  // through the door. The path is the one route_manager publishes.
  folder_ = new QToolButton();
  folder_->setAutoRaise(true);
  connect(folder_, &QToolButton::clicked, this, &RoutesTab::openFolder);
  top->addWidget(folder_);
  lib->addLayout(top);

  description_ = new QLabel();
  description_->setWordWrap(true);
  description_->setStyleSheet(QStringLiteral("color: #888;"));
  lib->addWidget(description_);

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
  // What is wrong with the route on show, said in words under the table: a
  // red row alone makes the operator hover over it to learn why.
  problems_ = new QLabel();
  problems_->setWordWrap(true);
  problems_->setTextFormat(Qt::PlainText);
  problems_->setStyleSheet(QStringLiteral(
      "background: #f8d7da; color: #721c24; border: 1px solid #e0a0a8;"
      " border-radius: 3px; padding: 3px;"));
  problems_->setVisible(false);
  cs->addWidget(problems_);
  lib->addWidget(g_steps_, 1);

  // ---------------------------------------------------------------- running
  g_run_ = new QGroupBox();
  auto * cp = new QVBoxLayout(g_run_);
  cp->setSpacing(4);

  auto * r1 = new QHBoxLayout();
  run_ = new QPushButton();
  run_from_ = new QPushButton();
  loop_ = new QCheckBox();
  e_speed_ = new QLabel();
  // 0 is "not given": the goal carries 0 and the route's own speed, or the
  // node's default, applies. Shown as a word, not as 0 %, because 0 % would
  // read as "do not move".
  speed_ = new QSpinBox();
  speed_->setRange(0, 100);
  speed_->setSingleStep(5);
  speed_->setValue(0);
  speed_->setSuffix(QStringLiteral(" %"));
  r1->addWidget(run_);
  r1->addWidget(run_from_);
  r1->addWidget(loop_);
  r1->addStretch(1);
  r1->addWidget(e_speed_);
  r1->addWidget(speed_);
  cp->addLayout(r1);

  // `route:loop:from:speed`, input_router's run_route. The speed travels as a
  // fraction, and only when one was given.
  auto send_run = [this](int from) {
      QString arg = selected() + QStringLiteral(":") +
        (loop_->isChecked() ? QStringLiteral("loop") : QStringLiteral("once")) +
        QStringLiteral(":") + QString::number(from);
      if (speed_->value() > 0) {
        arg += QStringLiteral(":") + QString::number(speed_->value() / 100.0, 'f', 2);
      }
      bridge_->request(QStringLiteral("run_route"), arg);
    };
  connect(run_, &QPushButton::clicked, this, [send_run]() {send_run(0);});
  connect(run_from_, &QPushButton::clicked, this, [this, send_run]() {
      if (pickedStep() >= 0) {
        send_run(pickedStep());
      }
    });

  auto * r2 = new QHBoxLayout();
  pause_ = new QPushButton();
  resume_ = new QPushButton();
  stop_ = new QPushButton();
  goto_ = new QPushButton();
  connect(pause_, &QPushButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("pause"));});
  connect(resume_, &QPushButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("play"));});
  connect(stop_, &QPushButton::clicked, this,
    [this]() {bridge_->request(QStringLiteral("stop"));});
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
  r2->addWidget(pause_);
  r2->addWidget(resume_);
  r2->addWidget(stop_);
  r2->addStretch(1);
  r2->addWidget(goto_);
  cp->addLayout(r2);

  auto * r3 = new QHBoxLayout();
  status_ = new QLabel();
  status_->setWordWrap(true);
  show_running_ = new QPushButton();
  show_running_->setVisible(false);
  connect(show_running_, &QPushButton::clicked, this, [this]() {
      if (playback_) {
        select(QString::fromStdString(playback_->route_name));
      }
    });
  r3->addWidget(status_, 1);
  r3->addWidget(show_running_);
  cp->addLayout(r3);
  lib->addWidget(g_run_);

  connect(bridge_, &Bridge::catalogueChanged, this, &RoutesTab::onCatalogue);
  connect(bridge_, &Bridge::playbackChanged, this, &RoutesTab::onPlayback);
  connect(bridge_, &Bridge::routeLoaded, this, &RoutesTab::onLoaded);

  retranslate();
}

// ------------------------------------------------------------------- input
void RoutesTab::refresh(const barc_interfaces::msg::SystemState & state)
{
  state_ = state;
  has_state_ = true;
  mode_->refresh(state);
  updateButtons();
}

void RoutesTab::onCatalogue(Catalogue::ConstSharedPtr catalogue)
{
  catalogue_ = catalogue;
  // Every route is loaded, not only the one on show: that is how the list
  // knows which ones have steps that cannot be flown before they are opened.
  // A handful of small files, one call each, queued in the bridge.
  for (const auto & s : catalogue->routes) {
    if (s.problem.empty()) {
      bridge_->loadRoute(QString::fromStdString(s.name));
    }
  }
  fillRoutes();
}

void RoutesTab::onPlayback(Playback::ConstSharedPtr playback)
{
  playback_ = playback;
  // A run that starts or ends reloads the route on show: it may have been
  // edited, and the table must say what the NEXT run will do.
  if (playback->state != last_play_state_ &&
    (playback->state == Playback::STATE_IDLE || last_play_state_ == Playback::STATE_IDLE))
  {
    if (!selected().isEmpty()) {
      bridge_->loadRoute(selected());
    }
  }
  last_play_state_ = playback->state;
  paintProgress();
  updateButtons();
  updateStatus();
}

void RoutesTab::onLoaded(QString name, Loaded response)
{
  loaded_[name] = response;
  fillRoutes();
  if (name == selected()) {
    fillSteps();
  }
}

// --------------------------------------------------------------- the list
QString RoutesTab::selected() const
{
  return routes_->currentData().toString();
}

void RoutesTab::select(const QString & name)
{
  const int i = routes_->findData(name);
  if (i >= 0) {
    routes_->setCurrentIndex(i);
  }
}

const barc_interfaces::msg::RouteSummary * RoutesTab::summary(const QString & name) const
{
  if (!catalogue_) {
    return nullptr;
  }
  for (const auto & s : catalogue_->routes) {
    if (QString::fromStdString(s.name) == name) {
      return &s;
    }
  }
  return nullptr;
}

void RoutesTab::describeRoute(int index, const barc_interfaces::msg::RouteSummary & s)
{
  const QString name = QString::fromStdString(s.name);
  QStringList tip;
  bool warn = false;
  if (!s.problem.empty()) {
    warn = true;
    tip << T("routes_broken").arg(bridge_->text(QString::fromStdString(s.problem)));
  } else {
    auto it = loaded_.find(name);
    if (it != loaded_.end() && it->second && !it->second->invalid_indices.empty()) {
      warn = true;
      tip << T("routes_invalid_count").arg(it->second->invalid_indices.size());
    }
    if (!s.description.empty()) {
      tip << QString::fromStdString(s.description);
    }
    tip << T("routes_item_steps").arg(s.point_count);
  }
  // recorded_at zero is "nobody wrote it down": no date rather than 1970.
  if (s.recorded_at.sec != 0) {
    tip << T("routes_item_date").arg(QDateTime::fromSecsSinceEpoch(s.recorded_at.sec)
      .toString(QStringLiteral("yyyy-MM-dd")));
  }
  // The sign in front of the name and the reason on hover. The steps table
  // says the rest once the route is chosen.
  routes_->setItemText(index, warn ? QStringLiteral("⚠ ") + name : name);
  routes_->setItemData(index, warn ? QVariant(QColor(0x9b, 0x1c, 0x1c)) : QVariant(),
    Qt::ForegroundRole);
  routes_->setItemData(index, wrapped(tip.join(QStringLiteral("\n"))), Qt::ToolTipRole);
}

void RoutesTab::fillRoutes()
{
  const bool have = catalogue_ && !catalogue_->routes.empty();
  QStringList names;
  if (catalogue_) {
    for (const auto & s : catalogue_->routes) {
      names << QString::fromStdString(s.name);
    }
  }
  QStringList shown;
  for (int i = 0; i < routes_->count(); ++i) {
    shown << routes_->itemData(i).toString();
  }

  const QString keep = selected();
  {
    const QSignalBlocker block(routes_);
    // Rebuilt only when the names change. Every answer of the library passes
    // through here, and clearing the list would close it under the mouse of
    // whoever has it open.
    if (!have || names != shown) {
      routes_->clear();
      for (const auto & name : names) {
        routes_->addItem(name, name);
      }
      if (!have) {
        // A single row saying why the list is empty, with no route behind it.
        routes_->addItem(catalogue_ ? T("routes_empty") : T("routes_library_none"));
      }
    }
    if (catalogue_) {
      for (int i = 0; i < static_cast<int>(catalogue_->routes.size()); ++i) {
        describeRoute(i, catalogue_->routes[i]);
      }
    }
    // The choice is put back BY NAME: a route that appears before it must not
    // move the choice onto another one. With nothing to put back, the first.
    const int i = routes_->findData(keep);
    routes_->setCurrentIndex(i >= 0 ? i : 0);
  }
  routes_->setToolTip(routes_->currentData(Qt::ToolTipRole).toString());
  if (selected() != keep && !selected().isEmpty()) {
    bridge_->loadRoute(selected());
  }

  if (catalogue_) {
    const QString path = QString::fromStdString(catalogue_->library_path);
    folder_->setEnabled(!path.isEmpty());
    folder_->setToolTip(wrapped(T("routes_folder_help").arg(path)));
  } else {
    folder_->setEnabled(false);
    folder_->setToolTip(wrapped(T("routes_library_none")));
  }
  fillSteps();
}

void RoutesTab::openFolder()
{
  if (!catalogue_ || catalogue_->library_path.empty()) {
    return;
  }
  const QString path = QString::fromStdString(catalogue_->library_path);
  if (!QDesktopServices::openUrl(QUrl::fromLocalFile(path))) {
    RCLCPP_WARN(bridge_->node()->get_logger(),
      "could not open %s in the file manager", qUtf8Printable(path));
  }
}

// -------------------------------------------------------------- the steps
QString RoutesTab::stepType(const Step & s) const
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

QString RoutesTab::stepTarget(const Step & s) const
{
  if (s.kind == Step::KIND_TOOL) {
    return s.wait_for_completion ? T("step_tool_wait") : T("step_tool_nowait");
  }
  const auto & w = s.point;
  if (w.target_kind == barc_interfaces::msg::Waypoint::TARGET_JOINTS) {
    return T("step_target_joints");
  }
  if (w.has_position && w.has_orientation) {
    return T("step_target_pose");
  }
  return w.has_position ? T("step_target_position") : T("step_target_rotation");
}

QString RoutesTab::stepTip(const Step & s) const
{
  QStringList lines;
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

void RoutesTab::fillSteps()
{
  const QString name = selected();
  g_steps_->setTitle(name.isEmpty() ? T("steps_title_none") : T("steps_title").arg(name));
  const auto * s = summary(name);
  description_->setText(s ? QString::fromStdString(s->description) : QString());
  description_->setVisible(!description_->text().isEmpty());

  const int keep = pickedStep();
  move_rows_.clear();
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
        if (!tool) {
          move_rows_.push_back(r);
        }
        steps_->setItem(r, 0, cell(QString::number(r + 1), Qt::AlignRight));
        steps_->setItem(r, 1, cell(QString::fromStdString(tool ? st.action : st.point.name)));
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
  updateStatus();
}

void RoutesTab::fillProblems()
{
  const QString name = selected();
  QStringList lines;
  const auto * s = summary(name);
  auto it = loaded_.find(name);
  if (s && !s->problem.empty()) {
    lines << T("routes_broken").arg(bridge_->text(QString::fromStdString(s->problem)));
  } else if (!name.isEmpty() && it != loaded_.end()) {
    if (!it->second) {
      lines << T("routes_no_answer");
    } else if (!it->second->success) {
      lines << bridge_->text(QString::fromStdString(it->second->message));
    } else if (!it->second->invalid_indices.empty()) {
      lines << T("routes_cannot_run");
      for (const auto & reason : it->second->invalid_reasons) {
        lines << QStringLiteral("  • ") + bridge_->text(QString::fromStdString(reason));
      }
    }
  }
  problems_->setText(lines.join(QStringLiteral("\n")));
  problems_->setVisible(!lines.isEmpty());
}

void RoutesTab::repaintForeign()
{
  fillProblems();
  fillRoutes();
}

// --------------------------------------------------------------- progress
void RoutesTab::paintProgress()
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

  // The run in progress, if it is this route: from the move being travelled
  // to up to the next tool action, which is the stretch the system flies as
  // one trajectory (see the header).
  int from = -1;
  int to = -1;
  const bool on_show = playback_ && playback_->state != Playback::STATE_IDLE &&
    QString::fromStdString(playback_->route_name) == selected();
  if (on_show && playback_->current_index < move_rows_.size()) {
    from = move_rows_[playback_->current_index];
    to = from;
    auto res = it->second;
    while (to + 1 < steps_->rowCount() &&
      res->steps[to + 1].kind != Step::KIND_TOOL)
    {
      ++to;
    }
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

  // The lit stretch is kept in view in a route longer than the table. Its
  // last row first and then its first, so that a stretch taller than the
  // table shows where it starts.
  if (from >= 0 && from != followed_row_) {
    steps_->scrollToItem(steps_->item(to, 0), QAbstractItemView::EnsureVisible);
    steps_->scrollToItem(steps_->item(from, 0), QAbstractItemView::EnsureVisible);
  }
  followed_row_ = from;
}

// ---------------------------------------------------------------- buttons
int RoutesTab::pickedStep() const
{
  const auto rows = steps_->selectionModel()->selectedRows();
  return rows.isEmpty() ? -1 : rows.first().row();
}

QString RoutesTab::runBlocked() const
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
  if (!state_.allow_route) {
    return T("run_blocked_mode");
  }
  return QString();
}

void RoutesTab::updateButtons()
{
  // ENABLED FROM WHAT THE SYSTEM PUBLISHES, and nothing more: input_router
  // decides, and a refusal still reaches the log. Disabled buttons say why on
  // hover, so a grey button is never a mystery.
  const QString blocked = runBlocked();
  run_->setEnabled(blocked.isEmpty());
  run_->setToolTip(wrapped(blocked.isEmpty() ? T("run_help") : blocked));

  const int step = pickedStep();
  run_from_->setText(step >= 0 ? T("run_from").arg(step + 1) : T("run_from_none"));
  run_from_->setEnabled(blocked.isEmpty() && step >= 0);
  run_from_->setToolTip(wrapped(T("run_from_help") +
    (blocked.isEmpty() ? QString() : QStringLiteral("\n\n") + blocked)));

  const uint8_t play = playback_ ? playback_->state : Playback::STATE_IDLE;
  pause_->setEnabled(play == Playback::STATE_PLAYING);
  resume_->setEnabled(play == Playback::STATE_PAUSED);
  stop_->setEnabled(play != Playback::STATE_IDLE);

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
  const bool can_goto = taught && has_state_ && state_.allow_goal &&
    play == Playback::STATE_IDLE;
  goto_->setEnabled(can_goto);
  goto_->setToolTip(wrapped(taught ? T("goto_help") : T("goto_only_taught")));
}

void RoutesTab::updateStatus()
{
  if (!playback_ || playback_->state == Playback::STATE_IDLE) {
    status_->setText(T("play_idle"));
    show_running_->setVisible(false);
    return;
  }
  const QString name = QString::fromStdString(playback_->route_name);
  // IN ROWS OF THE TABLE, not in moves. /playback_state counts moves, and a
  // route with a tool action would say "point 4 of 5" beside a table of six
  // rows. The running route's steps are known -- every route in the list is
  // loaded -- so the move is turned into its row; without them, the moves.
  uint32_t at = playback_->current_index;
  uint32_t of = playback_->total_points;
  auto it = loaded_.find(name);
  if (it != loaded_.end() && it->second) {
    const auto & steps = it->second->steps;
    uint32_t moves = 0;
    uint32_t row = static_cast<uint32_t>(steps.size());
    for (uint32_t r = 0; r < steps.size(); ++r) {
      if (steps[r].kind == Step::KIND_MOVE && moves++ == at) {
        row = r;
        break;
      }
    }
    at = row;
    of = static_cast<uint32_t>(steps.size());
  }
  // Counted from 1 like the rows; the lap from 1 as well, since "lap 0"
  // reads as none.
  const uint32_t shown = std::min(at + 1, of);
  status_->setText(T(playback_->state == Playback::STATE_PAUSED ? "play_paused" : "play_running")
    .arg(name).arg(shown).arg(of).arg(playback_->laps_completed + 1));
  show_running_->setVisible(name != selected());
}

// ------------------------------------------------------------ translation
void RoutesTab::retranslate()
{
  mode_->retranslate();
  pages_->setTabText(0, T("tab_library"));
  pages_->setTabText(1, T("tab_teach"));
  teach_->retranslate();
  e_route_->setText(T("routes_route"));
  reload_->setToolTip(wrapped(T("routes_reload_help")));
  folder_->setText(T("routes_folder"));
  steps_->setHorizontalHeaderLabels(
    {QStringLiteral("#"), T("step_col_name"), T("step_col_type")});
  g_run_->setTitle(T("run_title"));
  run_->setText(T("run_button"));
  loop_->setText(T("run_loop"));
  loop_->setToolTip(wrapped(T("run_loop_help")));
  e_speed_->setText(T("run_speed"));
  speed_->setSpecialValueText(T("run_speed_route"));
  speed_->setToolTip(wrapped(T("run_speed_help")));
  pause_->setText(T("play_pause"));
  pause_->setToolTip(wrapped(T("play_pause_help")));
  resume_->setText(T("play_resume"));
  stop_->setText(T("play_stop"));
  stop_->setToolTip(wrapped(T("play_stop_help")));
  goto_->setText(T("goto_button"));
  show_running_->setText(T("play_show"));
  fillRoutes();
}

}  // namespace barc_gui
