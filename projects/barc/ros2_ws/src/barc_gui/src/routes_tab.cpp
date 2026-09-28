#include "barc_gui/routes_tab.hpp"

#include <algorithm>
#include <cmath>

#include <QDateTime>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QSignalBlocker>
#include <QVBoxLayout>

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

/// A table set up the way both of this tab's are: whole rows, one at a time,
/// no grid, the last column taking the spare width.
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

  // ------------------------------------------------------------ the library
  g_routes_ = new QGroupBox();
  auto * cr = new QVBoxLayout(g_routes_);
  cr->setSpacing(4);
  auto * top = new QHBoxLayout();
  library_ = new QLabel();
  library_->setStyleSheet(QStringLiteral("color: #888; font-size: 8pt;"));
  // The path can be long; the label must not widen the column for it, so it
  // is cut and the whole path is in the tooltip.
  library_->setMinimumWidth(10);
  library_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  reload_ = new QPushButton();
  connect(reload_, &QPushButton::clicked, this, [this]() {
      if (!selected().isEmpty()) {
        bridge_->loadRoute(selected());
      }
    });
  top->addWidget(library_, 1);
  top->addWidget(reload_);
  cr->addLayout(top);

  routes_ = table(3);
  routes_->setMinimumHeight(6 * 20 + 26);
  routes_->setMaximumHeight(6 * 20 + 26);
  routes_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
  routes_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
  routes_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
  routes_->horizontalHeader()->setStretchLastSection(false);
  connect(routes_, &QTableWidget::itemSelectionChanged, this, [this]() {
      const QString name = selected();
      if (!name.isEmpty()) {
        // What is known is shown at once, and asked again: the file is the
        // truth and it may have changed since.
        bridge_->loadRoute(name);
      }
      fillSteps();
    });
  cr->addWidget(routes_);
  description_ = new QLabel();
  description_->setWordWrap(true);
  description_->setStyleSheet(QStringLiteral("color: #555;"));
  cr->addWidget(description_);
  out->addWidget(g_routes_);

  // -------------------------------------------------------------- the steps
  g_steps_ = new QGroupBox();
  auto * cs = new QVBoxLayout(g_steps_);
  cs->setSpacing(4);
  steps_ = table(7);
  auto * h = steps_->horizontalHeader();
  h->setSectionResizeMode(QHeaderView::ResizeToContents);
  h->setSectionResizeMode(3, QHeaderView::Stretch);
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
  out->addWidget(g_steps_, 1);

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
  out->addWidget(g_run_);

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
  const auto rows = routes_->selectionModel()->selectedRows();
  if (rows.isEmpty()) {
    return QString();
  }
  auto * item = routes_->item(rows.first().row(), 0);
  return item ? item->data(Qt::UserRole).toString() : QString();
}

void RoutesTab::select(const QString & name)
{
  for (int r = 0; r < routes_->rowCount(); ++r) {
    auto * item = routes_->item(r, 0);
    if (item && item->data(Qt::UserRole).toString() == name) {
      routes_->selectRow(r);
      return;
    }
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

void RoutesTab::fillRoutes()
{
  if (catalogue_) {
    const QString path = QString::fromStdString(catalogue_->library_path);
    library_->setText(T("routes_library").arg(path));
    library_->setToolTip(path);
  } else {
    library_->setText(T("routes_library_none"));
    library_->setToolTip(QString());
  }

  // Rebuilt whole and the choice put back BY NAME: a route that appears
  // before it in the list must not move the selection onto another one.
  const QString keep = selected();
  {
    const QSignalBlocker block(routes_);
    routes_->setRowCount(0);
    if (catalogue_) {
      for (const auto & s : catalogue_->routes) {
        const QString name = QString::fromStdString(s.name);
        const int r = routes_->rowCount();
        routes_->insertRow(r);
        auto * c0 = cell(name);
        c0->setData(Qt::UserRole, name);
        QString tip;
        bool warn = false;
        if (!s.problem.empty()) {
          warn = true;
          tip = T("routes_broken").arg(bridge_->text(QString::fromStdString(s.problem)));
        } else {
          auto it = loaded_.find(name);
          if (it != loaded_.end() && it->second && !it->second->invalid_indices.empty()) {
            warn = true;
            tip = T("routes_invalid_count").arg(it->second->invalid_indices.size());
          }
        }
        if (warn) {
          // The sign in front of the name, and the reason on hover. The
          // steps table says the rest once the route is picked.
          c0->setText(QStringLiteral("⚠ ") + name);
          c0->setForeground(QColor(0x9b, 0x1c, 0x1c));
        }
        if (!tip.isEmpty()) {
          c0->setToolTip(wrapped(tip));
        } else if (!s.description.empty()) {
          c0->setToolTip(wrapped(QString::fromStdString(s.description)));
        }
        routes_->setItem(r, 0, c0);
        routes_->setItem(r, 1, cell(s.problem.empty() ? QString::number(s.point_count) :
          T("no_data"), Qt::AlignRight));
        // recorded_at zero is "nobody wrote it down", and says so with dashes.
        QString date = T("no_data");
        if (s.recorded_at.sec != 0) {
          date = QDateTime::fromSecsSinceEpoch(s.recorded_at.sec)
            .toString(QStringLiteral("yyyy-MM-dd"));
        }
        routes_->setItem(r, 2, cell(date, Qt::AlignRight));
      }
    }
    if (routes_->rowCount() == 0) {
      routes_->setRowCount(1);
      auto * none = cell(catalogue_ ? T("routes_empty") : T("routes_library_none"));
      none->setFlags(Qt::NoItemFlags);
      routes_->setItem(0, 0, none);
    }
    select(keep);
  }
  fillSteps();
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
    return lines.join(QStringLiteral("\n"));
  }
  const auto & w = s.point;
  if (!w.description.empty()) {
    lines << QString::fromStdString(w.description);
  }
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
        steps_->setItem(r, 3, cell(stepTarget(st)));
        const QString dash = T("no_data");
        steps_->setItem(r, 4, cell(tool || st.blend_radius == 0.0 ? dash :
          QStringLiteral("%1 mm").arg(st.blend_radius * 1000.0, 0, 'f', 0), Qt::AlignRight));
        steps_->setItem(r, 5, cell(tool || st.point.dwell_time == 0.0 ? dash :
          QStringLiteral("%1 s").arg(st.point.dwell_time, 0, 'f', 1), Qt::AlignRight));
        steps_->setItem(r, 6, cell(tool || st.point.velocity_scaling == 0.0 ? dash :
          QStringLiteral("%1 %").arg(st.point.velocity_scaling * 100.0, 0, 'f', 0),
          Qt::AlignRight));
        const QString tip = wrapped(stepTip(st));
        for (int c = 0; c < steps_->columnCount(); ++c) {
          steps_->item(r, c)->setToolTip(tip);
        }
      }
      // The dash of the speed column means "the one of the route or of the
      // order", which is not obvious from a dash.
      for (int r = 0; r < steps_->rowCount(); ++r) {
        if (steps_->item(r, 6)->text() == T("no_data")) {
          steps_->item(r, 6)->setToolTip(wrapped(T("step_speed_default")));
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
  g_routes_->setTitle(T("routes_title"));
  reload_->setText(T("routes_reload"));
  reload_->setToolTip(wrapped(T("routes_reload_help")));
  routes_->setHorizontalHeaderLabels(
    {T("routes_col_name"), T("routes_col_steps"), T("routes_col_date")});
  steps_->setHorizontalHeaderLabels(
    {QStringLiteral("#"), T("step_col_name"), T("step_col_type"), T("step_col_target"),
      T("step_col_blend"), T("step_col_dwell"), T("step_col_speed")});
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
