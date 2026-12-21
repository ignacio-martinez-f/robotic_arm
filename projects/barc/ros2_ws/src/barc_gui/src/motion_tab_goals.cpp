// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// MotionTab, goals side: the typed goal, the saved points and the requests of
// the gamepad pad. The rest of the class is in motion_tab.cpp and
// motion_tab_jog.cpp.

#include "barc_gui/motion_tab.hpp"

#include <QButtonGroup>
#include <QComboBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QSignalBlocker>
#include <QWidget>

#include "barc_gui/colors.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/units.hpp"
#include "barc_gui/coordinates_panel.hpp"
#include "barc_gui/mode_panel.hpp"

namespace barc_gui
{

QString MotionTab::spaceName(int which)
{
  if (which == 0) {return T("space_absolute");}
  if (which == 4) {return T("coord_machine");}
  if (which == 5) {return T("coord_base");}
  return T("space_relative").arg(which);
}

QWidget * MotionTab::buildGoals()
{
  // GO TO A POINT, which is what the jog cannot do: the jog gets there step by
  // step and this goes in one go to a place known beforehand.
  //
  // THREE COLUMNS IN ONE GRID: how to go, where to, and what to work with.
  // The grid is what lines them up -- "free" with the X, "straight" with the
  // R, "arc" with the arc's own symbol -- and it does so BY ITSELF. With three
  // loose layouts the spacings would have to be matched by eye, and that
  // would hold until someone changed the height of a field.
  //
  // THE NUMBERS ARE IN THE SPACE SHOWN ABOVE. There is no selector of its
  // own: they are typed in the same space they are read in, and the
  // coordinates selector chooses it. input_router adds the active space's
  // origin and refuses if that space has no zero set, so typing 100 leads to
  // where the screen says 100.
  auto * w = new QWidget();
  auto * grid = new QGridLayout(w);
  grid->setContentsMargins(0, 0, 0, 0);
  grid->setHorizontalSpacing(4);
  grid->setVerticalSpacing(4);

  addPathRow(grid);
  addCoordinateRows(grid);
  addPointRows(grid);

  // The two gaps between the columns share whatever is left over. A fixed
  // width would push the layout against one side as soon as the bar changes.
  grid->setColumnStretch(1, 1);
  grid->setColumnStretch(8, 1);

  // No taught points here. A taught point lives in routine_manager and is
  // picked from a list, so its place is the Routines tab. The `goto` action
  // exists, with nothing in this window that presses it.

  return w;
}

void MotionTab::addPathRow(QGridLayout * grid)
{
  // No heading on top. "free (PTP)", "straight (LIN)" and "arc (CIRC)" already
  // say what the column is about, and one more word spends the height this
  // layout exists to save.
  goal_ptp_ = new QRadioButton();
  goal_lin_ = new QRadioButton();
  goal_circ_ = new QRadioButton();
  goal_ptp_->setChecked(true);
  auto * group = new QButtonGroup(this);
  group->addButton(goal_ptp_);
  group->addButton(goal_lin_);
  group->addButton(goal_circ_);
  grid->addWidget(goal_ptp_, 0, 0);
  grid->addWidget(goal_lin_, 1, 0);
  grid->addWidget(goal_circ_, 2, 0);

  // The arc is disabled: from the rest posture the wrist is singular and no
  // arc leaves it.
  goal_circ_->setEnabled(false);
}

void MotionTab::addCoordinateRows(QGridLayout * grid)
{
  auto field = []() {
      auto * c = new QLineEdit();
      c->setFixedWidth(56);
      c->setAlignment(Qt::AlignRight);
      return c;
    };
  auto mark = [](const QString & text, int color) {
      auto * l = new QLabel(text);
      QFont f;
      f.setBold(true);
      l->setFont(f);
      // color < 0 means "this is not an axis": the arc's two angles belong to
      // no axis, and painting them in one's colour would say something false.
      if (color >= 0) {
        l->setStyleSheet(QStringLiteral("color: %1;")
          .arg(QString::fromLatin1(kAxisColor[color])));
      }
      return l;
    };

  // The letters in their axis colour, as in the coordinates above: it is the
  // same number, written instead of read.
  const char * const names[3] = {"X", "Y", "Z"};
  for (int i = 0; i < 3; ++i) {
    grid->addWidget(mark(QString::fromLatin1(names[i]), i), 0, 2 + i * 2);
    auto * c = field();
    goal_pos_.push_back(c);
    grid->addWidget(c, 0, 3 + i * 2);
  }

  // Orientation. No switch: an empty field already means "not asking for that
  // one", as above. A button saying the same as leaving all three blank would
  // be a second way of saying it, and of contradicting it.
  const char * const turns[3] = {"R", "P", "Y"};
  for (int i = 0; i < 3; ++i) {
    grid->addWidget(mark(QString::fromLatin1(turns[i]), i), 1, 2 + i * 2);
    auto * c = field();
    goal_ori_.push_back(c);
    grid->addWidget(c, 1, 3 + i * 2);
  }

  // The arc, on the third row and UNDER THE COORDINATES: they are two more
  // numbers of the destination, not a property of the path.
  //
  // SWEEP AND TILT, the two angles. The radius is not asked for because it
  // is not needed: the start and the end are already set, and two points
  // with the angle they span give the radius by themselves. The tilt is
  // needed, because the arc's plane is one more degree of freedom and no
  // number about the shape decides it. Disabled along with their button: see
  // addPathRow.
  e_circ_r_ = mark(QStringLiteral("θ"), -1);
  e_circ_a_ = mark(QStringLiteral("α"), -1);
  goal_radius_ = field();
  goal_angle_ = field();
  goal_radius_->setEnabled(false);
  goal_angle_->setEnabled(false);   // choosing the arc turns them on
  grid->addWidget(e_circ_r_, 2, 2);
  grid->addWidget(goal_radius_, 2, 3);
  grid->addWidget(e_circ_a_, 2, 4);
  grid->addWidget(goal_angle_, 2, 5);

  // The turning direction, with a toggling button instead of a sign hidden in
  // the tilt. "Clockwise or counter-clockwise" is a question answered by
  // looking at the arm; "positive or negative" is not.
  goal_turn_ = new QPushButton();
  goal_turn_->setEnabled(false);   // choosing the arc turns it on
  goal_turn_->setFixedWidth(56);   // the width of the fields above
  connect(goal_turn_, &QPushButton::clicked, this, [this]() {
      arc_clockwise_ = !arc_clockwise_;
      goal_turn_->setText(arc_clockwise_ ? QStringLiteral("CW")
                                        : QStringLiteral("CCW"));
    });
  // In the fields' column, not the labels': that keeps it plumb with the Z
  // field above and the same width.
  grid->addWidget(goal_turn_, 2, 7);
}

void MotionTab::addPointRows(QGridLayout * grid)
{
  // THE POINTS BELONG TO THE SESSION and do not survive closing the window.
  // It is a chosen simplification: keeping them on disk brings a format, a
  // place, a version and what to do when the file is from another arm, and
  // none of that is needed for what they are for -- marking three or four
  // places while working.
  //
  // ADD AND DELETE ON TOP, the list underneath at full width. Sharing a row
  // with a button, the list and the button would both come out narrow: the
  // list would clip its own text and the button would have to be called "+"
  // to fit. The two buttons together do fit, being short, and the list keeps
  // the whole row.
  auto * f_buttons = new QHBoxLayout();
  f_buttons->setSpacing(3);
  goal_save_ = new QPushButton();
  connect(goal_save_, &QPushButton::clicked, this, [this]() {savePoint();});
  f_buttons->addWidget(goal_save_, 1);
  goal_delete_ = new QPushButton();
  connect(goal_delete_, &QPushButton::clicked, this, [this]() {
      // IT DELETES THE POINT THAT IS TYPED, not the one the list points at.
      // Choosing one loads its figures into the fields, so "what is typed"
      // and "the loaded one" are the same while nothing is touched; and if
      // something is touched, it is a different point, and deleting the
      // loaded one would delete something else. Comparing by what is
      // typed is the only way that cannot pick the wrong point.
      const int slot_idx = matchingPoint();
      if (slot_idx < 0) {
        emit notice(1, QStringLiteral("mov_point_mismatch"), QString(), QString());
        return;
      }
      deletePoint(slot_idx + 1);
    });
  f_buttons->addWidget(goal_delete_, 1);
  grid->addLayout(f_buttons, 0, 9);

  points_ = new NoWheelCombo();
  points_->setMinimumWidth(60);
  // CENTRED. A combo paints the chosen item against the left edge and at this
  // width the name gets lost in a corner. The only way to move it is to give
  // the combo a text box of its own, so it gets one, read-only: it is still
  // a list, nothing can be typed into it.
  points_->setEditable(true);
  points_->lineEdit()->setReadOnly(true);
  points_->lineEdit()->setAlignment(Qt::AlignCenter);
  points_->lineEdit()->setFocusPolicy(Qt::NoFocus);
  points_->lineEdit()->setContextMenuPolicy(Qt::NoContextMenu);
  grid->addWidget(points_, 1, 9);

  // `activated` and not `currentIndexChanged`: the list rebuilds itself on
  // save and on delete, and with the latter every rebuild would load a point
  // into the fields without anyone asking.
  connect(points_, QOverload<int>::of(&QComboBox::activated), this,
    [this](int i) {
      const int slot_idx = points_->itemData(i).toInt();
      if (slot_idx >= 0) {
        loadPoint(slot_idx);
      }
    });

  goal_take_ = new QPushButton();
  connect(goal_take_, &QPushButton::clicked, this, [this]() {takeCurrent();});
  grid->addWidget(goal_take_, 2, 9);

  // GO AND CLEAR, at the bottom and across the whole grid. They are the two
  // commands given over EVERYTHING typed above, not over one column: the
  // right column keeps what concerns the saved points.
  goal_go_ = new QPushButton();
  connect(goal_go_, &QPushButton::clicked, this, [this]() {sendGoal();});

  goal_clear_ = new QPushButton();
  connect(goal_clear_, &QPushButton::clicked, this, [this]() {
      for (auto * c : goal_pos_) {
        c->clear();
      }
      for (auto * c : goal_ori_) {
        c->clear();
      }
      goal_radius_->clear();
      goal_angle_->clear();
      // The list goes back to its first line: leaving it on a point whose
      // figures were just cleared would say that point is still loaded.
      points_->setCurrentIndex(0);
    });

  // CLEAR FIRST AND BOTH THE SAME WIDTH. Spread over the grid's columns they
  // would come out uneven -- the columns are not the same width -- so they go
  // on their own row, in exact halves. And clear before go, which is the
  // order they are used in: empty what was there, then send the new one.
  auto * f_bottom = new QHBoxLayout();
  f_bottom->setSpacing(4);
  f_bottom->addWidget(goal_clear_, 1);
  f_bottom->addWidget(goal_go_, 1);
  grid->addLayout(f_bottom, 3, 0, 1, 10);
}

void MotionTab::savePoint()
{
  // WHAT IS IN THE FIELDS IS SAVED, not where the arm is. That way the two
  // buttons compose -- "Take" then "+" saves where you are -- instead of doing
  // nearly the same thing, and a point corrected by hand, or a partial one
  // never visited, can be saved too.
  int slot_idx = -1;
  for (int k = 0; k < kMaxPoints; ++k) {
    if (!saved_[k].used) {
      slot_idx = k;
      break;
    }
  }
  if (slot_idx < 0) {
    emit notice(1, QStringLiteral("mov_max_points"), QString(), QString());
    return;
  }

  SavedPoint fresh;
  for (int i = 0; i < 6; ++i) {
    QLineEdit * c = (i < 3) ? goal_pos_[i] : goal_ori_[i - 3];
    const QString raw = c->text().trimmed();
    if (raw.isEmpty()) {
      continue;              // blank stays blank: the point may be partial
    }
    bool ok = false;
    const double parsed = raw.toDouble(&ok);
    if (!ok) {
      emit notice(1, QStringLiteral("mov_point_bad"), raw, QString());
      return;
    }
    fresh.has[i] = true;
    // The position, as typed: the space in which it means that is kept apart.
    // The angle goes to degrees, the unit it travels in and the only one that
    // does not change when the deg/rad button is pressed.
    fresh.value[i] = (i < 3) ? parsed : units().toDegrees(parsed);
  }
  fresh.space = goal_space_;
  bool any_set = false;
  for (int i = 0; i < 6; ++i) {
    any_set = any_set || fresh.has[i];
  }
  if (!any_set) {
    emit notice(1, QStringLiteral("mov_point_empty"), QString(), QString());
    return;
  }

  fresh.used = true;
  saved_[slot_idx] = fresh;
  last_saved_ = slot_idx;
  rebuildPoints();
  emit notice(0, QStringLiteral("mov_point_saved"),
    pointName(slot_idx), QString());
}

void MotionTab::padRequest(QString what)
{
  // THE SAME BUTTONS, PRESSED FROM THE PAD. Nothing here is the pad's own:
  // each request does what a button of the Goals box does, so what the pad
  // saves is in the list, what it chooses shows in the fields, and where it
  // goes is what Go would send.
  if (what == QLatin1String("point_save")) {
    if (!last_tcp_.valid) {
      emit notice(1, QStringLiteral("mov_pad_no_tcp"), QString(), QString());
      return;
    }
    last_saved_ = -1;
    takeCurrent();
    savePoint();
    // The one just saved is the chosen one: the next "go" or "next" starts
    // from it. Told by savePoint and not found by comparing the fields: a
    // "-0.00" read back as "0.00" is the same point and a different text.
    if (last_saved_ >= 0) {
      points_->setCurrentIndex(points_->findData(last_saved_));
    }
    return;
  }

  QVector<int> used;
  for (int k = 0; k < kMaxPoints; ++k) {
    if (saved_[k].used) {
      used.push_back(k);
    }
  }
  if (used.isEmpty()) {
    emit notice(1, QStringLiteral("mov_pad_no_points"), QString(), QString());
    return;
  }
  const int current = points_->currentData().toInt();

  if (what == QLatin1String("point_next") || what == QLatin1String("point_prev")) {
    const int step = what == QLatin1String("point_next") ? 1 : -1;
    int at = used.indexOf(current);
    // From "choose one", next is the first and previous the last.
    at = at < 0 ? (step > 0 ? 0 : used.size() - 1)
                : (at + step + used.size()) % used.size();
    points_->setCurrentIndex(points_->findData(used[at]));
    loadPoint(used[at]);
    emit notice(0, QStringLiteral("mov_pad_selected"), pointName(used[at]), QString());
    return;
  }

  if (what == QLatin1String("point_go")) {
    if (current < 0) {
      emit notice(1, QStringLiteral("mov_pad_choose"), QString(), QString());
      return;
    }
    // The point as it was saved, not what the fields were left holding: on
    // screen Go sends what is typed, but the pad's key says "the point".
    if (matchingPoint() != current) {
      loadPoint(current);
    }
    // Loading a point of another work space asks for the change and disables
    // Go until it arrives (loadPoint): sending now would add the wrong origin.
    if (!goal_go_->isEnabled()) {
      emit notice(1, QStringLiteral("mov_pad_wait"), pointName(current), QString());
      return;
    }
    sendGoal();
  }
}

void MotionTab::loadPoint(int slot_idx)
{
  if (slot_idx < 0 || slot_idx >= kMaxPoints || !saved_[slot_idx].used) {
    return;
  }
  // It loads into the fields and that is all: from there it is a goal like
  // any other, which can be corrected before pressing Go. A point that ran by
  // itself when chosen would move the arm for opening a list.
  const SavedPoint & p = saved_[slot_idx];

  // AND IT RETURNS TO ITS SPACE. Its figures only mean what was saved from
  // there; loaded into another space they would be the same numbers pointing
  // somewhere else, and nothing on screen would say so. The change is
  // requested, not assumed: if the space has no zero set, mode_manager
  // rejects it and the reason shows in the log as with the selector above.
  if (p.space != goal_space_) {
    requested_space_ = p.space;
    requested_point_ = pointName(slot_idx);
    space_waits_ = 0;
    // GO IS DISABLED UNTIL THE REFERENCE CHANGES. Between requesting it and
    // the state arriving there are a few tenths of a second, and in that gap
    // the fields already hold the point's numbers while the active space is
    // still the other one: pressing then would have the arm add an origin
    // that is not theirs, and it would move somewhere nobody asked for
    // without any warning.
    goal_go_->setEnabled(false);
    bridge_->request(QStringLiteral("set_work_space"),
      p.space == 0 ? QStringLiteral("abs") : QString::number(p.space));
    emit notice(0, QStringLiteral("mov_point_space"), requested_point_,
      spaceName(p.space));
  }

  for (int i = 0; i < 6; ++i) {
    QLineEdit * c = (i < 3) ? goal_pos_[i] : goal_ori_[i - 3];
    c->setText(written(p, i));
  }
}

QString MotionTab::written(const SavedPoint & p, int i) const
{
  // The ONLY way to write a component. Loading uses it and comparing uses it,
  // which is why comparing cannot fail over a decimal: what is compared is
  // the same thing that was written.
  if (!p.has[i]) {
    return QString();
  }
  return i < 3 ? QStringLiteral("%1").arg(p.value[i], 0, 'f', 1)
               : units().format(p.value[i]);
}

QString MotionTab::pointName(int slot_idx)
{
  // In one single place, because the name shows in the list and in every log
  // line: with two ways of writing it, the day one changes the operator reads
  // two different names for the same point.
  return T("mov_point_name").arg(slot_idx + 1);
}

int MotionTab::matchingPoint() const
{
  for (int k = 0; k < kMaxPoints; ++k) {
    if (!saved_[k].used || saved_[k].space != goal_space_) {
      // The space counts. The same figures in two different spaces are two
      // different places, and deleting the wrong one would be deleting blind.
      continue;
    }
    bool same = true;
    for (int i = 0; i < 6 && same; ++i) {
      const QLineEdit * c = (i < 3) ? goal_pos_[i] : goal_ori_[i - 3];
      same = c->text().trimmed() == written(saved_[k], i);
    }
    if (same) {
      return k;
    }
  }
  return -1;
}

void MotionTab::deletePoint(int slot_idx)
{
  if (slot_idx == 0) {
    for (int k = 0; k < kMaxPoints; ++k) {
      saved_[k] = SavedPoint();
    }
    rebuildPoints();
    emit notice(0, QStringLiteral("mov_points_deleted"), QString(), QString());
    return;
  }
  if (slot_idx < 1 || slot_idx > kMaxPoints || !saved_[slot_idx - 1].used) {
    emit notice(1, QStringLiteral("mov_point_missing"),
      pointName(slot_idx - 1), QString());
    return;
  }
  saved_[slot_idx - 1] = SavedPoint();
  rebuildPoints();
  emit notice(0, QStringLiteral("mov_point_deleted"),
    pointName(slot_idx - 1), QString());
}

void MotionTab::rebuildPoints()
{
  // THE SLOT IS THE NAME. Deleting P3 leaves it free and does not renumber the
  // rest: if P4 became P3, deleting one would rename every point after it and
  // `/clear_point_4` would delete something different from the day before.
  const QSignalBlocker b(points_);
  points_->clear();
  int known = 0;
  for (int k = 0; k < kMaxPoints; ++k) {
    known += saved_[k].used ? 1 : 0;
  }
  // Only the occupied slots show. Showing all ten with eight leading nowhere
  // would turn the list into a question -- which of these exists -- instead
  // of an answer. And when there are none it says so, instead of inviting
  // the opening of an empty list.
  points_->addItem(known ? T("mov_point_choose") : T("mov_point_none"), -1);
  points_->setItemData(0, static_cast<int>(Qt::AlignCenter), Qt::TextAlignmentRole);
  for (int k = 0; k < kMaxPoints; ++k) {
    if (saved_[k].used) {
      points_->addItem(pointName(k), k);
      // Centred when dropped down too, or the open and the closed list would
      // show the same name in two different places.
      points_->setItemData(points_->count() - 1,
        static_cast<int>(Qt::AlignCenter), Qt::TextAlignmentRole);
    }
  }
  points_->setCurrentIndex(0);
}

void MotionTab::takeCurrent()
{
  // Start from where it is. That is how a real goal is written: bring the arm
  // close by hand, copy, and correct the number that matters.
  if (!last_tcp_.valid || !last_tcp_.wpos_valid) {
    return;
  }
  // WPOS, the chosen space and its axes, not the base's. What is copied has
  // to be what is read above: if the screen says 0 and the button wrote 344,
  // pressing Go would send the arm 344 mm from where it already is.
  const double xyz[3] = {last_tcp_.wpos.x, last_tcp_.wpos.y, last_tcp_.wpos.z};
  for (int i = 0; i < 3; ++i) {
    goal_pos_[i]->setText(QStringLiteral("%1").arg(xyz[i], 0, 'f', 1));
  }
  const double rpy[3] = {last_tcp_.wpos.rx, last_tcp_.wpos.ry, last_tcp_.wpos.rz};
  for (int i = 0; i < 3; ++i) {
    goal_ori_[i]->setText(units().format(rpy[i]));
  }
}

void MotionTab::sendGoal()
{
  // THE NUMBERS ARE SENT AS TYPED, and input_router decides whether they are
  // valid. The only `move` validator lives there, tested, and it is the one
  // that can say what fails and why; repeating it here would give two places
  // to fix the same rule and two different messages for the same error.
  //
  // The angles are the exception, because they must be turned into degrees
  // before leaving: input_router speaks degrees whatever happens. If an
  // angle cannot be parsed the raw text goes, so the rejection downstream
  // names it instead of nothing happening here.
  QStringList xyz;
  for (auto * c : goal_pos_) {
    xyz << c->text().trimmed();
  }
  QString arg = QStringLiteral("cart:") + xyz.join(QStringLiteral(","));

  // Empty slots travel empty: that is how "not asking for that one" is said,
  // and motion_controller decides what to do with them, being the only one
  // that knows how the arm is posed right now.
  QStringList rpy;
  bool any_set = false;
  for (auto * c : goal_ori_) {
    const QString raw = c->text().trimmed();
    if (raw.isEmpty()) {
      rpy << QString();
      continue;
    }
    any_set = true;
    bool ok = false;
    const double parsed = raw.toDouble(&ok);
    rpy << (ok
      ? QStringLiteral("%1").arg(units().toDegrees(parsed), 0, 'f', 4)
      : raw);
  }
  if (any_set) {
    arg += QStringLiteral(";rpy:") + rpy.join(QStringLiteral(","));
  }
  if (goal_lin_->isChecked()) {
    arg += QStringLiteral(";lin");
  } else if (goal_circ_->isChecked()) {
    // Sweep and tilt, both in degrees, which is how input_router receives
    // them. Without a number a zero is sent, which is rejected there with the
    // valid range: better that than inventing a sweep nobody typed.
    bool has_b = false;
    const double b = goal_radius_->text().trimmed().toDouble(&has_b);
    bool has_a = false;
    const double a = goal_angle_->text().trimmed().toDouble(&has_a);
    arg += QStringLiteral(";circ:%1,%2;%3")
      .arg(has_b ? units().toDegrees(b) : 0.0, 0, 'f', 4)
      .arg(has_a ? units().toDegrees(a) : 0.0, 0, 'f', 4)
      .arg(arc_clockwise_ ? QStringLiteral("cw") : QStringLiteral("ccw"));
  }
  bridge_->request(QStringLiteral("move"), arg);
}

}  // namespace barc_gui
