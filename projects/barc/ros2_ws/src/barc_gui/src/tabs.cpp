#include "barc_gui/tabs.hpp"

#include <cmath>

#include <QButtonGroup>
#include <QFrame>
#include <QHBoxLayout>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QVBoxLayout>

#include "barc_gui/colors.hpp"
#include "barc_gui/window.hpp"

namespace barc_gui
{

namespace
{
// The pad buttons are square and large: they are pressed while looking at the
// arm, not the screen, and a small button forces a look at where to click.
constexpr int kButtonSide = 34;

/// A vertical rule to separate two groups on the same row.
QFrame * vRule()
{
  auto * rule = new QFrame();
  rule->setFrameShape(QFrame::VLine);
  rule->setFrameShadow(QFrame::Plain);
  rule->setStyleSheet(QStringLiteral("color: #999;"));
  return rule;
}

/// A horizontal rule, to split a group into its two halves.
QFrame * hRule()
{
  auto * rule = new QFrame();
  rule->setFrameShape(QFrame::HLine);
  rule->setFrameShadow(QFrame::Plain);
  rule->setStyleSheet(QStringLiteral("color: #ccc;"));
  return rule;
}

}  // namespace

// --------------------------------------------------------- CoordinatesPanel
CoordinatesPanel::CoordinatesPanel(Bridge * bridge)
: bridge_(bridge)
{
  auto * col = new QVBoxLayout(this);
  col->setSpacing(4);

  // Two blocks in two columns: position on the left, orientation on the
  // right. One under the other would make the tab twice as long for six
  // numbers.
  auto * grid = new QGridLayout();
  grid->setHorizontalSpacing(10);
  grid->setVerticalSpacing(1);

  e_position_ = new QLabel();
  e_position_->setAlignment(Qt::AlignCenter);
  e_position_->setStyleSheet(QStringLiteral("color: #888; font-size: 8pt;"));
  e_orientation_ = new QLabel();
  e_orientation_->setAlignment(Qt::AlignCenter);
  e_orientation_->setStyleSheet(QStringLiteral("color: #888; font-size: 8pt;"));
  // What ties the letters to the RX/RY/RZ buttons is the colour, and in case
  // that is not enough, it is said on hover.
  e_orientation_->setToolTip(T("coord_orientation_help"));
  grid->addWidget(e_position_, 0, 0, 1, 3);
  grid->addWidget(e_orientation_, 0, 4, 1, 3);

  // fromUtf8 AND NOT fromLatin1. These literals are UTF-8, where a degree
  // sign is TWO bytes; fromLatin1 paints each byte on its own and shows the
  // two garbage characters instead. There is no compile or run-time error:
  // it only shows on screen, and only if someone looks.
  static const char * const kAxes[6] = {"X", "Y", "Z", "R", "P", "Y"};
  // retranslate() rewrites the three angular ones with the current unit;
  // here something is left only so the column is born with its width.
  static const char * const kUnit[6] = {"mm", "mm", "mm", "grad", "grad", "grad"};
  for (int i = 0; i < 6; ++i) {
    const int column = (i < 3) ? 0 : 4;
    const int row = (i % 3) + 1;

    auto * axis = new QLabel(QString::fromUtf8(kAxes[i]));
    auto * f = new QFont();
    f->setBold(true);
    axis->setFont(*f);
    axis->setStyleSheet(QStringLiteral("color: %1;")
      .arg(QString::fromLatin1(kAxisColor[i % 3])));
    axis->setFixedWidth(14);

    value_[i] = new QLabel();
    value_[i]->setFont(mono(11));
    value_[i]->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    value_[i]->setMinimumWidth(72);

    unit_[i] = new QLabel(QString::fromUtf8(kUnit[i]));
    unit_[i]->setStyleSheet(QStringLiteral("color: #888; font-size: 8pt;"));
    auto * unit = unit_[i];

    grid->addWidget(axis, row, column);
    grid->addWidget(value_[i], row, column + 1);
    grid->addWidget(unit, row, column + 2);
  }
  grid->addWidget(vRule(), 0, 3, 4, 1);
  // The two blocks, centred in the column: the spare room is shared between
  // the sides instead of all going to the right.
  auto * centered = new QHBoxLayout();
  centered->setContentsMargins(0, 0, 0, 0);
  centered->addStretch(1);
  centered->addLayout(grid);
  centered->addStretch(1);
  col->addLayout(centered);

  // The joint angles, on ONE line under the coordinates. It is the third way
  // of saying where the arm is -- position, orientation and configuration --
  // and the only one that says WHICH of the infinite ways of reaching the
  // same point it is using. On one line because only the number is needed
  // here; the per-joint detail, with its encoder, is in Status.
  joints_ = new QLabel();
  // Rich text, so the separators can be painted fainter than the readings.
  // With everything the same grey, the rule competes with the number.
  joints_->setTextFormat(Qt::RichText);
  joints_->setFont(mono(9));
  joints_->setStyleSheet(QStringLiteral("color: #555;"));
  joints_->setAlignment(Qt::AlignCenter);
  col->addWidget(joints_);

  col->addWidget(hRule());

  // The work space, here, because this is where its numbers show. CHOOSING IS
  // NOT SETTING: a space's zero is set with SET ZERO, in the permanent block
  // below, and it lands wherever the tip is.
  auto * row = new QHBoxLayout();
  row->setSpacing(6);
  e_space_ = new QLabel();
  space_ = new NoWheelCombo();
  connect(space_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int i) {
      if (setting_space_ || i < 0) {
        return;
      }
      bridge_->request(QStringLiteral("set_work_space"),
        i == 0 ? QStringLiteral("abs") : QString::number(i));
    });
  row->addWidget(e_space_);
  row->addWidget(space_, 1);
  col->addLayout(row);

  // Only when the chosen space is empty. A permanent notice is noise, and the
  // room it takes when it appears moves nothing above because it sits at the
  // end of the group.
  notice_ = new QLabel();
  notice_->setWordWrap(true);
  notice_->setStyleSheet(QStringLiteral(
      "background: #fff3cd; color: #5c4400; border: 1px solid #d9a520;"
      " border-radius: 3px; padding: 3px;"));
  notice_->setVisible(false);
  col->addWidget(notice_);

  retranslate();
}

void CoordinatesPanel::setTcp(const TcpReading & tcp)
{
  tcp_ = tcp;
  draw();
}

void CoordinatesPanel::setJoints(const JointReadings & joints)
{
  last_joints_ = joints;
  if (joints.isEmpty()) {
    joints_->setText(T("no_joints"));
    return;
  }
  QStringList pieces;
  for (const auto & j : joints) {
    QString short_name = j.name;
    short_name.replace(QLatin1String("joint_"), QLatin1String("J"));
    pieces << short_name + QStringLiteral(" ") + units().format(j.degrees);
  }
  // A RULE BETWEEN READINGS. With six numbers in a row separated only by
  // spaces, the eye joins one joint's value with the next one's name --
  // "-74.15 J5" reads as one -- and it takes counting to know whose figure
  // each is. The rule breaks that and costs one character.
  //
  // Fainter than the figures on purpose: it separates without being read.
  // And a single one, not two spaces and one: with six joints every extra
  // character is one decimal less that fits in the column.
  joints_->setText(pieces.join(QStringLiteral(
        " <span style=\"color:#bbb\">│</span> ")));
}

void CoordinatesPanel::refresh(const barc_interfaces::msg::SystemState & state)
{
  origin_[0] = state.work_origin[0] * 1000.0;
  origin_[1] = state.work_origin[1] * 1000.0;
  origin_[2] = state.work_origin[2] * 1000.0;
  origin_set_ = state.work_origin_set;
  active_space_ = static_cast<int>(state.active_work_space);

  // The combo shows what the system says is active, not what was requested.
  // If mode_manager rejected the change, it returns by itself to the one in
  // force and the reason is in the log.
  if (space_->currentIndex() != active_space_) {
    setting_space_ = true;
    space_->setCurrentIndex(active_space_);
    setting_space_ = false;
  }
  draw();
}

void CoordinatesPanel::draw()
{
  if (!tcp_.valid) {
    for (auto * v : value_) {
      v->setText(T("no_data"));
    }
    notice_->setVisible(false);
    return;
  }

  // The numbers come out IN THE CHOSEN SPACE. With the absolute one, the
  // origin the system publishes is three zeros, so the subtraction does
  // nothing and there is no need to ask which space is active.
  // The first three are millimetres and never change; the last three are
  // angles and come out in the unit that is set. So do the decimals: in
  // radians, one degree is 0.017 and with one decimal it would read as zero.
  const double v[6] = {
    tcp_.x - origin_[0], tcp_.y - origin_[1], tcp_.z - origin_[2],
    units().present(tcp_.rx), units().present(tcp_.ry),
    units().present(tcp_.rz)};
  for (int i = 0; i < 6; ++i) {
    const int dec = (i < 3) ? 1 : units().decimals();
    value_[i]->setText(QStringLiteral("%1").arg(v[i], 0, 'f', dec));
  }

  // A relative space with no zero set shows the machine position, which is
  // not what the operator believes they are reading. So it is said.
  const bool blank = active_space_ != 0 && !origin_set_;
  notice_->setVisible(blank);
}

void CoordinatesPanel::retranslate()
{
  // NO TITLE. The block describes itself -- six numbers with their axis in
  // front need nobody to say they are coordinates -- and the word overlaps
  // what sits next to it. The frame stays, since that is what groups.
  setTitle(QString());
  e_position_->setText(T("coord_position"));
  e_orientation_->setText(T("coord_orientation"));
  e_space_->setText(T("work_space"));
  setJoints(last_joints_);
  for (int i = 3; i < 6; ++i) {
    unit_[i]->setText(units().name());
  }
  space_->setToolTip(T("space_help"));
  notice_->setText(T("space_no_zero"));

  const int chosen = space_->currentIndex();
  {
    const QSignalBlocker b(space_);
    space_->clear();
    space_->addItem(T("space_absolute"));
    for (int i = 1; i <= 3; ++i) {
      space_->addItem(T("space_relative").arg(i));
    }
    space_->setCurrentIndex(chosen < 0 ? 0 : chosen);
  }
  draw();
}

// ---------------------------------------------------------------- MotionTab
MotionTab::MotionTab(Bridge * bridge)
: bridge_(bridge)
{
  auto * out = new QVBoxLayout(this);
  out->setContentsMargins(0, 0, 0, 0);
  out->setSpacing(0);

  // ANCHORED, outside the scroll: the mode and the coordinates. They are the
  // two things that must be visible WHILE the arm moves -- whether it accepts
  // commands, and where the tip is -- and both would scroll out of sight
  // right when going down to the buttons, which is when they are needed.
  //
  // The mode is compact, only the colour strip: the question in this tab is
  // "can I move", not "what is going on"; the detail and the permissions are
  // in the status tab.
  mode_ = new ModePanel([this](const QString & s) {return bridge_->text(s);},
      true);
  mode_->setContentsMargins(4, 4, 4, 2);
  connect(mode_, &ModePanel::recordingPressed, this, [this]() {emit recordingPressed();});
  out->addWidget(mode_);

  coords_ = new CoordinatesPanel(bridge_);
  coords_->setContentsMargins(4, 0, 4, 0);
  out->addWidget(coords_);

  auto * scroll = new QScrollArea();
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  auto * inside = new QWidget();
  auto * col = new QVBoxLayout(inside);
  col->setContentsMargins(4, 2, 4, 4);
  col->setSpacing(6);
  scroll->setWidget(inside);
  out->addWidget(scroll, 1);

  // --------------------------------------------------------------------- Jog
  // NO FRAME SELECTOR. It would ask to choose between `base_link` and
  // `end_efector` as if they were two different places to work from, when
  // the only thing that moves is the tip and the base never moves. The
  // operator would be left with two things called "reference" -- the frame
  // and the work space -- meaning different things, and a modal selector that
  // changes what EVERY other button does without saying so is exactly what
  // this window avoids.
  //
  // What is chosen is the zero the coordinates are read from, and that lives
  // in the coordinates panel. The active frame is still SHOWN in the status
  // tab: the gamepad can change it, and anything that can change by itself
  // has to be visible.
  g_jog_ = new QGroupBox();
  auto * cj = new QVBoxLayout(g_jog_);
  cj->setSpacing(5);

  // TWO steps because input_router keeps two, one linear and one angular. A
  // single field would force a choice of which one is being set, and getting
  // that wrong moves the arm ten times what was meant.
  //
  // And a LIST instead of a free field, as in bCNC. A continuous step lets
  // anyone type 0.01 mm and this arm cannot give it: one microstep of J1 --
  // the one with the lowest reduction and the longest lever -- moves the tip
  // 0.45 mm at 1/8. Inverse kinematics will solve that 0.01 without complaint
  // and the arm will not move, or something else will; offering it is a
  // screen that lies.
  //
  // The values are PARAMETERS, not constants. The 0.45 comes from assuming
  // 1/8 microstepping, which is not fixed yet; the day it is, the list
  // changes without touching code. The full estimate is in the
  // barc_description README.
  e_step_ = new QLabel();
  step_mm_ = new NoWheelCombo();
  step_deg_ = new NoWheelCombo();
  for (auto * c : {step_mm_, step_deg_}) {
    c->setMaximumWidth(84);
  }
  steps_mm_ = bridge_->linearSteps();
  steps_deg_ = bridge_->angularSteps();
  // It opens at 1 mm and 1 degree, not at the finest step in the list. The
  // minimum is for fine tuning at the end of an approach, and starting there
  // forces raising it as soon as one wants to go anywhere -- every session
  // would begin by changing it. One is the neutral step: it moves just enough
  // to see that it moved, and from there the multipliers go up or down.
  auto closest_to_one = [](const std::vector<double> & list) {
      if (list.empty()) {
        return 1.0;
      }
      double best = list[0];
      for (double v : list) {
        if (std::abs(v - 1.0) < std::abs(best - 1.0)) {
          best = v;
        }
      }
      return best;
    };
  step_mm_value_ = closest_to_one(steps_mm_);
  step_deg_degrees_ = closest_to_one(steps_deg_);
  connect(step_mm_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int i) {
      if (i < 0 || i >= static_cast<int>(steps_mm_.size())) {
        return;
      }
      step_mm_value_ = steps_mm_[i];
      sendStep();
    });
  connect(step_deg_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int i) {
      if (i < 0 || i >= static_cast<int>(steps_deg_.size())) {
        return;
      }
      step_deg_degrees_ = steps_deg_[i];
      sendStep();
    });

  times10_ = new QPushButton(QStringLiteral("×10"));
  div10_ = new QPushButton(QStringLiteral("÷10"));
  // The unit switch, next to the multipliers: this is where an angle is typed
  // for the first time, and that is where one wonders which unit is in use.
  // It changes how angles read in the WHOLE window, not only here.
  unit_ = new QPushButton();
  // A little wider than the multipliers: "grad" does not fit in 38.
  unit_->setFixedWidth(48);
  connect(unit_, &QPushButton::clicked, this, [this]() {
      units().toggle();
      emit unitChanged();
    });

  times10_->setFixedWidth(38);
  div10_->setFixedWidth(38);
  connect(times10_, &QPushButton::clicked, this, [this]() {scaleStep(10.0);});
  connect(div10_, &QPushButton::clicked, this, [this]() {scaleStep(0.1);});

  // GROUPED BY WHAT THEY AFFECT, not by control type: first the linear step
  // with its multipliers, then the angular one with its unit, and a rule in
  // between. With the four buttons in a row at the end there would be no way
  // to tell that x10 acts on the millimetres and deg/rad on the angles; laid
  // out like this it needs no explaining.
  auto * row_step = new QHBoxLayout();
  row_step->setSpacing(3);
  row_step->addWidget(e_step_);
  row_step->addWidget(step_mm_, 1);
  row_step->addWidget(times10_);
  row_step->addWidget(div10_);
  row_step->addWidget(vRule());
  row_step->addWidget(step_deg_, 1);
  row_step->addWidget(unit_);

  // The step goes UNDER the buttons, not above. It is set once and then the
  // buttons are pressed many times: on top it would take the first glance
  // every time the tab is opened, when what is wanted is the arrows.
  cj->addWidget(buildJogPad());
  cj->addWidget(hRule());
  cj->addWidget(buildJoints());
  cj->addWidget(hRule());
  cj->addLayout(row_step);
  col->addWidget(g_jog_);

  // ------------------------------------------------------------------- Goals
  g_goals_ = new QGroupBox();
  auto * cm = new QVBoxLayout(g_goals_);
  cm->setSpacing(6);
  cm->addWidget(buildGoals());
  col->addWidget(g_goals_);

  col->addStretch(1);
  retranslate();
}

QPushButton * MotionTab::jogButton(const QString & label, const QString & axis)
{
  auto * b = new QPushButton(label);
  b->setFixedSize(kButtonSide, kButtonSide);
  b->setAutoRepeat(true);
  // It repeats while held, but spaced out: motion_controller DROPS a step that
  // arrives while another one runs, so repeating faster than a step only
  // throws requests away and makes the interface look unresponsive.
  b->setAutoRepeatDelay(400);
  b->setAutoRepeatInterval(250);
  connect(b, &QPushButton::clicked, this, [this, axis]() {
      bridge_->request(QStringLiteral("jog"), axis);
    });
  return b;
}

QWidget * MotionTab::buildJogPad()
{
  // The bCNC pad, with corners, HOME in the middle and the rotations on the
  // right. X goes up and down and Y left and right, with +Y to the LEFT: the
  // arm as it is seen from behind, looking along +X, so the arrow points
  // where the tip goes. The pad's left stick is laid out the same way
  // (gamepad_driver), and the two point alike.
  //
  // THE ROTATIONS GO IN THIS SAME GRID, not in a widget beside it. Set apart
  // they would have to be centred against the pad by eye, and they would not
  // line up: the label row on top lowers the pad's centre by ten pixels, so
  // RY would sit above the middle row. Sharing the grid they align by
  // themselves -- RX on the +X row, RY on the Y row, RZ on the -X row -- and
  // stay aligned the day a button changes size.
  auto * w = new QWidget();
  auto * box = new QHBoxLayout(w);
  box->setContentsMargins(0, 0, 0, 0);
  box->addStretch(1);
  auto * grid = new QGridLayout();
  grid->setSpacing(3);
  box->addLayout(grid);
  box->addStretch(1);

  auto label = [](const QString & text, int color) {
      auto * l = new QLabel(text);
      l->setAlignment(Qt::AlignCenter);
      QFont f;
      f.setBold(true);
      l->setFont(f);
      l->setStyleSheet(QStringLiteral("color: %1;")
        .arg(QString::fromLatin1(kAxisColor[color])));
      return l;
    };
  // The sign goes OUTSIDE the buttons, in its own corner: inside, one would
  // have to choose between the arrow and the sign, and the arrow tells the
  // direction without being read. This way the positive one is known without
  // trying.
  auto signLabel = [](const QString & text) {
      auto * l = new QLabel(text);
      l->setAlignment(Qt::AlignCenter);
      l->setStyleSheet(QStringLiteral("color: #999; font-size: 8pt;"));
      return l;
    };

  // Column 0: the Z, with its sign to the left of each button.
  grid->addWidget(label(QStringLiteral("Z"), 2), 0, 1);
  grid->addWidget(signLabel(QStringLiteral("+")), 1, 0);
  grid->addWidget(jogButton(QStringLiteral("▲"), QStringLiteral("+z")), 1, 1);
  grid->addWidget(signLabel(QStringLiteral("−")), 3, 0);
  grid->addWidget(jogButton(QStringLiteral("▼"), QStringLiteral("-z")), 3, 1);

  auto * slot_idx = new QLabel();
  slot_idx->setFixedWidth(14);
  grid->addWidget(slot_idx, 2, 2);

  // Columns 3..5: the X and Y pad. The X signs share a column with the -Y
  // button, so they stick to the LEFT edge of that cell to sit as close to
  // their button as the Z ones do to theirs.
  //
  // The nine-button pad. The CORNERS send both axes in ONE SINGLE JogStep: as
  // two requests they would not work, because motion_controller drops the
  // second while the first runs and the arm would go along one axis only
  // with nothing saying so. The message carries a Vector3, so the diagonal
  // fits whole, is solved with a single inverse kinematics and comes out as a
  // straight move -- not a staircase.
  grid->addWidget(label(QStringLiteral("X"), 0), 0, 4);
  grid->addWidget(jogButton(QStringLiteral("◤"), QStringLiteral("+x+y")), 1, 3);
  grid->addWidget(jogButton(QStringLiteral("▲"), QStringLiteral("+x")), 1, 4);
  grid->addWidget(jogButton(QStringLiteral("◥"), QStringLiteral("+x-y")), 1, 5);
  grid->addWidget(signLabel(QStringLiteral("+")), 1, 6, Qt::AlignLeft | Qt::AlignVCenter);

  grid->addWidget(signLabel(QStringLiteral("+")), 2, 2);
  grid->addWidget(jogButton(QStringLiteral("◀"), QStringLiteral("+y")), 2, 3);
  grid->addWidget(homeButton(), 2, 4);
  grid->addWidget(jogButton(QStringLiteral("▶"), QStringLiteral("-y")), 2, 5);
  grid->addWidget(signLabel(QStringLiteral("−")), 2, 6);

  grid->addWidget(jogButton(QStringLiteral("◣"), QStringLiteral("-x+y")), 3, 3);
  grid->addWidget(jogButton(QStringLiteral("▼"), QStringLiteral("-x")), 3, 4);
  grid->addWidget(jogButton(QStringLiteral("◢"), QStringLiteral("-x-y")), 3, 5);
  grid->addWidget(signLabel(QStringLiteral("−")), 3, 6, Qt::AlignLeft | Qt::AlignVCenter);

  // The Y goes OUTSIDE the pad. In the middle it would be unclear whether it
  // names the horizontal or the vertical arrows, and that cell belongs to
  // HOME anyway. It sits on the side of the row away from the Z column, as
  // the X sits on top of its own: the sign beside each button says which way
  // grows.
  auto * axis_y = label(QStringLiteral("Y"), 1);
  axis_y->setContentsMargins(4, 0, 0, 0);
  grid->addWidget(axis_y, 2, 7);

  addRotations(grid);
  return w;
}

QPushButton * MotionTab::homeButton()
{
  // The middle of the pad, the only spot on it with no direction of its own:
  // from the middle one goes nowhere, one RETURNS. That is what bCNC does
  // with the same cell.
  //
  // ROUND on purpose. The eight around it are square and send a step; this
  // one sends a whole move to the origin, and telling it apart without
  // reading avoids pressing it in the belief of advancing a millimetre. No
  // autoRepeat for the same reason: holding it down means nothing.
  //
  // The same HOME as the block below, not another one: the origin depends on
  // the chosen space -- in absolute it is the joint zeros, in a relative
  // space it is its origin -- and that decision lives in input_router, not
  // here.
  home_pad_ = new QPushButton(QStringLiteral("⌂"));
  home_pad_->setFixedSize(kButtonSide, kButtonSide);
  home_pad_->setStyleSheet(QStringLiteral(
      "QPushButton { border-radius: %1px; border: 1px solid #b0b0b0;"
      " background: #f2f2f2; font-size: 15pt; }"
      "QPushButton:hover { background: #e6e6e6; }"
      "QPushButton:pressed { background: #d8d8d8; }").arg(kButtonSide / 2));
  connect(home_pad_, &QPushButton::clicked, this, [this]() {
      bridge_->request(QStringLiteral("home"));
    });
  return home_pad_;
}

void MotionTab::addRotations(QGridLayout * grid)
{
  // Stacked, to the right of the pad. In a row underneath they would take a
  // whole height of the module for three pairs of buttons while the spare
  // width beside the pad stayed empty. In a column they fit in that gap and
  // the jog gets shorter, which is what a side bar is short of.
  //
  // The rule separates the two spaces. Without it, six buttons in a row read
  // as a single block, and they are not: on the left the tip moves, on the
  // right it turns.
  //
  // The same rule that separates the rest of the window, not one of its own.
  // It is a separator, not a border: in black it would weigh more than the
  // buttons it separates and become the first thing looked at in the module.
  auto * gap_left = new QLabel();
  gap_left->setFixedWidth(11);
  grid->addWidget(gap_left, 2, 8);
  grid->addWidget(vRule(), 0, 9, 4, 1);
  auto * gap_right = new QLabel();
  gap_right->setFixedWidth(11);
  grid->addWidget(gap_right, 2, 10);

  const char * const turns[3] = {"rx", "ry", "rz"};
  for (int i = 0; i < 3; ++i) {
    auto * mark = new QLabel(QString::fromLatin1(turns[i]).toUpper());
    QFont f;
    f.setBold(true);
    mark->setFont(f);
    // To the RIGHT of its cell, so the three letters end where the buttons
    // begin and the plus and minus columns stay plumb.
    mark->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    mark->setStyleSheet(QStringLiteral("color: %1;")
      .arg(QString::fromLatin1(kAxisColor[i])));
    grid->addWidget(mark, i + 1, 11);
    grid->addWidget(jogButton(QStringLiteral("−"),
      QStringLiteral("-") + QString::fromLatin1(turns[i])), i + 1, 12);
    grid->addWidget(jogButton(QStringLiteral("+"),
      QStringLiteral("+") + QString::fromLatin1(turns[i])), i + 1, 13);
  }
}

QString MotionTab::spaceName(int which)
{
  return which == 0 ? T("space_absolute") : T("space_relative").arg(which);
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

  // No taught points here. A taught point lives in route_manager and is
  // picked from a list, so its place is the Routes tab. The `goto` action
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

  // CIRC frozen: from the rest posture the wrist is singular and no arc leaves it.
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

void MotionTab::setRecording(bool active, int steps)
{
  mode_->setRecording(active, steps);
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
  if (!last_tcp_.valid) {
    return;
  }
  // IN THE CHOSEN SPACE, not the base's. What is copied has to be what is
  // read above: if the screen says 0 and the button wrote 344, pressing Go
  // would send the arm 344 mm from where it already is.
  const double xyz[3] = {last_tcp_.x - goal_origin_[0],
    last_tcp_.y - goal_origin_[1], last_tcp_.z - goal_origin_[2]};
  for (int i = 0; i < 3; ++i) {
    goal_pos_[i]->setText(QStringLiteral("%1").arg(xyz[i], 0, 'f', 1));
  }
  const double rpy[3] = {last_tcp_.rx, last_tcp_.ry, last_tcp_.rz};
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

QPushButton * MotionTab::jointButton(const QString & label,
  const QString & axis)
{
  auto * b = jogButton(label, axis);
  // Smaller than the pad's: there are six pairs and each has a field beside
  // it. The pad is pressed while looking at the arm and needs a big target;
  // these are pressed while looking at the joint being placed.
  b->setFixedSize(24, 24);
  return b;
}

QWidget * MotionTab::buildJoints()
{
  // This is NOT a luxury. Against a joint limit inverse kinematics has no
  // neighbouring solution, every Cartesian increment is rejected and the arm
  // looks frozen for no visible reason. Getting out of there takes a joint
  // move, and this is the only way to ask for one from the screen.
  //
  // One row per triad, and inside it the three groups STUCK to their label:
  // the spare room goes to a stretch at the end, where it separates nothing
  // that belongs together.
  auto * w = new QWidget();
  auto * col = new QVBoxLayout(w);
  col->setContentsMargins(0, 0, 0, 0);
  col->setSpacing(4);

  // Three per row and CENTRED, with the angle field beside its buttons. The
  // buttons move one step; the field says WHERE to go, which is what is
  // needed when the number is known -- a posture from a drawing, a maker's
  // zero -- and counting it in increments would be doing the subtraction by
  // hand.
  for (int triad = 0; triad < 2; ++triad) {
    auto * row = new QHBoxLayout();
    row->setSpacing(4);
    row->addStretch(1);
    for (int k = 0; k < 3; ++k) {
      const int i = triad * 3 + k + 1;
      const QString axis = QStringLiteral("j%1").arg(i);
      if (k > 0) {
        row->addWidget(vRule());
      }
      auto * label = new QLabel(QStringLiteral("J%1").arg(i));
      label->setStyleSheet(QStringLiteral("color: #444; font-weight: bold;"));
      row->addWidget(label);
      // The order is + field -, with the angle BETWEEN its two buttons: the
      // three move the same joint, and the field between them groups them
      // by itself with no need for a frame.
      row->addWidget(jointButton(QStringLiteral("+"), QStringLiteral("+") + axis));

      auto * field = new QLineEdit();
      field->setFixedWidth(48);
      field->setAlignment(Qt::AlignRight);
      field->setPlaceholderText(units().name());
      joint_fields_.push_back(field);
      field->setToolTip(T("joint_help"));
      // On Enter. There is no button: one more per joint would be six buttons
      // saying nothing the key does not already say. And the field is
      // cleared afterwards, so a stale number does not pass for the joint's
      // current position.
      connect(field, &QLineEdit::returnPressed, this, [this, field, i]() {
          const QString v = field->text().trimmed();
          if (v.isEmpty()) {
            return;
          }
          bool ok = false;
          const double parsed = v.toDouble(&ok);
          if (!ok) {
            return;
          }
          bridge_->request(QStringLiteral("joint"),
            QStringLiteral("j%1:%2").arg(i).arg(units().toDegrees(parsed)));
          field->clear();
        });
      row->addWidget(field);
      row->addWidget(jointButton(QStringLiteral("−"), QStringLiteral("-") + axis));
    }
    row->addStretch(1);
    col->addLayout(row);
  }
  return w;
}

void MotionTab::sendStep()
{
  bridge_->request(QStringLiteral("set_jog_step"),
    QStringLiteral("%1").arg(step_mm_value_));
  // The router speaks degrees, always. The unit is the screen's business.
  bridge_->request(QStringLiteral("set_jog_step"),
    QStringLiteral("deg:%1").arg(step_deg_degrees_));
}

void MotionTab::scaleStep(double factor)
{
  // With a list, multiplying by ten means JUMPING to the listed value closest
  // to the result, not writing the result: the list is the list, and a value
  // not in it cannot be given. At the ends it stays where it is.
  auto skip = [factor](NoWheelCombo * box, const std::vector<double> & list,
      double current) {
      if (list.empty()) {
        return;
      }
      const double wanted = current * factor;
      int best = 0;
      double dist = std::abs(list[0] - wanted);
      for (std::size_t k = 1; k < list.size(); ++k) {
        const double d = std::abs(list[k] - wanted);
        if (d < dist) {
          dist = d;
          best = static_cast<int>(k);
        }
      }
      box->setCurrentIndex(best);
    };
  // ONLY THE LINEAR ONE. Multiplying an angle by ten does not mean the same --
  // from 5 to 50 degrees is half a wrist turn -- and the angular list ends at
  // 90 as well, so x10 would overshoot almost every time. That is why the
  // multipliers sit next to the millimetre step.
  skip(step_mm_, steps_mm_, step_mm_value_);
}

void MotionTab::rebuildSteps()
{
  // The angular list shows in the unit that is set, but the values that
  // define it are ALWAYS degrees: they are machine steps and do not change
  // because the way they are read changes.
  {
    const QSignalBlocker b(step_mm_);
    const double before = step_mm_value_;
    step_mm_->clear();
    for (double v : steps_mm_) {
      step_mm_->addItem(QStringLiteral("%1 mm").arg(v, 0, 'g', 4));
    }
    for (std::size_t k = 0; k < steps_mm_.size(); ++k) {
      if (steps_mm_[k] == before) {
        step_mm_->setCurrentIndex(static_cast<int>(k));
      }
    }
  }
  {
    const QSignalBlocker b(step_deg_);
    const double before = step_deg_degrees_;
    step_deg_->clear();
    for (double v : steps_deg_) {
      step_deg_->addItem(units().format(v) + units().suffix());
    }
    for (std::size_t k = 0; k < steps_deg_.size(); ++k) {
      if (steps_deg_[k] == before) {
        step_deg_->setCurrentIndex(static_cast<int>(k));
      }
    }
  }
}

void MotionTab::setTcp(const TcpReading & tcp)
{
  last_tcp_ = tcp;
  coords_->setTcp(tcp);
}

void MotionTab::setJoints(const JointReadings & joints)
{
  coords_->setJoints(joints);
}

void MotionTab::refresh(const barc_interfaces::msg::SystemState & state)
{
  mode_->refresh(state);
  coords_->refresh(state);
  // The active space's origin, for the take-current button. The reading
  // arrives raw from the base and whoever shows it converts it to the chosen
  // space; copying the number on screen requires the same subtraction here.
  goal_origin_[0] = state.work_origin[0] * 1000.0;
  goal_origin_[1] = state.work_origin[1] * 1000.0;
  goal_origin_[2] = state.work_origin[2] * 1000.0;
  goal_space_ = static_cast<int>(state.active_work_space);
  goal_origin_set_ = state.work_origin_set;

  // THE REFERENCE CHANGE IS CONFIRMED, not assumed. Loading a point REQUESTS
  // its space, and mode_manager decides: if that space has no zero set it
  // rejects it. Announcing the change on request would say something
  // happened that maybe did not, and the fields would keep numbers from
  // another reference with nothing saying so.
  if (requested_space_ >= 0) {
    if (goal_space_ == requested_space_) {
      // AND IF THAT SPACE HAS NO ZERO, it is said here. mode_manager accepts
      // the change anyway -- measured: it leaves active_work_space set and
      // work_origin_set false -- so the reference does change, but the
      // point's figures are measured from an origin that does not exist and
      // `Go` will be rejected downstream. Learning it on load and not on
      // press is the difference between fixing it and not understanding why
      // the arm does not move.
      if (goal_origin_set_) {
        emit notice(0, QStringLiteral("mov_space_set"),
          spaceName(goal_space_), QString());
      } else {
        emit notice(1, QStringLiteral("mov_space_no_zero"),
          spaceName(goal_space_), QString());
      }
      requested_space_ = -1;
      goal_go_->setEnabled(true);
    } else if (++space_waits_ > 20) {
      // A good two seconds at the state rate. Past that it is not late: it is
      // not going to happen.
      emit notice(1, QStringLiteral("mov_space_failed"), requested_point_,
        spaceName(requested_space_));
      requested_space_ = -1;
      // It is enabled again even though nothing changed: the notice already
      // said the fields do not belong to this reference, and leaving the
      // button dead forever would be worse than letting the reader decide.
      goal_go_->setEnabled(true);
    }
  }

}

void MotionTab::retranslate()
{
  mode_->retranslate();
  coords_->retranslate();
  rebuildSteps();
  for (auto * c : joint_fields_) {
    c->setPlaceholderText(units().name());
    c->setToolTip(T("joint_help"));
  }
  unit_->setText(units().name());
  unit_->setToolTip(T("mov_unit_help"));

  g_jog_->setTitle(T("group_jog"));
  g_goals_->setTitle(T("group_goals"));
  e_step_->setText(T("mov_step"));
  home_pad_->setToolTip(T("home_help"));
  goal_ptp_->setText(T("mov_ptp"));
  goal_lin_->setText(T("mov_lin"));
  goal_circ_->setText(T("mov_circ"));
  goal_ptp_->setToolTip(T("mov_path_help"));
  goal_lin_->setToolTip(T("mov_path_help"));
  goal_circ_->setToolTip(T("mov_path_help"));
  for (QWidget * c : {static_cast<QWidget *>(goal_circ_),
      static_cast<QWidget *>(goal_radius_), static_cast<QWidget *>(goal_angle_),
      static_cast<QWidget *>(e_circ_r_), static_cast<QWidget *>(e_circ_a_),
      static_cast<QWidget *>(goal_turn_)})
  {
    c->setToolTip(T("mov_circ_frozen"));
  }
  goal_angle_->setPlaceholderText(units().name());
  goal_radius_->setPlaceholderText(units().name());
  goal_turn_->setText(arc_clockwise_ ? QStringLiteral("CW") : QStringLiteral("CCW"));
  goal_save_->setText(T("mov_add"));
  goal_save_->setToolTip(T("mov_save_help"));
  goal_delete_->setText(T("mov_delete"));
  goal_delete_->setToolTip(T("mov_delete_help"));
  points_->setToolTip(T("mov_points_help"));
  rebuildPoints();
  goal_take_->setText(T("mov_take"));
  goal_take_->setToolTip(T("mov_take_help"));
  goal_go_->setText(T("mov_go"));
  goal_clear_->setText(T("mov_clear"));
  goal_clear_->setToolTip(T("mov_clear_help"));
  // The unit goes as a hint inside the field. It does not fit beside it: the
  // middle column shares its rows with the path and with the points.
  for (auto * c : goal_pos_) {
    c->setPlaceholderText(QStringLiteral("mm"));
    c->setToolTip(T("mov_orientation_help"));
  }
  for (auto * c : goal_ori_) {
    c->setPlaceholderText(units().name());
    c->setToolTip(T("mov_orientation_help"));
  }
  times10_->setToolTip(T("mov_step_help"));
  div10_->setToolTip(T("mov_step_help"));
}

// ----------------------------------------------------------------- EmptyTab
EmptyTab::EmptyTab(const char * title_key)
: title_key_(title_key)
{
  auto * col = new QVBoxLayout(this);
  text_ = new QLabel();
  text_->setAlignment(Qt::AlignCenter);
  text_->setWordWrap(true);
  text_->setStyleSheet(QStringLiteral("color: #888;"));
  col->addStretch(1);
  col->addWidget(text_);
  col->addStretch(2);
  retranslate();
}

void EmptyTab::retranslate()
{
  text_->setText(QStringLiteral("%1\n\n%2")
    .arg(T(title_key_), T("tab_pending")));
}

}  // namespace barc_gui
