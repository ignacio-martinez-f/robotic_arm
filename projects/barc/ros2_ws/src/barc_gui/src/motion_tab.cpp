// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// MotionTab: constructor, state refresh and retranslation. The jog pad, joints
// and steps are in motion_tab_jog.cpp; the goals and saved points in
// motion_tab_goals.cpp.

#include "barc_gui/motion_tab.hpp"

#include <cmath>

#include <QComboBox>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QVBoxLayout>
#include <QWidget>

#include "barc_gui/mode_panel.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/separators.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/units.hpp"
#include "barc_gui/coordinates_panel.hpp"

namespace barc_gui
{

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
  // NO FRAME SELECTOR. It would ask to choose between the base frame
  // (`base_link`) and the tip frame (`tcp`) as if they were two different
  // places to work from, when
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
  // by far more than that. Inverse kinematics will solve that 0.01 without
  // complaint and the arm will not move, or something else will; offering it
  // is a screen that lies.
  //
  // The lists are PARAMETERS of the bridge (jog_steps_mm, jog_steps_deg), not
  // constants: they follow from the driver's microstepping, which is an
  // assumption, so they can change without touching code. The per-joint
  // estimate of how far one microstep moves the tip is in
  // docs/en/packages/barc_description.md.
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

void MotionTab::setRecording(bool active, int steps)
{
  mode_->setRecording(active, steps);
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

}  // namespace barc_gui
