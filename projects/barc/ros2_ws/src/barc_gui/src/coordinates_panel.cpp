// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// CoordinatesPanel: the tip's six numbers, the joint angles and the work space
// selector of the motion tab. The rest of the tab is in motion_tab*.cpp.

#include "barc_gui/coordinates_panel.hpp"

#include <QComboBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QSignalBlocker>
#include <QVBoxLayout>

#include "barc_gui/colors.hpp"
#include "barc_gui/fonts.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/separators.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/units.hpp"

namespace barc_gui
{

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

  // fromUtf8 AND NOT fromLatin1, for the labels built from literals. The
  // literals are UTF-8, where a character such as the degree sign is TWO
  // bytes; fromLatin1 would paint each byte on its own and show two garbage
  // characters. There is no compile or run-time error: it only shows on
  // screen. The angle unit is written "grad" (see units.cpp), so the tables
  // below are plain ASCII.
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

  // WPOS, the TCP in the chosen space and along its axes, as mode_manager
  // computes it: what is shown here is what a goal is written in.
  // A relative space with no zero has no WPos: dashes, and it is said.
  if (!tcp_.wpos_valid) {
    for (auto * v : value_) {
      v->setText(T("no_data"));
    }
    notice_->setVisible(true);
    return;
  }
  // The first three are millimetres and never change; the last three are
  // angles and come out in the unit that is set. So do the decimals: in
  // radians, one degree is 0.017 and with one decimal it would read as zero.
  const double v[6] = {
    tcp_.wpos.x, tcp_.wpos.y, tcp_.wpos.z,
    units().present(tcp_.wpos.rx), units().present(tcp_.wpos.ry),
    units().present(tcp_.wpos.rz)};
  for (int i = 0; i < 6; ++i) {
    const int dec = (i < 3) ? 1 : units().decimals();
    value_[i]->setText(QStringLiteral("%1").arg(v[i], 0, 'f', dec));
  }
  notice_->setVisible(false);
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
    // In the order of SystemState's numbers, so the index IS the space:
    // the TCP origin, WPos1..3, MPos (which places the flange) and BPos.
    space_->addItem(T("space_absolute"));
    for (int i = 1; i <= 3; ++i) {
      space_->addItem(T("space_relative").arg(i));
    }
    space_->addItem(T("coord_machine"));
    space_->addItem(T("coord_base"));
    space_->setCurrentIndex(chosen < 0 ? 0 : chosen);
  }
  draw();
}

}  // namespace barc_gui
