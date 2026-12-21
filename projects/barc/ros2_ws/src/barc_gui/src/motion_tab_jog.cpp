// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// MotionTab, jog side: the pad, the joint rows and the step lists. The rest of
// the class is in motion_tab.cpp and motion_tab_goals.cpp.

#include "barc_gui/motion_tab.hpp"

#include <cmath>

#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <QWidget>

#include "barc_gui/colors.hpp"
#include "barc_gui/no_wheel_combo.hpp"
#include "barc_gui/separators.hpp"
#include "barc_gui/texts.hpp"
#include "barc_gui/units.hpp"
#include "barc_gui/coordinates_panel.hpp"
#include "barc_gui/mode_panel.hpp"

namespace barc_gui
{

namespace
{
// The pad buttons are square and large: they are pressed while looking at the
// arm, not the screen, and a small button forces a look at where to click.
constexpr int kButtonSide = 34;
}  // namespace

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

}  // namespace barc_gui
