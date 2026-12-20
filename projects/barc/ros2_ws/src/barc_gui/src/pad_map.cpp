// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#include "barc_gui/pad_map.hpp"

#include <algorithm>
#include <cmath>

#include <QDateTime>
#include <QEvent>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include "barc_gui/texts.hpp"

namespace barc_gui
{

namespace
{

// The drawing is laid out on a fixed canvas and scaled to the widget: the
// left column of labels, the pad in the middle, the right column. The pad is
// small and the words large on purpose: the box is read from where the arm
// is being watched, and what matters in it is what each control does.
constexpr double kWidth = 1034.0;
// The left column is the wider one: the longest label, the emergency stop,
// is on that side. Everything below is laid out from this offset.
constexpr double kShift = 34.0;
constexpr double kHeight = 412.0;
constexpr double kLeftColumn = 246.0;     // left labels end here
constexpr double kRightColumn = 754.0;    // right labels start here
constexpr double kFont = 23.0;            // the labels
// How opaque the box's background is. The box sits on the 3D view, and at
// six tenths the arm behind it is seen through it; the words and the
// drawing stay fully opaque.
constexpr double kBoxOpacity = 0.6;
constexpr double kNameFont = 14.0;        // what is written on a control

const QColor kAccent(0x2b, 0x6c, 0xb0);
const QColor kStop(0xa4, 0x16, 0x1a);
const QColor kGrey(0x9a, 0x9a, 0x9a);
const QColor kBoundFill(0xe6, 0xee, 0xf7);
const QColor kIdleFill(0xf2, 0xf2, 0xf2);
const QColor kBodyFill(0xfa, 0xfa, 0xfa);
const QColor kBodyLine(0x88, 0x88, 0x88);

// The indices in the canonical order: gamepad_driver reads every pad through
// its layout (barc_gamepad_driver/layouts.py) and republishes it in this order
// on /gamepad_driver/joy, so this file never knows which pad is plugged in.
constexpr int kAxisLX = 0, kAxisLY = 1, kAxisRX = 2, kAxisRY = 3;
constexpr int kAxisR2 = 4, kAxisL2 = 5, kAxisPadX = 6, kAxisPadY = 7;

enum class Shape {Round, Small, Square, Stick, Trigger, Bumper, Arrow};

/// One control: where it is, how it is drawn, which side its label goes and
/// at what height, and the joy index that lights it up (-1: none).
struct Spot
{
  const char * control;    // as in /controller_bindings
  const char * name;       // what is written on it
  Shape shape;
  double x, y;             // centre; for Trigger and Bumper, the top left corner
  double w, h;             // radius for the round ones
  int side;                // -1 left column, +1 right, 0 no label
  double label_y;
  int button;
};

// An Xbox pad seen from the front, triggers drawn above the body: the left
// stick above the d-pad, the right stick below the four buttons, Y on top
// and A at the bottom.
const Spot kSpots[] = {
  {"L2", "L2", Shape::Trigger, 290, 14, 110, 30, -1, 29, 8},
  {"L1", "L1", Shape::Bumper, 290, 50, 110, 24, -1, 62, 6},
  {"R2", "R2", Shape::Trigger, 600, 14, 110, 30, +1, 29, 9},
  {"R1", "R1", Shape::Bumper, 600, 50, 110, 24, +1, 62, 7},
  {"SELECT", "−", Shape::Small, 452, 160, 11, 11, -1, 130, 10},
  {"PLAY", "+", Shape::Small, 548, 160, 11, 11, +1, 98, 11},
  {"HOME", "⌂", Shape::Round, 500, 122, 13, 13, -1, 96, 15},
  {"CAPTURE", "", Shape::Square, 500, 196, 9, 9, 0, 0, 12},
  {"STICK_L", "L", Shape::Stick, 345, 160, 36, 36, -1, 164, 13},
  {"STICK_R", "R", Shape::Stick, 590, 252, 36, 36, +1, 332, 14},
  {"PAD_UP", "↑", Shape::Arrow, 410, 228, 11, 11, -1, 216, -1},
  {"PAD_LEFT", "←", Shape::Arrow, 387, 251, 11, 11, -1, 251, -1},
  {"PAD_RIGHT", "→", Shape::Arrow, 433, 251, 11, 11, -1, 318, -1},
  {"PAD_DOWN", "↓", Shape::Arrow, 410, 274, 11, 11, -1, 285, -1},
  {"Y", "Y", Shape::Round, 655, 126, 15, 15, +1, 132, 4},
  {"B", "B", Shape::Round, 689, 160, 15, 15, +1, 166, 1},
  {"X", "X", Shape::Round, 621, 160, 15, 15, +1, 234, 3},
  {"A", "A", Shape::Round, 655, 194, 15, 15, +1, 200, 0},
};

// THE LEADERS, ROUTED BY HAND. Each runs from the end of its label to the
// edge of its control in horizontal, vertical and 45-degree stretches, in a
// lane of its own: no two touch and none crosses a control that is not its
// own (test_pad_map checks both), so a line can be followed by eye from a
// word to its key. The rows of the labels (Spot::label_y) are the lanes'
// starts, which is why HOME is labelled on the left and the right column
// reads Y, B, A, X from the top: the order in which their lanes do not cross.
constexpr double kR = 0.70710678;        // cos 45
struct Route
{
  const char * control;
  int n;
  QPointF points[5];
};
const Route kRoutes[] = {
  {"L2", 2, {{251, 29}, {290, 29}}},
  {"L1", 2, {{251, 62}, {290, 62}}},
  {"HOME", 3, {{251, 96}, {474, 96}, {500 - 13 * kR, 122 - 13 * kR}}},
  {"SELECT", 5, {{251, 130}, {275, 130}, {295, 110}, {402, 110},
    {452 - 11 * kR, 160 - 11 * kR}}},
  {"STICK_L", 2, {{251, 164}, {309.22, 164}}},
  {"PAD_UP", 3, {{251, 216}, {387, 216}, {399, 228}}},
  {"PAD_LEFT", 2, {{251, 251}, {376, 251}}},
  {"PAD_DOWN", 3, {{251, 285}, {388, 285}, {399, 274}}},
  {"PAD_RIGHT", 3, {{251, 318}, {433, 318}, {433, 262}}},
  {"R2", 2, {{749, 29}, {710, 29}}},
  {"R1", 2, {{749, 62}, {710, 62}}},
  {"PLAY", 3, {{749, 98}, {548, 98}, {548, 149}}},
  {"Y", 2, {{749, 132}, {668.75, 132}}},
  {"B", 2, {{749, 166}, {702.75, 166}}},
  {"A", 2, {{749, 200}, {668.75, 200}}},
  {"X", 4, {{749, 234}, {650, 234}, {631, 215}, {631, 171.18}}},
  {"STICK_R", 3, {{749, 332}, {670, 332}, {590 + 36 * kR, 252 + 36 * kR}}},
};

QPainterPath leaderPath(const QString & control)
{
  QPainterPath path;
  for (const auto & r : kRoutes) {
    if (control == QLatin1String(r.control)) {
      path.moveTo(r.points[0]);
      for (int i = 1; i < r.n; ++i) {
        path.lineTo(r.points[i]);
      }
    }
  }
  return path;
}

/// What is written on a control, on the drawing and in its label. The spots
/// are drawn the same for every pad; the marks follow the pad, so the map
/// reads like the pad in the hand: on an Xbox pad the small keys are View and
/// Menu, the centre one the Xbox key, and the shoulders LB, RB, LT, RT.
QString glyphFor(const Spot & spot, const QString & layout)
{
  if (layout.startsWith(QLatin1String("xbox"))) {
    static const struct {const char * control; const char * mark;} kXbox[] = {
      {"SELECT", "⧉"}, {"PLAY", "≡"}, {"HOME", "⊗"},
      {"L1", "LB"}, {"R1", "RB"}, {"L2", "LT"}, {"R2", "RT"},
    };
    for (const auto & m : kXbox) {
      if (qstrcmp(spot.control, m.control) == 0) {return QString::fromUtf8(m.mark);}
    }
  }
  return QString::fromUtf8(spot.name);
}

}  // namespace

QVector<PadLeader> padLeaders()
{
  QVector<PadLeader> out;
  for (const auto & r : kRoutes) {
    PadLeader l;
    l.control = QString::fromLatin1(r.control);
    for (int i = 0; i < r.n; ++i) {
      l.path.push_back(r.points[i]);
    }
    for (const auto & spot : kSpots) {
      if (qstrcmp(spot.control, r.control) == 0) {
        l.side = spot.side;
        l.label_y = spot.label_y;
      }
    }
    out.push_back(l);
  }
  return out;
}

QVector<PadControlShape> padControls()
{
  QVector<PadControlShape> out;
  for (const auto & spot : kSpots) {
    PadControlShape c;
    c.control = QString::fromLatin1(spot.control);
    c.round = spot.shape != Shape::Trigger && spot.shape != Shape::Bumper &&
      spot.shape != Shape::Arrow && spot.shape != Shape::Square;
    c.rect = (spot.shape == Shape::Trigger || spot.shape == Shape::Bumper) ?
      QRectF(spot.x, spot.y, spot.w, spot.h) :
      QRectF(spot.x - spot.w, spot.y - spot.h, 2 * spot.w, 2 * spot.h);
    c.labelled = spot.side != 0;
    out.push_back(c);
  }
  return out;
}

QString padArmGlyph(const QString & layout)
{
  for (const auto & spot : kSpots) {
    if (qstrcmp(spot.control, "PLAY") == 0) {
      return glyphFor(spot, layout);
    }
  }
  return QStringLiteral("+");
}

// ---------------------------------------------------------------- canvas
PadCanvas::PadCanvas(QWidget * parent)
: QWidget(parent)
{
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

QSize PadCanvas::sizeHint() const {return QSize(700, 260);}
QSize PadCanvas::minimumSizeHint() const {return QSize(400, 150);}

const PadBinding * PadCanvas::binding(const QString & control) const
{
  for (const auto & b : pad_.bindings) {
    if (b.control == control) {
      return &b;
    }
  }
  return nullptr;
}

bool PadCanvas::jogs() const
{
  // The sticks move the arm where the system allows jogging, which is what
  // these two profiles are for; in the others they are dead.
  return pad_.profile == QLatin1String("idle") || pad_.profile == QLatin1String("teach");
}

QString PadCanvas::actionText(const PadBinding & b) const
{
  const QString & a = b.action;
  const QString & p = pad_.profile;
  // One literal T("...") per key, and not a key built at run time: that is
  // how test_keys sees that every one is in use.
  if (a == QLatin1String("teach_toggle")) {
    return p == QLatin1String("teach") ? T("pad_act_teach_leave") : T("pad_act_teach_enter");
  }
  if (a == QLatin1String("estop")) {
    return p == QLatin1String("estop") ? T("pad_act_rearm") : T("pad_act_estop");
  }
  if (a == QLatin1String("play")) {
    return p == QLatin1String("auto") ? T("pad_act_resume") : T("pad_act_play");
  }
  if (a == QLatin1String("space_next")) {
    // ONE of the two, the one the press leads to: with both written the
    // label says the same in either space and tells nothing about now.
    return pad_.space == 1 ? T("pad_act_to_cart") : T("pad_act_to_joint");
  }
  if (a == QLatin1String("home")) {return T("pad_act_home");}
  if (a == QLatin1String("speed_up")) {return T("pad_act_speed_up");}
  if (a == QLatin1String("speed_down")) {return T("pad_act_speed_down");}
  if (a == QLatin1String("save_point")) {return T("pad_act_save_point");}
  if (a == QLatin1String("point_save")) {return T("pad_act_save_point");}
  if (a == QLatin1String("point_prev")) {return T("pad_act_point_prev");}
  if (a == QLatin1String("point_next")) {return T("pad_act_point_next");}
  if (a == QLatin1String("point_go")) {return T("pad_act_point_go");}
  if (a == QLatin1String("tool")) {return T("pad_act_tool");}
  // The teach profile: the same gestures, on the routine being taught.
  if (a == QLatin1String("teach_tool")) {return T("pad_act_tool");}
  if (a == QLatin1String("teach_save")) {return T("pad_act_save_point");}
  if (a == QLatin1String("teach_goto")) {return T("pad_act_point_go");}
  if (a == QLatin1String("teach_cursor_prev")) {return T("pad_act_step_prev");}
  if (a == QLatin1String("teach_cursor_next")) {return T("pad_act_step_next");}
  if (a == QLatin1String("set_zero")) {return T("pad_act_set_zero");}
  if (a == QLatin1String("work_space_prev")) {return T("pad_act_space_prev");}
  if (a == QLatin1String("work_space_next")) {return T("pad_act_space_next");}
  if (a == QLatin1String("pause")) {return T("pad_act_pause");}
  if (a == QLatin1String("stop")) {return T("pad_act_stop");}
  if (a == QLatin1String("clear_alarm")) {return T("pad_act_clear_alarm");}
  if (a == QLatin1String("frame_next")) {return T("pad_act_frame");}
  // An action this map does not know: the pad's own words for it.
  return b.label.isEmpty() ? a : b.label;
}

QString PadCanvas::textFor(const QString & control) const
{
  const bool joint = pad_.space == 1;     // JogStep.SPACE_JOINT
  const PadBinding * b = binding(control);
  if (b != nullptr && !b->action.isEmpty()) {
    return actionText(*b);
  }
  // Reported, not bound: the arming button and the jog controls, whose
  // meaning depends on the space.
  if (b != nullptr && control == QLatin1String("PLAY")) {
    // Like every label here: what the press does NOW, one thing and not
    // the pair it toggles between.
    return pad_.armed ? T("pad_act_disarm") : T("pad_act_arm");
  }
  if (control == QLatin1String("STICK_L")) {
    return joint ? QStringLiteral("J1 ←→   J2 ↑↓")
                 : QStringLiteral("X ↑↓   Y ←→");
  }
  if (control == QLatin1String("STICK_R")) {
    return joint ? QStringLiteral("J4 ←→   J5 ↑↓")
                 : QStringLiteral("RX ←→   RY ↑↓");
  }
  if (control == QLatin1String("L2")) {return joint ? QStringLiteral("+J3") : QStringLiteral("+Z");}
  if (control == QLatin1String("R2")) {return joint ? QStringLiteral("−J3") : QStringLiteral("−Z");}
  if (control == QLatin1String("L1")) {return joint ? QStringLiteral("−J6") : QStringLiteral("−RZ");}
  if (control == QLatin1String("R1")) {return joint ? QStringLiteral("+J6") : QStringLiteral("+RZ");}
  return QString();
}

bool PadCanvas::pressed(int button) const
{
  return live_ && button >= 0 && button < input_.buttons.size() && input_.buttons[button] != 0;
}

float PadCanvas::axis(int index) const
{
  return (live_ && index < input_.axes.size()) ? input_.axes[index] : 0.0f;
}

void PadCanvas::paintEvent(QPaintEvent *)
{
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  const double s = std::min(width() / kWidth, height() / kHeight);
  p.translate((width() - kWidth * s) / 2.0, (height() - kHeight * s) / 2.0);
  p.scale(s, s);
  p.translate(kShift, 0.0);

  QFont font = p.font();
  font.setPixelSize(static_cast<int>(kFont));
  QFont small = font;
  small.setPixelSize(static_cast<int>(kNameFont));
  p.setFont(small);
  const QColor text = palette().color(QPalette::WindowText);
  // WITH NO PAD, THE NAMES AND THE LEADERS STAY DARK. Everything grey on a
  // translucent box is a drawing nobody can read; the names of the controls
  // and the lines to their labels in black keep the pad legible, and the
  // fills and the words stay grey, so it still does not look connected.
  // With a pad, grey is for the control that does nothing in this profile.
  const QColor name_off = live_ ? kGrey : text;
  // The leaders black, always: they are what the eye follows from a word to
  // its key, and grey ones were lost against the body's outline.
  const QColor leader = text;

  // ---- the body: a rounded slab with two grips.
  // One outline: united, not three shapes drawn over each other.
  QPainterPath slab;
  slab.addRoundedRect(QRectF(262, 86, 476, 214), 60, 60);
  QPainterPath grips;
  // As wide as fits inside the slab: each grip's outer edge is the slab's
  // (262 and 738), so the outline has no bulge where the two meet.
  grips.addEllipse(QPointF(322, 300), 60, 66);
  grips.addEllipse(QPointF(678, 300), 60, 66);
  // A square over the centre of each grip, as wide as the grip and up to
  // its top. The slab's round corner and the grip's round shoulder curve
  // away from each other and leave a notch on each side; the square fills
  // it, so the outline runs straight down from the slab into the grip.
  // United one after the other, never added to the grips' path: two shapes
  // that overlap inside ONE path cancel out where they do, and the notch
  // would come back as a hole.
  QPainterPath squares;
  squares.addRect(QRectF(262, 234, 120, 66));
  squares.addRect(QRectF(618, 234, 120, 66));
  const QPainterPath body = slab.united(grips).united(squares);
  p.setPen(QPen(kBodyLine, 2));
  p.setBrush(kBodyFill);
  p.drawPath(body);
  // The d-pad's cross, under its four arms.
  p.setPen(Qt::NoPen);
  p.setBrush(kIdleFill.darker(105));
  p.drawRoundedRect(QRectF(399, 217, 22, 68), 4, 4);
  p.drawRoundedRect(QRectF(376, 240, 68, 22), 4, 4);

  // THE LEADERS FIRST, under the controls, along their lanes (kRoutes):
  // black and thick enough to follow, and drawn first so a control is never struck
  // through even where a lane passes close to it.
  p.setBrush(Qt::NoBrush);
  for (const auto & spot : kSpots) {
    if (spot.side == 0 || textFor(QString::fromLatin1(spot.control)).isEmpty()) {
      continue;
    }
    p.setPen(QPen(leader, 3.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPath(leaderPath(QString::fromLatin1(spot.control)));
  }

  const float pad_x = axis(kAxisPadX);
  const float pad_y = axis(kAxisPadY);

  for (const auto & spot : kSpots) {
    const QString control = QString::fromLatin1(spot.control);
    const QString what = textFor(control);
    const PadBinding * b = binding(control);
    const bool is_stop = b != nullptr && b->action == QLatin1String("estop");
    const bool jog_control = b == nullptr || b->action.isEmpty();
    // Bound: does something now. A jog control does something only where
    // the sticks jog.
    const bool active = live_ && !what.isEmpty() &&
      (!jog_control || control == QLatin1String("PLAY") || jogs());

    // How far it is pressed, 0..1.
    double amount = pressed(spot.button) ? 1.0 : 0.0;
    if (spot.shape == Shape::Trigger) {
      // At rest +1, fully pressed -1. One not yet seen moving comes as at
      // rest (PadMap); with no pad, axis() is 0 and live_ is false anyway.
      if (live_) {
        const float raw = axis(control == QLatin1String("L2") ? kAxisL2 : kAxisR2);
        amount = std::max(amount, std::clamp((1.0 - raw) / 2.0, 0.0, 1.0));
      }
    } else if (spot.shape == Shape::Arrow) {
      if (control == QLatin1String("PAD_UP")) {amount = pad_y > 0.5f ? 1.0 : 0.0;}
      if (control == QLatin1String("PAD_DOWN")) {amount = pad_y < -0.5f ? 1.0 : 0.0;}
      if (control == QLatin1String("PAD_LEFT")) {amount = pad_x > 0.5f ? 1.0 : 0.0;}
      if (control == QLatin1String("PAD_RIGHT")) {amount = pad_x < -0.5f ? 1.0 : 0.0;}
    }

    const QColor line = !active ? kGrey : (is_stop ? kStop : kAccent);
    const QColor fill = active ? kBoundFill : kIdleFill;
    const QColor lit = is_stop ? kStop : kAccent;
    p.setPen(QPen(line, active ? 2.0 : 1.2));

    switch (spot.shape) {
      case Shape::Trigger:
      case Shape::Bumper: {
          const QRectF r(spot.x, spot.y, spot.w, spot.h);
          p.setBrush(fill);
          p.drawRoundedRect(r, 8, 8);
          if (amount > 0.0) {
            p.setPen(Qt::NoPen);
            p.setBrush(lit);
            p.drawRoundedRect(QRectF(r.x(), r.y(), r.width() * amount, r.height()), 8, 8);
          }
          p.setPen(amount > 0.5 ? Qt::white : (active ? text : name_off));
          p.drawText(r, Qt::AlignCenter, glyphFor(spot, pad_.layout));
          break;
        }
      case Shape::Stick: {
          p.setBrush(fill);
          p.drawEllipse(QPointF(spot.x, spot.y), spot.w, spot.h);
          // The knob where the stick is: joy reads left and up positive.
          const int ax = control == QLatin1String("STICK_L") ? kAxisLX : kAxisRX;
          const int ay = control == QLatin1String("STICK_L") ? kAxisLY : kAxisRY;
          const QPointF knob(spot.x - axis(ax) * 18.0, spot.y - axis(ay) * 18.0);
          p.setBrush(amount > 0.0 ? lit : (active ? kAccent.lighter(170) : kIdleFill.darker(110)));
          p.setPen(QPen(line, 1.5));
          p.drawEllipse(knob, 16, 16);
          p.setPen(amount > 0.0 ? Qt::white : (active ? text : name_off));
          p.drawText(QRectF(knob.x() - 16, knob.y() - 16, 32, 32), Qt::AlignCenter,
            QString::fromLatin1(spot.name));
          break;
        }
      case Shape::Square: {
          // Bound to nothing, but lit when pressed: it shows the key reaches
          // the system.
          p.setBrush(amount > 0.0 ? kAccent : kIdleFill);
          p.setPen(QPen(kGrey, 1.2));
          p.drawRoundedRect(QRectF(spot.x - spot.w, spot.y - spot.h, 2 * spot.w, 2 * spot.h), 3, 3);
          break;
        }
      case Shape::Arrow: {
          const QRectF r(spot.x - spot.w, spot.y - spot.h, 2 * spot.w, 2 * spot.h);
          p.setBrush(amount > 0.0 ? lit : fill);
          p.drawRoundedRect(r, 4, 4);
          p.setPen(amount > 0.0 ? Qt::white : (active ? text : name_off));
          p.drawText(r, Qt::AlignCenter, QString::fromUtf8(spot.name));
          break;
        }
      case Shape::Round:
      case Shape::Small: {
          const QPointF c(spot.x, spot.y);
          p.setBrush(amount > 0.0 ? lit : fill);
          p.drawEllipse(c, spot.w, spot.h);
          p.setPen(amount > 0.0 ? Qt::white : (active ? text : name_off));
          p.drawText(QRectF(c.x() - spot.w, c.y() - spot.h, 2 * spot.w, 2 * spot.h),
            Qt::AlignCenter, glyphFor(spot, pad_.layout));
          break;
        }
    }

    // A LABEL ONLY FOR WHAT DOES SOMETHING NOW. A control with no function
    // in this profile is drawn grey and says nothing: a column of dashes is
    // noise around the few lines that matter.
    if (spot.side == 0 || what.isEmpty()) {
      continue;
    }
    // ---- the label, in its column, with a leader to the control.
    const double lx = spot.side < 0 ? kLeftColumn : kRightColumn;

    QString name = glyphFor(spot, pad_.layout);
    if (spot.shape == Shape::Stick) {
      name = control == QLatin1String("STICK_L") ? QStringLiteral("L") : QStringLiteral("R");
    }
    QString words = what;
    QFont bold = font;
    bold.setBold(true);
    const QFontMetricsF mb(bold);
    const QFontMetricsF mn(font);
    const double name_w = mb.horizontalAdvance(name + QStringLiteral("  "));
    const double words_w = mn.horizontalAdvance(words);
    const double y = spot.label_y + kFont * 0.35;
    double x = spot.side < 0 ? lx - name_w - words_w - 10.0 : lx + 5.0;
    p.setFont(bold);
    p.setPen(active ? (is_stop ? kStop : text) : name_off);
    p.drawText(QPointF(x, y), name);
    p.setFont(font);
    p.setPen(active ? (is_stop ? kStop : text) : kGrey);
    p.drawText(QPointF(x + name_w, y), words);
    p.setFont(small);
  }

  // THE STICKS' CLICKS AND THE PAIRS ("L3", "R3", "L3+R3") are written under
  // the pad, side by side in one line: a click has no place of its own on
  // the drawing -- the stick's label is taken by what the stick jogs -- and
  // a pair has none at all.
  QFont bold = font;
  bold.setBold(true);
  const QFontMetricsF mb(bold);
  const QFontMetricsF mn(font);
  struct Under {QString name; QString words; double name_w; double width;};
  QVector<Under> under;
  const double gap = 34.0;
  double total = 0.0;
  for (const auto & b : pad_.bindings) {
    const bool click = b.control == QLatin1String("L3") || b.control == QLatin1String("R3");
    if ((!click && !b.control.contains(QLatin1Char('+'))) || b.action.isEmpty()) {
      continue;
    }
    Under u;
    u.name = QString(b.control).replace(QLatin1Char('+'), QStringLiteral(" + "))
      + QStringLiteral("  ");
    u.words = actionText(b);
    u.name_w = mb.horizontalAdvance(u.name);
    u.width = u.name_w + mn.horizontalAdvance(u.words);
    total += u.width + (under.isEmpty() ? 0.0 : gap);
    under.push_back(u);
  }
  double x = 500.0 - total / 2.0;
  const double under_y = 398.0;
  for (const auto & u : under) {
    p.setPen(live_ ? text : name_off);
    p.setFont(bold);
    p.drawText(QPointF(x, under_y), u.name);
    p.setFont(font);
    p.setPen(live_ ? text : kGrey);
    p.drawText(QPointF(x + u.name_w, under_y), u.words);
    x += u.width + gap;
  }
}

// ---------------------------------------------------------------- window
PadMap::PadMap(QWidget * parent)
: QFrame(parent, Qt::Tool | Qt::FramelessWindowHint)
{
  // It shows without taking the keyboard: P, Space and M of the main window
  // keep working with the map open.
  setAttribute(Qt::WA_ShowWithoutActivating);
  setFocusPolicy(Qt::NoFocus);
  // The background is painted here (paintEvent), translucent: the window
  // itself has none.
  setAttribute(Qt::WA_TranslucentBackground);
  setFrameShape(QFrame::NoFrame);

  header_ = new QLabel(this);
  header_->setTextFormat(Qt::RichText);
  header_->setWordWrap(true);
  header_->setAlignment(Qt::AlignHCenter | Qt::AlignVCenter);
  auto * close = new QToolButton(this);
  close->setText(QStringLiteral("×"));
  close->setAutoRaise(true);
  close->setFocusPolicy(Qt::NoFocus);
  connect(close, &QToolButton::clicked, this, [this]() {hide(); emit closed();});
  canvas_ = new PadCanvas(this);

  auto * top = new QHBoxLayout();
  // As wide as the close button, on the other side: the header is centred
  // on the box and not on what the button leaves.
  top->addSpacing(close->sizeHint().width());
  top->addWidget(header_, 1);
  top->addWidget(close, 0, Qt::AlignTop);
  auto * layout = new QVBoxLayout(this);
  layout->setContentsMargins(8, 6, 8, 6);
  layout->setSpacing(4);
  layout->addLayout(top);
  layout->addWidget(canvas_, 1);

  // The countdown and the pad going away are seen without a message: twice
  // a second is enough for a number of seconds.
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, [this]() {refresh();});
  timer_->start(500);

  axis_live_ = QVector<bool>(8, false);
  retranslate();
}

void PadMap::retranslate()
{
  setWindowTitle(T("padmap_title"));
  refresh();
  canvas_->update();
}

void PadMap::anchorTo(QWidget * view)
{
  view_ = view;
  // The view moves with its window and is resized with it and with the
  // splitter beside it: the box follows all three.
  view_->installEventFilter(this);
  view_->window()->installEventFilter(this);
  place();
}

bool PadMap::eventFilter(QObject * watched, QEvent * event)
{
  const auto type = event->type();
  if (type == QEvent::Move || type == QEvent::Resize || type == QEvent::Show ||
    type == QEvent::WindowStateChange)
  {
    place();
  }
  return QFrame::eventFilter(watched, event);
}

void PadMap::paintEvent(QPaintEvent *)
{
  QPainter p(this);
  QColor back = palette().color(QPalette::Window);
  back.setAlphaF(kBoxOpacity);
  p.setPen(QPen(kBodyLine, 1));
  p.setBrush(back);
  p.drawRect(QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5));
}

void PadMap::showEvent(QShowEvent * event)
{
  QFrame::showEvent(event);
  place();
}

void PadMap::place()
{
  if (view_ == nullptr || !view_->isVisible()) {
    return;
  }
  // Six tenths of the view, between a width where the words can still be
  // read and one that does not hide the arm.
  const int margin = 8;
  const int width = std::clamp(view_->width() * 6 / 10, 560, 860);
  const auto m = layout()->contentsMargins();
  const int inner = width - m.left() - m.right() - 2 * frameWidth();
  canvas_->setFixedSize(inner, static_cast<int>(inner * kHeight / kWidth));
  setFixedWidth(width);
  adjustSize();
  const QPoint corner = view_->mapToGlobal(QPoint(view_->width(), 0));
  move(corner.x() - width - margin, corner.y() + margin);
}

void PadMap::setPad(barc_gui::PadState pad)
{
  pad_ = pad;
  canvas_->setPad(pad);
  refresh();
}

void PadMap::setInput(barc_gui::PadInput input)
{
  const qint64 now = QDateTime::currentMSecsSinceEpoch();
  if (input_at_ < 0 || now - input_at_ > 1000) {
    // A pad that comes back is a new connection: every axis is dead again.
    axis_live_.fill(false);
  }
  input_at_ = now;
  if (axis_live_.size() < input.axes.size()) {
    axis_live_.resize(input.axes.size());
  }
  for (int i = 0; i < input.axes.size(); ++i) {
    const float v = std::fabs(input.axes[i]);
    if (!axis_live_[i] && v > 1e-3f && v < 0.99f) {
      axis_live_[i] = true;
    }
    // The d-pad reports exact -1, 0, +1 and nothing made up: it is always
    // believed. A dead axis reads as at rest: centre for a stick, +1 for a
    // trigger.
    if (!axis_live_[i] && i != kAxisPadX && i != kAxisPadY) {
      input.axes[i] = (i == kAxisL2 || i == kAxisR2) ? 1.0f : 0.0f;
    }
  }
  canvas_->setInput(input);
  refresh();
}

void PadMap::setNodes(barc_gui::NodeReadings nodes)
{
  bool alive = false;
  for (const auto & n : nodes) {
    if (n.name == QLatin1String("gamepad_driver")) {
      alive = n.alive;
    }
  }
  if (alive != driver_alive_) {
    driver_alive_ = alive;
    refresh();
  }
}

void PadMap::refresh()
{
  const qint64 now = QDateTime::currentMSecsSinceEpoch();
  const bool signal = input_at_ >= 0 && now - input_at_ < 1500;
  canvas_->setLive(driver_alive_ && signal);

  QStringList parts;
  if (!driver_alive_) {
    parts << T("padmap_driver_off");
  } else if (!signal) {
    parts << T("padmap_no_signal");
  }
  if (!pad_.received) {
    if (driver_alive_) {
      parts << T("padmap_waiting");
    }
    header_->setText(parts.join(QStringLiteral("<br>")));
    adjustSize();
    return;
  }

  QString profile = pad_.profile;
  if (profile == QLatin1String("idle")) {profile = T("mode_idle");}
  if (profile == QLatin1String("teach")) {profile = T("mode_teach");}
  if (profile == QLatin1String("auto")) {profile = T("mode_auto");}
  if (profile == QLatin1String("estop")) {profile = T("mode_estop");}
  if (profile == QLatin1String("alarm")) {profile = T("mode_alarm");}

  QStringList state;
  if (!pad_.pad.isEmpty()) {
    state << T("padmap_pad").arg(pad_.pad.toHtmlEscaped());
  }
  state << T("padmap_profile").arg(profile.toHtmlEscaped());
  state << (pad_.armed ?
    T("padmap_armed").arg(static_cast<int>(std::ceil(pad_.disarm_in))) :
    T("padmap_disarmed").arg(padArmGlyph(pad_.layout)));
  state << T("padmap_speed").arg(QString::number(pad_.speed, 'g', 3));
  state << (pad_.space == 1 ? T("padmap_space_joint") : T("padmap_space_cart"));
  parts << state.join(QStringLiteral(" &nbsp;·&nbsp; "));
  header_->setText(parts.join(QStringLiteral("<br>")));
  adjustSize();
}

}  // namespace barc_gui
