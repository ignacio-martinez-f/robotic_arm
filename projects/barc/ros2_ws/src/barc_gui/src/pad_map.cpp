#include "barc_gui/pad_map.hpp"

#include <algorithm>
#include <cmath>

#include <QDateTime>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QTimer>
#include <QVBoxLayout>

#include "barc_gui/texts.hpp"

namespace barc_gui
{

namespace
{

// The drawing is laid out on a fixed canvas and scaled to the widget: the
// left column of labels, the pad in the middle, the right column.
constexpr double kWidth = 1300.0;
constexpr double kHeight = 560.0;
constexpr double kLeftColumn = 310.0;     // left labels end here
constexpr double kRightColumn = 990.0;    // right labels start here
constexpr double kFont = 15.0;

const QColor kAccent(0x2b, 0x6c, 0xb0);
const QColor kStop(0xa4, 0x16, 0x1a);
const QColor kGrey(0x9a, 0x9a, 0x9a);
const QColor kBoundFill(0xe6, 0xee, 0xf7);
const QColor kIdleFill(0xf2, 0xf2, 0xf2);
const QColor kBodyFill(0xfa, 0xfa, 0xfa);
const QColor kBodyLine(0x88, 0x88, 0x88);

// joy's indices on this pad, as gamepad_driver has them (BUTTONS, AXIS_*).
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

// The glap.play p/1 seen from the front, triggers drawn above the body.
const Spot kSpots[] = {
  {"L2", "L2", Shape::Trigger, 360, 20, 160, 36, -1, 38, 8},
  {"L1", "L1", Shape::Bumper, 360, 66, 160, 30, -1, 81, 6},
  {"R2", "R2", Shape::Trigger, 780, 20, 160, 36, +1, 38, 9},
  {"R1", "R1", Shape::Bumper, 780, 66, 160, 30, +1, 81, 7},
  {"SELECT", "−", Shape::Small, 575, 165, 13, 13, -1, 135, 10},
  {"PLAY", "+", Shape::Small, 725, 165, 13, 13, +1, 130, 11},
  {"HOME", "⌂", Shape::Round, 690, 235, 15, 15, +1, 305, 15},
  {"CAPTURE", "", Shape::Square, 610, 235, 11, 11, 0, 0, -1},
  {"STICK_L", "L", Shape::Stick, 440, 200, 50, 50, -1, 200, 13},
  {"STICK_R", "R", Shape::Stick, 775, 330, 50, 50, +1, 345, 14},
  {"PAD_UP", "↑", Shape::Arrow, 535, 302, 14, 14, -1, 280, -1},
  {"PAD_LEFT", "←", Shape::Arrow, 507, 330, 14, 14, -1, 312, -1},
  {"PAD_RIGHT", "→", Shape::Arrow, 563, 330, 14, 14, -1, 344, -1},
  {"PAD_DOWN", "↓", Shape::Arrow, 535, 358, 14, 14, -1, 376, -1},
  {"X", "X", Shape::Round, 870, 160, 19, 19, +1, 165, 3},
  {"Y", "Y", Shape::Round, 830, 200, 19, 19, +1, 200, 4},
  {"A", "A", Shape::Round, 910, 200, 19, 19, +1, 235, 0},
  {"B", "B", Shape::Round, 870, 240, 19, 19, +1, 270, 1},
};

/// Where a label's leader line meets the control: its near edge.
QPointF anchor(const Spot & s)
{
  if (s.shape == Shape::Trigger || s.shape == Shape::Bumper) {
    return QPointF(s.side < 0 ? s.x : s.x + s.w, s.y + s.h / 2.0);
  }
  return QPointF(s.x + s.side * s.w, s.y);
}

}  // namespace

// ---------------------------------------------------------------- canvas
PadCanvas::PadCanvas(QWidget * parent)
: QWidget(parent)
{
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

QSize PadCanvas::sizeHint() const {return QSize(980, 420);}
QSize PadCanvas::minimumSizeHint() const {return QSize(650, 280);}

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
  if (a == QLatin1String("space_next")) {return T("pad_act_space");}
  if (a == QLatin1String("home")) {return T("pad_act_home");}
  if (a == QLatin1String("speed_up")) {return T("pad_act_speed_up");}
  if (a == QLatin1String("speed_down")) {return T("pad_act_speed_down");}
  if (a == QLatin1String("save_point")) {return T("pad_act_save_point");}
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
    return T("pad_act_arm");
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

  QFont font = p.font();
  font.setPixelSize(static_cast<int>(kFont));
  p.setFont(font);
  const QColor text = palette().color(QPalette::WindowText);

  // ---- the body: a rounded slab with two grips.
  // One outline: united, not three shapes drawn over each other.
  QPainterPath slab;
  slab.addRoundedRect(QRectF(330, 110, 640, 290), 70, 70);
  QPainterPath grips;
  grips.addEllipse(QPointF(420, 420), 95, 100);
  grips.addEllipse(QPointF(880, 420), 95, 100);
  const QPainterPath body = slab.united(grips);
  p.setPen(QPen(kBodyLine, 2));
  p.setBrush(kBodyFill);
  p.drawPath(body);
  // The d-pad's cross, under its four arms.
  p.setPen(Qt::NoPen);
  p.setBrush(kIdleFill.darker(105));
  p.drawRoundedRect(QRectF(521, 288, 28, 84), 4, 4);
  p.drawRoundedRect(QRectF(493, 316, 84, 28), 4, 4);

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
          p.drawRoundedRect(r, 10, 10);
          if (amount > 0.0) {
            p.setPen(Qt::NoPen);
            p.setBrush(lit);
            p.drawRoundedRect(QRectF(r.x(), r.y(), r.width() * amount, r.height()), 10, 10);
          }
          p.setPen(amount > 0.5 ? Qt::white : (active ? text : kGrey));
          p.drawText(r, Qt::AlignCenter, QString::fromLatin1(spot.name));
          break;
        }
      case Shape::Stick: {
          p.setBrush(fill);
          p.drawEllipse(QPointF(spot.x, spot.y), spot.w, spot.h);
          // The knob where the stick is: joy reads left and up positive.
          const int ax = control == QLatin1String("STICK_L") ? kAxisLX : kAxisRX;
          const int ay = control == QLatin1String("STICK_L") ? kAxisLY : kAxisRY;
          const QPointF knob(spot.x - axis(ax) * 26.0, spot.y - axis(ay) * 26.0);
          p.setBrush(amount > 0.0 ? lit : (active ? kAccent.lighter(170) : kIdleFill.darker(110)));
          p.setPen(QPen(line, 1.5));
          p.drawEllipse(knob, 20, 20);
          p.setPen(amount > 0.0 ? Qt::white : (active ? text : kGrey));
          p.drawText(QRectF(knob.x() - 20, knob.y() - 20, 40, 40), Qt::AlignCenter,
            QString::fromLatin1(spot.name));
          break;
        }
      case Shape::Square: {
          p.setBrush(kIdleFill);
          p.setPen(QPen(kGrey, 1.2));
          p.drawRoundedRect(QRectF(spot.x - spot.w, spot.y - spot.h, 2 * spot.w, 2 * spot.h), 3, 3);
          break;
        }
      case Shape::Arrow: {
          const QRectF r(spot.x - spot.w, spot.y - spot.h, 2 * spot.w, 2 * spot.h);
          p.setBrush(amount > 0.0 ? lit : fill);
          p.drawRoundedRect(r, 4, 4);
          p.setPen(amount > 0.0 ? Qt::white : (active ? text : kGrey));
          p.drawText(r, Qt::AlignCenter, QString::fromUtf8(spot.name));
          break;
        }
      case Shape::Round:
      case Shape::Small: {
          const QPointF c(spot.x, spot.y);
          p.setBrush(amount > 0.0 ? lit : fill);
          p.drawEllipse(c, spot.w, spot.h);
          p.setPen(amount > 0.0 ? Qt::white : (active ? text : kGrey));
          p.drawText(QRectF(c.x() - spot.w, c.y() - spot.h, 2 * spot.w, 2 * spot.h),
            Qt::AlignCenter, QString::fromUtf8(spot.name));
          break;
        }
    }

    if (spot.side == 0) {
      continue;
    }
    // ---- the label, in its column, with a leader to the control.
    const double lx = spot.side < 0 ? kLeftColumn : kRightColumn;
    const QPointF from(lx + spot.side * -5.0, spot.label_y);
    p.setPen(QPen(active ? kBodyLine : kGrey.lighter(120), 1.0));
    p.drawLine(from, anchor(spot));

    QString name = QString::fromUtf8(spot.name);
    if (spot.shape == Shape::Stick) {
      name = control == QLatin1String("STICK_L") ? QStringLiteral("L") : QStringLiteral("R");
    }
    QString words = what.isEmpty() ? QStringLiteral("—") : what;
    // A stick's click, if it is bound to something.
    if (spot.shape == Shape::Stick) {
      const PadBinding * click = binding(control == QLatin1String("STICK_L") ?
        QStringLiteral("L3") : QStringLiteral("R3"));
      if (click != nullptr && !click->action.isEmpty()) {
        words += QStringLiteral(" · ") + actionText(*click);
      }
    }
    QFont bold = font;
    bold.setBold(true);
    const QFontMetricsF mb(bold);
    const QFontMetricsF mn(font);
    const double name_w = mb.horizontalAdvance(name + QStringLiteral("  "));
    const double words_w = mn.horizontalAdvance(words);
    const double y = spot.label_y + kFont * 0.35;
    double x = spot.side < 0 ? lx - name_w - words_w - 10.0 : lx + 5.0;
    p.setFont(bold);
    p.setPen(active ? (is_stop ? kStop : text) : kGrey);
    p.drawText(QPointF(x, y), name);
    p.setFont(font);
    p.drawText(QPointF(x + name_w, y), words);
  }
}

// ---------------------------------------------------------------- window
PadMap::PadMap(QWidget * parent)
: QDialog(parent)
{
  setModal(false);
  header_ = new QLabel(this);
  header_->setTextFormat(Qt::RichText);
  header_->setWordWrap(true);
  canvas_ = new PadCanvas(this);
  note_ = new QLabel(this);
  note_->setWordWrap(true);
  note_->setStyleSheet(QStringLiteral("color: #666;"));

  auto * layout = new QVBoxLayout(this);
  layout->addWidget(header_);
  layout->addWidget(canvas_, 1);
  layout->addWidget(note_);

  // The countdown and the pad going away are seen without a message: twice
  // a second is enough for a number of seconds.
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, [this]() {refresh();});
  timer_->start(500);

  axis_live_ = QVector<bool>(8, false);
  resize(1000, 520);
  retranslate();
}

void PadMap::retranslate()
{
  setWindowTitle(T("padmap_title"));
  note_->setText(T("padmap_note"));
  refresh();
  canvas_->update();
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
    return;
  }

  QString profile = pad_.profile;
  if (profile == QLatin1String("idle")) {profile = T("mode_idle");}
  if (profile == QLatin1String("teach")) {profile = T("mode_teach");}
  if (profile == QLatin1String("auto")) {profile = T("mode_auto");}
  if (profile == QLatin1String("estop")) {profile = T("mode_estop");}
  if (profile == QLatin1String("alarm")) {profile = T("mode_alarm");}

  QStringList state;
  state << T("padmap_profile").arg(profile.toHtmlEscaped());
  state << (pad_.armed ?
    T("padmap_armed").arg(static_cast<int>(std::ceil(pad_.disarm_in))) :
    T("padmap_disarmed"));
  state << T("padmap_speed").arg(QString::number(pad_.speed, 'g', 3));
  state << (pad_.space == 1 ? T("padmap_space_joint") : T("padmap_space_cart"));
  parts << state.join(QStringLiteral(" &nbsp;·&nbsp; "));
  header_->setText(parts.join(QStringLiteral("<br>")));
}

}  // namespace barc_gui
