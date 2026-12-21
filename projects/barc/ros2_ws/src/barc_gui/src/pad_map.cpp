// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// PadMap (pad_map.hpp): the box that holds the pad's drawing, its placement
// over the 3D view and the filtering of the live input. The drawing itself is
// PadCanvas, in pad_canvas.cpp.

#include "barc_gui/pad_map.hpp"

#include <algorithm>
#include <cmath>

#include <QColor>
#include <QDateTime>
#include <QEvent>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QObject>
#include <QPaintEvent>
#include <QPainter>
#include <QPalette>
#include <QPen>
#include <QPoint>
#include <QRectF>
#include <QShowEvent>
#include <QString>
#include <QStringList>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>
#include <QVector>
#include <QWidget>

#include "barc_gui/pad_canvas.hpp"
#include "barc_gui/pad_drawing.hpp"
#include "barc_gui/texts.hpp"

namespace barc_gui
{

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
