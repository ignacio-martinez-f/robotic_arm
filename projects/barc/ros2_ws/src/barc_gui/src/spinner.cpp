// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Implements spinner.hpp.

#include "barc_gui/spinner.hpp"

#include <QColor>
#include <QObject>
#include <QPainter>
#include <QPen>
#include <QRectF>

namespace barc_gui
{

Spinner::Spinner(QWidget * parent)
: QWidget(parent)
{
    setFixedSize(kWheelSide, kWheelSide);
    // About 30 Hz and twelve degrees a frame, one turn a second: smooth to the
    // eye and slow enough not to look like an alarm.
    timer_.setInterval(33);
    QObject::connect(&timer_, &QTimer::timeout, this, [this]() {
        angle_ = (angle_ + 12) % 360;
        update();
      });
}

void Spinner::showEvent(QShowEvent * event)
{
    QWidget::showEvent(event);
    timer_.start();
}

void Spinner::hideEvent(QHideEvent * event)
{
    QWidget::hideEvent(event);
    timer_.stop();
}

void Spinner::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const qreal pen = 2.5;
    const QRectF box = QRectF(rect()).adjusted(pen, pen, -pen, -pen);
    // A faint full ring as the track, and three quarters of it bright on top:
    // the gap is what the eye follows round.
    p.setPen(QPen(QColor(0x5a, 0x5a, 0x5a), pen));
    p.drawEllipse(box);
    p.setPen(QPen(QColor(0xdd, 0xdd, 0xdd), pen, Qt::SolidLine, Qt::RoundCap));
    // Qt counts angles counter-clockwise in sixteenths of a degree; the
    // negative start makes the wheel turn clockwise.
    p.drawArc(box, -angle_ * 16, 270 * 16);
}

}  // namespace barc_gui
