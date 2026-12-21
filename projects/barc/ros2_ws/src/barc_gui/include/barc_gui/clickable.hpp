// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// A label that can be pressed. QLabel has no click signal; this adds one. It
// is used by the mode banner and the recording mark (mode_panel.hpp) and by
// the alarm counter (status_panels.hpp). It is a header of its own so those
// panels share it without depending on each other.

#ifndef BARC_GUI__CLICKABLE_HPP_
#define BARC_GUI__CLICKABLE_HPP_

#include <QLabel>

namespace barc_gui
{

/// A label that tells when it is pressed.
class Clickable : public QLabel
{
  Q_OBJECT

public:
  using QLabel::QLabel;

signals:
  /// Emitted on every mouse press over the label, whatever the button.
  void pressed();

protected:
  /// Emits `pressed()` and then lets QLabel handle the event as usual.
  void mousePressEvent(QMouseEvent * event) override;
};

}  // namespace barc_gui

#endif  // BARC_GUI__CLICKABLE_HPP_
