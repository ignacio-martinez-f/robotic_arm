// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#ifndef BARC_GUI__SPINNER_HPP_
#define BARC_GUI__SPINNER_HPP_

#include <QTimer>
#include <QWidget>

namespace barc_gui
{

/// The wheel's side [px]: about the height of the label's text, so it reads as
/// part of the line and not as a second element beside it. Used by Spinner for
/// its size and by View to leave room for it in the label's padding.
constexpr int kWheelSide = 18;

/// A spinning arc: the wheel that says "something is under way". View puts one
/// on the "no model" label while the port connects, closes or retries.
/**
 * Painted with QPainter and not taken from an animated image: there is no file
 * to ship or to lose, and it is drawn in its own colours. The timer runs only
 * while the wheel is on screen; a hidden wheel that keeps ticking wakes the
 * GUI thirty times a second for nothing.
 */
class Spinner : public QWidget
{
public:
  /// A wheel of kWheelSide, child of `parent`. Hidden wheels do not tick.
  explicit Spinner(QWidget * parent);

protected:
  /// Starts the timer when the wheel appears.
  void showEvent(QShowEvent * event) override;
  /// Stops the timer when the wheel is hidden.
  void hideEvent(QHideEvent * event) override;
  /// Draws the track ring and the bright arc at the current angle.
  void paintEvent(QPaintEvent *) override;

private:
  /// Advances the angle 12 degrees every 33 ms and repaints.
  QTimer timer_;
  /// Start of the bright arc [degrees], 0 to 359.
  int angle_ {0};
};

}  // namespace barc_gui

#endif  // BARC_GUI__SPINNER_HPP_
