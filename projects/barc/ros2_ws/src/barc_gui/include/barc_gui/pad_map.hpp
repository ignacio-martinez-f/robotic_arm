// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Help > Pad map: the pad drawn, with what each control does right now.
//
// A BOX IN THE TOP RIGHT CORNER OF THE 3D VIEW
//   Not a window to place by hand: it opens there, follows the view when
//   the main window moves or is resized, and takes no focus, so the keys of
//   the main window keep working with it open. It is a frameless tool window
//   and not a child widget of the view: the view is a native OpenGL window,
//   and a widget laid over one is not reliably painted.
//
// WHAT IT SHOWS COMES FROM THE PAD, NOT FROM HERE
//   gamepad_driver publishes on /controller_bindings what each control does
//   in the active profile -- and the profile follows the system's state --
//   so the map changes by itself on entering TEACH, a routine, the stop. Nothing
//   here knows which button does what: a profile rearranged in its YAML file
//   shows as it is, with no change to this file.
//
// WHAT IT SAYS IS SAID HERE
//   The words are the interface's, chosen by ACTION (pad_act_* in texts.cpp),
//   so the map follows the interface's language. The label in the message is
//   only the fallback for an action this file does not know.
//
// LIVE
//   /gamepad_driver/joy lights up what is being pressed: the buttons fill, the sticks' knobs
//   move, the triggers fill as far as they are pressed. It is how the pad is
//   learnt, and how it is checked: a control that does not light up does not
//   reach the system.
//
// ONE DRAWING FOR EVERY PAD
//   The positions in pad_map.cpp (kSpots) are those of an Xbox pad, which is
//   how both pads of BARC are laid out (the "glap.play p/1" and the Xbox
//   Wireless Controller): left stick above the d-pad, the right stick below
//   the four buttons, Y on top and A at the bottom. The indices are the
//   canonical ones gamepad_driver republishes every pad in
//   (barc_gamepad_driver/layouts.py), so a new pad is a layout there and
//   nothing here; only the marks on the small keys follow the layout the
//   driver names on /controller_bindings (glyphFor).

#ifndef BARC_GUI__PAD_MAP_HPP_
#define BARC_GUI__PAD_MAP_HPP_

#include <QFrame>
#include <QPointF>
#include <QRectF>
#include <QVector>
#include <QWidget>

#include "barc_gui/readings.hpp"

class QEvent;
class QLabel;
class QTimer;

namespace barc_gui
{

/// The mark on the arming key (PLAY) for a layout: "+", or Menu's on an Xbox.
QString padArmGlyph(const QString & layout);

/// One leader of the map, in the drawing's units: the control it points at,
/// and its path from the end of the label to the edge of the control.
struct PadLeader
{
  QString control;
  QVector<QPointF> path;
  int side {0};             // -1 the left column, +1 the right
  double label_y {0.0};     // the row of its label
};
/// Every leader, for test_pad_map: they must not touch each other, nor cross
/// a control that is not theirs.
QVector<PadLeader> padLeaders();

/// Every control's outline, in the drawing's units, for the same test.
struct PadControlShape
{
  QString control;
  bool round {false};       // an ellipse in `rect`; otherwise the rectangle
  QRectF rect;
  bool labelled {false};    // it has a label, and so a leader
};
QVector<PadControlShape> padControls();

/// The pad, drawn and labelled. It only paints: PadMap feeds it.
class PadCanvas : public QWidget
{
public:
  explicit PadCanvas(QWidget * parent = nullptr);

  void setPad(const PadState & pad) {pad_ = pad; update();}
  /// The controls as they are, already filtered: an axis that has not been
  /// seen in mid travel counts as at rest (see PadMap::setInput).
  void setInput(const PadInput & input) {input_ = input; update();}
  /// Whether there is a pad to show: without one everything is drawn grey.
  void setLive(bool live) {live_ = live; update();}

  QSize sizeHint() const override;
  QSize minimumSizeHint() const override;

protected:
  void paintEvent(QPaintEvent * event) override;

private:
  /// The binding of a control, or null.
  const PadBinding * binding(const QString & control) const;
  /// What a control does now, in the interface's words; empty if nothing.
  QString textFor(const QString & control) const;
  /// The words for an action, in the context of the active profile.
  QString actionText(const PadBinding & b) const;
  bool pressed(int button) const;
  float axis(int index) const;
  bool jogs() const;

  PadState pad_;
  PadInput input_;
  bool live_ {false};
};

/// The box: a line of state on top, centred, and the drawing.
class PadMap : public QFrame
{
  Q_OBJECT

public:
  explicit PadMap(QWidget * parent = nullptr);
  void retranslate();
  /// The widget whose top right corner the box sits in: the 3D view.
  void anchorTo(QWidget * view);

signals:
  /// Closed from its own button: the menu entry unchecks itself.
  void closed();

protected:
  bool eventFilter(QObject * watched, QEvent * event) override;
  void showEvent(QShowEvent * event) override;
  /// The box's own background, at kBoxOpacity: the arm shows through it.
  void paintEvent(QPaintEvent * event) override;

public slots:
  void setPad(barc_gui::PadState pad);
  void setInput(barc_gui::PadInput input);
  /// Whether gamepad_driver is alive, from the nodes' heartbeats.
  void setNodes(barc_gui::NodeReadings nodes);

private:
  void refresh();
  /// Sizes the box for the view and puts it in its top right corner.
  void place();

  QWidget * view_ {nullptr};
  QLabel * header_ {nullptr};
  PadCanvas * canvas_ {nullptr};
  QTimer * timer_ {nullptr};

  PadState pad_;
  bool driver_alive_ {false};
  /// When /joy last arrived (QDateTime ms), or -1. joy_node repeats its
  /// message at 20 Hz while a pad is there, so a silence of a second and a
  /// half is no pad.
  qint64 input_at_ {-1};
  /// AN AXIS COUNTS FOR NOTHING UNTIL IT HAS BEEN SEEN IN MID TRAVEL, as in
  /// gamepad_driver: a pad that has just connected reports sticks at full
  /// deflection and triggers half pressed that nobody touched. Reset when
  /// the pad has been away.
  QVector<bool> axis_live_;
};

}  // namespace barc_gui

#endif  // BARC_GUI__PAD_MAP_HPP_
