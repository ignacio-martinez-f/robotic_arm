// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The pad drawn and labelled (PadCanvas), and the geometry of its leaders and
// controls that test_pad_map reads. PadMap (pad_map.hpp) is the box around it.
// Implemented in pad_canvas.cpp.

#ifndef BARC_GUI__PAD_CANVAS_HPP_
#define BARC_GUI__PAD_CANVAS_HPP_

#include <QPointF>
#include <QRectF>
#include <QSize>
#include <QString>
#include <QVector>
#include <QWidget>

#include "barc_gui/readings.hpp"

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
/// The geometry of every leader, as the canvas draws it (the same routes), in
/// the drawing's units. test_pad_map checks that they do not touch each other
/// nor cross a control that is not theirs.
QVector<PadLeader> padLeaders();

/// The outline of a control, as the canvas draws it, in the drawing's units.
struct PadControlShape
{
  QString control;
  bool round {false};       // an ellipse in `rect`; otherwise the rectangle
  QRectF rect;
  bool labelled {false};    // it has a label, and so a leader
};
/// Every control's outline, for the same test as `padLeaders`.
QVector<PadControlShape> padControls();

/// The pad, drawn and labelled. It only paints: PadMap feeds it.
class PadCanvas : public QWidget
{
public:
  explicit PadCanvas(QWidget * parent = nullptr);

  /// The active profile and what each control does in it (from
  /// /controller_bindings).
  void setPad(const PadState & pad) {pad_ = pad; update();}
  /// The controls as they are, already filtered: an axis that has not been
  /// seen in mid travel counts as at rest (see PadMap::setInput).
  void setInput(const PadInput & input) {input_ = input; update();}
  /// Whether there is a pad to show: without one everything is drawn grey.
  void setLive(bool live) {live_ = live; update();}

  /// The preferred and the smallest size of the drawing.
  QSize sizeHint() const override;
  QSize minimumSizeHint() const override;

protected:
  /// Draws the pad, the leaders and the labels, scaled to the widget.
  void paintEvent(QPaintEvent * event) override;

private:
  /// The binding of a control, or null.
  const PadBinding * binding(const QString & control) const;
  /// What a control does now, in the interface's words; empty if nothing.
  QString textFor(const QString & control) const;
  /// The words for an action, in the context of the active profile.
  QString actionText(const PadBinding & b) const;
  /// Whether button `button` is held (false with no live pad).
  bool pressed(int button) const;
  /// Axis `index` as published, -1..+1; 0 with no live pad.
  float axis(int index) const;
  /// Whether the active profile lets the sticks jog the arm.
  bool jogs() const;

  PadState pad_;
  PadInput input_;
  bool live_ {false};
};

}  // namespace barc_gui

#endif  // BARC_GUI__PAD_CANVAS_HPP_
