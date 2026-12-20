// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The 3D view, inside the window and not beside it.
//
// WHY THIS IS C++
//   This class is the reason the GUI is written in C++. RViz has no Python
//   bindings for `RenderPanel`; the only way to show it from Python is a
//   separate RViz whose window is reparented over X, which costs a third of
//   the frames and leaves an orphan window when something goes wrong. Here the
//   render is embedded through RViz's own API.
//
// LOOK, DO NOT TOUCH
//   The only tool mounted is MoveCamera: no Interact, no goals, no interactive
//   markers. A view from which the arm could be dragged would be a second hand
//   on the machine, bypassing the mode, the permissions and the stop -- all
//   that decides whether the arm may move right now. The view is for
//   understanding what happens; commands go through the buttons.
//
// PAINTS BY PHASE
//   The model is drawn only in CONNECTED. Outside it the Robot display is off
//   and the label says why there is no arm, with one text per phase: no port,
//   connecting, no link, closing, no answer. A model left painted under the
//   label would sit still in the previous session's pose and make the label
//   false. On each new session RViz's time is reset (`resetTime()`, which
//   empties its TF buffer and resets the displays) before the model is
//   switched back on: otherwise the arm would be drawn where it was in the
//   previous session.
//
// A WHEEL WHILE SOMETHING IS UNDER WAY
//   Connecting, closing and a lost link that link_manager is retrying are
//   phases that end on their own, and the label carries a spinning wheel on
//   its left to say so. With no port, or once the port gave no answer,
//   nothing is under way and the label stands still: a wheel there would ask
//   the operator to wait for something that is not coming.

#ifndef BARC_GUI__VIEW_HPP_
#define BARC_GUI__VIEW_HPP_

#include <memory>
#include <string>

#include <QCheckBox>
#include <QLabel>
#include <QPointer>
#include <QTimer>
#include <QWidget>

#include "barc_gui/readings.hpp"

namespace rviz_common
{
class Display;
class RenderPanel;
class VisualizationManager;
namespace ros_integration
{
class RosNodeAbstraction;
}
}  // namespace rviz_common

namespace barc_gui
{

class Spinner;

class View : public QWidget
{
  Q_OBJECT

public:
  /// `tcp_frame` is where the tool triad is drawn.
  View(const std::string & fixed_frame, const std::string & tcp_frame,
    QWidget * parent = nullptr);
  ~View() override;

  /// Mounts the render. Called AFTER the window is on screen.
  /**
   * The render window's `initialize()` needs a real native window, and before
   * `show()` there is none. Calling it from the constructor leaves a black
   * panel that never recovers.
   *
   * Returns false if it could not be mounted. That is no reason not to open:
   * the GUI works without the 3D view -- the drawing is lost, not the control --
   * so a notice takes its place and everything else keeps working.
   */
  bool start();

  /// Stops the render and releases RViz, in order and before Qt shuts down.
  void release();

  void retranslate();

public slots:
  /// The published port. Without CONNECTED there is no model to draw, and the
  /// view says so: the Robot display goes off and the label shows the phase.
  void onPort(barc_gui::PortState port);
  /// New session (one connection is one session): RViz `resetTime()`. It
  /// arrives through the Qt queue before the phase of the same message, so the
  /// model is switched on afterwards.
  void onSessionStarted();

signals:
  /// Frames per second, once per second. They come from RViz's frame counter,
  /// not from an estimate: it is the real number.
  void fpsChanged(double fps);

protected:
  void resizeEvent(QResizeEvent * event) override;

private:
  void showTree(bool visible);
  void showAxes(bool visible);
  void measureFps();
  void isometricCamera();
  void placeNoModel();
  /// The label text for the current phase; empty in CONNECTED.
  QString noModelText() const;
  /// True in the phases that end on their own: the label carries the wheel.
  bool underWay() const;
  /// The label's stylesheet, with room on the left for the wheel or without.
  static QString labelStyle(bool wheel);

  QCheckBox * tree_ {nullptr};
  QCheckBox * axes_ {nullptr};
  QLabel * notice_ {nullptr};
  /// The "no model" label over the render while no port is connected. A viewer
  /// with the grid and nothing else looks broken. QPointer: once mounted it
  /// hangs from the main window, which decides when it is destroyed.
  QPointer<QLabel> no_model_;
  /// The wheel on the label's left while a phase is under way. A child of the
  /// label, so it lives in the label's own X window and stays above the
  /// render with it; a sibling would need raising of its own.
  Spinner * wheel_ {nullptr};
  /// The /link_state phase. With none received, NO_PORT: without a port there
  /// is nothing to know about the arm.
  uint8_t phase_ {PortState::NO_PORT};
  std::string fixed_frame_;
  std::string tcp_frame_;

  std::shared_ptr<rviz_common::ros_integration::RosNodeAbstraction> node_;
  rviz_common::RenderPanel * panel_ {nullptr};
  rviz_common::VisualizationManager * manager_ {nullptr};
  /// The arm model: enabled only in CONNECTED.
  rviz_common::Display * robot_ {nullptr};
  /// The fitted tool's model (tool_manager's /tool_description), drawn on
  /// the arm's flange: enabled with the arm.
  rviz_common::Display * tool_ {nullptr};
  rviz_common::Display * tf_ {nullptr};
  rviz_common::Display * axes_display_ {nullptr};
  bool mounted_ {false};

  QTimer * fps_timer_ {nullptr};
  uint64_t frames_ {0};
  qint64 measured_at_ {0};
};

}  // namespace barc_gui

#endif  // BARC_GUI__VIEW_HPP_
