// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The small box over the 3D view that stands in for the Teach page.

#ifndef BARC_GUI__TEACH_MINI_HPP_
#define BARC_GUI__TEACH_MINI_HPP_

#include <QFrame>
#include <QWidget>

#include <barc_interfaces/msg/system_state.hpp>
#include <barc_interfaces/msg/teach_state.hpp>

#include "barc_gui/bridge.hpp"

class QEvent;
class QLabel;
class QPushButton;
class QToolButton;

namespace barc_gui
{

/// The box over the 3D view: the cursor and what it takes to go on teaching.
/**
 * A frameless tool window anchored to the view, like the pad map and for the
 * same reason: the view is a native OpenGL window, and a widget laid over one
 * is not reliably painted. It sits in the top left corner, under the view's
 * own toggles, and takes no focus.
 */
class TeachMini : public QFrame
{
  Q_OBJECT

public:
  /// Builds the box and connects it to the bridge's teach topic.
  TeachMini(Bridge * bridge, QWidget * parent);

  /// Pins the box to the top left corner of `view` and follows its window.
  void anchorTo(QWidget * view);
  /// Takes the system state: whether the session is paused depends on the mode.
  void refresh(const barc_interfaces::msg::SystemState & state);
  /// Sets every text again after a language change.
  void retranslate();
  /// Whether the window wants it in sight: a session open and the Teach page
  /// not the one on show.
  void setWanted(bool wanted);

protected:
  /// Follows the view's window when it moves or resizes, to keep the box in place.
  bool eventFilter(QObject * watched, QEvent * event) override;
  /// Puts the box in place as it appears.
  void showEvent(QShowEvent * event) override;
  /// Paints the translucent background of the box.
  void paintEvent(QPaintEvent * event) override;

private:
  using State = barc_interfaces::msg::TeachState;

  /// A /teach_state message arrived: updates the cursor and the buttons.
  void onTeach(State::ConstSharedPtr teach);
  /// Shows or hides the box and sets what can be pressed, for the session as it is.
  void sync();
  /// Moves the box to the top left corner of the view, under its toggles.
  void place();

  Bridge * bridge_ {nullptr};
  QWidget * view_ {nullptr};
  State::ConstSharedPtr teach_;
  barc_interfaces::msg::SystemState state_;
  bool has_state_ {false};
  bool wanted_ {false};

  QLabel * dot_ {nullptr};
  QToolButton * prev_ {nullptr};
  QToolButton * next_ {nullptr};
  QLabel * cursor_ {nullptr};
  QPushButton * save_ {nullptr};
  QPushButton * reteach_ {nullptr};
  QPushButton * goto_ {nullptr};
  QPushButton * tool_ {nullptr};
  QPushButton * delete_ {nullptr};
};

}  // namespace barc_gui

#endif  // BARC_GUI__TEACH_MINI_HPP_
