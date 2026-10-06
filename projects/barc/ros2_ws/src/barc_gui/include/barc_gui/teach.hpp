// Teaching, on screen: the Teach page of the Routes tab, and the small box
// that stands in for it over the 3D view.
//
// WHAT A SESSION IS, IS NOT DECIDED HERE
//   route_manager keeps the session: a draft with no name, and a cursor in
//   it (TeachState.msg). Everything on these two widgets is a request through
//   the door (`teach_*` in input_router) and a painting of /teach_state. The
//   pad asks through the same door, so what one does shows on the other.
//
// THE NAME COMES AT THE END
//   A session starts on a new route or on a copy of one, and is named when it
//   is FINISHED: that is when the name and the folder are asked for, the
//   library's folder by default. DISCARDED, the draft is deleted whole, and
//   the route it was copied from is as it was.
//
// THE PAGE HAS EVERYTHING, THE BOX WHAT IT TAKES TO GO ON
//   Teaching is moving the arm, and the jog is in another tab. So while a
//   session is open and this page is not the one in sight, TeachMini sits in
//   the top left corner of the 3D view with the cursor and five buttons: save,
//   re-teach, go, tool, delete. Starting, finishing, discarding and reordering
//   are the page's, a click on the mode bar's recording mark away.

#ifndef BARC_GUI__TEACH_HPP_
#define BARC_GUI__TEACH_HPP_

#include <QFrame>
#include <QWidget>

#include <barc_interfaces/msg/route_catalogue.hpp>
#include <barc_interfaces/msg/system_state.hpp>
#include <barc_interfaces/msg/teach_state.hpp>

#include "barc_gui/bridge.hpp"

class QEvent;
class QLabel;
class QPushButton;
class QTableWidget;
class QToolButton;

namespace barc_gui
{

class NoWheelCombo;

/// What both widgets ask the same way: the requests that need a yes first.
/**
 * Re-teaching and deleting change something already taught, and discarding
 * throws the session away, so each asks before it goes through the door. In
 * one place, so the page and the box ask with the same words.
 */
struct TeachAsk
{
  using State = barc_interfaces::msg::TeachState;

  /// Whether a session is open but cannot be taught into right now: the
  /// system left TEACH under it (a stop, an alarm) and it has to be resumed.
  static bool paused(const State * teach, bool has_state,
    const barc_interfaces::msg::SystemState & state);
  /// The name of the step under the cursor, as the table writes it; empty
  /// with no step.
  static QString cursorName(const State & teach);
  static bool cursorOnPoint(const State & teach);

  static void reteach(QWidget * parent, Bridge * bridge, const State & teach);
  static void remove(QWidget * parent, Bridge * bridge, const State & teach);
  static void discard(QWidget * parent, Bridge * bridge, const State & teach);
  /// Asks for the name and the folder, and finishes the session.
  static void finish(QWidget * parent, Bridge * bridge, const State & teach);
};

/// Routes > Teach: the whole of a session.
class TeachTab : public QWidget
{
  Q_OBJECT

public:
  explicit TeachTab(Bridge * bridge);

  void refresh(const barc_interfaces::msg::SystemState & state);
  void retranslate();

private:
  using State = barc_interfaces::msg::TeachState;
  using Catalogue = barc_interfaces::msg::RouteCatalogue;

  void onTeach(State::ConstSharedPtr teach);
  void onCatalogue(Catalogue::ConstSharedPtr catalogue);
  void fillFrom();
  void fillSteps();
  /// What is in sight and what can be pressed, for the session as it is.
  void sync();

  Bridge * bridge_ {nullptr};
  State::ConstSharedPtr teach_;
  Catalogue::ConstSharedPtr catalogue_;
  barc_interfaces::msg::SystemState state_;
  bool has_state_ {false};

  QLabel * e_from_ {nullptr};
  NoWheelCombo * from_ {nullptr};
  QPushButton * start_ {nullptr};
  QLabel * status_ {nullptr};
  QPushButton * resume_ {nullptr};
  QPushButton * finish_ {nullptr};
  QPushButton * discard_ {nullptr};

  QTableWidget * steps_ {nullptr};
  QPushButton * save_ {nullptr};
  QPushButton * reteach_ {nullptr};
  QPushButton * goto_ {nullptr};
  QPushButton * tool_ {nullptr};
  QPushButton * delete_ {nullptr};
  QPushButton * up_ {nullptr};
  QPushButton * down_ {nullptr};
  QLabel * hint_ {nullptr};
};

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
  TeachMini(Bridge * bridge, QWidget * parent);

  void anchorTo(QWidget * view);
  void refresh(const barc_interfaces::msg::SystemState & state);
  void retranslate();
  /// Whether the window wants it in sight: a session open and the Teach page
  /// not the one on show.
  void setWanted(bool wanted);

protected:
  bool eventFilter(QObject * watched, QEvent * event) override;
  void showEvent(QShowEvent * event) override;
  void paintEvent(QPaintEvent * event) override;

private:
  using State = barc_interfaces::msg::TeachState;

  void onTeach(State::ConstSharedPtr teach);
  void sync();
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

#endif  // BARC_GUI__TEACH_HPP_
