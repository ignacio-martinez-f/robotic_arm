// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Teaching, on screen: the Teach page of the Routines tab, and the small box
// that stands in for it over the 3D view.
//
// WHAT A SESSION IS, IS NOT DECIDED HERE
//   routine_manager keeps the session: a draft with no name, and a cursor in
//   it (TeachState.msg). Everything on these two widgets is a request through
//   the door (`teach_*` in input_router) and a painting of /teach_state. The
//   pad asks through the same door, so what one does shows on the other.
//
// A ROUTINE IS POINTS FIRST AND HOW THEY JOIN AFTER
//   Teaching commands points; then each is told how the arm gets to it. So
//   under the table a box holds what the point under the cursor IS -- free
//   path or straight line, speed, dwell, blend, name, description -- and two
//   keys rehearse the draft a step at a time, forwards and back, the pair of
//   arrows every player has beside play.
//
// BLENDING IS JOINING POINTS
//   A blend radius on one point does not say what it does. So it is not a
//   box of the point: several consecutive points are picked in the table and
//   JOINED into one movement -- the arm reaches the first and the last
//   exactly and passes near the ones in between without stopping -- and the
//   table brackets what is joined. Left alone, the arm reaches every point.
//
// THE NAME COMES AT THE END
//   A session starts on a new routine or on a copy of one, and is named when it
//   is FINISHED: that is when the name and the folder are asked for, the
//   library's folder by default. DISCARDED, the draft is deleted whole, and
//   the routine it was copied from is as it was.
//
// THE PAGE HAS EVERYTHING, THE BOX WHAT IT TAKES TO GO ON
//   Teaching is moving the arm, and the jog is in another tab. So while a
//   session is open and this page is not the one in sight, TeachMini sits in
//   the top left corner of the 3D view with the cursor and five buttons: save,
//   re-teach, go, tool, delete. Starting, finishing, discarding and reordering
//   are the page's, a click on the mode bar's recording mark away.

#ifndef BARC_GUI__TEACH_TAB_HPP_
#define BARC_GUI__TEACH_TAB_HPP_

#include <QString>
#include <QVector>
#include <QWidget>

#include <barc_interfaces/msg/routine_catalogue.hpp>
#include <barc_interfaces/msg/system_state.hpp>
#include <barc_interfaces/msg/teach_state.hpp>

#include "barc_gui/bridge.hpp"

class QCheckBox;
class QDoubleSpinBox;
class QGroupBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QRadioButton;
class QSpinBox;
class QTableWidget;

namespace barc_gui
{

class NoWheelCombo;

/// Routines > Teach: the whole of a session.
class TeachTab : public QWidget
{
  Q_OBJECT

public:
  /// Builds the page and connects it to the bridge's teach, positions and catalogue topics.
  explicit TeachTab(Bridge * bridge);

  /// Takes the system state: whether the session is paused depends on the mode.
  void refresh(const barc_interfaces::msg::SystemState & state);
  /// Sets every text again after a language change.
  void retranslate();

signals:
  /// A line for the window's log.
  void notice(int level, QString key, QString a1, QString a2);

private:
  using State = barc_interfaces::msg::TeachState;
  using Catalogue = barc_interfaces::msg::RoutineCatalogue;

  /// A /teach_state message arrived: refills the table and the box.
  void onTeach(State::ConstSharedPtr teach);
  /// The routine catalogue changed: kept for the folder the file dialog opens in.
  void onCatalogue(Catalogue::ConstSharedPtr catalogue);
  /// The positions of the steps arrived: refills the table, whose corner figures use them.
  void onLocated(barc_gui::TeachPositions positions);
  /// [mm] the blend radius `percent` gives at the point of `row`: that share
  /// of the way to the nearer of the two points beside it. Negative while
  /// where those points are is not known.
  double cornerMm(int row, double percent) const;
  /// Rewrites the table from the session: number, bracket, name, type, speed.
  void fillSteps();
  /// The box under the table: what the point under the cursor is.
  void fillStep();
  /// Sends the box's fields as an update of the step under the cursor.
  void applyStep();
  /// The rows picked in the table, in order.
  QVector<int> pickedRows() const;
  /// The box that joins the rows picked into one movement: in sight with
  /// two or more picked, and saying why not when they cannot be joined.
  void syncJoin();
  /// What is in sight and what can be pressed, for the session as it is.
  void sync();

  Bridge * bridge_ {nullptr};
  State::ConstSharedPtr teach_;
  /// Where the tip is at each step of `teach_`, from the kinematics.
  TeachPositions where_;
  Catalogue::ConstSharedPtr catalogue_;
  barc_interfaces::msg::SystemState state_;
  bool has_state_ {false};

  QPushButton * new_ {nullptr};
  QPushButton * open_ {nullptr};
  QLabel * status_ {nullptr};
  QPushButton * resume_ {nullptr};
  QPushButton * finish_ {nullptr};
  QPushButton * discard_ {nullptr};

  QTableWidget * steps_ {nullptr};

  QGroupBox * g_join_ {nullptr};
  QLabel * join_note_ {nullptr};
  /// How round the corners in between are: a percentage of the way to the
  /// nearer neighbouring point, up to RoutineStep.BLEND_MAX_PERCENT.
  QDoubleSpinBox * join_pct_ {nullptr};
  QPushButton * join_ {nullptr};
  QPushButton * split_ {nullptr};

  QGroupBox * g_step_ {nullptr};
  QLabel * e_name_ {nullptr};
  QLineEdit * name_ {nullptr};
  QRadioButton * ptp_ {nullptr};
  QRadioButton * lin_ {nullptr};
  QRadioButton * circ_ {nullptr};
  QLabel * e_speed_ {nullptr};
  QSpinBox * speed_ {nullptr};
  /// Ticked, the point sets no speed of its own and runs at the routine's.
  QCheckBox * routine_speed_ {nullptr};
  QLabel * e_dwell_ {nullptr};
  QDoubleSpinBox * dwell_ {nullptr};
  QLabel * e_desc_ {nullptr};
  QLineEdit * desc_ {nullptr};
  QPushButton * apply_ {nullptr};
  /// The step the box was last filled from, so a message that changes
  /// nothing about it does not wipe what is being typed.
  QString filled_;

  QPushButton * step_prev_ {nullptr};
  QPushButton * step_next_ {nullptr};
  QPushButton * save_ {nullptr};
  QPushButton * reteach_ {nullptr};
  QPushButton * goto_ {nullptr};
  QPushButton * tool_ {nullptr};
  QPushButton * delete_ {nullptr};
  QPushButton * up_ {nullptr};
  QPushButton * down_ {nullptr};
};

}  // namespace barc_gui

#endif  // BARC_GUI__TEACH_TAB_HPP_
