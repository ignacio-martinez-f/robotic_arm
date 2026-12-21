// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Routines tab: see the library, see a routine's steps, run one and follow it.
//
// Top to bottom, in the order the questions come: can I run (the mode, anchored
// like in the motion tab), which routine (a drop-down of the library), what does
// it do (its steps, with the ones that cannot be flown in red), how far has it
// gone (a large coloured panel, readable from across the room), and run it.
//
// TWO SUB-TABS UNDER THE MODE: Library, which is all of the above, and Teach,
// reserved for teaching points and routines. The mode stays above both because
// it answers the first question of either.
//
// IT DOES NOT EDIT. The steps table is read-only: teaching and editing are a
// separate piece of work, and a table that looks editable and is not is worse
// than one that plainly is not.
//
// READING IS DIRECT, ORDERS GO THROUGH THE DOOR. The library comes from
// /routine_catalogue, the steps from routine_manager's load_routine and the routine in
// progress from /playback_state, all through the bridge. Run, pause, resume,
// stop and go-to are input_router actions like everything else, and whether
// they are allowed is decided there: a button enabled here can still be
// refused, and the reason reaches the log with the request's name in front.
//
// PROGRESS IS COUNTED IN ACTIONS. motion_controller flies a routine as a
// sequence of actions: a run of consecutive moves, planned and executed as one
// blended trajectory, or a tool action between two runs. /playback_state says
// which action is in progress, which rows it spans and how far along it is,
// so that is what the panel shows and the table lights: the unit the system
// can vouch for, which also takes in tool actions and whatever kind of action
// a routine may hold later.
//
// TRANSPORT BY ICON. Play, pause and stop are the three symbols every player
// uses, one button each, so the one to press is recognised without reading.
// Play starts the chosen routine or resumes the one on hold: the two never
// apply at once. Speed and acceleration are always sent with the run, each
// set with a slider or typed in the box beside it, the two kept together.

#ifndef BARC_GUI__ROUTINES_TAB_HPP_
#define BARC_GUI__ROUTINES_TAB_HPP_

#include <map>
#include <vector>

#include <QFrame>
#include <QGroupBox>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QSlider>
#include <QSpinBox>
#include <QTabWidget>
#include <QTableWidget>
#include <QToolButton>
#include <QWidget>

#include "barc_gui/bridge.hpp"

namespace barc_gui
{

class ModePanel;     // in mode_panel.hpp
class NoWheelCombo;  // in no_wheel_combo.hpp
class TeachTab;      // in teach.hpp

class RoutinesTab : public QWidget
{
  Q_OBJECT

public:
  explicit RoutinesTab(Bridge * bridge);

  void refresh(const barc_interfaces::msg::SystemState & state);
  void retranslate();
  /// Repaints only what other nodes wrote -- the reasons a step or a file
  /// fails -- when their translation arrives.
  void repaintForeign();
  /// Pauses the routine in progress, or resumes it if it is on hold, like one
  /// button. Nothing with no routine running: a key does not start a routine.
  void togglePlayback();
  /// Stops the routine in progress, if there is one.
  void stopPlayback();
  /// The routine in progress in one line -- name, state, action -- or empty
  /// with none.
  QString runningSummary() const;
  /// Opens the routine library's folder in the file browser. False when
  /// routine_manager has not said where it is yet.
  bool openFolder();
  /// The recording mark of this tab's mode band (ModePanel::setRecording).
  void setRecording(bool active, int steps);
  /// Brings the Teach page to the front.
  void showTeach();
  /// Whether the Teach page is the one on show in this tab.
  bool teachShown() const;

signals:
  /// Library or Teach came to the front.
  void pageChanged();
  /// The recording mark of the mode band was pressed.
  void recordingPressed();
  /// A line for the window's log.
  void notice(int level, QString key, QString a1, QString a2);

private:
  using Catalogue = barc_interfaces::msg::RoutineCatalogue;
  using Playback = barc_interfaces::msg::PlaybackState;
  using Values = barc_interfaces::msg::RoutineValues;
  using Loaded = barc_interfaces::srv::LoadRoutine::Response::SharedPtr;
  using Step = barc_interfaces::msg::RoutineStep;

  void onCatalogue(Catalogue::ConstSharedPtr catalogue);
  void onPlayback(Playback::ConstSharedPtr playback);
  /// The running routine's signals and variables, in the panel.
  void onValues(Values::ConstSharedPtr values);
  void onLoaded(QString name, Loaded response);
  /// Asks which tool a routine from before was made for, and declares it.
  void declareTool();

  /// The routine chosen in the drop-down, or empty.
  QString selected() const;
  void select(const QString & name);
  void fillRoutines();
  /// What the drop-down says of a routine: the name, with a warning sign in
  /// front if it cannot run, and in the tooltip why, how long and when.
  void describeRoutine(int index, const barc_interfaces::msg::RoutineSummary & s);
  void fillSteps();
  void fillProblems();
  /// Lights the run in progress, if it is the routine on show.
  void paintProgress();
  void updateButtons();
  /// Picks the step `by` places from the one picked, round the ends, and
  /// does it: goes to the point, or forwards works the tool.
  void stepBy(int by);
  /// The running panel: state, routine, step and progress.
  void updatePanel();

  /// The summary of a routine in the last catalogue, or null.
  const barc_interfaces::msg::RoutineSummary * summary(const QString & name) const;
  /// The row of the step picked in the table, or -1.
  int pickedStep() const;
  /// Why the routine on show cannot be run from here, or empty if it can.
  QString runBlocked() const;
  /// How many actions a routine's steps make: each run of consecutive moves is
  /// one, and each tool action another, the way motion_controller flies it.
  static int actionCount(const std::vector<Step> & steps);
  /// A slider and a box for one scaling, 5 to 100 %, kept together: moving
  /// either moves the other.
  void scale(QSlider ** slider, QSpinBox ** box, int initial);

  // What a step says, for its cells and its tooltip.
  QString stepType(const Step & s) const;
  QString stepTarget(const Step & s) const;
  QString stepTip(const Step & s) const;

  Bridge * bridge_ {nullptr};
  ModePanel * mode_ {nullptr};

  QTabWidget * pages_ {nullptr};
  TeachTab * teach_ {nullptr};

  QLabel * e_routine_ {nullptr};
  NoWheelCombo * routines_ {nullptr};
  QToolButton * reload_ {nullptr};
  QToolButton * folder_ {nullptr};
  QLabel * description_ {nullptr};
  /// The tool the chosen routine is for.
  QLabel * tool_ {nullptr};
  QGroupBox * g_steps_ {nullptr};
  QTableWidget * steps_ {nullptr};
  QLabel * problems_ {nullptr};
  /// Only for a routine from before routines said their tool.
  QPushButton * declare_ {nullptr};
  /// The tools a routine can be declared for.
  barc_interfaces::msg::ToolLibrary::ConstSharedPtr library_;

  QFrame * panel_ {nullptr};
  QFrame * band_ {nullptr};
  QLabel * band_state_ {nullptr};
  QLabel * band_routine_ {nullptr};
  QPushButton * show_running_ {nullptr};
  QLabel * panel_step_ {nullptr};
  QLabel * panel_name_ {nullptr};
  QLabel * panel_type_ {nullptr};
  QLabel * panel_done_ {nullptr};
  QProgressBar * panel_bar_ {nullptr};
  /// Its signals and variables, live; hidden for a routine without them.
  QTableWidget * values_ {nullptr};

  QGroupBox * g_run_ {nullptr};
  QToolButton * play_ {nullptr};
  QToolButton * pause_ {nullptr};
  QToolButton * stop_ {nullptr};
  QPushButton * run_from_ {nullptr};
  QPushButton * loop_ {nullptr};
  QPushButton * goto_ {nullptr};
  /// Rehearsing the routine on show a step at a time, like in Teach.
  QToolButton * step_prev_ {nullptr};
  QToolButton * step_next_ {nullptr};
  QLabel * e_speed_ {nullptr};
  QSlider * speed_ {nullptr};
  QSpinBox * speed_box_ {nullptr};
  QLabel * e_accel_ {nullptr};
  QSlider * accel_ {nullptr};
  QSpinBox * accel_box_ {nullptr};

  Catalogue::ConstSharedPtr catalogue_;
  Playback::ConstSharedPtr playback_;
  /// The last answer for each routine. A null entry is a load that got no
  /// answer; a missing one, a routine not asked for yet.
  std::map<QString, Loaded> loaded_;
  /// The row the table was last scrolled to for the run in progress. It
  /// scrolls when the run moves on, not on every message, so the operator can
  /// still scroll away to read another row.
  int followed_row_ {-1};

  barc_interfaces::msg::SystemState state_;
  bool has_state_ {false};
  /// So as not to reload the routine on show on every playback message, only
  /// when a run starts or ends.
  uint8_t last_play_state_ {Playback::STATE_IDLE};
};

}  // namespace barc_gui

#endif  // BARC_GUI__ROUTINES_TAB_HPP_
