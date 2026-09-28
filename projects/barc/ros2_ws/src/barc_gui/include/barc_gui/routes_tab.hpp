// The Routes tab: see the library, see a route's steps, run one and follow it.
//
// Top to bottom, in the order the questions come: can I run (the mode, anchored
// like in the motion tab), which route (a drop-down of the library), what does
// it do (its steps, with the ones that cannot be flown in red), how far has it
// gone (a large coloured panel, readable from across the room), and run it.
//
// TWO SUB-TABS UNDER THE MODE: Library, which is all of the above, and Teach,
// reserved for teaching points and routes. The mode stays above both because
// it answers the first question of either.
//
// IT DOES NOT EDIT. The steps table is read-only: teaching and editing are a
// separate piece of work, and a table that looks editable and is not is worse
// than one that plainly is not.
//
// READING IS DIRECT, ORDERS GO THROUGH THE DOOR. The library comes from
// /route_catalogue, the steps from route_manager's load_route and the route in
// progress from /playback_state, all through the bridge. Run, pause, resume,
// stop and go-to are input_router actions like everything else, and whether
// they are allowed is decided there: a button enabled here can still be
// refused, and the reason reaches the log with the request's name in front.
//
// WHAT THE SYSTEM KNOWS ABOUT PROGRESS IS WHAT IS PAINTED. /playback_state
// counts moves, not steps, and advances once per run of blended moves: Pilz
// plans the run as one trajectory and reports nothing inside it. So the whole
// run is lit, from the move being travelled to up to the next tool action,
// rather than a single row the system cannot vouch for, and the panel names
// the first step of that run.
//
// TRANSPORT BY ICON. Play, pause and stop are the three symbols every player
// uses, one button each, so the one to press is recognised without reading.
// Play starts the chosen route or resumes the one on hold: the two never
// apply at once. The speed is a slider that is always sent with the run.

#ifndef BARC_GUI__ROUTES_TAB_HPP_
#define BARC_GUI__ROUTES_TAB_HPP_

#include <map>
#include <vector>

#include <QFrame>
#include <QGroupBox>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QSlider>
#include <QTabWidget>
#include <QTableWidget>
#include <QToolButton>
#include <QWidget>

#include "barc_gui/bridge.hpp"

namespace barc_gui
{

class ModePanel;     // in window.hpp
class NoWheelCombo;  // in window.hpp
class EmptyTab;      // in tabs.hpp

class RoutesTab : public QWidget
{
  Q_OBJECT

public:
  explicit RoutesTab(Bridge * bridge);

  void refresh(const barc_interfaces::msg::SystemState & state);
  void retranslate();
  /// Repaints only what other nodes wrote -- the reasons a step or a file
  /// fails -- when their translation arrives.
  void repaintForeign();

private:
  using Catalogue = barc_interfaces::msg::RouteCatalogue;
  using Playback = barc_interfaces::msg::PlaybackState;
  using Loaded = barc_interfaces::srv::LoadRoute::Response::SharedPtr;
  using Step = barc_interfaces::msg::RouteStep;

  void onCatalogue(Catalogue::ConstSharedPtr catalogue);
  void onPlayback(Playback::ConstSharedPtr playback);
  void onLoaded(QString name, Loaded response);

  /// The route chosen in the drop-down, or empty.
  QString selected() const;
  void select(const QString & name);
  void fillRoutes();
  /// What the drop-down says of a route: the name, with a warning sign in
  /// front if it cannot run, and in the tooltip why, how long and when.
  void describeRoute(int index, const barc_interfaces::msg::RouteSummary & s);
  void openFolder();
  void fillSteps();
  void fillProblems();
  /// Lights the run in progress, if it is the route on show.
  void paintProgress();
  void updateButtons();
  /// The running panel: state, route, step and progress.
  void updatePanel();

  /// The summary of a route in the last catalogue, or null.
  const barc_interfaces::msg::RouteSummary * summary(const QString & name) const;
  /// The row of the step picked in the table, or -1.
  int pickedStep() const;
  /// Why the route on show cannot be run from here, or empty if it can.
  QString runBlocked() const;
  /// The row of `route` where the run in progress is, and in `rows` how many
  /// the route has. Without its steps, the move and the moves.
  uint32_t runningRow(const QString & route, uint32_t * rows) const;

  // What a step says, for its cells and its tooltip.
  QString stepType(const Step & s) const;
  QString stepTarget(const Step & s) const;
  QString stepTip(const Step & s) const;

  Bridge * bridge_ {nullptr};
  ModePanel * mode_ {nullptr};

  QTabWidget * pages_ {nullptr};
  EmptyTab * teach_ {nullptr};

  QLabel * e_route_ {nullptr};
  NoWheelCombo * routes_ {nullptr};
  QToolButton * reload_ {nullptr};
  QToolButton * folder_ {nullptr};
  QLabel * description_ {nullptr};
  QGroupBox * g_steps_ {nullptr};
  QTableWidget * steps_ {nullptr};
  QLabel * problems_ {nullptr};

  QFrame * panel_ {nullptr};
  QFrame * band_ {nullptr};
  QLabel * band_state_ {nullptr};
  QLabel * band_route_ {nullptr};
  QPushButton * show_running_ {nullptr};
  QLabel * panel_step_ {nullptr};
  QLabel * panel_name_ {nullptr};
  QLabel * panel_type_ {nullptr};
  QProgressBar * panel_bar_ {nullptr};

  QGroupBox * g_run_ {nullptr};
  QToolButton * play_ {nullptr};
  QToolButton * pause_ {nullptr};
  QToolButton * stop_ {nullptr};
  QPushButton * run_from_ {nullptr};
  QPushButton * loop_ {nullptr};
  QPushButton * goto_ {nullptr};
  QLabel * e_speed_ {nullptr};
  QSlider * speed_ {nullptr};
  QLabel * speed_value_ {nullptr};

  Catalogue::ConstSharedPtr catalogue_;
  Playback::ConstSharedPtr playback_;
  /// The last answer for each route. A null entry is a load that got no
  /// answer; a missing one, a route not asked for yet.
  std::map<QString, Loaded> loaded_;
  /// The row of each move of the route on show, in order: /playback_state's
  /// index counts moves, and this turns it into a row.
  std::vector<int> move_rows_;
  /// The row the table was last scrolled to for the run in progress. It
  /// scrolls when the run moves on, not on every message, so the operator can
  /// still scroll away to read another row.
  int followed_row_ {-1};

  barc_interfaces::msg::SystemState state_;
  bool has_state_ {false};
  /// So as not to reload the route on show on every playback message, only
  /// when a run starts or ends.
  uint8_t last_play_state_ {Playback::STATE_IDLE};
};

}  // namespace barc_gui

#endif  // BARC_GUI__ROUTES_TAB_HPP_
