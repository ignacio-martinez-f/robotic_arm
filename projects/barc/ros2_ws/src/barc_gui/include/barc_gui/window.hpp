// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The window: what the operator sees, and only what the system reported.
//
// With bCNC's layout, the interface this project thinks in: one column with
// the ribbon of contexts on top and, under a rule, the permanent block --
// estop, event log, command line -- that does not change with the tab and
// does not move with the scroll.
//
// NOTHING IS PAINTED FOR HAVING PRESSED A BUTTON. Every widget is filled from
// a topic. Pressing sends a request and changes nothing on screen; the screen
// changes when the system says something changed. It feels less responsive,
// and it is the difference between a screen and one that can be trusted.
//
// WHERE THINGS ARE
//   The class Window is one, implemented in several files, each for one
//   responsibility:
//   window.cpp           wiring (constructor), the top strip (buildMenus), closing.
//   window_layout.cpp    the side column: status tab, scroll wrapper, permanent block.
//   window_updates.cpp   the slots that receive state, alarms, joints, tip, nodes, port.
//   window_language.cpp  language change, retranslate, stop button look, status bar.
//   window_commands.cpp  stop button, `/` commands, sending to the system, detached launch.
//   window_restart.cpp   layer restart and its companion dialog.
//   window_help.cpp      About, Shortcuts, Pad map, opening paths and addresses.
//   window_teach.cpp     teaching marks, the box over the view, the draft question.

#ifndef BARC_GUI__WINDOW_HPP_
#define BARC_GUI__WINDOW_HPP_

#include <functional>
#include <string>
#include <vector>

#include <QAction>
#include <QCheckBox>
#include <QComboBox>
#include <QCompleter>
#include <QDialog>
#include <QFrame>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QMenu>
#include <QPushButton>
#include <QStandardItemModel>
#include <QStringList>
#include <QTabWidget>
#include <QTextEdit>
#include <QToolButton>

#include "barc_gui/alarm_dialog.hpp"
#include "barc_gui/alarms_panel.hpp"
#include "barc_gui/bridge.hpp"
#include "barc_gui/control_mode_panel.hpp"
#include "barc_gui/drivers_panel.hpp"
#include "barc_gui/joints_panel.hpp"
#include "barc_gui/link_panel.hpp"
#include "barc_gui/motion_tab.hpp"
#include "barc_gui/nodes_panel.hpp"
#include "barc_gui/pad_map.hpp"
#include "barc_gui/position_panel.hpp"
#include "barc_gui/routines_tab.hpp"
#include "barc_gui/teach_mini.hpp"
#include "barc_gui/tool_tab.hpp"
#include "barc_gui/view.hpp"

namespace barc_gui
{

class ModePanel;
class LogPanel;
class CommandLine;

/// The main window: it builds the panels, feeds them from the bridge's
/// signals and sends the operator's requests back through the bridge.
class Window : public QMainWindow
{
  Q_OBJECT

public:
  /// Builds the window around `bridge` (not owned) and connects its signals.
  explicit Window(Bridge * bridge);

  /// Builds the 3D view. Called AFTER `show()`: the RViz render needs a
  /// native window, which does not exist until the window is shown.
  void startView();

  /// Called on the way out by any routine, `app.quit()` included.
  void releaseResources();

public slots:
  /// /system_state arrived: repaints the mode, the permissions and whatever
  /// depends on them.
  void onState(barc_interfaces::msg::SystemState::ConstSharedPtr state);
  /// /active_alarms arrived: stores the conditions seen now and repaints the
  /// alarm box.
  void onAlarms(barc_interfaces::msg::ActiveAlarms::ConstSharedPtr alarms);
  /// Joint readings arrived: repaints the joints panel and the motion tab.
  void onJoints(barc_gui::JointReadings joints);
  /// The tip's pose arrived: stores it and repaints the position.
  void onTcp(barc_gui::TcpReading tcp);
  /// Node heartbeats arrived: repaints the node panel and the age of the state,
  /// updates the pad mark and advances the restart companion.
  void onNodes(barc_gui::NodeReadings nodes);
  /// A new translation of foreign text arrived: whatever uses it is repainted.
  void onTranslationsReady();
  /// The 3D view's frame rate, in frames per second, for the status strip.
  void onFpsChanged(double fps);
  /// /ui/event_log arrived: adds the line to the log.
  void onEvent(barc_interfaces::msg::EventLog::ConstSharedPtr event);
  /// The link to the system came up or went down. On a drop, the mode, link,
  /// joints, drivers and control-mode panels are marked as without data and
  /// the simulator actions and status bar are updated. On a return, the link
  /// panel and the 3D view are repainted with the last /link_state, if any.
  void onConnectionChanged(bool connected);
  /// /link_state arrived (the port and its phase, from link_manager): repaints
  /// the link, joints, drivers and control-mode panels and the title.
  void onPort(barc_gui::PortState port);
  /// A line the window writes itself: `key` is a text-table key, `a1` and `a2`
  /// its arguments, `level` 0 info, 1 warning, 2 error.
  void onOwnLine(int level, QString key, QString a1, QString a2);

protected:
  /// Closing the window offers to stop the system too, unless the window was
  /// told to close alone or the installation gave no stop command.
  void closeEvent(QCloseEvent * event) override;

private:
  /// Builds the one column: the ribbon of tabs and, under a rule, the
  /// permanent block (estop, log, command line).
  QWidget * buildColumn();

  /// Builds the status tab: how the arm is, and where. Five boxes and a
  /// switch, in this order: what it is doing (the mode, which lives in
  /// mode_panel.hpp because it is also the banner), what needs attention,
  /// whether it answers (the link), where the tip is, where each joint is,
  /// and, behind the "advanced" switch, the drivers, the control modes and
  /// who is alive. The order is not cosmetic: the tab answers "how is the
  /// arm", so where it is comes second, and the per-node diagnosis is useful
  /// when something goes wrong and noise the rest of the time.
  QWidget * buildStatusTab();
  /// Wraps `content` in a scroll area that never grows the window.
  static QWidget * withScroll(QWidget * content);
  /// Builds the top strip: icon, drop-down menus and the tab buttons.
  void buildMenus();
  /// Rewrites every visible text in the current language.
  void retranslate();
  /// Writes the waiting or no-state message in the status bar, or clears it
  /// once a state has arrived.
  void updateStatusBar();
  /// Switches to `language` and repaints everything.
  void changeLanguage(Language language);
  /// The stop button: sends one `estop` request; input_router decides whether
  /// it stops or rearms.
  void estopPressed();
  /// Runs a command that starts with `/` in the window itself. Returns false
  /// when `text` is not one, so the caller sends it to the system.
  bool localCommand(const QString & text);
  /// /status: the mode, the port, the routine in progress and the pad, as
  /// lines of the log.
  void printStatus();
  /// /help [topic | command | word | console]: this window's commands and
  /// the door's, from the command catalogue (commands.hpp), as lines of the
  /// log, one item per line.
  void printHelp(const QString & what);
  /// Takes the text of the command line, records it in the history and runs
  /// it: as a window command if it starts with `/`, otherwise as a request to
  /// the system (first word the action, the rest its argument).
  void sendCommand();
  /// Runs `command` in a login shell that outlives this process.
  void launchDetached(const QString & command);
  /// Asks for confirmation, runs the installation's restart command and opens
  /// the restart companion.
  void restartLayer();
  /// Help > About: version, ROS distribution and project address.
  void showAbout();
  /// Help > Shortcuts: the keys and the window's own commands.
  void showShortcuts();
  /// /teach_state arrived: the recording marks, the box over the view, and
  /// the draft a session cut short left behind.
  void onTeach(barc_interfaces::msg::TeachState::ConstSharedPtr teach);
  /// Opens Routines > Teach.
  void goTeach();
  /// Whether the box over the view is wanted: a session open and the Teach
  /// page not in sight.
  void placeTeachMini();
  /// Asks what to do with a draft: go on with it or discard it. `text` says
  /// why it is being asked (a session cut short, a stop).
  void askDraft(const QString & text);
  /// Help > Pad map: shows or hides the map, which lives from the start
  /// (pad_map_), in the top right corner of the 3D view.
  void showPadMap();
  /// Opens a folder or a file with the desktop's own program. A desktop
  /// matter, not an arm one: it does not go through the door.
  void openPath(const QString & path);
  /// And a web address, in the desktop's browser.
  void openUrl(const QString & url);
  /// Repaints the alarm box from the union of the conditions seen now and the
  /// alarm raised in the state.
  void refreshAlarms();
  /// Opens the alarm dialog with every active alarm.
  void showAlarms();
  /// Opens the alarm dialog with only the alarms blocking motion (the banner
  /// was pressed).
  void showBlockingAlarm();
  /// Paints the tip's pose in the position panel, the corner line and the
  /// motion tab.
  void refreshPosition();
  /// Launches the Gazebo window, detached.
  void openGazebo();
  /// The Gazebo window and Put the world back: enabled only with the
  /// simulator port connected, grey otherwise.
  void updateSimActions();
  /// Switches the pad the other way from what its heartbeat says.
  void togglePad();
  /// Opens the restart companion and notes whom to wait for.
  void beginRestart(const NodeReadings & before);
  /// Ticks nodes off as they come back. Closes itself when they are all back.
  void followRestart(const NodeReadings & now);

  /// The ROS side (not owned): every request and every reading goes through it.
  Bridge * bridge_ {nullptr};
  /// Whether any /system_state has arrived since the link came up.
  bool has_state_ {false};
  /// The published port, for the title: BARC Sim with SIM, BARC with the rest.
  uint8_t current_port_ {0};
  /// The last /link_state, and whether any arrived: when /system_state comes
  /// back it is repainted with it, because link_manager does not republish it.
  PortState port_;
  bool has_port_ {false};
  /// The last /system_state received; valid only when `has_state_`.
  Bridge::StateMsg last_state_;

  QMenu * m_file_ {nullptr};
  QMenu * m_language_ {nullptr};
  QMenu * m_extras_ {nullptr};
  QMenu * m_help_ {nullptr};
  QAction * a_gazebo_ {nullptr};
  /// Puts the simulator's loose objects back (the door's reset_world).
  QAction * a_reset_world_ {nullptr};
  /// Checkable; its mark is gamepad_driver's heartbeat, not the last click.
  QAction * a_pad_ {nullptr};
  /// Whether gamepad_driver is beating, as the node panel reads it.
  bool pad_on_ {false};
  /// Set by /gui_off: the window closes alone and the system stays up.
  bool alone_ {false};
  /// The strip buttons that open each drop-down menu. Their text is what is
  /// read on top; the QMenu's title is not shown anywhere.
  QToolButton * b_file_ {nullptr};
  QToolButton * b_extras_ {nullptr};
  QToolButton * b_help_ {nullptr};
  /// The tabs live in the top bar, not in a row of their own, and they are
  /// BUTTONS and not menu actions. See buildMenus() for why.
  std::vector<QToolButton *> contexts_;
  QAction * a_quit_ {nullptr};
  QAction * a_about_ {nullptr};
  QAction * a_routines_folder_ {nullptr};
  QAction * a_worlds_folder_ {nullptr};
  QAction * a_logs_folder_ {nullptr};
  QAction * a_guide_ {nullptr};
  QAction * a_terminal_ {nullptr};
  QAction * a_shortcuts_ {nullptr};
  QAction * a_pad_map_ {nullptr};
  /// Built with the window and hidden, connected to the bridge from the
  /// start: /controller_bindings is latched and arrives once, so a map built
  /// on the first click would wait for the next change to show anything.
  PadMap * pad_map_ {nullptr};
  TeachMini * teach_mini_ {nullptr};
  barc_interfaces::msg::TeachState::ConstSharedPtr teach_;
  /// A draft left behind is asked about once per window, not at every
  /// message: answered "later", it waits in the Teach page.
  bool pending_asked_ {false};
  bool asking_draft_ {false};
  QAction * a_language_[kNumLanguages] {nullptr, nullptr};

  QTabWidget * ribbon_ {nullptr};
  MotionTab * motion_ {nullptr};
  RoutinesTab * routines_ {nullptr};
  ToolTab * tool_ {nullptr};
  ModePanel * mode_ {nullptr};
  AlarmsPanel * alarms_ {nullptr};
  AlarmDialog * dialog_ {nullptr};
  LinkPanel * link_ {nullptr};
  PositionPanel * position_ {nullptr};
  JointsPanel * joints_ {nullptr};
  DriversPanel * drivers_ {nullptr};
  ControlModePanel * control_mode_ {nullptr};
  NodesPanel * nodes_ {nullptr};
  QCheckBox * advanced_ {nullptr};
  QLabel * corner_ {nullptr};
  QLabel * fps_ {nullptr};

  // The restart companion. Without it the interface goes silent for twenty to
  // thirty seconds and there is no way to tell whether the restart is running
  // or hung, which is when people press the button again.
  QDialog * dlg_restart_ {nullptr};
  QLabel * lbl_restart_ {nullptr};
  QLabel * restart_list_ {nullptr};
  QStringList expected_;
  /// Whether anybody has been seen going down. The same guard the watchdog
  /// uses: without it, the window closes itself on the first heartbeat --
  /// before the kill order has arrived -- and it looks as if nothing happened.
  bool restart_began_ {false};
  qint64 restart_since_ {0};

  // What is seen NOW and what is RAISED are two different lists, and the union
  // of both has to be painted. See refreshAlarms().
  std::vector<barc_interfaces::msg::Alarm> conditions_;
  std::vector<barc_interfaces::msg::Alarm> active_;
  TcpReading tcp_;
  QPushButton * b_home_ {nullptr};
  QPushButton * b_zero_ {nullptr};
  /// X=0, Y=0, Z=0. The text is not translated -- it is notation, not language.
  QPushButton * b_zero_axis_[3] {nullptr, nullptr, nullptr};
  /// Whether SET ZERO also takes the TCP's orientation as the zero's axes.
  QCheckBox * zero_rot_ {nullptr};
  QPushButton * estop_ {nullptr};
  bool estop_latched_ {false};
  /// How the stop button looks: 0 the stop, 1 rearm possible (the strip's
  /// orange: an action), 2 latched and not rearmable (the button down, or an
  /// alarm). Painted again only when it changes (paintEstop).
  int estop_look_ {-1};
  /// Restyles and retitles the stop button for the current state; does
  /// nothing if the look is unchanged, unless `force` is set.
  void paintEstop(bool force = false);
  LogPanel * log_ {nullptr};
  CommandLine * command_ {nullptr};
  View * view_ {nullptr};
};

}  // namespace barc_gui

#endif  // BARC_GUI__WINDOW_HPP_
