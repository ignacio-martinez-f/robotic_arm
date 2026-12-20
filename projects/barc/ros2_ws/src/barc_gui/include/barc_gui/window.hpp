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

#ifndef BARC_GUI__WINDOW_HPP_
#define BARC_GUI__WINDOW_HPP_

#include <functional>
#include <string>
#include <vector>

#include <QAction>
#include <QCheckBox>
#include <QComboBox>
#include <QCompleter>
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

#include "barc_gui/bridge.hpp"
#include "barc_gui/pad_map.hpp"
#include "barc_gui/teach.hpp"
#include "barc_gui/routines_tab.hpp"
#include "barc_gui/tool_tab.hpp"
#include "barc_gui/status_panels.hpp"
#include "barc_gui/tabs.hpp"
#include "barc_gui/view.hpp"

namespace barc_gui
{

/// The typeface of the numbers that are read at a glance.
/**
 * Monospaced so the columns do not dance: with a proportional one, a -100.0
 * and a 99.9 do not end in the same column and the eye has to reread each
 * line instead of sweeping over them.
 */
QFont mono(int point = 9);

/// The word for a mode, as the mode banner writes it, in the current language.
QString modeWord(uint8_t mode);

/// A label that tells when it is pressed.
class Clickable : public QLabel
{
  Q_OBJECT

public:
  using QLabel::QLabel;

signals:
  void pressed();

protected:
  void mousePressEvent(QMouseEvent * event) override;
};

/// What the arm is doing and what it will accept.
/**
 * The banner is deliberately smaller than the estop button. Both are bands of
 * colour in the same column, and if they compete for the eye the one that
 * matters in a hurry loses.
 */
class ModePanel : public QGroupBox
{
  Q_OBJECT

public:
  /// `foreign` translates what other nodes write. It comes in as a function
  /// and not as a pointer to the bridge so the panel cannot talk to ROS: here
  /// it only paints.
  /// `compact` leaves ONLY the band of colour: neither the detail nor the
  /// permissions.
  /**
   * That is how it goes in the motion menu, where the question is not "what
   * is going on" but "can I move now". Repeating there the whole panel of the
   * status tab would say the same thing twice and take room from the jog.
   */
  explicit ModePanel(std::function<QString(const QString &)> foreign,
    bool compact = false);
  void refresh(const Bridge::StateMsg & state);
  void markDisconnected();
  void retranslate();
  /// The recording mark at the right end of the band: a teaching session is
  /// open, with this many steps in its draft. It is in every tab's band, so
  /// leaving the Teach page for the jog does not hide that it goes on.
  void setRecording(bool active, int steps);

signals:
  /// The banner can be pressed: it leads to the alarm that is blocking motion.
  void pressed();
  /// And so can the recording mark: it leads to the Teach page.
  void recordingPressed();

private:
  std::function<QString(const QString &)> foreign_;
  bool compact_ {false};
  void draw(const QString & text, const QString & color);

  Clickable * banner_ {nullptr};
  Clickable * rec_ {nullptr};
  bool recording_ {false};
  int recorded_ {0};
  void drawRecording();
  QLabel * detail_ {nullptr};
  QLabel * permissions_ {nullptr};
  bool has_state_ {false};
  Bridge::StateMsg last_state_;
};

/// A combo box whose value the mouse wheel does not change.
/**
 * Inside a scrolling area, the wheel over a combo box changes ITS value
 * instead of moving the panel. That changes the reference frame by accident,
 * and with it the meaning of every number beside it. The event is IGNORED,
 * not consumed, so it goes up to the area and the panel moves, which is what
 * was being asked for.
 *
 * The same holds for the numeric boxes of the jog, which have the same
 * problem.
 */
class NoWheelCombo : public QComboBox
{
  Q_OBJECT

public:
  using QComboBox::QComboBox;

protected:
  void wheelEvent(QWheelEvent * event) override;
};

/// The text box for commands, with history on the arrow keys and, as one
/// types, a list under it of the commands the text finds.
/**
 * The list is a search, not a prefix match (CommandCatalog::completions()):
 * `zero` offers `set_zero` and `clear_zero`, `pinza` the tool's commands, by
 * name, keyword or summary, in either language. One command per row, read
 * downwards, with its summary. `/help ` offers the topics.
 *
 * Up and down walk the list while it is open and the history when it is
 * not; Enter or a click takes the highlighted row (Enter with none
 * highlighted sends what is written, as always); Tab takes the highlighted
 * row or the first; a command that takes an argument comes with a space after
 * it. Esc closes the list. Once the first word is a command the list stays
 * closed: what follows is its argument.
 */
class CommandLine : public QLineEdit
{
  Q_OBJECT

public:
  CommandLine();

protected:
  bool event(QEvent * event) override;
  void keyPressEvent(QKeyEvent * event) override;

private:
  void refreshList(const QString & text);
  void take(const QModelIndex & row);

  QStringList history_;
  int index_ {-1};
  QCompleter * completer_ {nullptr};
  QStandardItemModel * rows_ {nullptr};
  friend class Window;
};

/// What the system has been saying.
/**
 * EVERYTHING IS SHOWN, ALWAYS. No filter: eight lines fit easily in anyone's
 * memory, the rest scrolls, and a selector left on "errors only" hides
 * precisely the line that explained the error.
 *
 * Two kinds of line, kept apart on purpose: a line from another node arrives
 * already written and THE ORIGINAL is stored; an own line is stored as key
 * and arguments. Storing what was shown would leave half the panel in the
 * previous language after a switch.
 *
 * A line from another node is shown through `foreign`, the bridge's translation
 * cache: the nodes write in English and the operator may be reading Spanish.
 * The first paint shows the original; when the translation arrives the window
 * calls `retranslate()` and the panel is painted again.
 */
class LogPanel : public QWidget
{
  Q_OBJECT

public:
  explicit LogPanel(std::function<QString(const QString &)> foreign);
  void addEvent(const Bridge::EventMsg & event);
  void addOwn(int level, const QString & key,
    const QString & a1, const QString & a2);
  void wipe();
  void retranslate();

private:
  struct LogLine
  {
    int level;
    QString source;
    QString text;     // from another node: the original
    QString key;     // own: the key
    QString a1, a2;
  };

  void writeLine(const LogLine & line);
  void redraw();

  std::function<QString(const QString &)> foreign_;
  QTextEdit * view_ {nullptr};
  std::vector<LogLine> lines_;
};

class Window : public QMainWindow
{
  Q_OBJECT

public:
  explicit Window(Bridge * bridge);

  /// Builds the 3D view. Called AFTER `show()`: the RViz render needs a
  /// native window, which does not exist until the window is shown.
  void startView();

  /// Called on the way out by any routine, `app.quit()` included.
  void releaseResources();

public slots:
  void onState(barc_interfaces::msg::SystemState::ConstSharedPtr state);
  void onAlarms(barc_interfaces::msg::ActiveAlarms::ConstSharedPtr alarms);
  void onJoints(barc_gui::JointReadings joints);
  void onTcp(barc_gui::TcpReading tcp);
  void onNodes(barc_gui::NodeReadings nodes);
  /// A new translation of foreign text arrived: whatever uses it is repainted.
  void onTranslationsReady();
  void onFpsChanged(double fps);
  void onEvent(barc_interfaces::msg::EventLog::ConstSharedPtr event);
  void onConnectionChanged(bool connected);
  /// What link_manager publishes on /link_state.
  void onPort(barc_gui::PortState port);
  void onOwnLine(int level, QString key, QString a1, QString a2);

protected:
  void closeEvent(QCloseEvent * event) override;

private:
  QWidget * buildColumn();
  QWidget * buildStatusTab();
  static QWidget * withScroll(QWidget * content);
  void buildMenus();
  void retranslate();
  void updateStatusBar();
  void changeLanguage(Language language);
  void estopPressed();
  bool localCommand(const QString & text);
  /// /status: the mode, the port, the routine in progress and the pad, as
  /// lines of the log.
  void printStatus();
  /// /help [topic | command | word | console]: this window's commands and
  /// the door's, from the command catalogue (commands.hpp), as lines of the
  /// log, one item per line.
  void printHelp(const QString & what);
  void sendCommand();
  void launchDetached(const QString & command);
  void restartLayer();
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
  void refreshAlarms();
  void showAlarms();
  void showBlockingAlarm();
  void refreshPosition();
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

  Bridge * bridge_ {nullptr};
  bool has_state_ {false};
  /// The published port, for the title: BARC Sim with SIM, BARC with the rest.
  uint8_t current_port_ {0};
  /// The last /link_state, and whether any arrived: when /system_state comes
  /// back it is repainted with it, because link_manager does not republish it.
  PortState port_;
  bool has_port_ {false};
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
  void paintEstop(bool force = false);
  LogPanel * log_ {nullptr};
  CommandLine * command_ {nullptr};
  View * view_ {nullptr};
};

}  // namespace barc_gui

#endif  // BARC_GUI__WINDOW_HPP_
