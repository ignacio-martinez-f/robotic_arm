// The status tab: how the arm is, and where.
//
// Five boxes and a switch, in this order: what it is doing (the mode, which
// lives in window.hpp because it is also the banner), what needs attention,
// whether it answers, where the tip is, where each joint is, and -- only when
// asked for -- who is alive.
//
// THE ORDER IS NOT COSMETIC
//   This menu answers "how is the arm"; where it is comes second here, and the
//   per-node diagnosis is useful when something goes wrong and noise the rest
//   of the time, so it sits behind a switch instead of outside the program.

#ifndef BARC_GUI__STATUS_PANELS_HPP_
#define BARC_GUI__STATUS_PANELS_HPP_

#include <functional>
#include <vector>

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QElapsedTimer>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QStandardItemModel>
#include <QTimer>
#include <QToolButton>

#include <barc_interfaces/msg/alarm.hpp>
#include <barc_interfaces/msg/system_state.hpp>

#include "barc_gui/bridge.hpp"
#include "barc_gui/readings.hpp"

namespace barc_gui
{

class Clickable;   // in window.hpp

/// The three systems are the ones JogStep and Waypoint define.
/**
 * If they were read any other way here, the screen and the arm would be
 * talking about different points.
 */
enum class CoordSystem {Cartesian, Cylindrical, Spherical};

/// Where the tip is. One line, in machine coordinates.
/**
 * Compact on purpose: in this menu what matters is knowing WHERE it is, not
 * working with it. Choosing the frame and the coordinate system belongs to the
 * motion menu, which is the one that uses them -- having them here invites
 * changing them by accident and leaves the numbers meaning something else
 * without anything saying so.
 */
class PositionPanel : public QGroupBox
{
  Q_OBJECT

public:
  PositionPanel();
  /// Returns the same line it paints, so the corner does not compute it again.
  QString present(const TcpReading & tcp);
  /// Under which frame and in which system the numbers are being read.
  /**
   * It is NOT chosen here: it is shown. Choosing belongs to the motion menu,
   * which is the one that uses them. A drop-down in this tab invites changing
   * it by accident and leaves the numbers beside it meaning something else
   * without anything saying so. Showing it does matter: without the label,
   * three bare numbers do not say what they are measured against.
   */
  void setMode(bool relative, CoordSystem coord_system);
  /// The work zero, which the SYSTEM sets and not this window: here it is only
  /// subtracted. `is_set` tells "the zero is at the origin" from "there is no
  /// zero", which are different things and read the same if you only look at
  /// three numbers.
  void setOrigin(double x, double y, double z, bool is_set);
  /// The machine zero: where the tip lands with the joints at their zero. It
  /// is what MPos takes as its origin, and not the base_link origin -- that one
  /// is inside the machine and the arm cannot go there.
  void setMachineZero(double x, double y, double z);
  void retranslate();

private:
  QString compose(double x, double y, double z) const;

  QLabel * e_machine_ {nullptr};
  QLabel * line_ {nullptr};
  QLabel * e_work_ {nullptr};
  QLabel * work_ {nullptr};
  QLabel * e_base_ {nullptr};
  QLabel * base_ {nullptr};
  QLabel * note_ {nullptr};
  QLabel * mode_ {nullptr};
  TcpReading last_reading_;
  bool relative_ {false};
  CoordSystem coord_system_ {CoordSystem::Cartesian};
  double origin_[3] {0.0, 0.0, 0.0};
  bool origin_set_ {false};
  double machine_[3] {0.0, 0.0, 0.0};
};

/// Where each joint is, and what the arm says about its encoder.
/**
 * POSITION, NOT VELOCITY OR EFFORT. Gazebo publishes all three and the real
 * arm can only report the first; a panel that fills in simulation and empties
 * on the bench is designed against the wrong machine.
 *
 * "ok" MEANS NOBODY HAS SAID ANYTHING, not that it was checked -- that is why
 * it shows in grey and not in green.
 */
class JointsPanel : public QGroupBox
{
  Q_OBJECT

public:
  JointsPanel();
  void refresh(const JointReadings & joints);
  void retranslate();

private:
  struct Row {QLabel * value; QLabel * state; QLabel * unit;};
  Row & row(const QString & name);

  QGridLayout * grid_ {nullptr};
  QLabel * note_ {nullptr};
  std::vector<QString> order_;
  std::vector<Row> rows_;
  JointReadings last_joints_read_;
};

/// Who is alive. Behind the advanced switch.
/**
 * Listening to the heartbeats does NOT make this a second watchdog: nothing is
 * judged or alarmed here, only shown. Who decides whether an absent node is a
 * problem -- and how severe -- is system_watchdog, and this window learns it
 * from the alarm like everyone else.
 */
class NodesPanel : public QGroupBox
{
  Q_OBJECT

public:
  /// `foreign` translates the heartbeat detail each node writes in English.
  explicit NodesPanel(std::function<QString(const QString &)> foreign);
  void refresh(const NodeReadings & nodes);
  /// The last thing known, for whoever needs the list and not another copy.
  const NodeReadings & latest() const {return latest_;}
  void retranslate();

private:
  void draw();

  std::function<QString(const QString &)> foreign_;
  QLabel * lines_ {nullptr};
  NodeReadings latest_;
};

class NoWheelCombo;   // in window.hpp

/// The word the gate uses for a port ("sim", "usb", "wifi"), for `connect` and
/// `rescan`. Empty for NONE.
/**
 * It sits next to the panel because everything port-specific on the screen
 * lives in one place, the table in status_panels.cpp: the application is three
 * operating modes in one program, and whoever is not the panel does not ask
 * which one.
 */
QString portWord(int port);

/// Through what the arm is reached, to what, and whether it answers.
/**
 * The bCNC connection panel, adapted, in two levels. The first row is THROUGH
 * WHAT: Simulator, USB or WiFi, with the Open/Close button. The second is TO
 * WHAT, and it changes with the first: the world in the simulator, the serial
 * device on USB, the network this computer is on on WiFi (one entry, with its
 * signal; available only when it is the arm's). Both are filled with what
 * link_manager found on this computer; they are chosen, not typed. Below, the
 * rest: whether there is a link, the physical button, the frame, the age of
 * the state and how to fix it when it is missing.
 *
 * Everything painted comes from /system_state and /link_state. The two
 * drop-downs are the only part of the panel composed locally -- like a set of
 * coordinates before pressing move -- and as soon as a port is set they show
 * the published one, not the clicked one. Open, Close and the rescan button
 * are requests to the gate: nothing changes on screen for pressing them,
 * except that Open/Close goes dim until the phase changes.
 *
 * Without a link the system authorises nothing -- mode_manager sees to that,
 * not this window -- so nothing needs blocking here: what is needed is SAYING
 * HOW TO FIX IT, and that depends on the port. In the simulator a dropped link
 * means Gazebo went away, and sending the operator off to look for a WiFi
 * would be sending them after something that does not exist.
 */
class LinkPanel : public QGroupBox
{
  Q_OBJECT

public:
  /// `foreign` translates what link_manager writes in English: the phase detail,
  /// the help line and the reasons behind what is not available.
  LinkPanel(const QString & network, std::function<QString(const QString &)> foreign);
  void refresh(const barc_interfaces::msg::SystemState & state);
  void refreshPort(const PortState & port);
  void markDisconnected();
  void setAge(double seconds);
  void retranslate();
  /// Paints again only what comes from link_manager, for when a translation
  /// arrives. The option list is not rebuilt: that would close it under the
  /// operator's cursor if it happened to be open.
  void redrawForeign();

signals:
  /// Open through the chosen port, with the chosen option (empty: default).
  void openRequested(int port, QString option);
  void closeRequested();
  /// Search again in the second row of the chosen port: on SIM it rereads the
  /// worlds folder (and restores the default one if missing); on USB it looks
  /// for serial devices again; on WiFi it reads again which network this
  /// computer is on.
  void rescanRequested(int port);
  /// Open the worlds folder in the file browser: a desktop matter.
  void worldsRequested();

private:
  QString howToConnect() const;
  QString portName(uint8_t port) const;
  uint8_t shownMode() const;
  void drawPort();
  void drawOptions();
  void drawHelp();
  void drawLink();

  std::function<QString(const QString &)> foreign_;
  QLabel * e_port_ {nullptr};
  NoWheelCombo * port_ {nullptr};
  QToolButton * rescan_ {nullptr};
  QPushButton * open_ {nullptr};
  QLabel * e_option_ {nullptr};
  NoWheelCombo * option_ {nullptr};
  QLabel * help_ {nullptr};
  QToolButton * worlds_ {nullptr};
  QLabel * link_ {nullptr};
  QLabel * detail_ {nullptr};
  QProgressBar * progress_ {nullptr};
  QLabel * button_ {nullptr};
  QLabel * frame_ {nullptr};
  QLabel * age_ {nullptr};
  QLabel * how_ {nullptr};
  /// An Open or Close requested and not yet answered. It runs from the click
  /// until /link_state changes phase, or 3 s if it does not (a rejection), and
  /// while it runs the button is dim: a double click would send two requests,
  /// and the second would come back as a red rejection right after an Open
  /// that was going fine. It never ends sooner than a double click after the
  /// press (`since_click_`): the second click would cancel what the first one
  /// asked for.
  QTimer * pending_ {nullptr};
  QElapsedTimer since_click_;
  QString network_;
  bool has_state_ {false};
  /// Whether any /link_state has arrived. It is false only before the first
  /// one: a gap in /system_state does not clear it, because link_manager does
  /// not republish a steady CONNECTED and the panel would sit at NO SYSTEM
  /// with everything alive.
  bool has_port_ {false};
  /// Whether a port was set: when it closes, the first row goes back to the
  /// "choose" entry.
  bool had_port_ {false};
  /// The last thing the operator chose on each port, so it is not lost when
  /// switching port and back. Indexed like PortState (port - 1).
  QString chosen_[PortState::kPorts];
  barc_interfaces::msg::SystemState last_state_;
  PortState port_state_;
};

/// How many alarms there are and how severe. The detail, on click.
/**
 * It ALWAYS takes the same space, whether it has something to say or not. A
 * block that appears and disappears grows the window off the screen just when
 * something goes wrong, which is when chasing edges is least welcome.
 */
class AlarmsPanel : public QGroupBox
{
  Q_OBJECT

public:
  AlarmsPanel();
  void refresh(const std::vector<barc_interfaces::msg::Alarm> & alarms);
  void retranslate();

signals:
  void pressed();

private:
  void draw();

  Clickable * count_ {nullptr};
  QLabel * hint_ {nullptr};
  std::vector<barc_interfaces::msg::Alarm> alarms_;
};

/// The bubble: what is raised, with code, cause and remedy.
/**
 * IT IS NOT MODAL, and not for convenience. A modal dialog -- or one with
 * `Qt::Popup`, which grabs the mouse -- swallows the first click it gets: the
 * operator would press the stop and only manage to close this window. A stop
 * two clicks away is not a stop. So this one stays open, can be moved, and
 * takes the first click from nobody.
 */
class AlarmDialog : public QDialog
{
  Q_OBJECT

public:
  AlarmDialog(QWidget * parent, Bridge * bridge, bool has_restart);
  void present(const std::vector<barc_interfaces::msg::Alarm> & alarms);
  void retranslate();

signals:
  void clearRequested();
  void restartRequested();

private:
  void draw();

  Bridge * bridge_ {nullptr};
  QLabel * body_ {nullptr};
  QPushButton * clear_ {nullptr};
  QPushButton * restart_ {nullptr};
  QPushButton * close_ {nullptr};
  std::vector<barc_interfaces::msg::Alarm> alarms_;
};

}  // namespace barc_gui

#endif  // BARC_GUI__STATUS_PANELS_HPP_
