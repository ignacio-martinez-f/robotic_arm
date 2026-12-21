// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The status tab: how the arm is, and where.
//
// Five boxes and a switch, in this order: what it is doing (the mode, which
// lives in mode_panel.hpp because it is also the banner), what needs attention,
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

class Clickable;   // in clickable.hpp

/// The three systems are the ones JogStep and Waypoint define.
/**
 * If they were read any other way here, the screen and the arm would be
 * talking about different points.
 */
enum class CoordSystem {Cartesian, Cylindrical, Spherical};

// ------------------------------------------------------------------------
// What the drives strip, the driver toggles and "Set zero" may do, decided
// from what is published and nothing else. Free functions, so the tests can
// pin them without a display.
// ------------------------------------------------------------------------

/// The drives strip at the bottom of the link panel: what it says, its colour,
/// whether it can be pressed and what pressing it asks for.
struct DrivesLook
{
  enum Action {NONE, ENABLE, DISABLE, REARM};
  const char * key;      ///< its word: drives_disarmed, _armed, _stopped, _rearm
  const char * colour;
  bool can;
  Action action;
  const char * tip;      ///< its tooltip's key
};

/// The strip from /system_state alone. `has_state` false: nothing known.
/**
 *   grey       no arm: nothing to press
 *   red        Desarmado: press to arm (ENABLE)
 *   amber      Armado, the first HOME not done yet
 *   green      Armado: press, in IDLE, to disarm (DISABLE, after a question)
 *   dark red   En paro: the stop latched with the button down or an alarm
 *              that blocks: nothing to press
 *   orange     Rearmar after a stop (REARM, the door's `estop`), or after a
 *              driver was changed by hand (drivers_by_hand): ENABLE again,
 *              which turns every driver on and sends the arm HOME first
 */
DrivesLook drivesLook(bool has_state, const barc_interfaces::msg::SystemState & state);

/// Whether a latched stop can be released from the screen: the button on the
/// arm is up and no alarm blocks it. A joint that did not follow its order
/// (ALARM_ENCODER_MISMATCH) does not block it: that alarm comes from the stop
/// itself, and releasing the stop is what clears it (the owner, 2026-12-07).
/// The big stop button and the drives strip ask the same question here.
bool stopReleasable(const barc_interfaces::msg::SystemState & state);

/// Whether the port is the real arm's: USB or WiFi. The firmware's readiness,
/// the encoders and the drivers exist only there.
bool realArm(const PortState & port);

/// Why the driver toggles cannot be used now, as a text key; empty when they
/// can: the real arm, connected, armed, no stop latched and nothing moving
/// (what mode_manager's set_driver asks too).
QString driversBlocked(
  bool has_state, const barc_interfaces::msg::SystemState & state, const PortState & port);

/// The drivers panel's one button for all six: its text key and what it
/// asks for, from the drivers energised as the firmware reports them
/// (ArmReadiness.drives). Any off (or nothing known): `drv_all_on`, every
/// driver on; all six on: `drv_all_off`, every driver off. Either way by
/// hand: the arm stays DISABLED (energised is not armed). It can be pressed
/// when the boxes can (driversBlocked).
const char * allDriversToggle(const ReadinessReading & readiness, bool * on);

/// Why one encoder's "Set zero" cannot be used now, as a text key; empty when
/// it can: the real arm, connected, disarmed (the firmware refuses a zero
/// while armed; all six drivers on by hand is not armed), that encoder
/// reading, and no other zero waiting for its answer.
QString zeroBlocked(
  bool has_state, const barc_interfaces::msg::SystemState & state, const PortState & port,
  bool encoder_valid, bool pending);

/// The text key of one joint's control mode in the Joints box (contract 3):
/// `ctl_open`, `ctl_closed`, or `ctl_closed_open` when it is configured
/// closed loop and runs open loop (its encoder not reading, or no zero saved).
const char * controlModeKey(bool closed_loop, bool closed_active);

/// Why the Control mode box cannot be used now, as a text key; empty when it
/// can: the real arm connected, a firmware of this BARC's contract (version
/// 3 has the control mode; one of another version does not), its encoders
/// reported, no other change waiting for its answer, not armed (BARC's
/// state, SystemState.drives_enabled; all six on by hand is not armed) and
/// nothing moving. arm_control
/// asks the same before it sends it, and the firmware has the last word.
QString controlModeBlocked(
  bool has_state, const barc_interfaces::msg::SystemState & state, const PortState & port,
  const ReadinessReading & readiness, bool encoders_known, bool pending);

/// The Control mode box's one button that turns everything over: its text
/// key and the mask it asks for. Every joint closed loop on the board:
/// `ctl_all_open_button`, mask 0; anything else (none known included):
/// `ctl_all_closed_button`, mask 63.
const char * controlModeToggle(int board_mask, unsigned * target);

/// The door's argument for a closed-loop mask: `closed:j1,j2,j5`,
/// `closed:all` or `closed:none` (input_router's `control_mode`).
QString controlModeArgument(unsigned closed_mask);

/// The text key of one of the arming checklist's checks (ArmReadiness.
/// checks_failed: can, node, encoders, drivers, tilt, config, stop); empty for
/// a name this window does not know, which is then shown as it came.
QString checkKey(const QString & name);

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
  /// Returns the WPos line it paints, so the corner does not compute it again.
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
  void retranslate();

private:
  QString compose(double x, double y, double z) const;

  QLabel * e_machine_ {nullptr};
  QLabel * line_ {nullptr};
  QLabel * e_work0_ {nullptr};
  QLabel * work0_ {nullptr};
  QLabel * e_work_ {nullptr};
  QLabel * work_ {nullptr};
  QLabel * e_base_ {nullptr};
  QLabel * base_ {nullptr};
  QLabel * note_ {nullptr};
  QLabel * mode_ {nullptr};
  TcpReading last_reading_;
  bool relative_ {false};
  CoordSystem coord_system_ {CoordSystem::Cartesian};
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
  /// The real arm's encoders (/arm_encoders): each one's own angle beside its
  /// joint, and its "Set zero" button. Both columns exist only on USB and
  /// WiFi.
  void refreshEncoders(const EncoderReadings & encoders);
  void refreshState(const barc_interfaces::msg::SystemState & state);
  void refreshPort(const PortState & port);
  /// Without /system_state the buttons go dim: nothing is known.
  void markDisconnected();
  /// A zero of `joint` was sent: every "Set zero" goes dim until its answer.
  void startZero(int joint);
  /// The answer to a zero arrived (or never will): the buttons light again.
  void zeroAnswered(int joint);
  void retranslate();

signals:
  /// "Set zero" pressed for joint `joint` (1..6). The window asks first.
  void zeroRequested(int joint);

private:
  struct Row
  {
    QLabel * value; QLabel * state; QLabel * unit;
    QLabel * encoder; QLabel * mode; QToolButton * zero;
    int number;   ///< 1..6 once the encoders said which one it is; 0 before
    bool valid;   ///< its encoder's valid bit, last read
  };
  Row & row(const QString & name);
  void retranslateRow(Row & r);
  void drawEncoders();

  QGridLayout * grid_ {nullptr};
  QLabel * note_ {nullptr};
  std::vector<QString> order_;
  std::vector<Row> rows_;
  JointReadings last_joints_read_;
  EncoderReadings encoders_;
  barc_interfaces::msg::SystemState state_;
  bool has_state_ {false};
  PortState port_;
  /// The joint whose zero is waiting for its answer, 0 for none. A second
  /// zero is not sent over the first; a timer gives up on an answer that
  /// never comes (arm_control answers within about 3 s).
  int pending_ {0};
  QTimer * pending_timer_ {nullptr};
};

/// One toggle per driver, behind the Advanced switch: the real arm only.
/**
 * Each box says whether that joint's driver is ENERGISED as the firmware
 * reports it (ArmReadiness.drives); disarmed, every one is off. A click does
 * not change the box: the window warns first, and mode_manager's set_driver
 * is called only on yes. From then on the arm stays still and refuses every
 * motion (SystemState.drivers_by_hand) until it is armed again with every
 * driver on: the drives strip says "Rearmar" for it.
 */
class DriversPanel : public QGroupBox
{
  Q_OBJECT

public:
  DriversPanel();
  void refreshState(const barc_interfaces::msg::SystemState & state);
  void refreshPort(const PortState & port);
  void refreshReadiness(const ReadinessReading & readiness);
  void markDisconnected();
  void retranslate();

signals:
  /// A box clicked: turn joint `joint`'s driver on or off. Nothing changed yet.
  void driverRequested(int joint, bool on);
  /// "Energizar todos" (true) or "Desenergizar todos" (false) pressed.
  /// Nothing changed yet: the window warns.
  void allDriversRequested(bool on);

private:
  void draw();

  QLabel * note_ {nullptr};
  QCheckBox * boxes_[6] {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  QPushButton * all_ {nullptr};
  QLabel * why_ {nullptr};
  barc_interfaces::msg::SystemState state_;
  bool has_state_ {false};
  PortState port_;
  ReadinessReading readiness_;
};

/// Each joint's control mode, behind the Advanced switch: the real arm only.
/**
 * One box per joint, ticked for closed loop (a PID on its encoder corrects the
 * steps), clear for open loop (the steps alone), and Apply. The boxes show the
 * mode configured on the board (EncoderState.closed_loop) until one is
 * clicked; then they show the choice, and Apply sends the whole set after a
 * question. The board saves it in its flash and takes it only with the arm
 * disarmed and still; what it did comes back in /arm_encoders, and the boxes
 * follow the board again once it says so (or 6 s later).
 */
class ControlModePanel : public QGroupBox
{
  Q_OBJECT

public:
  ControlModePanel();
  void refreshEncoders(const EncoderReadings & encoders);
  void refreshState(const barc_interfaces::msg::SystemState & state);
  void refreshPort(const PortState & port);
  void refreshReadiness(const ReadinessReading & readiness);
  void markDisconnected();
  /// The mask was sent: everything dim until the board reports it, the door
  /// refuses it, or 6 s pass.
  void startApply(unsigned closed_mask);
  /// The door's answer: a refusal ends the wait at once.
  void applyAnswered(bool answered, bool success);
  void retranslate();

signals:
  /// Apply pressed with this mask (bit j: joint j+1 closed). Nothing sent yet:
  /// the window asks first.
  void modeRequested(unsigned closed_mask);

private:
  void draw();
  unsigned boxesMask() const;
  /// The board's configured mask; -1 with no encoders data.
  int boardMask() const;

  QLabel * note_ {nullptr};
  QCheckBox * boxes_[6] {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  QPushButton * apply_ {nullptr};
  /// Every joint closed, or every joint open: the label follows the board.
  QPushButton * all_ {nullptr};
  QLabel * board_ {nullptr};
  QLabel * why_ {nullptr};
  EncoderReadings encoders_;
  barc_interfaces::msg::SystemState state_;
  bool has_state_ {false};
  PortState port_;
  ReadinessReading readiness_;
  /// The operator's choice, -1 while the boxes follow the board.
  int edited_ {-1};
  /// The mask sent and not yet reported by the board, -1 for none.
  int pending_ {-1};
  QTimer * pending_timer_ {nullptr};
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

class NoWheelCombo;   // in no_wheel_combo.hpp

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
  /// /arm_readiness: the firmware line and, when the arm cannot be armed,
  /// why. Shown only on USB and WiFi, connected.
  void refreshReadiness(const ReadinessReading & readiness);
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
  /// The drives strip pressed while DISABLED: enable (the door's `enable`).
  void enableRequested();
  /// The drives strip pressed while enabled: disable, once confirmed.
  void disableRequested();
  /// The strip pressed while stopped and rearmable: rearm (the door's `estop`).
  void rearmRequested();
  /// The strip pressed after a driver was changed by hand comes out as
  /// enableRequested: mode_manager's enable is the rearm then.

private:
  void drawDrives();
  QString howToConnect() const;
  QString portName(uint8_t port) const;
  uint8_t shownMode() const;
  void drawPort();
  void drawOptions();
  void drawHelp();
  void drawLink();
  void drawReadiness();

  std::function<QString(const QString &)> foreign_;
  QLabel * e_port_ {nullptr};
  NoWheelCombo * port_ {nullptr};
  QToolButton * rescan_ {nullptr};
  QPushButton * open_ {nullptr};
  QPushButton * drives_ {nullptr};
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
  QLabel * firmware_ {nullptr};
  QLabel * readiness_ {nullptr};
  ReadinessReading readiness_state_;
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
