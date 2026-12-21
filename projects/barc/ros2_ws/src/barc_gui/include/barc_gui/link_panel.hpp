// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The link box of the status column. Implemented in link_panel.cpp (build and
// refresh) and link_panel_draw.cpp (painting).

#ifndef BARC_GUI__LINK_PANEL_HPP_
#define BARC_GUI__LINK_PANEL_HPP_

#include <functional>

#include <QElapsedTimer>
#include <QGroupBox>
#include <QLabel>
#include <QProgressBar>
#include <QPushButton>
#include <QString>
#include <QTimer>
#include <QToolButton>

#include <barc_interfaces/msg/system_state.hpp>

#include "barc_gui/readings.hpp"

namespace barc_gui
{

class NoWheelCombo;   // in no_wheel_combo.hpp

/// The word the gate uses for a port ("sim", "usb", "wifi"), for `connect` and
/// `rescan`. Empty for NONE.
/**
 * It sits next to the panel because everything port-specific on the screen
 * lives in one place, the table in link_port.cpp: the application is three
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
  /// `network` is the WiFi network the arm's access point is called, for the
  /// help line.
  LinkPanel(const QString & network, std::function<QString(const QString &)> foreign);
  /// The last /system_state: the physical button, the frame and the drives
  /// strip. Called with every state message.
  void refresh(const barc_interfaces::msg::SystemState & state);
  /// The last /link_state: phase, port, options and detail. Called when the
  /// port state changes; it ends the wait of an Open or Close.
  void refreshPort(const PortState & port);
  /// /arm_readiness: the firmware line and, when the arm cannot be armed,
  /// why. Shown only on USB and WiFi, connected.
  void refreshReadiness(const ReadinessReading & readiness);
  /// Without /system_state nothing is known about the arm (the port still is):
  /// everything about the arm is painted as unknown.
  void markDisconnected();
  /// How long ago the last /system_state arrived, in seconds; shown only when
  /// it starts to mean something (1.5 s or more).
  void setAge(double seconds);
  /// Sets the texts in the language in use. Called by the window when the
  /// language changes.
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
  /// Also what comes out when it is pressed after a driver was changed by hand:
  /// mode_manager's enable is the rearm then.
  void enableRequested();
  /// The drives strip pressed while enabled: disable, once confirmed.
  void disableRequested();
  /// The strip pressed while stopped and rearmable: rearm (the door's `estop`).
  void rearmRequested();

private:
  /// Paints the drives strip from the last state.
  void drawDrives();
  /// What to do to connect on the port in use, or after a failure.
  QString howToConnect() const;
  /// The name of `port` in the language in use; empty if it is none.
  QString portName(uint8_t port) const;
  /// The port the second row speaks of: the published one, or the chosen one.
  uint8_t shownMode() const;
  /// Paints the first row and the Open/Close button.
  void drawPort();
  /// Fills the second row (the list of options) for the port shown.
  void drawOptions();
  /// Paints the help line under the second row.
  void drawHelp();
  /// Paints the link line, the detail, the busy bar and the how-to-fix box.
  void drawLink();
  /// Paints the firmware line and why the arm cannot be armed.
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

}  // namespace barc_gui

#endif  // BARC_GUI__LINK_PANEL_HPP_
