// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The slots of the Window that receive what the bridge reports (state, alarms,
// joints, tip, nodes, port, events) and repaint the panels. The rest of the
// class is in window.cpp, window_layout.cpp, window_language.cpp,
// window_commands.cpp, window_restart.cpp, window_help.cpp and window_teach.cpp.

#include "barc_gui/window.hpp"

#include "barc_gui/units.hpp"

#include <QRegularExpression>
#include "barc_gui/texts.hpp"
#include "barc_gui/command_line.hpp"
#include "barc_gui/log_panel.hpp"
#include "barc_gui/mode_panel.hpp"

namespace barc_gui
{

// ------------------------------------------------------------------ data
void Window::onState(barc_interfaces::msg::SystemState::ConstSharedPtr state)
{
  last_state_ = *state;
  const bool first = !has_state_;
  has_state_ = true;
  if (first) {
    updateSimActions();   // the system answers again: the port decides
  }
  mode_->refresh(last_state_);
  link_->refresh(last_state_);
  joints_->refreshState(last_state_);
  drivers_->refreshState(last_state_);
  control_mode_->refreshState(last_state_);
  // The work zero is set by the system, not by this window. Here it is only
  // kept so it can be subtracted when the motion menu asks for relative.
  motion_->refresh(last_state_);
  routines_->refresh(last_state_);
  tool_->refresh(last_state_);
  teach_mini_->refresh(last_state_);
  // The state carries the RAISED alarm, which may not be in /active_alarms.
  refreshAlarms();

  if (last_state_.estop_latched != estop_latched_) {
    const bool rearmed = estop_latched_ && !last_state_.estop_latched;
    estop_latched_ = last_state_.estop_latched;
    retranslate();
    // A STOP HOLDS THE TEACHING SESSION, and rearming does not put it back by
    // itself: what was being taught may be why the stop was pressed. So once
    // rearmed it is asked -- go on with the draft, or discard it.
    if (rearmed && teach_ && teach_->active) {
      askDraft(T("teach_rearmed_text"));
    }
  }
  // The button down and up again changes the look with the latch unchanged.
  paintEstop();
  updateStatusBar();
}

void Window::onEvent(barc_interfaces::msg::EventLog::ConstSharedPtr event)
{
  log_->addEvent(*event);
}

void Window::onConnectionChanged(bool connected)
{
  if (!connected) {
    has_state_ = false;
    mode_->markDisconnected();
    link_->markDisconnected();
    joints_->markDisconnected();
    drivers_->markDisconnected();
    control_mode_->markDisconnected();
    updateSimActions();
    updateStatusBar();
    return;
  }
  // /system_state is back -- the layer restarted, or DDS hit a bump.
  // /link_state is not republished on a steady CONNECTED, so no new one will
  // come to repaint the panel and the view: they are repainted with the last.
  // With none yet there is nothing to repaint, and nothing is made up.
  if (has_port_) {
    link_->refreshPort(port_);
    view_->onPort(port_);
  }
  updateSimActions();
}

void Window::updateSimActions()
{
  // Only with the simulator connected: with USB, WiFi, no port, a port still
  // connecting or lost, or the system not answering, there is no Gazebo to
  // open a window on or to put a world back in. The Gazebo window also needs
  // the installation to say how to open it: nothing is guessed, as with
  // shutdown and restart.
  const bool sim = has_state_ && has_port_ && port_.port == PortState::SIM &&
    port_.phase == PortState::CONNECTED;
  a_gazebo_->setEnabled(sim && !bridge_->gazeboCommand().isEmpty());
  a_reset_world_->setEnabled(sim);
}

void Window::onPort(barc_gui::PortState port)
{
  port_ = port;
  has_port_ = true;
  updateSimActions();
  link_->refreshPort(port);
  joints_->refreshPort(port);
  drivers_->refreshPort(port);
  control_mode_->refreshPort(port);
  // The title follows the port: BARC Sim with the simulator, BARC with the rest.
  if (port.port != current_port_) {
    current_port_ = port.port;
    retranslate();
  }
}

void Window::onAlarms(barc_interfaces::msg::ActiveAlarms::ConstSharedPtr alarms)
{
  conditions_ = alarms->alarms;
  refreshAlarms();
}

void Window::refreshAlarms()
{
  // What needs attention is TWO different things, and both are needed.
  // /active_alarms says which conditions are seen at this instant;
  // SystemState says which one is RAISED. When a condition goes away -- the
  // missing node is relaunched -- the list empties but the alarm stays up
  // waiting for a clear_alarm, because this system does not take a fault as
  // seen just because it stopped happening.
  //
  // Feeding the box from the list alone would make it say "no alarms" with an
  // alarm raised and the arm waiting for someone to clear it.
  using E = barc_interfaces::msg::SystemState;
  std::vector<barc_interfaces::msg::Alarm> present = conditions_;
  if (has_state_ && last_state_.alarm_cause != E::ALARM_NONE) {
    bool repeated = false;
    for (const auto & a : present) {
      if (a.cause == last_state_.alarm_cause) {
        repeated = true;
      }
    }
    if (!repeated) {
      barc_interfaces::msg::Alarm raised;
      raised.cause = last_state_.alarm_cause;
      raised.severity = last_state_.alarm_severity;
      raised.detail = last_state_.alarm_detail;
      raised.action = last_state_.alarm_action;
      present.push_back(raised);
    }
  }
  active_ = present;
  alarms_->refresh(present);
  // If it is already open, it refreshes itself: an open bubble that does not
  // notice the alarm changed is worse than not having it.
  if (dialog_->isVisible()) {
    dialog_->present(present);
  }
}

void Window::showAlarms()
{
  dialog_->present(active_);
  dialog_->show();
  dialog_->raise();
}

void Window::showBlockingAlarm()
{
  // From the banner: only the one that is blocking motion. The others, if
  // any, are in their box. Putting them all here would mix up "why does it
  // not move" with "what else is going on".
  using E = barc_interfaces::msg::SystemState;
  std::vector<barc_interfaces::msg::Alarm> blocking;
  for (const auto & a : active_) {
    if (a.severity != E::SEVERITY_NOTICE) {
      blocking.push_back(a);
    }
  }
  dialog_->present(blocking.empty() ? active_ : blocking);
  dialog_->show();
  dialog_->raise();
}

void Window::onJoints(barc_gui::JointReadings joints)
{
  joints_->refresh(joints);
  motion_->setJoints(joints);
}

void Window::onTcp(barc_gui::TcpReading tcp)
{
  tcp_ = tcp;
  refreshPosition();
}

void Window::refreshPosition()
{
  // Computed once and painted in both places. The panel and the corner have
  // to say the same; computing it twice is how they end up saying different
  // things.
  // The corner shows WPos, the system the operator works in.
  const QString where = position_->present(tcp_);
  if (!tcp_.valid || !tcp_.wpos_valid) {
    corner_->setText(QStringLiteral("|  ") + where);
  } else {
    // The orientation follows the position: where the tip is says little
    // without how it is turned. Angles in the window's unit, like every other
    // angle on screen, and seven characters wide in both units ("-180.00",
    // " -3.142"), so the line keeps its length when the unit or a sign changes
    // and the numbers do not jump sideways under the eye.
    // A bar in front of every value, the position's included, and in front
    // of the fps beside it: with twelve figures on one line, spaces alone let
    // a value run into the next label.
    QString line = where;
    line.replace(QRegularExpression(QStringLiteral("\\s{2,}(?=[A-Za-z])")),
      QStringLiteral("  |  "));
    const int dec = units().decimals();
    corner_->setText(QStringLiteral("|  %1  |  R %2  |  P %3  |  Y %4")
      .arg(line)
      .arg(units().present(tcp_.wpos.rx), 7, 'f', dec)
      .arg(units().present(tcp_.wpos.ry), 7, 'f', dec)
      .arg(units().present(tcp_.wpos.rz), 7, 'f', dec));
  }
  motion_->setTcp(tcp_);
}

void Window::onNodes(barc_gui::NodeReadings nodes)
{
  nodes_->refresh(nodes);
  link_->setAge(bridge_->secondsSinceState());
  // The pad's mark says what the system says: on while gamepad_driver beats.
  pad_on_ = false;
  for (const auto & n : nodes) {
    if (n.name == QLatin1String("gamepad_driver")) {
      pad_on_ = n.alive;
      break;
    }
  }
  a_pad_->setChecked(pad_on_);
  followRestart(nodes);
}

void Window::onFpsChanged(double fps)
{
  fps_->setText(QStringLiteral("|  ") + T("view_fps").arg(fps, 0, 'f', 0));
}

void Window::openGazebo()
{
  // Launched detached and not waited for: it is a simulator window, not an
  // order to the arm. Closing it later does not stop the simulation -- the
  // server keeps publishing /joint_states, which is all the watchdog looks at
  // -- so it can be opened and closed as many times as needed.
  log_->addOwn(0, QStringLiteral("extras_gazebo_launched"),
    QString(), QString());
  launchDetached(bridge_->gazeboCommand());
}

void Window::togglePad()
{
  // The other way from what the heartbeat says, not from the mark Qt has
  // just flipped: the mark goes back to the heartbeat at once and moves when
  // gamepad_driver starts or stops beating. The script announces a stop to
  // the watchdog before killing, so switching it off raises no alarm.
  const bool on = !pad_on_;
  a_pad_->setChecked(pad_on_);
  log_->addOwn(0, QString::fromLatin1(on ? "extras_pad_on" : "extras_pad_off"),
    QString(), QString());
  launchDetached(QStringLiteral("\"%1\" %2")
    .arg(bridge_->padCommand(), on ? QStringLiteral("start") : QStringLiteral("stop")));
}

void Window::onTranslationsReady()
{
  // Only what paints foreign text. Repainting the whole window would work the
  // same and would steal the focus from the command line every time the
  // system said something new.
  routines_->repaintForeign();
  tool_->repaintForeign();
  if (has_state_) {
    mode_->refresh(last_state_);
  }
  if (dialog_->isVisible()) {
    dialog_->present(active_);
  }
  log_->retranslate();
  // The link and node panels also show link_manager's and the heartbeats'
  // own words; both repaint without rebuilding their lists.
  link_->redrawForeign();
  nodes_->retranslate();
}

void Window::onOwnLine(int level, QString key, QString a1, QString a2)
{
  log_->addOwn(level, key, a1, a2);
}

}  // namespace barc_gui
