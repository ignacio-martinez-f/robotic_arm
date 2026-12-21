// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Window's language and look: changing the language, rewriting every visible
// text, the stop button's look and the status bar message. The rest of the class
// is in window.cpp, window_layout.cpp, window_updates.cpp, window_commands.cpp,
// window_restart.cpp, window_help.cpp and window_teach.cpp.

#include "barc_gui/window.hpp"

#include "barc_gui/link_panel.hpp"
#include "barc_gui/status_logic.hpp"

#include <QStatusBar>
#include "barc_gui/texts.hpp"
#include "barc_gui/command_line.hpp"
#include "barc_gui/log_panel.hpp"
#include "barc_gui/mode_panel.hpp"

namespace barc_gui
{

// ----------------------------------------------------------- translation
void Window::changeLanguage(Language language)
{
  if (!t().change(language)) {
    return;
  }
  // The bridge has to know BEFORE repainting: its cache is keyed by (text,
  // language), so the first pass requests whatever it lacks in the new
  // language and the second -- the one translationsReady triggers -- finds it.
  bridge_->setLanguage(language);
  retranslate();
}

void Window::retranslate()
{
  // Against the simulator the program is called BARC Sim. It is not written
  // here: the port published on /link_state says so, because this same
  // program runs against the real arm and the port is chosen while running.
  const char * title_key =
    (current_port_ == PortState::SIM) ? "title_sim" : "title";
  setWindowTitle(T(title_key));

  m_file_->setTitle(T("menu_file"));
  b_file_->setText(T("menu_file"));
  a_routines_folder_->setText(T("file_routines_folder"));
  a_worlds_folder_->setText(T("file_worlds_folder"));
  a_logs_folder_->setText(T("file_logs_folder"));
  a_logs_folder_->setToolTip(bridge_->logFolder());
  a_guide_->setText(T("help_guide"));
  a_terminal_->setText(T("help_terminal"));
  a_shortcuts_->setText(T("help_shortcuts"));
  a_pad_map_->setText(T("help_pad_map"));
  if (pad_map_ != nullptr) {
    pad_map_->retranslate();
  }
  if (teach_mini_ != nullptr) {
    teach_mini_->retranslate();
  }
  m_language_->setTitle(T("menu_language"));
  a_quit_->setText(T("menu_quit"));
  m_extras_->setTitle(T("menu_extras"));
  b_extras_->setText(T("menu_extras"));
  a_gazebo_->setText(T("extras_gazebo"));
  a_gazebo_->setToolTip(T("extras_gazebo_help"));
  a_reset_world_->setText(T("extras_reset_world"));
  a_reset_world_->setToolTip(T("extras_reset_world_help"));
  a_pad_->setText(T("extras_pad"));
  a_pad_->setToolTip(T("extras_pad_help"));
  m_help_->setTitle(T("menu_help"));
  b_help_->setText(T("menu_help"));
  a_about_->setText(T("menu_about"));
  a_language_[static_cast<std::size_t>(t().language())]->setChecked(true);

  static const char * kContexts[] = {
    "tab_status", "tab_motion", "tab_routines", "tab_tool"};
  for (std::size_t i = 0; i < contexts_.size(); ++i) {
    contexts_[i]->setText(T(kContexts[i]));
    ribbon_->setTabText(static_cast<int>(i), T(kContexts[i]));
  }
  motion_->retranslate();
  routines_->retranslate();
  tool_->retranslate();
  b_home_->setText(T("button_home"));
  b_home_->setToolTip(T("home_help"));
  b_zero_->setText(T("button_zero"));
  b_zero_->setToolTip(T("zero_help"));
  for (auto * b : b_zero_axis_) {
    b->setToolTip(T("zero_axis_help"));
  }
  zero_rot_->setText(T("zero_rot"));
  zero_rot_->setToolTip(T("zero_rot_help"));

  paintEstop(true);

  command_->setPlaceholderText(T("cmd_hint"));
  command_->setToolTip(T("cmd_help"));
  view_->retranslate();
  position_->retranslate();

  advanced_->setText(T("advanced"));

  mode_->retranslate();
  alarms_->retranslate();
  dialog_->retranslate();
  link_->retranslate();
  joints_->retranslate();
  drivers_->retranslate();
  control_mode_->retranslate();
  nodes_->retranslate();
  log_->retranslate();
  refreshPosition();
  updateStatusBar();
}

void Window::paintEstop(bool force)
{
  // The same colours as the drives strip (LinkPanel::drawDrives), so that a
  // REARM reads as an action and not as a sign: red, the stop; orange, a
  // rearm that can be done now; dark red, latched with the physical button
  // down or a blocking alarm, when pressing it would only be refused.
  static const QString kRed = QStringLiteral(
    "QPushButton { background: #a4161a; color: white; font-size: 14pt;"
    " font-weight: bold; border: none; border-radius: 4px; }"
    "QPushButton:hover { background: #c1272d; }");
  static const QString kOrange = QStringLiteral(
    "QPushButton { background: #c2570c; color: white; font-size: 14pt;"
    " font-weight: bold; border: none; border-radius: 4px; }"
    "QPushButton:hover { background: #dd6b17; }");
  static const QString kDark = QStringLiteral(
    "QPushButton { background: #6a040f; color: white; font-size: 14pt;"
    " font-weight: bold; border: none; border-radius: 4px; }");
  int look = 0;
  if (estop_latched_) {
    // The same question as the drives strip: stopReleasable (the physical
    // button is up and no alarm blocks). Pressed then, the button RELEASES
    // the stop and nothing more: the arm stays disarmed, and arming it again
    // is the drives strip's rearm.
    const bool rearmable = has_state_ && barc_gui::stopReleasable(last_state_);
    look = rearmable ? 1 : 2;
  }
  if (look == estop_look_ && !force) {
    return;
  }
  estop_look_ = look;
  estop_->setText(estop_latched_ ? T("release_stop") : T("estop_button"));
  estop_->setStyleSheet(look == 0 ? kRed : (look == 1 ? kOrange : kDark));
}

void Window::updateStatusBar()
{
  if (!has_state_) {
    statusBar()->showMessage(bridge_->everConnected() ? T("no_state") : T("waiting"));
    return;
  }
  statusBar()->clearMessage();
}

}  // namespace barc_gui
