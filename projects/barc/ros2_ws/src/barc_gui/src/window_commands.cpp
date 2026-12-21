// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Window's command line: the stop button, the `/` commands the window answers
// itself (localCommand, printStatus, printHelp), the sending of everything else
// to the system, and launching detached processes. The rest of the class is in
// window.cpp, window_layout.cpp, window_updates.cpp, window_language.cpp,
// window_restart.cpp, window_help.cpp and window_teach.cpp.

#include "barc_gui/window.hpp"

#include "barc_gui/commands.hpp"

#include <QProcess>
#include "barc_gui/texts.hpp"
#include "barc_gui/command_line.hpp"
#include "barc_gui/log_panel.hpp"
#include "barc_gui/mode_panel.hpp"

namespace barc_gui
{

// -------------------------------------------------------------- commands
void Window::estopPressed()
{
  // One single command for both things: input_router looks at the state and
  // decides whether this is a stop or a rearm. Deciding it here would be a
  // second opinion on something already decided elsewhere.
  bridge_->request(QStringLiteral("estop"));
}

bool Window::localCommand(const QString & text)
{
  // The slash belongs to the window. It is checked BEFORE sending anything, so
  // a mistyped /whatever does not end up asking the arm for an order that does
  // not exist.
  if (!text.startsWith(QLatin1Char('/'))) {
    return false;
  }
  const QString command_name = text.mid(1).trimmed().toLower();
  if (command_name == QLatin1String("clear")) {
    log_->wipe();
    return true;
  }
  // The session points are deleted from here and not with a button. Deleting
  // is rare -- it is done when all ten are used -- and a button next to the
  // list gets pressed by mistake precisely when the intent was to pick one.
  // The slash asks for the number to be typed, which is a deliberate step.
  if (command_name.startsWith(QLatin1String("clear_point_"))) {
    const QString which = command_name.mid(12);
    if (which == QLatin1String("all")) {
      motion_->deletePoint(0);
      return true;
    }
    bool ok = false;
    const int n = which.toInt(&ok);
    if (ok) {
      motion_->deletePoint(n);
      return true;
    }
  }
  // What `barc_cmd.sh` does from a terminal, for the terminal of this window:
  // the state in one look, closing the window alone, and the pad.
  if (command_name == QLatin1String("status")) {
    printStatus();
    return true;
  }
  // The help of this console: its own commands and the door's, from the one
  // catalogue every console reads. barc_cmd.sh's own (`status`, `gui`) are
  // not listed: they are answered there, not here.
  if (command_name == QLatin1String("help") || command_name.startsWith(QLatin1String("help "))) {
    printHelp(command_name.mid(4).trimmed());
    return true;
  }
  if (command_name == QLatin1String("gui_off")) {
    // The window alone. Closing it from its X stops the whole system; this
    // is the way to leave the system up, as `barc_cmd.sh gui off` is from a
    // terminal.
    alone_ = true;
    close();
    return true;
  }
  if (command_name == QLatin1String("pad") || command_name.startsWith(QLatin1String("pad "))) {
    const QString arg = command_name.mid(3).trimmed();
    if (bridge_->padCommand().isEmpty()) {
      log_->addOwn(1, QStringLiteral("cmd_pad_not_offered"), QString(), QString());
    } else if (arg.isEmpty()) {
      log_->addOwn(0, QStringLiteral("cmd_status_pad"),
        T(pad_on_ ? "status_on" : "status_off"), QString());
    } else if ((arg == QLatin1String("on")) != pad_on_ &&
      (arg == QLatin1String("on") || arg == QLatin1String("off")))
    {
      togglePad();
    } else if (arg == QLatin1String("on") || arg == QLatin1String("off")) {
      log_->addOwn(0, QStringLiteral("cmd_status_pad"),
        T(pad_on_ ? "status_on" : "status_off"), QString());
    } else {
      log_->addOwn(1, QStringLiteral("cmd_local_unknown"), text, QString());
    }
    return true;
  }
  log_->addOwn(1, QStringLiteral("cmd_local_unknown"), text, QString());
  return true;
}

void Window::printStatus()
{
  if (has_state_) {
    log_->addOwn(0, QStringLiteral("cmd_status_mode"), modeWord(last_state_.mode),
      bridge_->text(QString::fromStdString(last_state_.status_message)));
  } else {
    log_->addOwn(1, QStringLiteral("cmd_status_mode"), T("no_system"), QString());
  }
  // The port by the words of the link panel, and its phase.
  static const char * kPort[] = {"port_sim", "port_usb", "port_wifi"};
  static const char * kPhase[] = {"status_phase_none", "status_phase_connecting",
    "status_phase_connected", "status_phase_lost", "status_phase_closing",
    "status_phase_failed"};
  const int port = PortState::index(port_.port);
  if (!has_port_ || port < 0) {
    log_->addOwn(0, QStringLiteral("cmd_status_no_port"), QString(), QString());
  } else {
    log_->addOwn(0, QStringLiteral("cmd_status_port"), T(kPort[port]),
      T(port_.phase <= PortState::FAILED ? kPhase[port_.phase] : "no_data"));
  }
  const QString routine = routines_->runningSummary();
  if (routine.isEmpty()) {
    log_->addOwn(0, QStringLiteral("cmd_status_no_routine"), QString(), QString());
  } else {
    log_->addOwn(0, QStringLiteral("cmd_status_routine"), routine, QString());
  }
  if (!bridge_->padCommand().isEmpty()) {
    log_->addOwn(0, QStringLiteral("cmd_status_pad"),
      T(pad_on_ ? "status_on" : "status_off"), QString());
  }
}

void Window::printHelp(const QString & what)
{
  const CommandCatalog & catalog = commands();
  if (!catalog.ok()) {
    log_->addOwn(2, QStringLiteral("cmd_help_unreadable"), catalog.error(), QString());
    return;
  }
  // Every answer is a list read downwards, one item per line, and only what
  // was asked for. Each line keeps ids ("door:tool", a topic id), not text:
  // the log resolves them when painting, so a language switch repaints them.
  const QStringList sections = {QStringLiteral("gui"), QStringLiteral("door")};
  const QString topic = CommandCatalog::fold(what);
  if (what.isEmpty()) {
    log_->addOwn(0, QStringLiteral("cmd_help_header"), QString(), QString());
    for (const auto & id : catalog.topics(sections)) {
      log_->addOwn(0, QStringLiteral("cmd_help_topic"), id,
        QString::number(catalog.inTopic(sections, id).size()));
    }
    log_->addOwn(0, QStringLiteral("cmd_help_topic_console"), QString(), QString());
    return;
  }
  if (topic == QLatin1String("console")) {
    log_->addOwn(0, QStringLiteral("cmd_help_console"), QString(), QString());
    return;
  }
  if (catalog.topics(sections).contains(topic)) {
    log_->addOwn(0, QStringLiteral("cmd_help_group"), topic, QString());
    for (const auto & hit : catalog.inTopic(sections, topic)) {
      log_->addOwn(0, QStringLiteral("cmd_help_line"), hit.second->usage,
        hit.first + QLatin1Char(':') + hit.second->name);
    }
    return;
  }
  const auto hits = catalog.find(sections, what);
  if (!hits.empty()) {
    for (const auto & hit : hits) {
      const CommandEntry & e = *hit.second;
      log_->addOwn(0, QStringLiteral("cmd_help_usage"), e.usage, e.group);
      log_->addOwn(0, QStringLiteral("cmd_help_summary"),
        hit.first + QLatin1Char(':') + e.name, QString());
      if (!e.example.isEmpty()) {
        log_->addOwn(0, QStringLiteral("cmd_help_example"), e.example, QString());
      }
    }
    return;
  }
  // Not a topic nor a command: a search, by name, keyword and summary.
  const auto found = catalog.search(sections, what);
  if (found.empty()) {
    log_->addOwn(1, QStringLiteral("cmd_help_unknown"), what, QString());
    return;
  }
  log_->addOwn(0, QStringLiteral("cmd_help_found"), what, QString());
  for (const auto & hit : found) {
    const QString typed = (hit.first == QLatin1String("gui") ? QStringLiteral("/") : QString()) +
      hit.second->name;
    log_->addOwn(0, QStringLiteral("cmd_help_line"), typed,
      hit.first + QLatin1Char(':') + hit.second->name);
  }
}

void Window::sendCommand()
{
  const QString text = command_->text().trimmed();
  if (text.isEmpty()) {
    return;
  }
  // The history keeps the last 100 lines. kMaxHistory in command_line.cpp holds
  // the same number and is not read here.
  command_->history_.append(text);
  while (command_->history_.size() > 100) {
    command_->history_.removeFirst();
  }
  // The box is emptied because the text went out, which is all this window
  // knows. If it is accepted it will show in the state; if rejected, in the
  // event log.
  command_->clear();
  if (localCommand(text)) {
    return;
  }
  const int cut = text.indexOf(QLatin1Char(' '));
  const QString action = (cut < 0) ? text : text.left(cut);
  const QString argument = (cut < 0) ? QString() : text.mid(cut + 1).trimmed();
  bridge_->request(action, argument);
}

void Window::launchDetached(const QString & command)
{
  // Starts something that is going to kill whoever started it: without
  // detaching it, the script that comes to shut the system down dies halfway
  // when its parent dies, which is the first thing the script does.
  QProcess::startDetached(QStringLiteral("bash"), {QStringLiteral("-lc"), command});
}

}  // namespace barc_gui
