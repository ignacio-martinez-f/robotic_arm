// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Window's Help menu actions (About, Shortcuts, Pad map) and the two ways to
// open a path or an address in the desktop. The rest of the class is in
// window.cpp, window_layout.cpp, window_updates.cpp, window_language.cpp,
// window_commands.cpp, window_restart.cpp and window_teach.cpp.

#include "barc_gui/window.hpp"

#include <QDesktopServices>
#include <QMessageBox>
#include <QUrl>
#include "barc_gui/texts.hpp"
#include "barc_gui/command_line.hpp"
#include "barc_gui/log_panel.hpp"
#include "barc_gui/mode_panel.hpp"

namespace barc_gui
{

void Window::showAbout()
{
  // By hand and not QMessageBox::about: the buttons Qt adds come out in
  // English whatever happens, because their catalogue is a .qm that is not
  // installed here.
  QMessageBox about(this);
  about.setWindowTitle(T("about_title"));
  about.setTextFormat(Qt::RichText);
  // The version it is, and that it is a beta: what whoever reports a
  // problem has to say first.
  const QString ros = QString::fromLocal8Bit(qgetenv("ROS_DISTRO"));
  // And where the project lives: a link that opens in the browser.
  const QString repo = bridge_->repoUrl().toHtmlEscaped();
  about.setText(T("about_text") + QStringLiteral("<br><br>") + T("about_version")
    .arg(bridge_->version().isEmpty() ? T("about_unknown") : bridge_->version().toHtmlEscaped(),
    ros.isEmpty() ? T("about_unknown") : ros.toHtmlEscaped()) +
    QStringLiteral("<br>") + T("about_repo")
    .arg(QStringLiteral("<a href=\"%1\">%1</a>").arg(repo)));
  about.setTextInteractionFlags(Qt::TextBrowserInteraction);
  about.addButton(T("button_close"), QMessageBox::AcceptRole);
  about.exec();
}

void Window::showShortcuts()
{
  QMessageBox keys(this);
  keys.setWindowTitle(T("shortcuts_title"));
  keys.setTextFormat(Qt::RichText);
  keys.setText(T("shortcuts_text"));
  keys.addButton(T("button_close"), QMessageBox::AcceptRole);
  keys.exec();
}

void Window::showPadMap()
{
  // A box in the top right corner of the 3D view, on or off from the menu.
  if (a_pad_map_->isChecked()) {
    // OPENING THE MAP SWITCHES THE PAD ON, if it is off: a map of a pad that
    // is not running has nothing to show, and whoever opens it is about to
    // use the pad. Closing the map does NOT switch it off: the map is a
    // help, and the pad is switched off where it is switched on, in
    // Utilities.
    if (!pad_on_ && !bridge_->padCommand().isEmpty()) {
      log_->addOwn(0, QStringLiteral("extras_pad_on"), QString(), QString());
      launchDetached(QStringLiteral("\"%1\" start").arg(bridge_->padCommand()));
    }
    pad_map_->show();
    pad_map_->raise();
  } else {
    pad_map_->hide();
  }
}

void Window::openPath(const QString & path)
{
  if (!QDesktopServices::openUrl(QUrl::fromLocalFile(path))) {
    log_->addOwn(1, QStringLiteral("file_open_failed"), path, QString());
  }
}

void Window::openUrl(const QString & url)
{
  if (!QDesktopServices::openUrl(QUrl(url))) {
    log_->addOwn(1, QStringLiteral("file_open_failed"), url, QString());
  }
}

}  // namespace barc_gui
