// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Window's layer restart: the confirmation, and the companion dialog that
// follows the nodes as they go down and come back. The rest of the class is in
// window.cpp, window_layout.cpp, window_updates.cpp, window_language.cpp,
// window_commands.cpp, window_help.cpp and window_teach.cpp.

#include "barc_gui/window.hpp"

#include "barc_gui/fonts.hpp"

#include <QDateTime>
#include <QDialog>
#include <QMessageBox>
#include <QVBoxLayout>
#include "barc_gui/texts.hpp"
#include "barc_gui/command_line.hpp"
#include "barc_gui/log_panel.hpp"
#include "barc_gui/mode_panel.hpp"

namespace barc_gui
{

void Window::restartLayer()
{
  const QString cmd = bridge_->restartCommand();
  if (cmd.isEmpty()) {
    return;
  }
  QMessageBox notice(this);
  notice.setWindowTitle(T("restart_title"));
  notice.setText(T("restart_text").arg(cmd));
  notice.setIcon(QMessageBox::Question);
  auto * yes = notice.addButton(T("button_yes"), QMessageBox::YesRole);
  notice.addButton(T("button_no"), QMessageBox::NoRole);
  notice.exec();
  if (notice.clickedButton() != yes) {
    return;
  }
  launchDetached(cmd);
  // Whom to wait for is decided at this moment, by looking at who is alive,
  // and not with a list written here: the restart script may change who goes
  // down, and a copied list goes stale silently.
  beginRestart(nodes_->latest());
}

void Window::beginRestart(const NodeReadings & before)
{
  expected_.clear();
  for (const auto & n : before) {
    if (n.alive) {
      expected_ << n.name;
    }
  }
  restart_began_ = false;
  restart_since_ = QDateTime::currentMSecsSinceEpoch();

  if (dlg_restart_ == nullptr) {
    dlg_restart_ = new QDialog(this);
    // Not modal, for the same reason as the alarm bubble: a modal dialog eats
    // the first click, and the estop has to stay a single click while
    // waiting.
    dlg_restart_->setWindowFlags(Qt::Tool | Qt::WindowTitleHint);
    dlg_restart_->setModal(false);
    dlg_restart_->resize(340, 260);
    auto * col = new QVBoxLayout(dlg_restart_);
    lbl_restart_ = new QLabel();
    lbl_restart_->setWordWrap(true);
    col->addWidget(lbl_restart_);
    restart_list_ = new QLabel();
    restart_list_->setFont(mono(9));
    restart_list_->setTextFormat(Qt::RichText);
    restart_list_->setAlignment(Qt::AlignTop);
    col->addWidget(restart_list_, 1);
  }
  dlg_restart_->setWindowTitle(T("restart_progress_title"));
  lbl_restart_->setText(T("restart_progress_text"));
  restart_list_->setText(QString());
  dlg_restart_->show();
  dlg_restart_->raise();
  followRestart(nodes_->latest());
}

void Window::followRestart(const NodeReadings & now)
{
  if (dlg_restart_ == nullptr || !dlg_restart_->isVisible()) {
    return;
  }
  int running = 0;
  QStringList lines;
  for (const QString & name : expected_) {
    bool alive = false;
    for (const auto & n : now) {
      if (n.name == name) {
        alive = n.alive;
        break;
      }
    }
    if (alive) {
      ++running;
    } else {
      restart_began_ = true;   // somebody has been seen going down
    }
    lines << QStringLiteral("%1 <span style='color:%2'>%3</span>")
      .arg(name.toHtmlEscaped(),
      alive ? QStringLiteral("#2d6a4f") : QStringLiteral("#a06000"),
      alive ? T("restart_node_ok") : T("restart_node_waiting"));
  }

  QString header = T("restart_count")
    .arg(running).arg(expected_.size());
  const qint64 elapsed_ms = QDateTime::currentMSecsSinceEpoch() - restart_since_;
  if (elapsed_ms > 90000 && running < expected_.size()) {
    header += QStringLiteral("\n") + T("restart_slow");
  }
  lbl_restart_->setText(T("restart_progress_text") + QStringLiteral("\n\n") + header);
  restart_list_->setText(lines.join(QStringLiteral("<br>")));

  // Close only when they are ALL back and somebody was also seen going down.
  // Without that second condition the window closes on the first heartbeat,
  // before the kill order arrives, and the operator sees a flicker instead of
  // a wait.
  if (restart_began_ && running == expected_.size() && !expected_.isEmpty()) {
    log_->addOwn(0, QStringLiteral("restart_done"),
      QString(), QString());
    dlg_restart_->hide();
  }
}

}  // namespace barc_gui
