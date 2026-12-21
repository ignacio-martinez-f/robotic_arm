// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The Window's teaching session: the recording marks, the box over the view and
// the question about a draft. The rest of the class is in window.cpp,
// window_layout.cpp, window_updates.cpp, window_language.cpp,
// window_commands.cpp, window_restart.cpp and window_help.cpp.

#include "barc_gui/window.hpp"

#include <QMessageBox>
#include <QTimer>
#include "barc_gui/texts.hpp"
#include "barc_gui/command_line.hpp"
#include "barc_gui/log_panel.hpp"
#include "barc_gui/mode_panel.hpp"

namespace barc_gui
{

void Window::onTeach(barc_interfaces::msg::TeachState::ConstSharedPtr teach)
{
  teach_ = teach;
  const bool active = teach->active;
  const int steps = static_cast<int>(teach->steps.size());
  mode_->setRecording(active, steps);
  motion_->setRecording(active, steps);
  routines_->setRecording(active, steps);
  placeTeachMini();
  // A DRAFT LEFT BEHIND: a session that was not finished -- the window
  // closed keeping it, the nodes stopped under it. Said once, when this
  // window learns of it.
  if (teach->pending && !active && !pending_asked_) {
    pending_asked_ = true;
    askDraft(T("teach_pending_text"));
  }
}

void Window::goTeach()
{
  ribbon_->setCurrentWidget(routines_);
  routines_->showTeach();
}

void Window::placeTeachMini()
{
  const bool page_shown = ribbon_->currentWidget() == routines_ && routines_->teachShown();
  teach_mini_->setWanted(!page_shown);
}

void Window::askDraft(const QString & text)
{
  // Through the event loop, never from inside the callback that noticed: a
  // modal dialog opened there would run a second loop under the signal that
  // is still being delivered.
  if (asking_draft_) {
    return;
  }
  asking_draft_ = true;
  QTimer::singleShot(0, this, [this, text]() {
      QMessageBox box(this);
      box.setWindowTitle(T("teach_pending_title"));
      box.setIcon(QMessageBox::Question);
      box.setText(text);
      auto * go_on = box.addButton(T("teach_resume"), QMessageBox::AcceptRole);
      auto * discard = box.addButton(T("teach_discard"), QMessageBox::DestructiveRole);
      box.addButton(T("teach_later"), QMessageBox::RejectRole);
      box.setDefaultButton(qobject_cast<QPushButton *>(go_on));
      box.exec();
      asking_draft_ = false;
      if (box.clickedButton() == go_on) {
        bridge_->request(QStringLiteral("teach_resume"));
        goTeach();
      } else if (box.clickedButton() == discard) {
        bridge_->request(QStringLiteral("teach_discard"));
      }
    });
}

}  // namespace barc_gui
