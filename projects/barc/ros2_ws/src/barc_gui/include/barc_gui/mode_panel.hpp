// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The mode banner: what the arm is doing and what it will accept, painted from
// /system_state. It is used by the status tab (full) and by the top of the
// motion, routines and tool tabs (compact), and the window feeds it. The word
// for a mode (modeWord) lives here because the banner owns the mode table. It
// is a header of its own so the tabs include the panel and not the window.

#ifndef BARC_GUI__MODE_PANEL_HPP_
#define BARC_GUI__MODE_PANEL_HPP_

#include <cstdint>
#include <functional>

#include <QGroupBox>
#include <QLabel>
#include <QString>

#include "barc_gui/bridge.hpp"
#include "barc_gui/clickable.hpp"

namespace barc_gui
{

/// The word for a mode, as the mode banner writes it, in the current language.
QString modeWord(uint8_t mode);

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
  /// Paints the banner, the detail line and the permissions from `state`.
  /// Called by the window on every /system_state message.
  void refresh(const Bridge::StateMsg & state);
  /// Forgets the last state and paints "no system". Called when the link to
  /// the system drops.
  void markDisconnected();
  /// Rewrites the title and repaints in the current language. Called when the
  /// language changes or a translation arrives.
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
  /// Translates a text another node wrote (the system translator, via the window).
  std::function<QString(const QString &)> foreign_;
  /// True: only the band of colour, no detail and no permissions.
  bool compact_ {false};
  /// Sets the banner's text and its background `color` (a CSS colour name or
  /// #rrggbb), with white text always.
  void draw(const QString & text, const QString & color);

  Clickable * banner_ {nullptr};   // the mode, in colour
  Clickable * rec_ {nullptr};      // the recording mark, hidden without a session
  bool recording_ {false};         // a teaching session is open
  int recorded_ {0};               // steps in its draft
  /// Shows or hides the recording mark and writes its dot and step count.
  void drawRecording();
  QLabel * detail_ {nullptr};        // the status_message line
  QLabel * permissions_ {nullptr};   // what jog, goals and routines accept
  /// False until the first /system_state, and after markDisconnected().
  bool has_state_ {false};
  /// The last state painted, kept to repaint on a language change.
  Bridge::StateMsg last_state_;
};

}  // namespace barc_gui

#endif  // BARC_GUI__MODE_PANEL_HPP_
