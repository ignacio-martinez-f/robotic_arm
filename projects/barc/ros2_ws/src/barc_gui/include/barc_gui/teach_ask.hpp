// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The questions both teaching widgets ask before a request goes through the door.

#ifndef BARC_GUI__TEACH_ASK_HPP_
#define BARC_GUI__TEACH_ASK_HPP_

#include <QString>
#include <QWidget>

#include <barc_interfaces/msg/routine_step.hpp>
#include <barc_interfaces/msg/system_state.hpp>
#include <barc_interfaces/msg/teach_state.hpp>

#include "barc_gui/bridge.hpp"

namespace barc_gui
{

/// The name of a step as the table writes it: the tool's action or the point's name.
QString stepName(const barc_interfaces::msg::RoutineStep & s);

/// What both widgets ask the same way: the requests that need a yes first.
/**
 * Re-teaching and deleting change something already taught, and discarding
 * throws the session away, so each asks before it goes through the door. In
 * one place, so the page and the box ask with the same words.
 */
struct TeachAsk
{
  using State = barc_interfaces::msg::TeachState;

  /// Whether a session is open but cannot be taught into right now: the
  /// system left TEACH under it (a stop, an alarm) and it has to be resumed.
  static bool paused(const State * teach, bool has_state,
    const barc_interfaces::msg::SystemState & state);
  /// The name of the step under the cursor, as the table writes it; empty
  /// with no step.
  static QString cursorName(const State & teach);
  /// Whether the step under the cursor is a point to move to (not a tool step).
  static bool cursorOnPoint(const State & teach);

  /// Asks before the point under the cursor is taught again, and requests it on a yes.
  static void reteach(QWidget * parent, Bridge * bridge, const State & teach);
  /// Asks before the step under the cursor is deleted, and requests it on a yes.
  static void remove(QWidget * parent, Bridge * bridge, const State & teach);
  /// Asks before the whole session is thrown away, and requests it on a yes.
  static void discard(QWidget * parent, Bridge * bridge, const State & teach);
  /// Asks for the name and the folder, and finishes the session.
  static void finish(QWidget * parent, Bridge * bridge, const State & teach);
};

}  // namespace barc_gui

#endif  // BARC_GUI__TEACH_ASK_HPP_
