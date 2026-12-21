// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// What several status panels share: the colour styles, the severity's key and
// colour, and the HTML escape. Defined in status_look.cpp.

#ifndef BARC_GUI__STATUS_LOOK_HPP_
#define BARC_GUI__STATUS_LOOK_HPP_

#include <cstdint>

#include <QString>

namespace barc_gui
{

// The grey of what goes along, the red of what stops and the green of what
// works. They live here and not scattered through the code so that two panels
// saying the same thing do not say it in two colours.
const char kGrey[] = "color: #888;";
const char kGreySmall[] = "color: #888; font-size: 8pt;";
const char kRed[] = "color: #a4161a; font-weight: bold;";
const char kGreen[] = "color: #2d6a4f;";
// The amber of what is under way and has not arrived yet: neither works nor
// fails.
const char kAmber[] = "color: #a06000; font-weight: bold;";

/// The text key and the colour of a severity. The numbers are NOT ordered by gravity -- HALT
/// is zero so that an unfilled field stops the arm -- so they are never compared
/// with < or >: they are looked up by name.
void severity(uint8_t sev, QString * key, QString * color);

/// The text with its HTML characters escaped, ready to go inside rich text.
/**
 * The detail of an alarm is written by whoever raised it, and it may carry a
 * `<` from a limit or an `&` from anywhere. Unescaped, Qt swallows it as
 * markup and the line disappears from the screen.
 */
QString escapeHtml(const QString & text);

}  // namespace barc_gui

#endif  // BARC_GUI__STATUS_LOOK_HPP_
