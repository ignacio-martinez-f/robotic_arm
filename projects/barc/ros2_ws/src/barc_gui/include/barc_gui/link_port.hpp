// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The table of what is specific to each port. Defined in link_port.cpp; used by
// link_panel.cpp and link_panel_draw.cpp.

#ifndef BARC_GUI__LINK_PORT_HPP_
#define BARC_GUI__LINK_PORT_HPP_

#include <cstdint>

namespace barc_gui
{

/// What is specific to each port on the screen, and nowhere else.
/**
 * The application is three operating modes in one program, one per port:
 * simulator, USB and WiFi. What changes from one to another -- its name, how
 * the gate names it, the label of the second row, what the rescan button looks
 * for, what to do if the link drops, whether it carries the folder button --
 * is in this table. The rest of the panel does not ask which port it is: it
 * looks here. Arranging the screen by port, should it ever be needed, starts
 * from this table and not from an `if` in every place.
 */
struct PortSide
{
  uint8_t port;
  const char * word;   ///< how the gate names it: connect/rescan <word>
  const char * name;    ///< key: the entry in the first row
  const char * option;    ///< key: the label of the second row
  const char * rescan;    ///< key: what the rescan button looks for
  const char * how;      ///< key: what to do when the link drops
  bool folder;           ///< whether it carries the Folder... button
};

/// One row per port: simulator, USB, WiFi, in the order of the first row's list.
extern const PortSide kPortSides[3];

/// The table row for that port, or null if it is none.
const PortSide * portSide(int port);

}  // namespace barc_gui

#endif  // BARC_GUI__LINK_PORT_HPP_
