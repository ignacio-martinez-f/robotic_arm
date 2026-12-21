// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The per-port table of the link panel (see link_port.hpp).

#include "barc_gui/link_port.hpp"

#include "barc_gui/readings.hpp"

namespace barc_gui
{

const PortSide kPortSides[] = {
  {PortState::SIM, "sim", "port_sim", "option_world", "rescan_worlds",
    "link_how_sim", true},
  {PortState::USB, "usb", "port_usb", "option_port", "rescan_ports",
    "link_how_usb", false},
  {PortState::WIFI, "wifi", "port_wifi", "option_network", "rescan_network",
    "link_how_wifi", false},
};

/// The table row for that port, or null if it is none.
const PortSide * portSide(int port)
{
  for (const auto & l : kPortSides) {
    if (l.port == port) {
      return &l;
    }
  }
  return nullptr;
}

}  // namespace barc_gui
