# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The port: open, close, rescan and reset the world.

Opening a port by word (`sim`, `usb`, `wifi`), closing it, scanning it
again, and putting the simulated world back as it was.

READS
  (none)
WRITES
  (none)
CALLS
  self._call (door.py).
"""

from std_srvs.srv import Trigger
from barc_interfaces.msg import LinkState
from barc_interfaces.srv import SetPort


# The word `connect` and `rescan` take, and the port it names. A table and not
# a chain of ifs: the door turns a word into a number and knows nothing else
# about ports. What each one needs -- a world, a serial device, an arm on the
# network -- is link_manager's business, one module per port there.
PORT_BY_WORD = {"sim": LinkState.SIM, "usb": LinkState.USB, "wifi": LinkState.WIFI}


class PortMixin:
    """Open, close and rescan a port; reset the simulated world."""

    # ---- The port ----
    def _act_connect(self, source, argument=""):
        """Open a port: `sim`, or `sim arm_world_cubo.sdf`.

        The first word is the port and the rest, if any, the option on its
        second row (a world, a serial device, the arm's network). Empty is
        the port's default, which link_manager resolves and announces in
        LinkPort.help -- this node does not know it and should not.

        No permission is looked at, as with the stop: opening a port moves
        nothing, and link_manager is who refuses (a port already open, a port
        not available on this machine, an option that does not exist). It
        also writes the refusal to /ui/event_log itself, once, so _call does
        not repeat it (SELF_LOGGING_CLIENTS).
        """
        parts = argument.split(None, 1)
        if not parts:
            return False, f"the port is missing: {', '.join(PORT_BY_WORD)}"
        port_word = parts[0]
        option = parts[1] if len(parts) > 1 else ""
        if port_word.lower() not in PORT_BY_WORD:
            return False, f"unknown port: {port_word}"
        req = SetPort.Request()
        req.port = PORT_BY_WORD[port_word.lower()]
        req.option = option.strip()
        return self._call("link_set_port", req)

    def _act_disconnect(self, source, argument=""):
        """Close the port that is open, whichever it is.

        No argument: there is only ever one port open, and link_manager knows
        which. It refuses while the arm is moving, and says so.
        """
        return self._call("link_disconnect", Trigger.Request())

    def _act_rescan(self, source, argument="sim"):
        """Look again at what a port offers: `rescan sim` (the default).

        The worlds folder, the serial devices, the WiFi network this
        computer is on -- whatever that port's second row lists.
        link_manager republishes /link_state only if the list changed.
        """
        port_word = argument.strip() or "sim"
        if port_word.lower() not in PORT_BY_WORD:
            return False, f"unknown port: {port_word}"
        req = SetPort.Request()
        req.port = PORT_BY_WORD[port_word.lower()]
        return self._call("link_rescan", req)

    def _act_reset_world(self, source, argument=""):
        """Put the simulator's loose objects back where its world file has them.

        The cubes of an example back in their places for the next run, the
        simulator running on. link_manager refuses it with the arm moving.
        """
        return self._call("link_reset_world", Trigger.Request())
