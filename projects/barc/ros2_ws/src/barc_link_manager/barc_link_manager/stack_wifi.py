# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The WiFi port: the arm over UDP, on the network the arm itself opens.

The stack itself is the real arm's, shared with USB (stack_arm.py): the
micro-ROS agent, here on UDP, and robot_state_publisher and move_group on the
wall clock. This file is what is WiFi's own: whether this machine is where
the arm can reach it.

WHY THERE IS NOTHING TO SEARCH FOR
  The arm's controller is the access point of its own network (arm_network,
  by default link.env's ARM_NETWORK), and its firmware sends its session to a
  fixed address and port (link.env's AGENT_ADDRESS and AGENT_UDP_PORT), the
  address the access point hands to the first machine that joins. The agent
  on UDP is a server: opening this port is starting it and waiting for the
  arm to arrive. So nothing is searched for on the network. What can be
  known beforehand is whether the arm CAN arrive: this machine is on the
  arm's network and holds that address. Which network it is on is the
  operating system's decision, taken in its own network panel; this module
  only reads it from NetworkManager.

WHAT IT OWNS
  The list, one entry: the network this machine is on, with the signal of
  its own link to the access point -- which, with the arm as the access
  point, is the arm's signal. Available when it is the arm's network and this
  machine holds the agent's address there; in grey with the reason when not
  ("this PC is on 'Home', not on 'ArmNet'"), and on no network at all the
  entry is the arm's network, in grey. The help line says which network this
  machine is on. rescan() reads NetworkManager again; it does not ask it to
  scan, which takes seconds and would stall the node's thread.

THE SIGNAL
  nmcli gives it as a percentage. NetworkManager makes that percentage from
  dBm by a straight line from -100 dBm (0 %) to -40 dBm (100 %), so the
  inverse gives dBm back, to the precision NetworkManager kept. The screen
  draws the bars from it. The list is republished only when the signal moves
  by SIGNAL_STEP dB or more, or anything else changes: every republish
  rebuilds the drop-down on the screen, and a signal that wanders by a dB
  every rescan would close it under the operator's hand.

WHAT IT DOES NOT DO
  Join networks, or change which one this machine is on.
"""

import re
import subprocess

from barc_interfaces.msg import LinkOption, LinkPort, LinkState

from barc_link_manager.stack_arm import StackArm


NMCLI = "nmcli"
# nmcli answers from what NetworkManager already holds in well under a second;
# a NetworkManager that does not answer in this time is reported, not waited.
NMCLI_TIMEOUT = 3.0
# A move of the signal smaller than this does not republish the list.
SIGNAL_STEP = 6
# In nmcli's terse output a ':' inside a field is written '\:'.
TERSE_SPLIT = re.compile(r"(?<!\\):")


def signal_dbm(percent):
    """NetworkManager's signal percentage back to dBm (never 0: 0 is 'unknown')."""
    percent = min(max(percent, 0), 100)
    return int(round(-40 - 0.6 * (100 - percent)))


def _terse(line):
    """Split a line of nmcli's terse output into its fields, undoing the
    escapes.
    """
    return [f.replace("\\:", ":").replace("\\\\", "\\")
            for f in TERSE_SPLIT.split(line)]


class StackWifi(StackArm):
    """The real arm over UDP, on the arm's own network."""

    port = LinkState.WIFI
    key = "wifi"
    name = "WiFi"
    transport = "udp4"

    def __init__(self, node, scripts_dir):
        """Name the arm's network (parameter arm_network) and set the state."""
        # Rung 1 of the ladder: a WiFi link blinks, and relaunching for a
        # blink is worse than the blink.
        super().__init__(node, scripts_dir, 10.0)
        # The network the arm opens. By default the one link.env names, which
        # is the one its firmware brings up; a parameter so another arm, or a
        # test, can name its own.
        node.declare_parameter(
            "arm_network", self._env.arm_network if self._env else "ArmNet")
        self._network = node.get_parameter("arm_network").value
        self._on = None       # the network this machine is on; None: none
        self._dbm = 0         # signal published with the entry
        self._nm_error = ""

    # ------------------------------------------------------------------
    # NetworkManager
    # ------------------------------------------------------------------
    def _nmcli(self, *args):
        """nmcli's terse output as lines; raises OSError or ValueError."""
        try:
            r = subprocess.run(
                [NMCLI, "-t"] + list(args), capture_output=True, text=True,
                timeout=NMCLI_TIMEOUT)
        except subprocess.TimeoutExpired:
            raise ValueError(
                f"NetworkManager did not answer in {NMCLI_TIMEOUT:.0f} s")
        if r.returncode != 0:
            raise ValueError(f"nmcli exited with {r.returncode}: "
                             f"{r.stderr.strip() or r.stdout.strip()}")
        return [line for line in r.stdout.splitlines() if line]

    def _read_network(self):
        """(ssid, percent, addresses) of the network this machine is on, or None."""
        for line in self._nmcli("-f", "ACTIVE,SSID,SIGNAL,DEVICE", "dev", "wifi",
                                "list", "--rescan", "no"):
            fields = _terse(line)
            if len(fields) == 4 and fields[0] == "yes":
                ssid, signal, device = fields[1], fields[2], fields[3]
                addresses = []
                for text in self._nmcli("-g", "IP4.ADDRESS", "dev", "show",
                                        device):
                    addresses += [a.strip().split("/")[0]
                                  for a in text.split("|") if a.strip()]
                percent = int(signal) if signal.isdigit() else 0
                return ssid, percent, addresses
        return None

    # ------------------------------------------------------------------
    # The list
    # ------------------------------------------------------------------
    def rescan(self):
        """Read NetworkManager again; True if what this port offers changed."""
        net = self._network
        if self._env is None:
            return self._publish_entry(self._unavailable(self._env_error), 0)
        try:
            found = self._read_network()
            self._nm_error = ""
        except FileNotFoundError:
            return self._publish_entry(self._unavailable(
                "NetworkManager (nmcli) is not installed: the network this PC "
                "is on cannot be read"), 0)
        except (OSError, ValueError) as e:
            found = None
            self._nm_error = f"could not read the WiFi network: {e}"
        agent = self._env.agent_address
        if found is None:
            self._on, dbm = None, 0
            value, reason = net, (self._nm_error
                                  or f"this PC is on no WiFi network, not on "
                                     f"'{net}'")
            help_line = f"This PC is on no WiFi network; the arm's is '{net}'"
        else:
            ssid, percent, addresses = found
            self._on, dbm = ssid, signal_dbm(percent)
            value = ssid
            if ssid != net:
                reason = f"this PC is on '{ssid}', not on '{net}'"
                help_line = (f"This PC is on '{ssid}', not on the arm's "
                             f"network '{net}'")
            elif agent not in addresses:
                held = ", ".join(addresses) or "no address"
                reason = (f"this PC has {held} on '{net}', and the arm sends "
                          f"its session to {agent}")
                help_line = f"This PC is on '{net}', the arm's network"
            else:
                reason = ""
                help_line = f"This PC is on '{net}', the arm's network"
        option = LinkOption(value=value, text=value, available=not reason,
                            unavailable_reason=reason, signal_dbm=dbm)
        return self._publish_entry(LinkPort(
            available=True, unavailable_reason="", options=[option],
            default_label=value, help=help_line, folder=""), dbm)

    def _publish_entry(self, entry, dbm):
        """Keep entry; True if it differs from the last one beyond the signal."""
        old = self._entry
        same = (old.options and entry.options
                and abs(dbm - self._dbm) < SIGNAL_STEP)
        if same:
            # Compare with the published signal, so that a small move is no
            # change at all -- and keep publishing that signal.
            entry.options[0].signal_dbm = old.options[0].signal_dbm
            dbm = self._dbm
        if entry == old:
            return False
        self._entry, self._dbm = entry, dbm
        return True

    def summary(self):
        """One line for /ui/event_log after a rescan: the network this PC is
        on.
        """
        return f"WiFi network: {self._on or 'none'}"

    def option_error(self, option):
        """'' if the arm's network `option` (empty: the default) can be opened,
        else why not.
        """
        options = self._entry.options
        if not options:
            return self._entry.unavailable_reason
        if option and option != options[0].value:
            where = f"'{self._on}'" if self._on else "no WiFi network"
            return f"this PC is on {where}, not on '{option}'"
        return options[0].unavailable_reason

    def label(self, option):
        """The network's name; empty is the one this PC is on, or the arm's."""
        if option:
            return option
        options = self._entry.options
        return options[0].value if options else self._network

    # ------------------------------------------------------------------
    # The stack
    # ------------------------------------------------------------------
    def _up_args(self, option):
        """Arguments of arm_stack.sh up: just 'wifi'."""
        return ["wifi"]

    def _no_session(self):
        """What to ask when the agent is up and the arm never opened a session.
        """
        return (f"is the arm on, does it run the firmware for WiFi, and is "
                f"this PC still on '{self._network}'?")
