# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The USB port: the arm over a serial line, and the devices this machine has.

The stack itself is the real arm's, shared with WiFi (stack_arm.py): the
micro-ROS agent, here on a serial device, and robot_state_publisher and
move_group on the wall clock. This file is what is USB's own: which devices
can be offered, and which one an empty choice means.

WHAT IT OWNS
  The list. The option of this port is the serial device, named by its link
  in /dev/serial/by-id: that name survives replugging, where /dev/ttyACM0 can
  come back as ttyACM1. Every device there is listed, with the device it
  points at and its chip ("/dev/ttyACM0 (CH343)"). The chip is looked up by
  the USB vendor and product ids the kernel shows for it, in the SERIAL_CHIPS
  table of projects/barc/config/link.env, which also gives the baud rate and the line
  flags arm_stack.sh starts the agent with: they go with the chip and are
  never chosen. A device whose chip is not in the table is listed in grey,
  because the rate its firmware speaks is unknown. The default is the first
  device of a known chip; with none, the port is not available, and the
  reason says what was found.

WHY THE IDS ARE READ FROM SYSFS
  The rescan runs in the node's own thread every rescan_period s while no
  port is open. Walking up /sys/class/tty/<device>/device to the USB device
  that holds idVendor and idProduct is a few file reads; asking udevadm, as
  arm_stack.sh does, is a process per device. Both read the same ids.

WHAT IT DOES NOT DO
  Hold the device. Only one process can have a serial line open, and that is
  the agent; whether something else has it is arm_stack.sh's to find out when
  the port opens (its exit 5, with the process that holds it).
"""

import os

from barc_interfaces.msg import LinkOption, LinkPort, LinkState

from barc_link_manager import processes
from barc_link_manager.stack_arm import StackArm


BY_ID = "/dev/serial/by-id"
SYS_TTY = "/sys/class/tty"
# How far above the tty's device the USB device with the ids can be: one
# level for an ACM interface, two for a usb-serial port (ttyUSB).
SYS_LEVELS = 4
HELP = "The baud rate goes with the chip, from projects/barc/config/link.env"


def usb_ids(device):
    """'vid:pid' in lower-case hex for a tty device, or '' if it has none."""
    path = os.path.realpath(
        os.path.join(SYS_TTY, os.path.basename(device), "device"))
    for _ in range(SYS_LEVELS):
        try:
            with open(os.path.join(path, "idVendor")) as v, \
                    open(os.path.join(path, "idProduct")) as p:
                return f"{v.read().strip()}:{p.read().strip()}".lower()
        except OSError:
            path = os.path.dirname(path)
    return ""


class StackUsb(StackArm):
    """The real arm over a serial device."""

    port = LinkState.USB
    key = "usb"
    name = "USB"
    transport = "serial"

    def __init__(self, node, scripts_dir):
        # Rung 1 of the ladder: a serial line does not blink, so a short wait
        # before relaunching the agent.
        super().__init__(node, scripts_dir, 3.0)
        self._found = []      # [(link, device, LinkOption)], in listing order
        self._default = ""    # link of the first device of a known chip
        self._device = ""     # the link the last up() opened

    # ------------------------------------------------------------------
    # The list
    # ------------------------------------------------------------------
    def rescan(self):
        """Look again at /dev/serial/by-id; True if what it offers changed."""
        if self._env is None:
            entry = self._unavailable(self._env_error)
            changed = entry != self._entry
            self._entry, self._found = entry, []
            return changed
        try:
            links = sorted(os.listdir(BY_ID))
        except OSError:
            # The folder only exists while some serial device is plugged in.
            links = []
        found = []
        for name in links:
            link = os.path.join(BY_ID, name)
            device = os.path.realpath(link)
            ids = usb_ids(device)
            chip = self._env.serial_chips.get(ids)
            if chip is not None:
                option = LinkOption(value=link, text=f"{device} ({chip.chip})",
                                    available=True, unavailable_reason="",
                                    signal_dbm=0)
            else:
                option = LinkOption(
                    value=link, text=f"{device} ({ids or 'no USB ids'})",
                    available=False,
                    unavailable_reason=(f"its chip ({ids or 'no USB ids'}) is "
                                        "not in projects/barc/config/link.env: its baud "
                                        "rate is unknown"),
                    signal_dbm=0)
            found.append((link, device, option))
        known = [o for _, _, o in found if o.available]
        self._default = known[0].value if known else ""
        if known:
            entry = LinkPort(available=True, unavailable_reason="",
                             options=[o for _, _, o in found],
                             default_label=known[0].text, help=HELP, folder="")
        elif found:
            entry = self._unavailable(
                "no serial device of a known chip: "
                + ", ".join(o.text for _, _, o in found))
        else:
            entry = self._unavailable("no serial device plugged in")
        self._found = found
        if entry == self._entry:
            return False
        self._entry = entry
        return True

    def summary(self):
        """One line for /ui/event_log after a rescan: serial devices found and
        how many are of a known chip.
        """
        known = sum(1 for _, _, o in self._found if o.available)
        return f"serial devices: {len(self._found)}, {known} of a known chip"

    def _find(self, option):
        """The entry for an option: its by-id link or the device it points at."""
        real = os.path.realpath(option)
        return next(((link, o) for link, device, o in self._found
                     if option in (link, device) or real == device), None)

    def option_error(self, option):
        """'' if the device `option` (empty: the default) can be opened, else
        why not.
        """
        if not option:
            return "" if self._default else self._entry.unavailable_reason
        found = self._find(option)
        if found is None:
            return f"{option} is not plugged in"
        return found[1].unavailable_reason

    def label(self, option):
        """The by-id link of the device the option names; empty is the default,
        or the last one opened.
        """
        if not option:
            return self._default or self._device
        found = self._find(option)
        return found[0] if found is not None else option

    # ------------------------------------------------------------------
    # The stack
    # ------------------------------------------------------------------
    def _up_args(self, option):
        """Arguments of arm_stack.sh up: 'usb' and the device (None keeps the
        last one).
        """
        if option is not None:
            self._device = self.label(option)
        return ["usb", self._device]

    def alive(self):
        """The stack is up (see StackArm); an adopted one also teaches the
        device its agent has open.
        """
        up = super().alive()
        if up and not self._device:
            # Adopted at birth: the device is the one the agent has open, so
            # that a relaunch of the agent opens it again.
            self._device = self._agent_device()
        return up

    def _agent_device(self):
        """The device after --dev on the running agent's command line, or ''.
        """
        for line in processes.command_lines(processes.PATTERN_AGENT):
            words = line.split()
            if "--dev" in words[:-1]:
                return words[words.index("--dev") + 1]
        return ""

    def _no_session(self):
        """What to ask when the agent is up and the arm never opened a session.
        """
        return ("is the arm on, and does it run the firmware for the serial "
                "line?")
