# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""projects/barc/config/link.env, read the way the stack script reads it.

Usage::

    from barc_utils.link_env import load

    env = load()
    env.agent_udp_port            # 8888
    env.agent_address             # "192.168.4.2"
    env.arm_network               # "ArmNet"
    env.serial_chips["1a86:55d3"] # SerialChip(vid_pid, chip, baud, stty)

WHY
  The serial chips' baud rates, the agent's UDP port and address and the
  arm's network are facts about the hardware and the firmware.
  projects/barc/scripts/arm_stack.sh sources the file to start the agent; a node
  that offers or explains the USB and WiFi ports has to reach the same
  numbers, and a second copy of them in Python would drift from the first
  without anything raising: the symptom is an agent at one baud rate and a
  screen promising another.

WHAT IT OWNS
  link_env_path()   the file, projects/barc/config/link.env in this repo
  read_env(path)    the KEY=value pairs, with double-quoted multi-line values
  load(path)        those pairs turned into a LinkEnv

WHAT IT DOES NOT DO
  Expand anything, or fall back to defaults. The file is written so that no
  shell expansion is needed (its header says so), and a missing file or a
  missing key raises: which ports can be offered without it is the caller's
  decision, not a guess made here.
"""

import os
from collections import namedtuple

from barc_utils.paths import repo_root


SerialChip = namedtuple("SerialChip", "vid_pid chip baud stty")
LinkEnv = namedtuple("LinkEnv",
                     "agent_udp_port agent_address arm_network serial_chips")

# The keys load() needs; the file may carry more.
KEYS = ("SERIAL_CHIPS", "AGENT_UDP_PORT", "ARM_NETWORK", "AGENT_ADDRESS")


def link_env_path():
    """projects/barc/config/link.env of the repo this workspace was built from."""
    return os.path.join(repo_root(), "projects", "barc", "config", "link.env")


def read_env(path):
    """The file's KEY=value pairs, as strings, quotes removed.

    A value that opens a double quote runs until the line that closes it, so
    a table can be written one row per line, as bash reads it.
    """
    values = {}
    with open(path, encoding="utf-8") as f:
        lines = iter(f.read().splitlines())
    for number, line in enumerate(lines, start=1):
        text = line.strip()
        if not text or text.startswith("#"):
            continue
        key, sep, value = text.partition("=")
        if not sep or not key.isidentifier():
            raise ValueError(f"{path}:{number}: not KEY=value: {line!r}")
        if value.startswith('"'):
            value = value[1:]
            parts = []
            while not value.endswith('"'):
                parts.append(value)
                try:
                    value = next(lines)
                except StopIteration:
                    raise ValueError(
                        f"{path}: the quote opened by {key} is never closed")
            parts.append(value[:-1])
            value = "\n".join(parts)
        values[key] = value
    return values


def _chips(table, path):
    """The SERIAL_CHIPS table as {vid_pid: SerialChip}; a bad row raises."""
    chips = {}
    for row in table.splitlines():
        if not row.strip():
            continue
        fields = row.split()
        if len(fields) != 4 or not fields[2].isdigit():
            raise ValueError(
                f"{path}: SERIAL_CHIPS row is not 'VID:PID chip baud stty': "
                f"{row.strip()!r}")
        vid_pid, chip, baud, stty = fields
        chips[vid_pid.lower()] = SerialChip(
            vid_pid.lower(), chip, int(baud), "" if stty == "-" else stty)
    return chips


def load(path=None):
    """The file as a LinkEnv; path defaults to link_env_path()."""
    path = path or link_env_path()
    values = read_env(path)
    missing = [k for k in KEYS if k not in values]
    if missing:
        raise ValueError(f"{path}: missing {', '.join(missing)}")
    return LinkEnv(
        agent_udp_port=int(values["AGENT_UDP_PORT"]),
        agent_address=values["AGENT_ADDRESS"],
        arm_network=values["ARM_NETWORK"],
        serial_chips=_chips(values["SERIAL_CHIPS"], path),
    )
