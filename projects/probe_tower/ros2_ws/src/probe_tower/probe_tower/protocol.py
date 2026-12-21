# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The probe's serial protocol, version 1 (docs/en/probe_tower.md, "Serial protocol").

ASCII lines ended by '\\n', each closed by an XOR checksum of its body:
"<body>*<HH>" (two upper-case hex digits).

Device -> host:
  BARC-PROBE <version> <board> <inputs>   on boot, and when asked ("?")
  E <seq> <mask> <t_us>                   an input changed (debounced)
  S <seq> <mask> <t_us>                   the state, every heartbeat
mask: the raw level of each input, bit i = input i (1 = high).
seq: counts the E lines, 0..65535 and round again; the host reads a jump as
lines lost. t_us: the board's clock (micros), only for intervals.

Host -> device: "?" -- send the hello line again.
"""
from dataclasses import dataclass

VERSION = 1
HELLO_WORD = "BARC-PROBE"


@dataclass
class Hello:
    """The board's hello line: protocol version, board name, number of inputs."""

    version: int
    board: str
    inputs: int


@dataclass
class State:
    """An E or S line: kind, sequence number, input mask, board clock [us]."""

    kind: str          # "E" (an edge) or "S" (the heartbeat)
    seq: int
    mask: int
    t_us: int


def checksum(body):
    """XOR of the ASCII bytes of `body`, as two upper-case hex digits."""
    c = 0
    for ch in body.encode("ascii"):
        c ^= ch
    return f"{c:02X}"


def frame(body):
    """A line as the device sends it (the firmware does the same)."""
    return f"{body}*{checksum(body)}\n"


def parse(line):
    """One received line -> Hello or State. Raises ValueError with the
    reason for anything else (bad checksum, unknown kind, bad fields)."""
    line = line.strip()
    if not line:
        raise ValueError("empty line")
    body, star, cs = line.rpartition("*")
    if not star:
        raise ValueError(f"no checksum: {line!r}")
    if checksum(body) != cs.upper():
        raise ValueError(f"bad checksum: {line!r}")
    f = body.split()
    if f[0] == HELLO_WORD:
        if len(f) != 4:
            raise ValueError(f"bad hello: {line!r}")
        return Hello(int(f[1]), f[2], int(f[3]))
    if f[0] in ("E", "S"):
        if len(f) != 4:
            raise ValueError(f"bad state line: {line!r}")
        seq, mask, t = (int(x) for x in f[1:])
        if not (0 <= seq <= 0xFFFF and 0 <= mask <= 0xFF and t >= 0):
            raise ValueError(f"field out of range: {line!r}")
        return State(f[0], seq, mask, t)
    raise ValueError(f"unknown line: {line!r}")


def lost_between(prev_seq, seq):
    """How many E lines were lost between two consecutive E sequences."""
    return (seq - prev_seq - 1) % 0x10000
