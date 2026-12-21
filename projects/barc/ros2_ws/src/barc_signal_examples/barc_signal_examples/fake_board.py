# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A board that is not there: the reference sketch's behaviour, in Python.

The bridge's `simulated` mode talks to one of these instead of a serial port,
in the same protocol, so a routine that reads a pedal or a
sensor can be tried in the simulator before any wire exists. The tests use it
too, to pin the protocol down from both ends.

It keeps the sketch's rules: it answers HELLO with READY, takes CFG and SET,
sends an input on every change and all of them every 50 ms, and drops every
output to 0 after 1 s without a line from the host.
"""

from barc_signal_examples.boards import BOARDS
from barc_signal_examples.protocol import PROTOCOL, decode, encode

REPORT_EVERY = 0.05   # [s] between reports of every input
HOST_SILENCE = 1.0    # [s] without a line from the host before the outputs drop to 0


class FakeBoard:
    """The sketch's behaviour in Python. Time is passed in (`now`, [s]), never read."""

    def __init__(self, board="uno"):
        self.board = board
        self.modes = {}       # pin -> mode, as configured by the host
        self.inputs = {}      # pin -> the level the "wire" has (raw, before pull-ups)
        self.outputs = {}     # pin -> what the board drives
        self.alive = True     # False: a pulled cable, nothing in or out
        self._out = []
        self._last_report = None
        self._last_host = None

    # The host's side of the cable.
    def write(self, text, now):
        if not self.alive:
            return
        for line in text.splitlines():
            f = decode(line)
            if f is None:
                continue
            self._last_host = now
            self._handle(f)

    def read_lines(self, now):
        if not self.alive:
            self._out.clear()
            return []
        self._tick(now)
        out, self._out = self._out, []
        return out

    # The "wire" side: what a pedal or a sensor would do.
    def set_input(self, pin, value):
        """Set the level the wire has on `pin`; a configured input reports a change at once."""
        changed = self.inputs.get(pin) != value
        self.inputs[pin] = value
        if changed and pin in self.modes and self.alive:
            self._send("IN", pin, value)

    def _handle(self, f):
        cmd = f[0]
        if cmd == "HELLO":
            self.modes.clear()
            self.outputs.clear()
            b = BOARDS[self.board]
            self._send("READY", self.board, PROTOCOL, b["analog_max"])
        elif cmd == "CFG" and len(f) == 3:
            pin, mode = int(f[1]), f[2]
            self.modes[pin] = mode
            if mode in ("OUT", "PWM"):
                self.outputs[pin] = 0
            else:
                self.inputs.setdefault(pin, 1 if mode == "IN_PULLUP" else 0)
        elif cmd == "SET" and len(f) == 3:
            pin = int(f[1])
            if self.modes.get(pin) in ("OUT", "PWM"):
                self.outputs[pin] = int(f[2])
            else:
                self._send("ERR", f"pin {pin} is not an output")
        else:
            self._send("ERR", f"unknown {cmd}")

    def _tick(self, now):
        if self._last_host is not None and now - self._last_host > HOST_SILENCE:
            for pin in self.outputs:
                self.outputs[pin] = 0
        if self._last_report is None or now - self._last_report >= REPORT_EVERY:
            self._last_report = now
            for pin, mode in sorted(self.modes.items()):
                if mode in ("IN", "IN_PULLUP", "ANALOG"):
                    self._send("IN", pin, self.inputs.get(pin, 0))

    def _send(self, *fields):
        self._out.append(encode(*fields))
