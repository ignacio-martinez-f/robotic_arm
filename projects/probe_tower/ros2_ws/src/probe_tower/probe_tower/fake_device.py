# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A stand-in for the probe's board on a pseudo-terminal: it speaks the
sketch's protocol (hello, edges, heartbeat), so the node can be tried and
tested with no board and without touching a real serial port.

    ros2 run probe_tower fake_probe          # prints the pty's path
    > x 1        # input X high      > z 0   # input Z low
    > garbage    # a line with a bad checksum (the node must drop it)
    > quit

Then: ros2 run probe_tower probe_node --ros-args -p port:=<path>
-p allow_any_port:=true
"""
import os
import pty
import sys
import threading
import time

from probe_tower import protocol

NAMES = "xyz"


class FakeDevice:
    """The board's behaviour on a pty's master end. Thread-safe set()."""

    def __init__(self, board="fake", inputs=3, heartbeat=0.05, levels=0b111):
        self.master, self.slave = pty.openpty()
        self.path = os.ttyname(self.slave)
        self.board, self.inputs, self.heartbeat = board, inputs, heartbeat
        self.mask = levels            # pull-ups: unplugged reads high
        self.seq = 0
        self.t0 = time.monotonic()
        self.lock = threading.Lock()
        self.running = True
        self.silent = False           # True: stops talking (a hung board)
        self.threads = [threading.Thread(target=self._beat, daemon=True),
                        threading.Thread(target=self._listen, daemon=True)]
        for t in self.threads:
            t.start()
        self._send(f"{protocol.HELLO_WORD} {protocol.VERSION} {board} {inputs}")

    def _t_us(self):
        return int((time.monotonic() - self.t0) * 1e6) & 0xFFFFFFFF

    def _send(self, body, raw=None):
        if self.silent:
            return
        data = raw if raw is not None else protocol.frame(body)
        try:
            os.write(self.master, data.encode("ascii"))
        except OSError:
            pass

    def set(self, index, high):
        """Set input `index` high or low; sends an E line when its level changes."""
        with self.lock:
            m = self.mask | (1 << index) if high else self.mask & ~(1 << index)
            if m == self.mask:
                return
            self.mask = m
            self.seq = (self.seq + 1) & 0xFFFF
            self._send(f"E {self.seq} {self.mask} {self._t_us()}")

    def skip_seq(self, n):
        """Pretend n edge lines were lost on the wire."""
        with self.lock:
            self.seq = (self.seq + n) & 0xFFFF

    def garbage(self):
        """Send one line with a bad checksum, which the node must drop."""
        self._send("", raw="E 1 7 12*00\n")

    def _beat(self):
        """Thread body: send the S line every `heartbeat` seconds."""
        while self.running:
            time.sleep(self.heartbeat)
            with self.lock:
                self._send(f"S {self.seq} {self.mask} {self._t_us()}")

    def _listen(self):
        """Thread body: answer a "?" from the host with the hello line."""
        while self.running:
            try:
                data = os.read(self.master, 64)
            except OSError:
                return
            if b"?" in data:
                self._send(f"{protocol.HELLO_WORD} {protocol.VERSION} {self.board} {self.inputs}")

    def close(self):
        """Stop the threads and close both ends of the pty."""
        self.running = False
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass


def main():
    """Entry point of `fake_probe`: print the pty's path and read commands from stdin."""
    dev = FakeDevice()
    print(dev.path, flush=True)
    print("x|y|z 0|1, garbage, quit", file=sys.stderr, flush=True)
    for line in sys.stdin:
        f = line.split()
        if not f:
            continue
        if f[0] == "quit":
            break
        if f[0] == "garbage":
            dev.garbage()
        elif len(f) == 2 and f[0] in NAMES and f[1] in ("0", "1"):
            dev.set(NAMES.index(f[0]), f[1] == "1")
        else:
            print("?", file=sys.stderr, flush=True)
    dev.close()


if __name__ == "__main__":
    main()
