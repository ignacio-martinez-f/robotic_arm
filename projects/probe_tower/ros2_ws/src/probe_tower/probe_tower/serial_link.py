# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Serial link of the probe node: the board, its handshake and its lines.

Responsibility: open and reopen the port, run the hello handshake, parse the
board's lines, count lost edge lines and turn the switch mask into a state.

READS (node attributes)   names, active_high, running, port, baud, timeout, lock.
WRITES (node attributes)  state.
CALLS (node methods)      _set_status, _update.
"""
import time

import rclpy

from probe_tower import protocol


class SerialLinkMixin:
    """Partial class of ProbeNode: the serial board (no constructor of its own)."""

    # ---- Serial board ----
    def _from_mask(self, mask):
        """Turn the board's switch bit mask into {name: pressed}, per active_level."""
        return {k: bool((mask >> i) & 1) == self.active_high for i, k in enumerate(self.names)}

    def _serial_loop(self):
        """Thread body: open the port, talk until it fails, mark the state unknown, retry.

        Runs until the node stops. Waits 1 s when the port cannot be opened and
        0.5 s after a lost link.
        """
        import serial
        while self.running and rclpy.ok():
            try:
                link = serial.Serial(self.port, self.baud, timeout=0.05)
            except (serial.SerialException, OSError) as e:
                self._set_status(f"waiting for {self.port}: {e}")
                time.sleep(1.0)
                continue
            try:
                self._talk(link)
            except (serial.SerialException, OSError) as e:
                self._set_status(f"lost {self.port}: {e}")
            finally:
                try:
                    link.close()
                except Exception:  # noqa: BLE001 -- closing a dead port
                    pass
            with self.lock:
                self.state = None
            time.sleep(0.5)

    def _talk(self, link):
        """Line loop on an open port.

        Does the hello handshake, parses each line, counts lost edge lines
        and publishes each state. Asks hello again every 1 s until the board
        answers. Raises OSError when nothing arrives for 3 x link_timeout.
        """
        link.reset_input_buffer()
        link.write(b"?\n")
        buf = b""
        last_rx = time.monotonic()
        last_seq = None
        asked = time.monotonic()
        board = None
        while self.running and rclpy.ok():
            data = link.read(256)
            now = time.monotonic()
            if data:
                buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                try:
                    msg = protocol.parse(raw.decode("ascii", errors="replace"))
                except ValueError as e:
                    self.get_logger().warning(f"dropped: {e}")
                    continue
                last_rx = now
                if isinstance(msg, protocol.Hello):
                    if msg.version != protocol.VERSION:
                        self._set_status(f"{self.port}: protocol {msg.version}, "
                                         f"this node speaks {protocol.VERSION}")
                        board = None
                        continue
                    if msg.inputs < len(self.names):
                        self.get_logger().error(
                            f"the board has {msg.inputs} inputs, inputs names {len(self.names)}")
                    board = msg.board
                    self._set_status(f"connected: {board} on {self.port}")
                    continue
                if board is None:
                    continue             # nothing trusted before a good hello
                if msg.kind == "E":
                    if last_seq is not None and protocol.lost_between(last_seq, msg.seq):
                        self.get_logger().warning(
                            f"{protocol.lost_between(last_seq, msg.seq)} edge line(s) lost")
                    last_seq = msg.seq
                elif last_seq is None:
                    last_seq = msg.seq
                self._update(self._from_mask(msg.mask))
            if board is None and now - asked > 1.0:
                link.write(b"?\n")       # no hello yet: ask again
                asked = now
            if now - last_rx > 3 * self.timeout:
                raise OSError("no data")
