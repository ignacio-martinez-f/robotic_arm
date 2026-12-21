# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""A board's pins as ROS 2 topics, for routines to read and write.

An input pin becomes a topic that a routine names under `signals:` (a pedal on
pin 7 -> std_msgs/Bool on /cell/pedal, 20 times a second); an output pin
becomes a topic the routine publishes to (a lamp, a valve). The pin file says
which is which; the board runs the reference sketch (sketch/serial_bridge),
which speaks the protocol in protocol.py.

Two modes:
  serial     the board, on /dev/serial/by-id/... only (/dev/ttyACM0 may be the
             arm's own board after a reconnection)
  simulated  a FakeBoard in this process, same protocol; its inputs are set
             with `~/simulate` (std_msgs/String "name=value")

What it never does: it publishes nothing on BARC's own topics, and nothing it
publishes arms the arm, releases a stop or changes a mode. A dead-man read
through here is a routine's condition, not a safety function.

If the board goes quiet for `silence` s the bridge stops publishing (the
topics go stale, so a routine's `stale:` sees it) and says hello again until
it answers.

WHY IT EXISTS
  A routine reads and writes ROS 2 topics, not pins. This node is the one
  place that knows a board, so a routine never does, and a different board or
  a different wiring changes only the pin file.

WHAT IT READS
  The board's lines over the serial port (or the FakeBoard's, simulated).
  Each output pin's topic from the pin file: std_msgs/Bool for OUT,
  std_msgs/Float32 (0..1) for PWM; the value is sent to the board at once and
  again every `refresh` s.
  ~/simulate  (simulated mode only) std_msgs/String "name=value": sets the
              raw level of the input pin called `name`.

WHAT IT PUBLISHES
  Each input pin's topic from the pin file: std_msgs/Bool for IN and
  IN_PULLUP (inverted if the pin says `invert`), std_msgs/Float32 (0..1 of
  the board's full scale) for ANALOG. Nothing while the board is not ready:
  its absence means the board is silent or not yet there.

PARAMETERS
  pins_file  (string) path of the pin file (config/example_pins.yaml).
  mode       (string) "simulated" (default) or "serial".
  port       (string) the board's /dev/serial/by-id/... name, serial mode only.
  baud       (int, [baud], default 115200) serial speed; the sketch uses 115200.
  refresh    (float, [s], default 0.2) how often the outputs are sent again, so
             the board does not drop them (it does after 1 s of silence).
  silence    (float, [s], default 0.5) quiet time after which the board is
             taken as gone.

WHAT IT DOES NOT DO
  It does not decide what a pin means for a routine, and it is not a safety
  function: see the paragraph above.

    ros2 run barc_signal_examples serial_bridge --ros-args -p pins_file:=<path>
"""

import time
from pathlib import Path

import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

from barc_signal_examples.boards import BOARDS
from barc_signal_examples.config import INPUTS, port_problem, read_pins
from barc_signal_examples.fake_board import FakeBoard
from barc_signal_examples.protocol import PROTOCOL, decode, encode

POLL = 0.01          # [s] how often the bridge looks at the cable
HELLO_EVERY = 1.0    # [s] between hellos while the board has not answered


class SerialLink:
    """pyserial, non-blocking, line by line."""

    def __init__(self, port, baud):
        import serial  # only here: the simulated mode does not need it
        self._s = serial.Serial(port, baud, timeout=0)
        self._buf = b""

    def write(self, text, now):
        self._s.write(text.encode("ascii"))

    def read_lines(self, now):
        self._buf += self._s.read(4096)
        *lines, self._buf = self._buf.split(b"\n")
        return [ln.decode("ascii", "replace") for ln in lines]

    def close(self):
        self._s.close()


class SimLink:
    """The simulated mode's cable: the same calls as SerialLink, a FakeBoard at the end."""

    def __init__(self, board):
        self.fake = FakeBoard(board)

    def write(self, text, now):
        self.fake.write(text, now)

    def read_lines(self, now):
        return self.fake.read_lines(now)

    def close(self):
        pass


class SerialBridge(Node):
    """The bridge's node: board lines to topics and topics to board lines."""

    def __init__(self, **kwargs):
        super().__init__("serial_bridge", **kwargs)
        self.declare_parameter("pins_file", "")
        self.declare_parameter("mode", "simulated")
        self.declare_parameter("port", "")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("refresh", 0.2)
        self.declare_parameter("silence", 0.5)
        p = self.get_parameter
        self._mode = p("mode").value
        self._port = p("port").value
        self._baud = int(p("baud").value)
        self._refresh = float(p("refresh").value)
        self._silence = float(p("silence").value)

        self.pins, self.board = self._read_file(p("pins_file").value)
        self._by_pin = {q["pin"]: q for q in self.pins}
        self._by_name = {q["name"]: q for q in self.pins}
        self._pubs, self._wanted = {}, {}
        for q in self.pins:
            if q["mode"] in INPUTS:
                kind = Float32 if q["mode"] == "ANALOG" else Bool
                self._pubs[q["pin"]] = self.create_publisher(kind, q["topic"], 10)
            else:
                kind = Float32 if q["mode"] == "PWM" else Bool
                self._wanted[q["pin"]] = 0
                self.create_subscription(kind, q["topic"],
                                         lambda m, q=q: self._on_output(q, m), 10)

        self.link = None
        self.ready = False
        self.dropped = 0
        self._analog_max = BOARDS[self.board]["analog_max"] if self.board else 1
        self._last_line = None
        self._last_hello = None
        self._last_refresh = None
        self._last_open = None
        if self._mode == "simulated":
            self.link = SimLink(self.board)
            self.create_subscription(String, "~/simulate", self._on_simulate, 10)
        elif self._mode != "serial":
            self.get_logger().error(f"mode '{self._mode}': it is serial or simulated")
        elif port_problem(self._port):
            self.get_logger().error(port_problem(self._port))
        if self.pins:
            self.create_timer(POLL, self._poll)

    def _read_file(self, path):
        """Read and check the pin file: (pins, board), or ([], "") with the problems logged."""
        try:
            doc = yaml.safe_load(Path(path).read_text())
        except (OSError, yaml.YAMLError) as e:
            self.get_logger().error(f"pin file '{path}' cannot be read: {e}")
            return [], ""
        board = doc.get("board") if isinstance(doc, dict) else None
        pins, problems = read_pins(doc, board)
        for why in problems:
            self.get_logger().error(f"pin file '{path}': {why}")
        if problems:
            return [], ""
        return pins, board

    # The cable.
    def _send(self, *fields):
        if self.link is not None:
            self.link.write(encode(*fields), time.monotonic())

    def _poll(self, now=None):
        """Every POLL s: read the board, watch its silence, say hello, refresh the outputs.
        `now` [s, monotonic] is a parameter so tests can drive the clock."""
        now = time.monotonic() if now is None else now
        if self.link is None:
            self._open(now)
            return
        try:
            lines = self.link.read_lines(now)
        except OSError as e:
            self.get_logger().error(f"the board's port failed: {e}")
            self._lost()
            return
        for line in lines:
            f = decode(line)
            if f is None:
                if line.strip():
                    self.dropped += 1
                continue
            self._last_line = now
            self._on_line(f)
        if self.ready and now - self._last_line > self._silence:
            self.get_logger().warning(
                f"the board has been quiet for {self._silence} s: its topics stop")
            self.ready = False
        if not self.ready and (self._last_hello is None or now - self._last_hello >= HELLO_EVERY):
            self._last_hello = now
            self._send("HELLO")
        if self.ready and now - self._last_refresh >= self._refresh:
            self._refresh_outputs(now)

    def _open(self, now):
        """Serial mode, no link yet: try to open the port, at most once every 2 s."""
        if self._mode != "serial" or port_problem(self._port):
            return
        if self._last_open is not None and now - self._last_open < 2.0:
            return
        self._last_open = now
        try:
            self.link = SerialLink(self._port, self._baud)
            self.get_logger().info(f"port {self._port} open")
        except Exception as e:  # pyserial raises its own; any of them means "not now"
            self.get_logger().warning(f"port {self._port} cannot be opened: {e}")

    def _lost(self):
        """The port failed: not ready, and in serial mode close it so _open tries again."""
        self.ready = False
        if self._mode == "serial" and self.link is not None:
            self.link.close()
            self.link = None

    def _on_line(self, f):
        """One valid line from the board, as fields: READY configures it, IN publishes, ERR is logged."""
        cmd = f[0]
        if cmd == "READY" and len(f) == 4:
            if f[1] != self.board or f[2] != str(PROTOCOL):
                self.get_logger().error(
                    f"the board says it is '{f[1]}' with protocol {f[2]}; "
                    f"the pin file is for '{self.board}' with protocol {PROTOCOL}")
                return
            self._analog_max = max(1, int(f[3]))
            for q in self.pins:
                self._send("CFG", q["pin"], q["mode"])
            self.ready = True
            self._refresh_outputs(self._last_line)
            self.get_logger().info(f"board '{self.board}' ready, {len(self.pins)} pin(s)")
        elif cmd == "IN" and len(f) == 3 and self.ready:
            q = self._by_pin.get(int(f[1])) if f[1].isdigit() else None
            if q is None or q["pin"] not in self._pubs:
                return
            value = int(f[2]) if f[2].isdigit() else 0
            if q["mode"] == "ANALOG":
                msg = Float32(data=value / self._analog_max)
            else:
                msg = Bool(data=(value != 0) != q["invert"])
            self._pubs[q["pin"]].publish(msg)
        elif cmd == "ERR":
            self.get_logger().warning(f"the board says: {','.join(f[1:])}")

    # Outputs: what the routine asked, sent at once and refreshed so the
    # board keeps it (it drops them after 1 s of silence).
    def _on_output(self, q, msg):
        if q["mode"] == "PWM":
            value = round(min(1.0, max(0.0, float(msg.data))) * 255)
        else:
            value = int(bool(msg.data) != q["invert"])
        self._wanted[q["pin"]] = value
        if self.ready:
            self._send("SET", q["pin"], value)

    def _refresh_outputs(self, now):
        """Send every wanted output to the board again; `now` is [s, monotonic]."""
        self._last_refresh = now
        for pin, value in self._wanted.items():
            self._send("SET", pin, value)

    def _on_simulate(self, msg):
        """~/simulate "name=value": set the raw level of a simulated input pin."""
        name, _, value = msg.data.partition("=")
        q = self._by_name.get(name.strip())
        if q is None or q["mode"] not in INPUTS:
            self.get_logger().warning(f"simulate '{msg.data}': no input pin by that name")
            return
        try:
            raw = int(float(value))
        except ValueError:
            self.get_logger().warning(f"simulate '{msg.data}': the value is a number")
            return
        self.link.fake.set_input(q["pin"], raw)

    def shut(self):
        """Outputs to 0 before going: the board would do it after 1 s anyway."""
        if self.ready:
            for pin in self._wanted:
                self._send("SET", pin, 0)
        if self.link is not None:
            self.link.close()


def main(args=None):
    """Entry point: spin the bridge until shutdown, outputs to 0 on the way out."""
    rclpy.init(args=args)
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Outputs to 0 on the way out; the board would do it after 1 s anyway.
        node.shut()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
