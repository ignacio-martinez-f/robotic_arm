#!/usr/bin/python3
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Console client of the central board, run by the operator on the host.

Reads the commands from the command line or from the keyboard, sends them to
the central and prints its answers. Two ways in, the same commands
(central/main/console.h):

  micro-ROS (USB or WiFi mode), with the micro-ROS agent running and
  arm_interfaces sourced (BARC's workspace). The commands go out as
  arm_interfaces/msg/ConsoleLine on <node>/console_in and the answers come
  back as the same type on <node>/console_out (<node> is --node):
      arm_console.py                    interactive
      arm_console.py show               one command, its answers, and out
      arm_console.py --node /barc_link_mock get reduction

  plain serial, WiFi mode only (micro-ROS leaves the USB free then):
      arm_console.py --serial /dev/ttyACM0 [--baud 115200] [command]

  recording a calibration test, either way in:
      arm_console.py --record rec.txt "cal ..."
      arm_console.py --serial /dev/ttyACM0 --record rec.txt "cal ..."
  sends the one command, prints every answer line and writes it raw to
  the file, and keeps listening until "cal done" or "cal aborted..."
  arrives (or --timeout, default 120 s), instead of the usual 2 s wait for
  an answer. A backlash test on J4 or J6 waits at each dwell: the recorder
  asks the operator for the link's measurement, writes it as a "cal ext"
  line and sends "cal next". It stops early when no "cal start" comes back
  within a few seconds (the board refused the test). Exit status 0 only
  after "cal done". The recording is then analysed with:
      cal_analyze.py rec.txt

Answers carry the command's seq; lines with seq 0 are the firmware's own
(the node's events, the stops it made) and are shown as "[arm] ...".
Writing the flash ("save") is refused by the board while the arm is moving,
or when the staged configuration is not valid.
"""
import argparse
import math
import random
import sys
import threading
import time

LINE_MAX = 96
ANSWER_WAIT_S = 2.0
RECORD_START_WAIT_S = 3.0     # --record: no "cal start" by then = refused

MEASURE_HELP = """  Measure the link after the joint (J4: the wrist; J6: the flange or the
  tool) with the joint's axis horizontal, the same way every time, and type:
    <degrees>                the link's level (angle to the ground), or
    mm <offset> <lever>      how far a point of the link moved, in mm, and
                             its distance to the joint's axis, in mm
  Positive the joint's positive way. 'stop' ends the test."""


def ask_measurement(direction, number):
    """The operator's measurement at one wait: a recording line, or None to stop."""
    print(f"\n--- the joint approached going {direction} (wait {number}) ---")
    print(MEASURE_HELP)
    while True:
        try:
            text = input(f"measurement {number} ({direction}): ").strip()
        except EOFError:
            return None
        if text == "stop":
            return None
        words = text.split()
        try:
            if len(words) == 1:
                return f"cal ext {direction} {number} deg {float(words[0]):.4f}"
            if len(words) == 3 and words[0] == "mm":
                offset, lever = float(words[1]), float(words[2])
                if lever > 0:
                    deg = math.degrees(math.atan2(offset, lever))
                    return (f"cal ext {direction} {number} deg {deg:.4f} "
                            f"mm {offset:g} lever {lever:g}")
        except ValueError:
            pass
        print("  not understood: a number of degrees, or: mm <offset> <lever>")


def _cal_words(text):
    """The words after "cal", or [] (tolerates a prefix like "[arm] ")."""
    tokens = text.split()
    return tokens[tokens.index("cal") + 1:] if "cal" in tokens else []


class Recorder:
    """--record: prints and writes every answer line until the test ends."""

    def __init__(self, path, timeout):
        self.path = path
        self.timeout = timeout
        self.fh = open(path, "w", encoding="ascii", errors="replace")
        self.started = False
        self.ended = threading.Event()
        self.status = 1                      # 0 only after "cal done"
        self.lock = threading.Lock()
        self.waiting = None                  # ("up"|"down", n): the board waits
        self.send_next = None                # sends "cal next" / "cal stop"

    def line(self, text):
        print(text)
        with self.lock:
            if self.fh.closed:
                return
            self.fh.write(text + "\n")
            self.fh.flush()
        words = _cal_words(text)
        if words[:1] == ["start"]:
            self.started = True
        elif words[:1] == ["wait"] and len(words) >= 3:
            self.waiting = (words[1], words[2])     # asked in wait(), the main thread
        elif words[:1] == ["done"]:                # "cal done dropped=N"
            self.status = 0
            self.ended.set()
        elif words[:1] and words[0].startswith(("aborted", "refused")):
            self.ended.set()                 # "cal refused: ..." never starts

    def wait(self, poll=None):
        """Until the test ends; poll() reads the port when there is one."""
        t0 = time.monotonic()
        while not self.ended.is_set():
            if poll is not None:
                poll()
            else:
                self.ended.wait(0.1)
            if self.waiting is not None and self.send_next is not None:
                direction, number = self.waiting
                self.waiting = None
                line = ask_measurement(direction, number)
                if line is None:
                    self.send_next("cal stop")
                else:
                    with self.lock:
                        self.fh.write(line + "\n")
                        self.fh.flush()
                    self.send_next("cal next")
                t0 = time.monotonic()           # the operator's time does not count
            elapsed = time.monotonic() - t0
            if self.ended.is_set():
                break
            if not self.started and elapsed > RECORD_START_WAIT_S:
                print("(no 'cal start' in %g s: the board refused the test, "
                      "or no answer)" % RECORD_START_WAIT_S)
                break
            if elapsed > self.timeout:
                print("(timeout: no 'cal done' in %g s; stopped listening)"
                      % self.timeout)
                break
        self.close()

    def close(self):
        with self.lock:
            if not self.fh.closed:
                self.fh.close()
                print("(recorded in %s)" % self.path)


def run_serial(args):
    """Console over the USB serial port: sends each command, prints the
    answer lines until the board goes quiet (or hands over to the recorder)."""
    import serial  # pyserial
    port = serial.Serial(args.serial, args.baud, timeout=0.1)

    def send(cmd):
        port.write(cmd.encode("ascii", "replace")[:LINE_MAX] + b"\n")
        if args.recorder:
            record_serial(port, args.recorder)
            return
        deadline = time.monotonic() + ANSWER_WAIT_S
        buf = b""
        while time.monotonic() < deadline:
            chunk = port.read(256)
            if chunk:
                buf += chunk
                deadline = time.monotonic() + 0.3   # until the board goes quiet
        for line in buf.decode("ascii", "replace").splitlines():
            if line.strip():
                print(line)

    loop(send, args.command)


def record_serial(port, recorder):
    """Feeds the recorder with the lines read from the serial port until the
    test ends; the recorder answers "cal next" / "cal stop" through the port."""
    pending = [b""]

    def poll():
        chunk = port.read(256)
        if not chunk:
            return
        *lines, pending[0] = (pending[0] + chunk).split(b"\n")
        for raw in lines:
            text = raw.decode("ascii", "replace").rstrip("\r")
            if text.strip():
                recorder.line(text)

    recorder.send_next = lambda cmd: port.write(cmd.encode("ascii") + b"\n")
    recorder.wait(poll)


def run_ros(args):
    """Console over micro-ROS: publishes each command as a ConsoleLine on
    <node>/console_in and prints the answers (the lines with the command's
    seq, or seq 0 for the firmware's own) from <node>/console_out."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from arm_interfaces.msg import ConsoleLine

    rclpy.init()
    node = Node("arm_console")
    qos = QoSProfile(depth=100 if args.recorder else 10,
                     reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST)
    pub = node.create_publisher(ConsoleLine, f"{args.node}/console_in", qos)
    answered = threading.Event()
    state = {"seq": random.randint(1_000_000, 2_000_000_000), "last": 0.0,
             "test": None}                   # the recorded test's seq

    def on_line(msg):
        n = min(int(msg.length), LINE_MAX)
        text = bytes(msg.text[:n]).decode("ascii", "replace")
        if msg.seq == 0:
            if args.recorder:
                args.recorder.line(f"[arm] {text}")
            else:
                print(f"[arm] {text}")
        elif msg.seq == state["seq"] or msg.seq == state["test"]:
            if args.recorder:
                args.recorder.line(text)
            else:
                print(text)
            state["last"] = time.monotonic()
            answered.set()

    node.create_subscription(ConsoleLine, f"{args.node}/console_out", on_line, qos)
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    time.sleep(0.5)                                 # discovery

    def send(cmd):
        data = cmd.encode("ascii", "replace")[:LINE_MAX]
        state["seq"] += 1
        answered.clear()
        line = ConsoleLine(seq=state["seq"], length=len(data))
        line.text = list(data) + [0] * (LINE_MAX - len(data))
        pub.publish(line)
        if args.recorder:
            if state["test"] is None:
                state["test"] = state["seq"]
                args.recorder.send_next = send
                args.recorder.wait()
            return
        if not answered.wait(ANSWER_WAIT_S):
            print("(no answer: is the agent running and the board in a session?)")
            return
        while time.monotonic() - state["last"] < 0.3:   # the rest of the lines
            time.sleep(0.05)

    try:
        loop(send, args.command)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def loop(send, command):
    """Sends the one command given, or reads commands from the keyboard
    until Ctrl-D; `send` is run_serial's or run_ros's sender."""
    if command:
        send(" ".join(command))
        return
    print("PCB-Central console; 'help' for the commands, Ctrl-D to leave")
    while True:
        try:
            cmd = input("> ").strip()
        except EOFError:
            print()
            return
        if cmd:
            send(cmd)


def main():
    """Parses the options, runs the serial or the micro-ROS console, and
    returns the exit status (the recorder's, else 0)."""
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--node", default="/barc_link_mock",
                    help="the firmware's node (arm_control's firmware_node)")
    ap.add_argument("--serial", help="the USB serial port, WiFi mode only")
    ap.add_argument("--baud", type=int, default=115200, help="CONFIG_BARC_CONSOLE_BAUD")
    ap.add_argument("--record", metavar="FILE",
                    help="calibration: write the answers to FILE and listen "
                         "until 'cal done' / 'cal aborted' (one command)")
    ap.add_argument("--timeout", type=float, default=120.0,
                    help="--record: give up after this many seconds")
    ap.add_argument("command", nargs="*", help="one command; none: interactive")
    args = ap.parse_args()
    if args.record and not args.command:
        ap.error('--record needs the command, e.g. --record rec.txt "cal ..."')
    args.recorder = Recorder(args.record, args.timeout) if args.record else None
    try:
        if args.serial:
            run_serial(args)
        else:
            run_ros(args)
    finally:
        if args.recorder:
            args.recorder.close()
    return args.recorder.status if args.recorder else 0


if __name__ == "__main__":
    sys.exit(main())
