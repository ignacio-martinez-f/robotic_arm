#!/usr/bin/python3
"""The central's console from the host (PLAN.md, "Configuration", Stage 6).

Two ways in, the same commands (central/main/console.h):

  micro-ROS (USB or WiFi mode), with the micro-ROS agent running and
  arm_interfaces sourced (BARC's workspace):
      arm_console.py                    interactive
      arm_console.py show               one command, its answers, and out
      arm_console.py --node /barc_link_mock get reduction

  plain serial, WiFi mode only (micro-ROS leaves the USB free then):
      arm_console.py --serial /dev/ttyACM0 [--baud 115200] [command]

Answers carry the command's seq; lines with seq 0 are the firmware's own
(the node's events, the stops it made) and are shown as "[arm] ...".
Writing the flash ("save") is refused by the board while the arm is armed
or moving.
"""
import argparse
import random
import sys
import threading
import time

LINE_MAX = 96
ANSWER_WAIT_S = 2.0


def run_serial(args):
    import serial  # pyserial
    port = serial.Serial(args.serial, args.baud, timeout=0.1)

    def send(cmd):
        port.write(cmd.encode("ascii", "replace")[:LINE_MAX] + b"\n")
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


def run_ros(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from arm_interfaces.msg import ConsoleLine

    rclpy.init()
    node = Node("arm_console")
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST)
    pub = node.create_publisher(ConsoleLine, f"{args.node}/console_in", qos)
    answered = threading.Event()
    state = {"seq": random.randint(1_000_000, 2_000_000_000), "last": 0.0}

    def on_line(msg):
        n = min(int(msg.length), LINE_MAX)
        text = bytes(msg.text[:n]).decode("ascii", "replace")
        if msg.seq == 0:
            print(f"[arm] {text}")
        elif msg.seq == state["seq"]:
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
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--node", default="/barc_link_mock",
                    help="the firmware's node (arm_control's firmware_node)")
    ap.add_argument("--serial", help="the USB serial port, WiFi mode only")
    ap.add_argument("--baud", type=int, default=115200, help="CONFIG_BARC_CONSOLE_BAUD")
    ap.add_argument("command", nargs="*", help="one command; none: interactive")
    args = ap.parse_args()
    if args.serial:
        run_serial(args)
    else:
        run_ros(args)


if __name__ == "__main__":
    sys.exit(main())
