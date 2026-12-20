# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The protocol, the pin file and the fake board, without ROS."""

from barc_signal_examples.config import port_problem, read_pins
from barc_signal_examples.fake_board import FakeBoard
from barc_signal_examples.protocol import checksum, decode, encode


def test_lines_round_trip_and_noise_is_dropped():
    line = encode("SET", 13, 1)
    assert line == f"$SET,13,1*{checksum('SET,13,1')}\n"
    assert decode(line) == ["SET", "13", "1"]
    assert decode(line.replace("13", "12")) is None
    assert decode("SET,13,1") is None
    assert decode("$SET,13,1") is None
    assert decode("") is None


def test_the_pin_file():
    doc = {"pins": [
        {"name": "pedal", "pin": 7, "mode": "in_pullup", "topic": "/cell/pedal", "invert": True},
        {"name": "lamp", "pin": 13, "mode": "out", "topic": "/cell/lamp"},
        {"name": "level", "pin": 14, "mode": "analog", "topic": "/cell/level"},
    ]}
    pins, problems = read_pins(doc, "uno")
    assert problems == [] and [p["mode"] for p in pins] == ["IN_PULLUP", "OUT", "ANALOG"]
    bad = {"pins": [
        {"name": "a", "pin": 1, "mode": "in", "topic": "/a"},          # Uno's serial
        {"name": "b", "pin": 4, "mode": "pwm", "topic": "/b"},         # no PWM on 4
        {"name": "c", "pin": 5, "mode": "in", "topic": "/arm_x"},      # BARC's
        {"name": "d", "pin": 6, "mode": "in", "topic": "/estop_button"},
        {"name": "e", "pin": 7, "mode": "blink", "topic": "/e"},
        {"name": "f", "pin": 8, "mode": "analog", "topic": "/f", "invert": True},
        {"name": "g", "pin": 9, "mode": "in", "topic": "/g", "speed": 3},
        {"name": "h", "pin": 10, "mode": "in", "topic": "/h"},
        {"name": "i", "pin": 10, "mode": "in", "topic": "/i"},         # pin used
    ]}
    pins, problems = read_pins(bad, "uno")
    text = "\n".join(problems)
    assert [p["name"] for p in pins] == ["h"]
    for why in ["pin 1 of the uno cannot be IN", "pin 4 of the uno cannot be PWM",
                "/arm_x is one of BARC", "/estop_button is one of BARC", "mode is one of",
                "'invert' is for digital", "unknown key(s) speed", "already used"]:
        assert why in text, why
    assert read_pins({"board": "uno"}, "uno")[1]
    assert "board 'mega'" in read_pins(doc, "mega")[1][0]
    _, problems = read_pins({"pins": [{"name": "x", "pin": 12, "mode": "analog", "topic": "/x"}]},
                            "esp32s3")
    assert "cannot be ANALOG" in problems[0]


def test_only_stable_port_names():
    assert port_problem("/dev/serial/by-id/usb-Arduino_Uno_123-if00") == ""
    assert "by-id" in port_problem("/dev/ttyACM0")
    assert port_problem("")


def test_the_fake_board_speaks_the_protocol():
    b = FakeBoard("uno")
    b.write(encode("HELLO"), 0.0)
    assert decode(b.read_lines(0.0)[0]) == ["READY", "uno", "1", "1023"]
    b.write(encode("CFG", 7, "IN_PULLUP") + encode("CFG", 13, "OUT"), 0.0)
    b.write(encode("SET", 13, 1), 0.0)
    assert b.outputs[13] == 1
    assert [decode(x) for x in b.read_lines(0.1)] == [["IN", "7", "1"]]   # the 50 ms report
    b.set_input(7, 0)                                                  # a change: at once
    assert [decode(x) for x in b.read_lines(0.11)] == [["IN", "7", "0"]]
    b.write(encode("SET", 7, 1), 0.2)
    assert decode(b.read_lines(0.2)[0])[0] == "ERR"
    b.read_lines(1.1)
    assert b.outputs[13] == 1                                          # heard 0.9 s ago
    b.read_lines(1.3)
    assert b.outputs[13] == 0                                          # 1.1 s of silence
