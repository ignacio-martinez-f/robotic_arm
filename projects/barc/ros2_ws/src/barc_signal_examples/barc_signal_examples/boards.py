# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""What each board's pins can do, to refuse a pin file that asks for what the
board has not got, before anything is sent to it."""

# Uno: 0 and 1 are the serial port; A0..A5 are 14..19.
UNO = {
    "digital": set(range(2, 20)),
    "pwm": {3, 5, 6, 9, 10, 11},
    "analog": set(range(14, 20)),
    "analog_max": 1023,
}

# ESP32-S3 (DevKitC-1): GPIO 0, 3, 45, 46 are strapping pins, 19 and 20 the
# native USB, 26..32 the flash and PSRAM, 43 and 44 the UART: left out. Any
# output can be PWM (LEDC); the ADC1 is GPIO 1..10 (ADC2 does not work
# alongside Wi-Fi: left out).
ESP32S3 = {
    "digital": (set(range(1, 19)) | {21} | set(range(33, 43)) | {47, 48}) - {3},
    "pwm": (set(range(1, 19)) | {21} | set(range(33, 43)) | {47, 48}) - {3},
    "analog": set(range(1, 11)) - {3},
    "analog_max": 4095,
}

BOARDS = {"uno": UNO, "esp32s3": ESP32S3}


def pin_problem(board, pin, mode):
    """Why `pin` cannot work in `mode` on `board`; '' if it can."""
    b = BOARDS.get(board)
    if b is None:
        return f"board '{board}' is not one of {', '.join(BOARDS)}"
    if isinstance(pin, bool) or not isinstance(pin, int):
        return f"pin '{pin}' is a number"
    group = {"IN": "digital", "IN_PULLUP": "digital", "OUT": "digital",
             "PWM": "pwm", "ANALOG": "analog"}[mode]
    if pin not in b[group]:
        return f"pin {pin} of the {board} cannot be {mode}"
    return ""
