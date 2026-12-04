# barc_signal_examples

Producers of **signals** for routines (see `barc_routine_logic` and the
`signals:` section of a routine file), as working examples:

| What | Where |
|---|---|
| A generic serial bridge: a board's pins as `std_msgs` topics, and back | `serial_bridge` node |
| A simulated board that speaks the same protocol, to try a routine with no wire | `mode: simulated` |
| The board's side, for Arduino Uno and ESP32-S3 | `sketch/serial_bridge/serial_bridge.ino` |
| A pin file to start from | `config/example_pins.yaml` |
| A routine that moves only while a dead-man is held | `routines/deadman_example.yaml` |
| A double touch with the touch probe | `routines/probe_example.yaml` |

Other producers live elsewhere: a gamepad button as a signal is the
`signal_buttons` parameter of `barc_gamepad_driver`; the touch probe is
the probe tower, a project outside BARC (`projects/probe_tower`: `/probe/x`, `/probe/y`, `/probe/z`,
`/probe/contact`, `std_msgs/Bool` at 20 Hz).

**Nothing here is a safety function.** No signal arms the arm, releases a stop
or changes a mode, and the bridge refuses to publish on BARC's own topics
(`/arm_*`, `/ui/*`, `/barc/*`, `/estop_button`, `/jog_step`,
`/joint_states`). A dead-man read through a bridge is a condition of the
routine; the e-stop and BARC's stops are what make the cell safe.

## The serial bridge

```bash
# no board: a simulated one, its inputs set by hand
ros2 run barc_signal_examples serial_bridge --ros-args \
  -p pins_file:=$(ros2 pkg prefix barc_signal_examples)/share/barc_signal_examples/config/example_pins.yaml
ros2 topic pub --once /serial_bridge/simulate std_msgs/msg/String "{data: 'deadman=0'}"

# a board running the sketch
ros2 run barc_signal_examples serial_bridge --ros-args -p mode:=serial \
  -p port:=/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_XXXX-if00 \
  -p pins_file:=/path/to/pins.yaml
```

### Parameters

| Parameter | Default | What |
|---|---|---|
| `pins_file` | (none) | The pin file (below). A file with any problem starts nothing, and says why. |
| `mode` | `simulated` | `simulated` (a FakeBoard in the node) or `serial`. |
| `port` | (none) | Serial mode: `/dev/serial/by-id/...` only. `/dev/ttyACM*` is refused: after a reconnection that name may be the arm's own board. |
| `baud` | `115200` | The sketch's. |
| `refresh` | `0.2` s | Every output is sent again this often; the board drops them all to 0 after 1 s without a line. |
| `silence` | `0.5` s | A board quiet this long: its topics stop (and go stale for the routine) and the bridge says HELLO every second until it answers. |

In simulated mode, `~/simulate` (`std_msgs/String`, `"name=value"`) sets an
input pin's level as the board would read it, before `invert`: for a switch
to ground on `in_pullup`, `0` is pressed.

### The pin file

```yaml
board: uno            # uno | esp32s3
pins:
  - {name: deadman, pin: 7,  mode: in_pullup, topic: /cell/deadman, invert: true}
  - {name: lamp,    pin: 13, mode: out,       topic: /cell/lamp}
```

| Key | What |
|---|---|
| `name` | Lowercase letters, digits, `_`: what `~/simulate` calls it. |
| `pin` | The board's number. Uno: 2–13, A0–A5 are 14–19, PWM on 3, 5, 6, 9, 10, 11. ESP32-S3: GPIO 1–18 (not 3), 21, 33–42, 47, 48; analog on 1–10 (ADC1). Strapping, USB, flash and UART pins are refused. |
| `mode` | `in`, `in_pullup` → `std_msgs/Bool`; `analog` → `std_msgs/Float32` 0..1 of full scale; `out` ← `std_msgs/Bool`; `pwm` ← `std_msgs/Float32` 0..1. |
| `topic` | Absolute; not one of BARC's. One pin per topic. |
| `invert` | Optional, digital pins only: the topic says the opposite of the pin. |

Inputs are published 20 times a second whether they change or not, so a
routine can give them `stale: 0.2`–`0.5` and see a pulled cable as unknown
(an unknown reads false).

### The protocol (1)

ASCII lines in the NMEA manner: `$` fields `*` XOR checksum in hex. A line
whose checksum fails is dropped (the bridge counts them), never read as a
wrong value.

| Direction | Line | What |
|---|---|---|
| host → board | `$HELLO` | The board resets every pin and answers READY. |
| host → board | `$CFG,<pin>,<IN\|IN_PULLUP\|OUT\|PWM\|ANALOG>` | Sent for every pin after READY. |
| host → board | `$SET,<pin>,<value>` | OUT 0/1, PWM 0..255. Refreshed every `refresh`. |
| board → host | `$READY,<board>,<protocol>,<analog max>` | The bridge checks board and protocol against the pin file. |
| board → host | `$IN,<pin>,<value>` | On a change (debounced 5 ms) and every 50 ms. |
| board → host | `$ERR,<text>` | Logged as a warning. |

The sketch is the reference; `fake_board.py` is the same rules in Python and
the tests hold both ends to them.

## The example routines

- `deadman_example.yaml`: goes between two joint positions three times
  (a `while`); it starts paused until the dead-man is held, since the watch
  holds from the first step; a `watch` pauses it whenever the dead-man is let go
  (or goes stale) and resumes the interrupted move when it is held again.
  To use a gamepad button instead, start the gamepad driver with
  `signal_buttons: ["L1=/pad/deadman"]` and change the signal's `sub:`.
- `probe_example.yaml`: checks the probe answers and is not touching, goes
  down up to 5 cm fast with `stop_when: probe_z`, backs off 3 mm, goes down
  again slowly, and publishes the second touch's z. No touch is a failure
  with its reason, never a push past the surface. It says `tool: none`
  until the probe has a sheet in the tool library (BARC runs a routine only
  with its own tool fitted); then that sheet goes there, so z is the tip's.
- `deadman_example.yaml` says `tool: ar4_gripper`, like the other examples:
  change it to whatever is on the arm.

Both are checked by the real compiler in the tests.

## Tests

`test_protocol_and_config.py` (no ROS), `test_bridge.py` (rclpy, domain 110,
simulated board: inputs, outputs, refresh, a pulled cable and the reconnect),
`test_examples.py`, `test_flake8.py`. No test opens a serial port.
