> Spanish version: [../../es/packages/barc_signal_examples.md](../../es/packages/barc_signal_examples.md)
> Both files have the same structure; change them together.

# barc_signal_examples

**Producers of signals for routines, as working examples.**

The package folder is
[`projects/barc/ros2_ws/src/barc_signal_examples/`](../../../projects/barc/ros2_ws/src/barc_signal_examples/).
A routine reads and writes signals declared in its `signals:` section (see
[`routines_guide.md`](../barc/routines_guide.md)). This package
holds examples of the nodes that feed them. It is not part of BARC: BARC knows
these nodes only as topics, and nothing here runs unless it is started by hand.

| What | Where |
|------|-------|
| A generic serial bridge: a board's pins as `std_msgs` topics, and back | The `serial_bridge` node |
| A simulated board that speaks the same protocol, to try a routine with no wire | `mode: simulated` |
| The board's side, for Arduino Uno and ESP32-S3 | `sketch/serial_bridge/serial_bridge.ino` |
| A pin file to start from | `config/example_pins.yaml` |
| A routine that moves only while a dead-man is held | `routines/deadman_example.yaml` |
| A double touch with a touch probe | `routines/probe_example.yaml` |

Other producers live elsewhere. A gamepad button as a signal is the
`signal_buttons` parameter of `barc_gamepad_driver`. The touch probe is the
probe tower, a project outside BARC
([`projects/probe_tower`](../../../projects/probe_tower/README.md)), which
publishes `/probe/x`, `/probe/y`, `/probe/z` and `/probe/contact` as
`std_msgs/Bool` at 20 Hz.

**Nothing here is a safety function.** No signal arms the arm, releases a stop
or changes a mode, and the bridge refuses to publish on BARC's own topics
(those starting with `/arm_`, `/ui/` or `/barc/`, and `/estop_button`,
`/jog_step` and `/joint_states`). A dead-man read through a bridge is a
condition of the routine; the e-stop and BARC's stops are what make the cell
safe.

## Files of the package

| Path | What it holds |
|------|---------------|
| `barc_signal_examples/serial_bridge.py` | The `serial_bridge` node, and the two links it talks through: `SerialLink` (pyserial) and `SimLink` (the simulated board). |
| `barc_signal_examples/config.py` | The pin file: reading it, and the rules a pin, a topic and a port must meet. |
| `barc_signal_examples/boards.py` | What each board's pins can do. |
| `barc_signal_examples/protocol.py` | The line protocol: checksum, encode, decode. |
| `barc_signal_examples/fake_board.py` | The sketch's behaviour in Python: the simulated board. |
| `sketch/serial_bridge/serial_bridge.ino` | The board's side. |
| `config/example_pins.yaml` | A pin file for an Arduino Uno. |
| `routines/deadman_example.yaml`, `routines/probe_example.yaml` | The two example routines. |
| `setup.py`, `setup.cfg`, `package.xml`, `resource/` | Build; `setup.py` installs the README, `config/`, `routines/` and the sketch into the package's share folder, and the entry point `serial_bridge`. |
| `test/test_protocol_and_config.py` | The protocol, the pin file and the fake board, without ROS. |
| `test/test_bridge.py` | The bridge in simulated mode, with rclpy. |
| `test/test_examples.py` | The two routines, compiled by the real compiler. |
| `test/test_flake8.py` | The flake8 check of the package, for defects only. |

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

The node is `serial_bridge`. Each input pin of the pin file becomes a
publisher on its topic, and each output pin a subscription to its topic.

### Parameters

| Parameter | Default | What |
|-----------|---------|------|
| `pins_file` | `""` (none) | The pin file (below). A file with any problem starts nothing, and says why in the log. |
| `mode` | `simulated` | `simulated` (a `FakeBoard` inside the node) or `serial`. Any other value is logged as an error. |
| `port` | `""` (none) | Serial mode: it must start with `/dev/serial/by-id/`; any other name is refused. `/dev/ttyACM*` is refused because, after a reconnection, that name may be the arm's own board. When it cannot be opened, the bridge tries again every 2 s. |
| `baud` | `115200` | The sketch's. |
| `refresh` | `0.2` s | Every output is sent again this often. The board drops them all to 0 after 1 s without a line. |
| `silence` | `0.5` s | A board quiet this long: its topics stop (and go stale for the routine), and the bridge says HELLO every second until it answers. |

In simulated mode, `~/simulate` (`/serial_bridge/simulate`, `std_msgs/String`,
`"name=value"`) sets an input pin's level as the board would read it, before
`invert`: for a switch to ground on `in_pullup`, `0` is pressed. For an
`analog` pin the value is the raw reading, up to 1023 on the Uno and 4095 on
the ESP32-S3. A name that is not an input pin, or a value that is not a number,
is logged as a warning.

When the node closes it sends every output to 0 before going.

### The pin file

```yaml
board: uno            # uno | esp32s3
pins:
  - {name: deadman, pin: 7,  mode: in_pullup, topic: /cell/deadman, invert: true}
  - {name: lamp,    pin: 13, mode: out,       topic: /cell/lamp}
```

| Key | What |
|-----|------|
| `name` | Lower case letters, digits and `_`, not starting with a digit: what `~/simulate` calls the pin. |
| `pin` | The board's number. **Uno:** 2 to 19 as digital pins (A0 to A5 are 14 to 19); PWM on 3, 5, 6, 9, 10 and 11; analog on 14 to 19. **ESP32-S3:** GPIO 1 to 18 (not 3), 21, 33 to 42, 47 and 48, for digital and PWM; analog on 1 to 10 except 3 (ADC1). The strapping, USB, flash and UART pins of the ESP32-S3 are refused. |
| `mode` | `in` and `in_pullup` publish `std_msgs/Bool`; `analog` publishes `std_msgs/Float32`, 0 to 1 of the board's full scale; `out` subscribes to `std_msgs/Bool`; `pwm` subscribes to `std_msgs/Float32`, 0 to 1 (sent to the board as 0 to 255). |
| `topic` | Absolute (letters, digits, `_` and `/`), and not one of BARC's. One pin per topic. |
| `invert` | Optional, for digital pins (`in`, `in_pullup`, `out`): the topic says the opposite of the pin. |

Any other key is refused, as is a name, pin or topic used twice. A pin file
with any problem starts nothing: no pin is served, so no topic is published
or subscribed and nothing is sent to the board.

Inputs are published as the board reports them, which is every 50 ms whether
they change or not (and at once on a change), so a routine can give them
`stale: 0.2` to `0.5` and see a pulled cable as unknown. An unknown value reads
false where it is used in a decision.

### The protocol (version 1)

ASCII lines in the NMEA manner: `$`, the fields joined by `,`, `*`, and the XOR
of the bytes between `$` and `*` as two hex digits. A line whose checksum fails
is dropped (the bridge counts them in `dropped`), never read as a wrong value.

| Direction | Line | What |
|-----------|------|------|
| host to board | `$HELLO` | The board resets every pin and answers READY. |
| host to board | `$CFG,<pin>,<IN\|IN_PULLUP\|OUT\|PWM\|ANALOG>` | Sent for every pin after READY. |
| host to board | `$SET,<pin>,<value>` | OUT 0/1, PWM 0 to 255. Sent when the topic changes and refreshed every `refresh`. |
| board to host | `$READY,<board>,<protocol>,<analog max>` | The bridge checks the board name and the protocol against the pin file. A mismatch is logged as an error and the board is not used. |
| board to host | `$IN,<pin>,<value>` | On a change (debounced 5 ms; for an analog pin, a change of more than 1 % of full scale) and every 50 ms. |
| board to host | `$ERR,<text>` | Logged as a warning. |

The board drops every output to 0 after 1 s without a line from the host. The
sketch is the reference for the board's side; `fake_board.py` follows the same
rules in Python, and the tests hold the bridge and the fake board to them (no
test runs the sketch).

## The example routines

- `deadman_example.yaml` goes between two joint positions three times (a
  `while`). A `watch` on `not deadman` pauses it whenever the dead-man is let
  go, or goes stale (the signal's `stale` is 0.3 s), and resumes the
  interrupted move when it is held again. It also publishes a lamp on
  `/cell/lamp`: true at the start and false at the end. To use a gamepad button instead, start the
  gamepad driver with `signal_buttons: ["L1=/pad/deadman"]` and change the
  signal's `sub:`.
- `probe_example.yaml` checks that the probe answers and is not touching, goes
  down up to 5 cm (velocity scaling 0.05) with `stop_when: probe_z`, backs
  off 3 mm, goes down again up to 5 mm (velocity scaling 0.005), and publishes the second
  touch's z (`/cell/surface_z`) and a status text (`/cell/status`). No touch is
  a failure with its reason, never a push past the surface.

A routine says its tool, and BARC runs it only with that tool fitted.
`deadman_example.yaml` says `tool: ar4_gripper`, a sheet of
`projects/barc/config/tools/`: change it to whatever is on the arm.
`probe_example.yaml` says `tool: none`, a routine made with no tool on the
arm. To work from the probe's tip, name in `tool:` a sheet that has it: the
probe tower's `make_tip_tool` writes one (`ar4_gripper_tip`) in BARC's tool
library. The sheet `example_probe.yaml` in `projects/barc/config/tools/` is
another example (a distance sensor, a light and a camera), not the touch
probe.

Both routines are compiled by the real compiler in the tests.

## Tests

```
colcon test --packages-select barc_signal_examples
```

- `test_protocol_and_config.py` (no ROS): the lines and the checksum, the pin
  file with its rules, the stable port names, and the fake board speaking the
  protocol.
- `test_bridge.py` (rclpy, domain 110, simulated board): inputs, outputs,
  refresh, a pulled cable and the reconnect, a bad pin file, and a serial port
  named `/dev/ttyACM0` being refused.
- `test_examples.py`: the two routines compile with no problem; the dead-man
  one has one watch, and the probe one has two guarded moves on `probe_z`.
- `test_flake8.py`: the flake8 check for defects.

No test opens a serial port.
