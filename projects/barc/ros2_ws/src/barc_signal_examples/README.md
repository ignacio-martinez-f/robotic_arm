# barc_signal_examples

Producers of signals for routines, as working examples (not part of BARC): a
generic serial bridge that turns a board's pins (Arduino Uno, ESP32-S3) into
`std_msgs` topics and back, a simulated board that speaks the same protocol,
the board's sketch, and two example routines. Nothing here is a safety
function.

## Files

| Path | What it holds |
|------|---------------|
| `barc_signal_examples/serial_bridge.py` | The `serial_bridge` node |
| `barc_signal_examples/config.py` | The pin file: reading it and its rules |
| `barc_signal_examples/boards.py` | What each board's pins can do |
| `barc_signal_examples/protocol.py` | The line protocol |
| `barc_signal_examples/fake_board.py` | The simulated board |
| `sketch/serial_bridge/serial_bridge.ino` | The board's side |
| `config/example_pins.yaml` | A pin file to start from |
| `routines/deadman_example.yaml`, `routines/probe_example.yaml` | The example routines |
| `setup.py`, `setup.cfg`, `package.xml`, `resource/` | Build |
| `test/` | `test_protocol_and_config.py`, `test_bridge.py`, `test_examples.py`, `test_flake8.py` |

## Tests

```
colcon test --packages-select barc_signal_examples
```

## Documentation

- [English](../../../../../docs/en/packages/barc_signal_examples.md)
- [Spanish](../../../../../docs/es/packages/barc_signal_examples.md)
