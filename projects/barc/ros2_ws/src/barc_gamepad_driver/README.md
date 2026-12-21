# barc_gamepad_driver

The gamepad as a peripheral. It reads `/joy`, translates it to a canonical
order with the layout of the plugged-in pad, and turns sticks into jog steps on
`/gamepad_driver/jog` and buttons into actions asked of `input_router`'s
`~/ui_action` (or of the interface, on `~/ui_request`). It publishes
`/controller_bindings` and the pad in canonical order on `~/joy`. It owns no
authority and cannot move the arm: the pad is armed by hand, disarms itself
after quiet, and the emergency stop works armed or not.

## Files

| Path | Responsibility |
|------|----------------|
| `barc_gamepad_driver/gamepad_driver_node.py` | The map of the node: header, wiring, `main` |
| `barc_gamepad_driver/controls.py` | The axes and buttons by name, in the canonical order |
| `barc_gamepad_driver/layouts.py` | Which pad is plugged in; one table per pad into the canonical order |
| `barc_gamepad_driver/signals.py` | Buttons as signals: topic rules and parsing |
| `barc_gamepad_driver/settings.py` | The pad's own jog space and speed, kept in the state file |
| `barc_gamepad_driver/profiles.py` | Finding and loading the profiles, which one serves the state, `/controller_bindings` |
| `barc_gamepad_driver/pad.py` | Reading `/joy`: which pad, live axes, signals out, a pad that goes quiet |
| `barc_gamepad_driver/buttons.py` | Presses: edges, pairs, debounce, the arming check, where each action goes |
| `barc_gamepad_driver/arming.py` | Arming by hand and disarming after quiet |
| `barc_gamepad_driver/jog.py` | Sticks, triggers and bumpers into jog steps; clashes; the brake |
| `launch/gamepad_driver.launch.py` | Brings up the node and its `joy_node` (`joy`, `profiles_file`, `state_file`) |
| `NEW_PAD.md`, `NEW_PAD.es.md` | Guide to adding a pad and to the profiles, in English and in Spanish; both copied next to the profiles file |
| `test/` | Tests of the node and its pure modules, and the flake8 check |

The tests are `test_driver_pad.py`, `test_layouts.py`, `test_signal_buttons.py`
and `test_flake8.py`.

## Tests

```
colcon test --packages-select barc_gamepad_driver
```

## Documentation

- [English](../../../../../docs/en/packages/barc_gamepad_driver.md)
- [Spanish](../../../../../docs/es/packages/barc_gamepad_driver.md)
