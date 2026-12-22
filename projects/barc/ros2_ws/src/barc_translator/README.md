# barc_translator

The node that translates the system's own messages for whoever is showing them.
Nodes publish their text in English; an interface asks this node for the same
text in another language through the service `~/translate`
(`barc_interfaces/Translate`: a batch of texts and a language in, the translated
batch and a `known` flag per text out). The catalog is a set of tables keyed by
the English text, with `{}` for inserted values. A text with no entry comes back
unchanged with `known = false`. It is a peripheral of the interfaces: without it
they show the English original and nothing else changes.

## Files

| Path | Responsibility |
|------|----------------|
| `barc_translator/translator_node.py` | The node: header, wiring, `~/translate`, `main` |
| `barc_translator/matcher.py` | How a text is matched: exact dict, anchored patterns (the firmware's first), nested holes (no ROS) |
| `barc_translator/catalog.py` | `LANGUAGES`, `FIRMWARE_ENTRIES`, `ENTRIES` joined from the tables, machine words, node names, `check()` |
| `barc_translator/tables/entry.py` | `_e`, how one entry is written |
| `barc_translator/tables/central_firmware.py` | The lines the central firmware sends unasked (`seq 0`) |
| `barc_translator/tables/<node>.py` | The texts of one node: `arm_control`, `gamepad_driver`, `input_router`, `link_manager`, `mode_manager`, `motion_controller`, `routine_manager`, `system_watchdog`, `tool_manager`, `translator` |
| `launch/barc_translator.launch.py` | Starts the node (`report_unknown` argument) |
| `test/` | `test_catalog.py` (catalog and matching), `test_firmware_lines.py` (the firmware table against the firmware sources), `test_reported.py` and the flake8 check |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/` | Package metadata and build files |

## Tests

```
colcon test --packages-select barc_translator
```

## Documentation

- [English](../../../../../docs/en/packages/barc_translator.md)
- [Spanish](../../../../../docs/es/packages/barc_translator.md)
