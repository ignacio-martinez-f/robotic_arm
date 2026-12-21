# barc_interfaces

The message, service and action definitions that BARC's application nodes speak
to one another. Definitions only: no node and no logic. Every application node
depends on this package, so they share one vocabulary and can be written and
tested apart. The firmware speaks `arm_interfaces`, not this package.

## Files

| File | Responsibility |
|------|----------------|
| `msg/` | 34 message definitions: states, alarms, routines, tools, the link. |
| `srv/` | 23 service definitions: commands to the mode, routine, tool, arm and link nodes. |
| `action/` | 3 action definitions: `MoveToPosition`, `ExecuteRoutine`, `ToolAction`. |
| `CMakeLists.txt` | Lists every definition for generation; one that is not listed does not exist. |
| `package.xml` | Package manifest and dependencies. |

## Documentation

- English: [docs/en/packages/barc_interfaces.md](../../../../../docs/en/packages/barc_interfaces.md)
- Spanish: [docs/es/packages/barc_interfaces.md](../../../../../docs/es/packages/barc_interfaces.md)
