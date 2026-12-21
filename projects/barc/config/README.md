# projects/barc/config -- BARC's machine, link and tool settings

What a machine or an arm may have to say for itself, kept out of the code:
nodes and scripts read the values from here instead of hard-coding them.

```
config/
  paths.env        data folder and interface language (commented out); repo root, agent workspace
  link.env         serial chips (VID:PID -> baud, stty), agent UDP port and address, arm network
  tool_ports.yaml  the ports of the arm's tool connector, the supplies and the payload
  tools/           the example tool sheets a new library starts with
  examples/        what a new installation starts with: three example routines
```

| File | Holds | Read by |
|------|-------|---------|
| `paths.env` | where the data folder is when it is not the default (`BARC_DATA_DIR`), one file of it moved on its own (`BARC_CONTROLLER_PROFILES`, `BARC_ROUTINES_DIR`, `BARC_TOOL_LIBRARY`), the language the interface opens in (`BARC_LANG`); and, active, the repo root (`REPO_ROOT`) and the micro-ROS agent workspace (`MICROROS_WS`) | **the launcher, never.** The nodes read the `BARC_*` values out of the environment they inherit, so it is you who `source`s the file in the shell that runs `launch_barc.sh`; those lines ship commented out. `scripts/bootstrap.sh` and `scripts/arm_stack.sh` source it themselves, and `scripts/install.sh` does when it checks the real arm's stack |
| `link.env` | the serial chips the USB port knows (USB `VID:PID` to chip name, baud rate and `stty` flags), the micro-ROS agent's UDP port, the network the arm opens and the address its firmware sends the session to. The UDP port and the address are also in the firmware's build configuration: change both ends together | `scripts/arm_stack.sh` (`source`) and `link_manager` through `barc_utils.link_env`, which parses the same file. Plain `KEY=value` with no expansion, so Python reads it without a shell |
| `tool_ports.yaml` | what the wrist offers a tool: the supplies, the payload, the output and input ports with their pins and PWM pairs | `tool_manager`; every tool sheet names its ports from here |
| `tools/` | the example tool sheets (`ar4_gripper`, `example_probe`, `example_suction`) and the AR4 gripper's 3D model | `tool_manager`, which copies them into the tool library when it finds none. See [`tools/README.md`](tools/README.md) |
| `examples/` | files copied into a NEW data folder by `scripts/bootstrap.sh`: `routines/` holds `ejemplo_rutinas.yaml` (the whole vocabulary of the Routines page on geometry that flies in the simulator), `stack_cubes.yaml` and `unstack_cubes.yaml` (the cube-stacking world of `barc_gazebo`) | `scripts/bootstrap.sh`, only into a `routines/` that does not exist yet |

`paths.env` derives its own location from `${BASH_SOURCE[0]}`, so it needs
**bash**.

## What a clone has to set here

Nothing in the ordinary case, and that is the intended state. The data folder
is `~/.local/share/barc/` and what it keeps appears by itself: the tool
library and the pad's profiles are written with defaults the first time their
node starts, the worlds folder when `link_manager` starts, the routines with the
examples or the first time a routine is taught.

Open `paths.env` only to keep the data somewhere else or to have the interface
open in English. Nothing sources it for you:

```bash
source projects/barc/config/paths.env
projects/barc/scripts/launch_barc.sh
```

`link.env` is edited only for other hardware: a USB-serial chip that is not in
its table (the USB port lists that device in grey, with the reason), or an arm
whose firmware opens another network or sends its session to another address
or port.

Installing BARC on a machine is not this file's business:
[`dependencies.md`](../../../docs/en/barc/dependencies.md), or
`scripts/install.sh`.
