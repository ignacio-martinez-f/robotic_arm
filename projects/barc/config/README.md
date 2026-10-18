# config/ — External paths & network configuration

Single, easy-to-find home for everything that is machine-specific or that a
cloner must set for their own setup. Node code and scripts stay clean: they read
the values from here instead of hard-coding them.

Mirrors the `scripts/` layout — one folder per project, each self-contained:

```
config/
  test_bench/  paths.env            # repo root, agent ws, reset script, runtime store, ESP-IDF component
               network.env          # SoftAP/agent/reset values
               apply_config.sh      # sync network.env -> firmware build config
  barc/        paths.env            # external tree location, interface language; repo root, agent ws
               link.env             # serial chips (VID:PID -> baud, stty), agent UDP port and address, arm network
```

| File | Holds | Consumed by |
|------|-------|-------------|
| `test_bench/paths.env`    | the bench's out-of-git runtime store (`NEMA_RUNTIME_DIR`) and the micro-ROS ESP-IDF component directory, both derived from this file's own location; plus the repo root, the micro-ROS agent workspace (`MICROROS_WS`) and the bench's own `reset_p4.sh` (`RESET_SCRIPT`) | `projects/test_bench/scripts/launch_nema_bench.sh` (which passes `NEMA_RUNTIME_DIR` to `nema_twin.launch.py` as `config_dir`), `projects/test_bench/scripts/bootstrap.sh`, the agent tools in `projects/test_bench/scripts/` and the bench's desktop installer |
| `test_bench/network.env`  | SoftAP SSID/password/channel/IP, agent IP/port, firmware-reset IPs | `projects/test_bench/scripts/launch_nema_bench.sh` (exports them for `reset_p4.sh`) and the ESP32-P4 firmware (via `apply_config.sh`) |
| `test_bench/apply_config.sh` | syncs `network.env` into the firmware build config (`sdkconfig`, `sdkconfig.defaults`) | run by hand after editing `network.env` |
| `barc/paths.env`          | where the out-of-git external tree lives (`ARM_EXTERNAL_ROOT`), and the language the interface opens in | **the launcher, never.** The nodes read the `ARM_*` values out of the environment they inherit, so it is you who `source`s the file in the shell that runs `projects/barc/scripts/launch_barc.sh`; those lines ship commented out, and a clone that kept the bootstrap layout never needs them. The block at the end (repo root, `MICROROS_WS`) is BARC's own copy for `projects/barc/scripts/bootstrap.sh` and `projects/barc/scripts/arm_stack.sh` |
| `barc/link.env`           | the serial chips the USB port knows (USB `VID:PID` to chip name, baud rate and `stty` flags), the micro-ROS agent's UDP port, the network the arm opens and the address its firmware sends the session to. The UDP port and the address are also in the firmware's build configuration: change both ends together | `projects/barc/scripts/arm_stack.sh` (`source`) and `link_manager` through `barc_utils.link_env`, which parses the same file. Plain `KEY=value` with no expansion, so Python reads it without a shell |

The `*.env` files are shell fragments you `source`. Two are plain
`KEY=value` (`test_bench/network.env`, and `barc/link.env`, which is written
without any expansion because Python reads it too); the other two derive their
own location from `${BASH_SOURCE[0]}`, so they need **bash**. Sourced from
`dash` (which is what `/bin/sh` is on Ubuntu) they print `Bad substitution`,
still exit 0, and leave `REPO_ROOT` as `/` with every path built on it wrong —
which is why the scripts that read them are `#!/bin/bash`.

## What a clone has to set here

Setting a machine up is not this file's recipe, and it should not be read as
one. The sequence that goes from a bare Ubuntu 24.04 to a moving arm lives in
one place, in the order the steps have to happen in:
[`projects/barc/dependencies.md`](../projects/barc/dependencies.md), from the
top. Not summarised here. Below is only the part of the job that lands in
`config/`.

**Test bench.** Two files to edit and one command to run, because network values
have to reach the firmware build config as well as the launcher:

```bash
# 1. Edit your paths and network
$EDITOR projects/test_bench/config/paths.env projects/test_bench/config/network.env
# 2. Push the network values into the firmware build config
bash projects/test_bench/config/apply_config.sh
```

The firmware and workspace builds that come after are in
[`projects/test_bench/dependencies.md`](../projects/test_bench/dependencies.md).

**BARC.** Nothing to edit in the ordinary case, and that is the intended
state: BARC derives its external tree from `barc`'s own installed `share/`,
and what it keeps there appears by itself — the tool library and the pad's
profiles are written with defaults the first time their node starts, the
worlds folder when `link_manager` starts, the route folder the first time a
route is taught.

Open `projects/barc/config/paths.env` only for the cases the derivation cannot
cover: an external tree that has to live somewhere else, or an interface that
should open in English. Its lines ship commented out, and nothing sources the
file for you — the values are read by the nodes from the environment they
inherit, so it has to be sourced into the shell that launches them:

```bash
source projects/barc/config/paths.env
projects/barc/scripts/launch_barc.sh
```

`projects/barc/config/link.env` is edited only for other hardware: a USB-serial chip
that is not in its table (the USB port lists that device in grey, with the
reason), or an arm whose firmware opens another network or sends its session
to another address or port.

## Before publishing the repo

Replace the real values in `test_bench/network.env` with placeholders so cloners
add their own, then re-sync the firmware files:

```
SOFTAP_SSID="YOUR_SSID"
SOFTAP_PASSWORD="YOUR_PASSWORD"
...
bash projects/test_bench/config/apply_config.sh   # writes the placeholders into sdkconfig too
```
