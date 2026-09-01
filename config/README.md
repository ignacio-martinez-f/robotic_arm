# config/ — External paths & network configuration

Single, easy-to-find home for everything that is machine-specific or that a
cloner must set for their own setup. Node code and scripts stay clean: they read
the values from here instead of hard-coding them.

Mirrors the `scripts/` layout — one folder per git package, plus `common/`:

```
config/
  common/      paths.env            # shared external paths
  test_bench/  paths.env            # bench runtime store, ESP-IDF component
               network.env          # SoftAP/agent/reset values
               apply_config.sh      # sync network.env -> firmware build config
  simulator/   paths.env            # external tree location, interface language
  arm_control/ (placeholder)
```

| File | Holds | Consumed by |
|------|-------|-------------|
| `common/paths.env`        | repo root, micro-ROS agent ws, the shared reset script | `scripts/bootstrap.sh`, `scripts/test_bench/launch_nema_bench.sh`, `scripts/common/launch_agent.sh`, `scripts/common/start_agent_bg.sh` and the bench's desktop installer. The simulator's launcher does not read it |
| `test_bench/paths.env`    | the bench's out-of-git runtime store (`NEMA_RUNTIME_DIR`) and the micro-ROS ESP-IDF component directory, both derived from this file's own location | `scripts/test_bench/launch_nema_bench.sh`, which passes `NEMA_RUNTIME_DIR` to `nema_twin.launch.py` as `config_dir` |
| `test_bench/network.env`  | SoftAP SSID/password/channel/IP, agent IP/port, firmware-reset IPs | `scripts/test_bench/launch_nema_bench.sh` (exports them for `reset_p4.sh`) and the ESP32-P4 firmware (via `apply_config.sh`) |
| `test_bench/apply_config.sh` | syncs `network.env` into the firmware build config (`sdkconfig`, `sdkconfig.defaults`) | run by hand after editing `network.env` |
| `simulator/paths.env`     | where the out-of-git external tree lives (`ARM_EXTERNAL_ROOT`), and the language the interface opens in | **nothing, automatically.** The simulator's nodes read these out of the environment they inherit, so it is you who `source`s the file in the shell that runs `scripts/simulator/launch_simulator.sh`. Ships fully commented out: a clone that kept the bootstrap layout never needs it |

All four `*.env` files are shell fragments you `source`, and shell expansion
applies in all four (e.g. `$HOME`). Two are plain `KEY=value`
(`test_bench/network.env`, `simulator/paths.env`); the other two derive their
own location from `${BASH_SOURCE[0]}`, so they need **bash**. Sourced from
`dash` (which is what `/bin/sh` is on Ubuntu) they print `Bad substitution`,
still exit 0, and leave `REPO_ROOT` as `/` with every path built on it wrong —
which is why the scripts that read them are `#!/bin/bash`.

## What a clone has to set here

Setting a machine up is not this file's recipe, and it should not be read as
one. The sequence that goes from a bare Ubuntu 24.04 to a moving arm — the `apt`
line, `scripts/bootstrap.sh`, the build, the launch, in the order they have to
happen — lives in one place, and only there:
[`projects/simulator/dependencies.md`](../projects/simulator/dependencies.md),
section **"From nothing to a moving arm"**. Keeping a second copy of those steps
here is how two files end up disagreeing about something as small as whether
`scripts/bootstrap.sh` is run before the build or after it — both work, and a
reader who has hit one order and then the other has no way to tell that. Below
is only the part of the job that lands in `config/`.

**Test bench.** Two files to edit and one command to run, because network values
have to reach the firmware build config as well as the launcher:

```bash
# 1. Edit your paths and network
$EDITOR config/common/paths.env config/test_bench/network.env
# 2. Push the network values into the firmware build config
bash config/test_bench/apply_config.sh
```

The firmware and workspace builds that come after are in
[`projects/test_bench/dependencies.md`](../projects/test_bench/dependencies.md).

**Simulator.** Nothing to edit in the ordinary case, and that is the intended
state: the simulator derives its external tree from `sim_common`'s own installed
`share/`, and what it keeps there appears by itself — the tool library and the
pad's profiles are written with defaults the first time their node starts, the
route folder the first time a route is taught.

Open `config/simulator/paths.env` only for the cases the derivation cannot
cover: an external tree that has to live somewhere else, or an interface that
should open in English. Its lines ship commented out, and nothing sources the
file for you — the values are read by the nodes from the environment they
inherit, so it has to be sourced into the shell that launches them:

```bash
source config/simulator/paths.env
scripts/simulator/launch_simulator.sh
```

## Before publishing the repo

Replace the real values in `test_bench/network.env` with placeholders so cloners
add their own, then re-sync the firmware files:

```
SOFTAP_SSID="YOUR_SSID"
SOFTAP_PASSWORD="YOUR_PASSWORD"
...
bash config/test_bench/apply_config.sh   # writes the placeholders into sdkconfig too
```
