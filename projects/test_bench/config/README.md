# projects/test_bench/config — the bench's paths and network

```
config/
  paths.env         repo root, agent workspace, reset script, runtime store, ESP-IDF component
  network.env       SoftAP, agent and firmware-reset values
  apply_config.sh   syncs network.env into the firmware build config
```

| File | Holds | Read by |
|------|-------|---------|
| `paths.env` | the bench's out-of-git runtime store (`NEMA_RUNTIME_DIR`) and the micro-ROS ESP-IDF component directory, both derived from this file's own location; plus the repo root, the micro-ROS agent workspace (`MICROROS_WS`) and the bench's own `reset_p4.sh` (`RESET_SCRIPT`) | `scripts/launch_nema_bench.sh` (which passes `NEMA_RUNTIME_DIR` to `nema_twin.launch.py` as `config_dir`), `scripts/bootstrap.sh`, the agent tools in `scripts/` and the bench's desktop installer |
| `network.env` | SoftAP SSID/password/channel/IP, agent IP/port, firmware-reset IPs | `scripts/launch_nema_bench.sh` (exports them for `reset_p4.sh`) and the ESP32-P4 firmware (via `apply_config.sh`) |
| `apply_config.sh` | syncs `network.env` into the firmware build config (`sdkconfig`, `sdkconfig.defaults`) | run by hand after editing `network.env` |

`paths.env` derives its location from `${BASH_SOURCE[0]}`, so it needs bash.
`network.env` is plain `KEY=value`.

## What a clone has to set here

Two files to edit and one command to run, because network values have to
reach the firmware build config as well as the launcher:

```bash
# 1. Edit your paths and network
$EDITOR projects/test_bench/config/paths.env projects/test_bench/config/network.env
# 2. Push the network values into the firmware build config
bash projects/test_bench/config/apply_config.sh
```

The firmware and workspace builds that come after are in
[`../dependencies.md`](../dependencies.md).
