# config/ — External paths & network configuration

Single, easy-to-find home for everything that is machine-specific or that a
cloner must set for their own setup. Node code and scripts stay clean: they read
the values from here instead of hard-coding them.

Mirrors the `scripts/` layout — one folder per git package, plus `common/`:

```
config/
  common/      paths.env            # shared external paths
  test_bench/  network.env          # SoftAP/agent/reset values
               apply_config.sh      # sync network.env -> firmware build config
  simulator/   (placeholder)
  arm_control/ (placeholder)
```

| File | Holds | Consumed by |
|------|-------|-------------|
| `common/paths.env`        | repo root, micro-ROS agent ws, the shared reset script | the launchers in `scripts/` and the desktop entries |
| `test_bench/network.env`  | SoftAP SSID/password/channel/IP, agent IP/port, firmware-reset IPs | `scripts/test_bench/launch_nema_bench.sh` (exports them for `reset_p4.sh`) and the ESP32-P4 firmware (via `apply_config.sh`) |
| `test_bench/apply_config.sh` | syncs `network.env` into the firmware build config (`sdkconfig`, `sdkconfig.defaults`) | run by hand after editing `network.env` |

Both `*.env` files are plain `KEY=value` so they can be `source`d from shell
scripts (shell expansion applies, e.g. `$HOME`).

## Setting up a clone

```bash
# 1. Edit your paths and network
$EDITOR config/common/paths.env config/test_bench/network.env
# 2. Push the network values into the firmware build config
bash config/test_bench/apply_config.sh
# 3. Build the firmware and the ROS 2 workspace as usual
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
