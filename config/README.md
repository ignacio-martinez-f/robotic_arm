# config/ — External paths & network configuration

Single, easy-to-find home for everything that is machine-specific or that a
cloner must set for their own setup. Node code and scripts stay clean: they read
the values from here instead of hard-coding them.

| File | Holds | Consumed by |
|------|-------|-------------|
| `paths.env`   | External/absolute paths (repo root, micro-ROS agent ws, reset script) | the launchers in `scripts/` and the desktop entries |
| `network.env` | SoftAP SSID/password/channel/IP, agent IP/port, firmware-reset IPs | `scripts/test_bench/reset_p4.sh` (host) and the ESP32-P4 firmware (via `apply_config.sh`) |
| `apply_config.sh` | Syncs `network.env` into the firmware build config (`sdkconfig`, `sdkconfig.defaults`) | run by hand after editing `network.env` |

Both `*.env` files are plain `KEY=value` so they can be `source`d from shell
scripts (shell expansion applies, e.g. `$HOME`).

## Setting up a clone

```bash
# 1. Edit your network and paths
$EDITOR config/network.env config/paths.env
# 2. Push the network values into the firmware build config
bash config/apply_config.sh
# 3. Build the firmware and the ROS 2 workspace as usual
```

## Before publishing the repo

Replace the real values in `network.env` with placeholders so cloners add their
own, then re-sync the firmware files:

```
SOFTAP_SSID="YOUR_SSID"
SOFTAP_PASSWORD="YOUR_PASSWORD"
...
bash config/apply_config.sh   # writes the placeholders into sdkconfig too
```
