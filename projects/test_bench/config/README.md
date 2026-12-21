# projects/test_bench/config

The bench's paths and network values, kept in three files.

| File | What it holds | Read by |
|------|---------------|---------|
| `paths.env` | The repository root, the runtime store `NEMA_RUNTIME_DIR` (where `system_config` keeps `config.yaml`), `ESP_COMPONENTS_DIR`, the micro-ROS agent workspace `MICROROS_WS` and the reset script `RESET_SCRIPT` | `scripts/launch_nema_bench.sh`, `scripts/launch_agent.sh`, `scripts/start_agent_bg.sh`, `scripts/bootstrap.sh`, `scripts/desktop/install.sh` |
| `network.env` | The SoftAP (`SOFTAP_SSID`, `SOFTAP_PASSWORD`, `SOFTAP_CHANNEL`, `SOFTAP_IP`), the agent (`AGENT_IP`, `AGENT_PORT`) and the firmware reset over WiFi (`P4_RESET_IPS`, `P4_RESET_PORT`, `RESET_MAGIC`) | `scripts/launch_nema_bench.sh` (exports the reset values to `reset_p4.sh`), `apply_config.sh` |
| `apply_config.sh` | Writes the network values of `network.env` into the firmware's build configuration | You, by hand, after editing `network.env` |
| `config.example.yaml` | A reference of the runtime `config.yaml` schema. It is not read by any program | Readers |

`paths.env` derives the repository root from its own location (`${BASH_SOURCE[0]}`),
so it needs bash, and it stays valid wherever the repository is cloned.
`network.env` is plain `KEY=value` and is `source`d by shell scripts.
`SOFTAP_IP` and `ESP_COMPONENTS_DIR` are not read by any script in the bench.

## Replacing the network values

The ESP32-P4 reads its SoftAP and agent settings at build time, from its
`sdkconfig`, so `network.env` alone does not reach the board.

1. Edit `network.env`: the SSID, the password (WPA2, at least 8 characters;
   empty means an open network) and the channel of the SoftAP, and the agent
   address and port.
2. Run the script from the repository root:

   ```bash
   bash projects/test_bench/config/apply_config.sh
   ```

   It rewrites, in `firmware/motor_controller_esp32p4/`:

   | Target | Lines rewritten |
   |--------|-----------------|
   | `main/Kconfig.projbuild` | the `default` of `ESP_WIFI_SSID` and `ESP_WIFI_PASSWORD` |
   | `sdkconfig` and `sdkconfig.defaults` | `CONFIG_ESP_WIFI_SSID`, `CONFIG_ESP_WIFI_PASSWORD`, `CONFIG_ESP_WIFI_CHANNEL`, `CONFIG_UROS_AGENT_IP`, `CONFIG_UROS_AGENT_PORT` |

   Only lines that already exist are rewritten, and running it twice gives the
   same result. The `default` of the channel, the agent address and the agent
   port in `Kconfig.projbuild` are not touched.
3. Rebuild and flash the firmware (see
   [the firmware page](../../../docs/en/test_bench/firmware.md)). The launcher
   reads `network.env` directly, so it needs no further step.

The reset values (`P4_RESET_IPS`, `P4_RESET_PORT`, `RESET_MAGIC`) are not part
of the firmware configuration. The firmware's own port (9999) and magic string
(`RESET_NEMA_P4`) are constants of `wifi_reset_listener.c`; if you change them
in `network.env`, change them there too.

The dependencies and the build steps that follow are in
[`../dependencies.md`](../dependencies.md).
