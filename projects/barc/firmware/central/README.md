# PCB-Central firmware (ESP32-P4)

The arm's controller board: the micro-ROS link to BARC (USB or WiFi), the six
stepper drivers, the STOP button and the CAN bus to the PCB-Nodo. One code base
builds two variants, `hw` (drives the arm) and `mock` (plays trajectories with no
motors and no CAN).

```bash
bash build.sh hw|mock|all       # build_hw/, build_mock/ (ESP-IDF pinned in ../toolchains.env)
bash flash.sh hw|mock [port]    # loads build_<variant>/ through the CH343 (default /dev/ttyACM0)
bash ../test/run.sh             # the host tests of the pure modules
```

Run them from `projects/barc/firmware/central/`.

| Path | What |
|---|---|
| `main/` | the firmware's sources: the session, the player, the transports, the console, the configuration, and the hw variant's control task and drivers |
| `config/` | `arm_default.h` (the compiled defaults) and `network.defaults` (the arm's WiFi network and the agent's address; `network.local`, not in git, replaces it) |
| `micro_ros/` | `colcon.meta` (micro-ROS build options) and `sources.lock` (pinned commits) |
| `build.sh`, `flash.sh` | build and flash |
| `CMakeLists.txt`, `sdkconfig.defaults`, `sdkconfig.hw`, `sdkconfig.mock`, `dependencies.lock.esp32p4`, `version.txt` | the project, the two variants' settings, the pinned WiFi components, the firmware's version |

`components/` and `managed_components/` are third-party code fetched by the build
(micro-ROS and the ESP-IDF component manager); they are not part of the sources.

Full description: [English](../../../../docs/en/firmware/central.md),
[Spanish](../../../../docs/es/firmware/central.md).
