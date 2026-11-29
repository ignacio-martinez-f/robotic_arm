# Changelog of the arm's firmware

Each board has its own version, independent of BARC's and of each other:
`central-vX.Y.Z` (PCB-Central) and `node-vX.Y.Z` (PCB-Nodo), both from
`0.1.0`; `1.0.0` is the first that runs the real arm end to end. X/Y/Z read
like BARC's (the root `CHANGELOG.md`, "How versions are numbered"). A
version is tagged only when the owner asks. The version lives in
`central/version.txt` and `node/version.txt`.

## PCB-Central

### [Unreleased] — 0.1.0

#### Added
- The ESP-IDF project (ESP-IDF v5.3.5, ESP32-P4), in two variants from one
  code base: `hw` and `mock` (`sdkconfig.hw`, `sdkconfig.mock`; `build.sh
  hw|mock|all`). An empty `app_main` (PLAN.md, Stage 1).
- micro-ROS pinned: `micro_ros_espidf_component` and the 29 repositories its
  build clones, at the commits the link mock was proven with
  (`micro_ros/sources.lock`), with the mock's `colcon.meta` (custom
  transport) and its IDF 5.3 atomic workaround (`tools/fetch_micro_ros.sh`).
- `arm_interfaces` copied into the micro-ROS build on every build, the
  library rebuilt when it changed, and checked after the build
  (`tools/sync_arm_interfaces.sh`, `tools/check_arm_interfaces.sh`,
  `main/contract_check.c`).
- `config/arm_default.h`, the compiled-in defaults (only the joint count
  yet).

## PCB-Nodo

### [Unreleased] — 0.1.0

#### Added
- The Pico SDK project (SDK 2.2.0, arm-none-eabi-gcc 13.2.1, board `pico`):
  an empty `main` with USB stdio (PLAN.md, Stage 1).

## Common

- `common/can_protocol.h` with `CAN_PROTOCOL_VERSION` 0 ("no protocol yet";
  Stage 4 writes it and makes it 1), and the host unit tests (`test/`).
- CI: `.github/workflows/firmware.yml` builds both boards and both central
  variants and runs the host tests on every push.
