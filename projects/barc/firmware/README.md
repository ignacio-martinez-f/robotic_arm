# The arm's firmware

The firmware of the real arm's two boards: **PCB-Central** (ESP32-P4: the
link to BARC, the six drivers, the STOP button) and **PCB-Nodo** (RP2040-Plus:
the encoders, the tilt, the buttons, the tool's outputs), talking over CAN.
[`PLAN.md`](PLAN.md) is the plan agreed with the owner, stage by stage; this
page is how to build what exists.

**State: Stage 7.** The closed loop (a PID per joint, selectable) and the
calibration tests with their host analysis (`central/README.md`, "The
closed loop and the calibration"). Before: The arm's configuration lives in flash and the
console reads and writes it (`central/README.md`, "The configuration and
the console"). The node's firmware speaks the CAN protocol version 1
(`common/CAN_PROTOCOL.md`, `node/README.md`). The central's `mock` variant is the link mock brought
in, with USB and WiFi in one build, chosen at boot, and it speaks the
contract's version 3 (`ros2_ws/src/arm_interfaces`; 3 adds each joint's
control mode), whose reference it is ([`central/README.md`](central/README.md):
the connection protocol, the arm's network, what the mock does with it). The central's
`hw` variant drives the arm in open loop and speaks CAN with the node
(Stage 5, [`central/README.md`](central/README.md), "The hw variant"); it
has not run on a board yet. The CI builds all three on every push and runs
the host tests. **To flash the boards and calibrate the arm the first
time: [`FIRST_FLASH.md`](FIRST_FLASH.md)** (`central/flash.sh`,
`node/flash.sh`; only with the owner present).

## Layout

```
firmware/
  PLAN.md                  the plan
  README.md                this page
  CHANGELOG.md             one section per board, each with its own versions
  toolchains.env           the pinned toolchain versions (below)
  common/
    can_protocol.h         the CAN contract, compiled by both boards (Stage 4)
    CAN_PROTOCOL.md        the same, explained
  central/                 ESP-IDF project, PCB-Central
    CMakeLists.txt         picks the variant, fetches micro-ROS, syncs arm_interfaces
    version.txt            the central's version (ESP-IDF's PROJECT_VER)
    sdkconfig.defaults     shared by both variants
    sdkconfig.hw           the hw variant
    sdkconfig.mock         the mock variant
    build.sh               hw|mock|all
    main/                  app_main, the player, the session, the link
    config/network.defaults  the arm's WiFi, generic; network.local is yours (not in git)
    README.md              the connection protocol, the network, the options
    config/arm_default.h   the per-arm defaults, compiled in
    micro_ros/             the micro-ROS pins (sources.lock) and colcon.meta
    components/            (fetched, not in git) micro_ros_espidf_component
    extra_ros_packages/    (generated, not in git) the copy of arm_interfaces
  node/                    Pico SDK project, PCB-Nodo
    README.md              what the node does, its pins, rates, frames and options
    node_main.cpp, node_*  the loop, the hardware layer, the pure modules (host tested)
    mcp2515/               the MCP2515 driver (autowp/arduino-mcp2515 port, MIT)
    CMakeLists.txt, version.txt, build.sh
  tools/                   host-side scripts (README.md there)
  test/                    host unit tests, gcc, no board (README.md there)
```

## Building

On arthos-IX, from this folder:

```bash
bash test/run.sh                 # host unit tests
bash node/build.sh               # node/build/barc_node.uf2
bash central/build.sh all        # central/build_hw and central/build_mock
bash central/flash.sh hw         # writes build_hw to /dev/ttyACM0 (FIRST_FLASH.md)
bash node/flash.sh               # reboots the node into BOOTSEL (1200 baud) and copies the UF2
```

- **The central's first build** fetches micro-ROS at its pinned commits and
  builds `libmicroros.a`: several minutes, and it needs the network. Run it
  in the background with a log (`nohup bash central/build.sh all >
  /tmp/fw_central.log 2>&1 &`). Later builds are incremental.
- `central/build.sh` loads ESP-IDF from `$IDF_PATH` or `~/esp/esp-idf` if
  `idf.py` is not on the PATH, and ends with
  `tools/check_arm_interfaces.sh`.
- `node/build.sh` takes the SDK from `$PICO_SDK_PATH` or `~/pico/pico-sdk`;
  extra arguments go to CMake (`-DPICO_BOARD=...`).

## The variants of the central

One code base, two firmwares (PLAN.md, decision 10), picked by the defaults
file on the command line; each builds in its own directory with its own
`sdkconfig`:

| Variant | Defaults | Build dir | What it is |
|---|---|---|---|
| `hw` | `sdkconfig.defaults;sdkconfig.hw` | `central/build_hw` | the arm: drivers, CAN, STOP button (Stage 5) |
| `mock` | `sdkconfig.defaults;sdkconfig.mock` | `central/build_mock` | no drivers, no CAN: plays the ring as its joint states, like `barc_link_mock`, contract 2 (Stages 2-3) |

`CONFIG_BARC_VARIANT_HW` / `CONFIG_BARC_VARIANT_MOCK` (main/Kconfig.projbuild)
is what the code tests. Both variants share one `libmicroros.a`: the
component builds it inside its own folder, not per build directory, with
the same `colcon.meta` for both.

## Versions

- **Each board has its own version**, `X.Y.Z`, in `central/version.txt` and
  `node/version.txt`, independent of BARC's. Both start at `0.1.0`; `1.0.0`
  is the first that runs the real arm end to end. The tags will be
  `central-vX.Y.Z` and `node-vX.Y.Z`, made only when the owner asks.
  X/Y/Z read like BARC's (the root `CHANGELOG.md`, "How versions are
  numbered"); [`CHANGELOG.md`](CHANGELOG.md) here has one section per board.
- The contract's version (`CONTRACT_VERSION` in `arm_interfaces`) arrives in
  Stage 3, the CAN protocol's (`CAN_PROTOCOL_VERSION`) in Stage 4; it is `0`
  ("no protocol") until then.

## Pinned toolchains

The versions the proven tests in `~/pruebas` were built with on arthos-IX
(read there on 2026-11-29). They are written once, in
[`toolchains.env`](toolchains.env), and each board's CMake refuses another
version; `-DBARC_ALLOW_OTHER_TOOLCHAIN=ON` builds anyway, with a warning.

| What | Version | Where it is checked |
|---|---|---|
| ESP-IDF | v5.3.5 | `central/CMakeLists.txt`; the CI runs in `espressif/idf:v5.3.5` |
| Pico SDK | 2.2.0 (tinyusb 0.18.0) | `node/CMakeLists.txt`; the CI clones tag `2.2.0` |
| arm-none-eabi-gcc | 13.2.1 (Ubuntu 24.04's `gcc-arm-none-eabi` 15:13.2.rel1-2) | `node/CMakeLists.txt`; the CI installs that package version |
| micro_ros_espidf_component | `jazzy` at `576f039` | `central/micro_ros/sources.lock` |
| micro-ROS sources (29 repositories) | the commits the link mock was built with | `central/micro_ros/sources.lock` |

**micro-ROS, pinned.** The component's `libmicroros.mk` clones the heads of
the `jazzy` branches, so two builds a month apart differ. `tools/
fetch_micro_ros.sh` rewrites every clone to check out the commit the lock
gives; a repository the lock does not name fails the build. To move to newer
micro-ROS: build with the new commits, prove it on the board, then write
them into the lock (the CI cache is keyed on it).

**The node's board.** `PICO_BOARD` is `pico`, as `nodo_brazo` was built.
The SDK also has `waveshare_rp2040_plus_4mb` and `waveshare_rp2040_plus_16mb`,
which describe the RP2040-Plus's flash exactly; the choice matters once the
node keeps its zeros in flash (Stage 4), and is made there.

## arm_interfaces in the micro-ROS build

The central compiles BARC's contract, `ros2_ws/src/arm_interfaces`, into its
micro-ROS library. On **every build** (`central/CMakeLists.txt`, at
configure, and the configure runs again whenever a file of the package
changes):

1. `tools/fetch_micro_ros.sh` makes sure the component is there, pinned and
   patched;
2. `tools/sync_arm_interfaces.sh` copies the package into the build; if the
   workspace's copy differs, it is replaced and the library rebuilt;
3. `main/contract_check.c` includes every message's header and checks the
   chunk's fixed sizes, so a missing message fails the build;
4. after the build, `tools/check_arm_interfaces.sh` (run by `build.sh` and
   by the CI) fails if the copy differs from the package, a message has no
   header, the library is older than the copy, or a message's type support
   is not in `libmicroros.a`.

The link mock's copy fell behind once (it has no `Drives.msg`); a firmware
built from an older copy still connects, because the agent matches topics by
type name only, and reads the new layout wrong.

## The CI

`.github/workflows/firmware.yml`, on every push that touches `firmware/`,
`arm_interfaces` or the workflow (PLAN.md, decision 11):

| Job | Runs on | Does |
|---|---|---|
| `host-tests` | ubuntu-24.04 | `test/run.sh` |
| `central` | `espressif/idf:v5.3.5` | installs colcon and rosidl's Python dependencies in ESP-IDF's Python, `central/build.sh all`, `tools/check_arm_interfaces.sh` |
| `node` | ubuntu-24.04 | the pinned compiler and SDK, `node/build.sh` |

The micro-ROS component (with `libmicroros.a`) is cached, keyed on its pins
and on `arm_interfaces`; a changed contract restores the previous library
and the sync rebuilds it, as on a developer's machine. BARC's own workflow
(`barc.yml`) skips pushes that touch only `firmware/`.

## Not in this folder

- Flashing: a later step, on arthos-IX over USB, when the owner asks.
- OTA over WiFi: an extra, after the main firmware (PLAN.md).
- The proven tests in `~/pruebas` stay there as history; what is reused is
  copied here, stage by stage.
