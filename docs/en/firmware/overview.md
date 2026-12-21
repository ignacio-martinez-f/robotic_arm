> Spanish version: [../../es/firmware/overview.md](../../es/firmware/overview.md)
> Both files have the same structure; change them together.

# The arm's firmware

The real arm has two boards, and each runs firmware that is written, built and
tested in this repository, in
[`projects/barc/firmware/`](../../../projects/barc/firmware/):

| | PCB-Central | PCB-Nodo |
|---|---|---|
| MCU | ESP32-P4 (WiFi through the on-board ESP32-C6); the USB-serial bridge CH343 on UART0 | RP2040-Plus |
| Toolchain | ESP-IDF | Pico SDK |
| Talks to | BARC over micro-ROS (USB or WiFi); the node over CAN | the central over CAN (MCP2515 on SPI0) |
| Drives | the six stepper drivers: step and direction from GPIO, the enables through a 74HC595 | the tool's ten ports, T1..T10 |
| Reads | the STOP button (GPIO27); CAN (the TWAI controller, GPIO20 and GPIO21, an SN65HVD230) | six AS5600 encoders through a TCA9548A, an MPU6050 (tilt, temperature), six buttons |
| Page | [central.md](central.md) | [node.md](node.md) |

The central is the arm's controller: it plays BARC's trajectories into the
steppers, keeps the stops whether a session is up or not, holds the arm's
configuration in its flash and answers for the whole arm. The node is the
sensor-and-tool board: it measures the joints and the tilt, reads the buttons
and runs the tool.

## Architecture

```
  BARC (PC)                 PCB-Central (ESP32-P4)              PCB-Nodo (RP2040)
  ---------                 ----------------------              -----------------
  micro-ROS agent  <------> micro-ROS session     <--- CAN ---> encoders, tilt,
  (USB or WiFi)             control task                        buttons, tool
                            6 drivers, STOP button
```

- **BARC and the central** speak the contract of
  [`arm_interfaces`](../packages/arm_interfaces.md) over micro-ROS. At boot the
  central looks for the agent on USB; if nobody answers it raises its access
  point and the session goes over WiFi until the board resets. BARC hears only
  the central.
- **The central and the node** speak the CAN protocol of
  [can_protocol.md](can_protocol.md). The link between them is their own
  contract: each board says in its own frames whether it accepts the other,
  and the central reports to BARC only what it concludes (the arming checks
  `CHECK_CAN` and `CHECK_NODE`, the silent stop `STOP_CAN_SILENT`).
- **The node never talks to BARC**, and BARC never reads the CAN bus.

## The contract between the boards

[`common/can_protocol.h`](../../../projects/barc/firmware/common/can_protocol.h)
is the single owner of every CAN id, layout and constant. One file, compiled by
both boards and by the host tests, so the two ends cannot disagree.
[can_protocol.md](can_protocol.md) explains it. In short:

- standard 11-bit ids at 250 kbps (the transceivers take 1 Mbps);
- the central sends a heartbeat at 10 Hz and orders on demand (zero, tilt
  zero, the tool's configuration and outputs);
- the node sends the six angles at 50 Hz, its status, the tilt and the tool's
  status at 10 Hz, diagnostics at 1 Hz, and events when something happens;
- 3 s without the other board's frames loses the link on both sides.

## The central's variants

One code base builds two firmwares, picked by the defaults file given to
`idf.py` (`central/build.sh` does it). Each builds in its own directory with its
own `sdkconfig`, and the code tests `CONFIG_BARC_VARIANT_HW` or
`CONFIG_BARC_VARIANT_MOCK` (`central/main/Kconfig.projbuild`).

| Variant | Defaults | Build directory | What it is |
|---|---|---|---|
| `hw` | `sdkconfig.defaults;sdkconfig.hw` | `central/build_hw` | the arm: drivers, CAN, STOP button |
| `mock` | `sdkconfig.defaults;sdkconfig.mock` | `central/build_mock` | no drivers and no CAN: it plays the trajectory ring and reports the samples as joint states, so BARC's side can be tried without the arm |

Both share the micro-ROS session, the transports and the player, and one
`libmicroros.a` (the component builds it inside its own folder, with the same
`colcon.meta` for both).

## Versions

| What | Value | Where |
|---|---|---|
| Central | 0.1.0 | `central/version.txt` (ESP-IDF's `PROJECT_VER`) |
| Node | 0.1.0 | `node/version.txt` (CMake passes it as `BARC_NODE_VERSION`; it travels in NODE_STATUS) |
| Contract with BARC | `CONTRACT_VERSION` 3 | `arm_interfaces/msg/FirmwareInfo.msg`; the central reports the one it was built with and BARC refuses to arm a firmware of another version |
| CAN protocol | `CAN_PROTOCOL_VERSION` 1 | `common/can_protocol.h`; each board refuses the other of another version |

Each board's version is independent of BARC's and of the other board's; the
changes per board are in
[`CHANGELOG.md`](../../../projects/barc/firmware/CHANGELOG.md).

## Pinned toolchains

The versions are written once, in
[`toolchains.env`](../../../projects/barc/firmware/toolchains.env). Each board's
CMake reads it and stops on another version; `-DBARC_ALLOW_OTHER_TOOLCHAIN=ON`
builds anyway, with a warning. Changing one means changing it in `toolchains.env`
and in `.github/workflows/firmware.yml`.

| What | Version | Checked in |
|---|---|---|
| ESP-IDF | v5.3.5 | `central/CMakeLists.txt`; the CI runs in `espressif/idf:v5.3.5` |
| Pico SDK | 2.2.0 | `node/CMakeLists.txt`; the CI clones tag `2.2.0` with `lib/tinyusb` |
| arm-none-eabi-gcc | 13.2.1 (Ubuntu 24.04's `gcc-arm-none-eabi` 15:13.2.rel1-2) | `node/CMakeLists.txt`; the CI installs that package version |
| micro_ros_espidf_component | branch `jazzy`, commit `576f039` | `central/micro_ros/sources.lock` |
| micro-ROS sources | 29 repositories, each at one commit | `central/micro_ros/sources.lock` |

**micro-ROS is pinned.** The component's `libmicroros.mk` clones the heads of
the `jazzy` branches, so two builds a month apart would differ.
`tools/fetch_micro_ros.sh` rewrites every clone to check out the commit the lock
gives, and a repository the lock does not name fails the build. To move to newer
micro-ROS: build with the new commits, prove it on the board, then write them
into the lock (the CI cache is keyed on it).

**The node's board.** `PICO_BOARD` is `pico`; the reason is in
[node.md](node.md) (the zeros' flash sector).

## `arm_interfaces` in the micro-ROS build

The central compiles BARC's contract, `ros2_ws/src/arm_interfaces`, into its
micro-ROS library. On every build (`central/CMakeLists.txt`, at configure; the
configure runs again whenever a file of the package changes):

1. `tools/fetch_micro_ros.sh` makes sure the component is there, pinned and
   patched;
2. `tools/sync_arm_interfaces.sh` copies the package into the build; if the
   workspace's copy differs, it is replaced and the library rebuilt;
3. `central/main/contract_check.c` includes the headers the library made and
   compares the trajectory chunk's fixed sizes and the constants of
   `central/main/contract.h` with the generated ones, so a missing message or a
   constant that differs fails the build;
4. after the build, `tools/check_arm_interfaces.sh` (run by `build.sh` and by
   the CI) fails if the copy differs from the package, a message has no header,
   the library is older than the copy, or a message's type support is not in
   `libmicroros.a`.

The check exists because the micro-ROS agent matches topics by type name only:
a firmware built from an older copy still connects and reads the new layout
wrong.

## The CI

`.github/workflows/firmware.yml` runs on every push and pull request that
touches `projects/barc/firmware/`, `projects/barc/ros2_ws/src/arm_interfaces/`
or the workflow, and on demand. It flashes nothing.

| Job | Runs on | Does |
|---|---|---|
| `host-tests` | ubuntu-24.04 | `test/run.sh` |
| `central` | `espressif/idf:v5.3.5` on ubuntu-24.04 | installs colcon and rosidl's Python dependencies in ESP-IDF's Python, `central/build.sh all`, `tools/check_arm_interfaces.sh` |
| `node` | ubuntu-24.04 | installs the pinned compiler, clones the pinned SDK, `node/build.sh` |

The micro-ROS component, with `libmicroros.a`, is cached. The key is the
hash of `central/micro_ros/`, `fetch_micro_ros.sh` and `uros_pinned_clone.sh`,
then the hash of `arm_interfaces`; a changed contract restores the previous
library through the first part and the sync rebuilds it, as on a developer's
machine. BARC's own workflow (`barc.yml`) leaves pushes that touch only
`projects/barc/firmware/` to this one.

## Building

From `projects/barc/firmware/`:

```bash
bash test/run.sh                 # host unit tests
bash node/build.sh               # node/build/barc_node.uf2
bash central/build.sh all        # central/build_hw and central/build_mock
bash central/flash.sh hw         # writes build_hw to the board
bash node/flash.sh               # loads the node's UF2
```

- The central's first build fetches micro-ROS at its pinned commits and builds
  `libmicroros.a`: several minutes, and it needs the network. Later builds are
  incremental.
- `central/build.sh` loads ESP-IDF from `$IDF_PATH` or `~/esp/esp-idf` when
  `idf.py` is not on the PATH, and ends with `tools/check_arm_interfaces.sh`.
- `node/build.sh` takes the Pico SDK from `$PICO_SDK_PATH` or `~/pico/pico-sdk`;
  its extra arguments go to CMake.
- The first flash of both boards, with the calibration that follows, is in
  [first_flash.md](first_flash.md).

## The folder

```
projects/barc/firmware/
  README.md               a short map and the build commands
  CHANGELOG.md            one section per board
  toolchains.env          the pinned toolchain versions
  common/
    can_protocol.h        the CAN contract, compiled by both boards
    CAN_PROTOCOL.md       what the folder holds, with a link to can_protocol.md
  central/                ESP-IDF project, PCB-Central
    main/                 app_main, the control task, the session, the link, the console
    config/               arm_default.h (per-arm defaults), network.defaults (the arm's WiFi)
    micro_ros/            sources.lock (the pins) and colcon.meta
    sdkconfig.defaults, sdkconfig.hw, sdkconfig.mock
    build.sh, flash.sh, version.txt
  node/                   Pico SDK project, PCB-Nodo (the files are in node.md)
  tools/                  host-side scripts: the micro-ROS pin and arm_interfaces sync,
                          the console client, the calibration analysis
  test/                   host unit tests, gcc, no board
  calibration/            the record of the arm's calibration (dated logs, recordings)
```

## The host tests

`bash test/run.sh` builds the pure logic of both boards with the host's gcc
(CMake and CTest, in `test/build`) and runs it with no board: 16 tests, listed
in [`test/README.md`](../../../projects/barc/firmware/test/README.md). The same
source files are compiled for the board and for the test, which is why the logic
worth testing lives in files with no board headers: the CAN packing, the
player's ring and braking, the emergency brake, the arming checklist, the
configuration and its console, the closed loop, the calibration motions, the
node's buttons, LED, link and tool, and the analysis script
(`tools/test_cal_analyze.py`). Warnings are errors.

## More

- [node.md](node.md): the node, its pins, rates, rules and options.
- [central.md](central.md): the central, its control task, stops, configuration
  and console.
- [can_protocol.md](can_protocol.md): the frames and what each board does with
  them.
- [first_flash.md](first_flash.md): flashing the boards and calibrating the
  arm for the first time.
