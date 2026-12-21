# The arm's firmware

The firmware of the real arm's two boards: **PCB-Central** (ESP32-P4: the link to
BARC over micro-ROS, the six drivers, the STOP button) and **PCB-Nodo**
(RP2040-Plus: the encoders, the tilt, the buttons, the tool's ports). They talk
over CAN with the protocol of `common/can_protocol.h`. The central builds in two
variants, `hw` (the arm) and `mock` (no drivers, no CAN).

The manual is in `docs/`: the two boards and how they fit together, the CAN
protocol, the first flash and the calibration.

| Page | English | Spanish |
|---|---|---|
| The firmware as a whole | [overview.md](../../../docs/en/firmware/overview.md) | [overview.md](../../../docs/es/firmware/overview.md) |
| First flash and calibration | [first_flash.md](../../../docs/en/firmware/first_flash.md) | [first_flash.md](../../../docs/es/firmware/first_flash.md) |
| The CAN protocol | [can_protocol.md](../../../docs/en/firmware/can_protocol.md) | [can_protocol.md](../../../docs/es/firmware/can_protocol.md) |
| PCB-Nodo | [node.md](../../../docs/en/firmware/node.md) | [node.md](../../../docs/es/firmware/node.md) |
| PCB-Central | [central.md](../../../docs/en/firmware/central.md) | [central.md](../../../docs/es/firmware/central.md) |

## Map of the folder

```
firmware/
  README.md               this page
  CHANGELOG.md            one section per board
  toolchains.env          the pinned toolchain versions
  PLAN.md, FIRST_FLASH.md only while they are still here
  common/                 can_protocol.h, the CAN contract both boards compile
  central/                ESP-IDF project, PCB-Central
  node/                   Pico SDK project, PCB-Nodo
  tools/                  host-side scripts (README.md there)
  test/                   host unit tests, gcc, no board (README.md there)
  calibration/            the record of the arm's calibration (README.md there)
```

## Building

From this folder:

```bash
bash test/run.sh                 # host unit tests
bash node/build.sh               # node/build/barc_node.uf2
bash central/build.sh all        # central/build_hw and central/build_mock
bash central/flash.sh hw         # writes build_hw to the board
bash node/flash.sh               # loads the node's UF2
```

The central's first build fetches micro-ROS and takes several minutes; the
toolchain versions are in `toolchains.env`. Details in
[overview.md](../../../docs/en/firmware/overview.md).
