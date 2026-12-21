# PCB-Nodo firmware (RP2040-Plus)

The arm's sensor-and-tool board. It reads the six joint encoders, the tilt and
the buttons, drives the tool's ten ports, and talks to the PCB-Central over CAN
with the protocol of `../common/can_protocol.h` (layouts in
`docs/en/firmware/can_protocol.md`). It never talks to BARC.

```bash
bash node/build.sh      # node/build/barc_node.uf2 (Pico SDK and compiler pinned in ../toolchains.env)
bash node/flash.sh      # loads it onto the board (picotool, or BOOTSEL and the UF2 drive)
bash test/run.sh        # the host tests of the pure modules
```

Run them from `projects/barc/firmware/`.

| File | What |
|---|---|
| `node_main.cpp` | the pass: wires the pure modules to the hardware, receives and sends every frame |
| `node_config.h` | every pin, rate and threshold, each with its default |
| `node_hw.{h,cpp}` | LED, the six buttons, the tool's ports (GPIO and PWM) |
| `node_i2c.{h,cpp}` | software I2C, TCA9548A, AS5600 encoders, MPU6050 (tilt, temperature) |
| `node_flash.{h,cpp}` | the encoders' zeros in the last flash sector |
| `node_can.{h,cpp}` | the MCP2515: init, RX ring, TX, health and re-init |
| `node_buttons.{h,c}` | the buttons' rules (pure, host tested) |
| `node_link.{h,c}` | the node's side of the link with the central (pure, host tested) |
| `node_tool.{h,c}` | the tool's ports, outputs and situations (pure, host tested) |
| `node_led.{h,c}` | what the LED shows (pure, host tested) |
| `mcp2515/` | the vendored MCP2515 driver (MIT, `mcp2515/LICENSE`; the repository's `NOTICE`) |
| `CMakeLists.txt`, `build.sh`, `flash.sh`, `version.txt` | the build, the flashing script, the node's version |

Full description: [English](../../../../docs/en/firmware/node.md),
[Spanish](../../../../docs/es/firmware/node.md).
