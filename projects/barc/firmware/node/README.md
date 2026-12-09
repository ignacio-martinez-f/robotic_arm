# PCB-Nodo firmware (RP2040-Plus)

The arm's sensor-and-tool board. It reads the six joint encoders, the tilt
and the buttons, drives the tool's ten ports, and talks to the PCB-Central
over CAN with the protocol of `../common/can_protocol.h` (version 1;
`../common/CAN_PROTOCOL.md` explains the layouts). It never talks to BARC:
the link between the boards is their own contract.

Stage 4 of `../PLAN.md`: flashed and running on the arm since 2026-12-07. It is
`nodo_brazo` (`~/pruebas/pcb_nodo_test/nodo_brazo`, proven on the board
2026-11-22) brought over to the new protocol, with the buttons, the link and
the tool's situations of decisions 7, 8 and 9.

```bash
bash node/build.sh      # node/build/barc_node.uf2 (Pico SDK 2.2.0, arm-none-eabi-gcc 13.2.1)
bash test/run.sh        # the host tests of the pure modules
```

## Files

| File | What |
|---|---|
| `node_main.cpp` | the loop: wires the pure modules to the hardware, sends and receives every frame |
| `node_config.h` | every pin, rate and threshold below, with its default |
| `node_hw.{h,cpp}` | LED, the six buttons, the tool's ports (GPIO and PWM) |
| `node_led.{h,c}` | what the LED shows: off when healthy, blinking for a button or a fault |
| `node_i2c.{h,cpp}` | software I²C with bus recovery, TCA9548A, AS5600, MPU6050 (tilt filter, temperature levels) |
| `node_flash.{h,cpp}` | the encoders' zeros in the last flash sector |
| `node_can.{h,cpp}` | the MCP2515: init, RX ring, TX with the busy wait, health and re-init |
| `node_buttons.{h,c}` | **pure**: the buttons' rules (decision 8), host tested |
| `node_link.{h,c}` | **pure**: the node's side of the link, host tested |
| `node_tool.{h,c}` | **pure**: the tool's ports, outputs and situations (decision 9), host tested |
| `mcp2515/` | the MCP2515 driver, a Pico SDK port of autowp/arduino-mcp2515 (MIT, `mcp2515/LICENSE`; the repo's `NOTICE`) |
| `CMakeLists.txt`, `build.sh`, `version.txt` | the build; the node's version (`0.1.0`), sent in NODE_STATUS |

The pure modules hold the rules and are the spec; the hardware layer does
not change their behaviour.

## Pins

| What | Pins |
|---|---|
| Software I²C | SDA GP26, SCL GP22, ~100 kHz, internal pull-ups, open drain by direction |
| TCA9548A | 0x70..0x77 (the first that answers); encoders E1..E6 = J1..J6 on channels 5, 6, 7, 2, 3, 4; MPU6050 on channel 0 |
| AS5600 | 0x36 on each channel: raw angle 0x0C, status 0x0B, AGC/magnitude 0x1A |
| MPU6050 | 0x68 or 0x69, channel 0 |
| MCP2515 | SPI0: SCK GP2, MOSI GP3, MISO GP4, CS GP5, INT GP1 (active low); 8 MHz crystal |
| Buttons E1..E6 = J1..J6 | GP18, GP21, GP17, GP20, GP16, GP19, to GND, internal pull-up |
| Tool T1..T10 | GP6..GP15 (PWM slices 3..7: T1/T2, T3/T4, T5/T6, T7/T8, T9/T10 share one) |
| LED | GP25 |
| Console | USB CDC (stdio), Spanish lines, nothing the protocol needs |

## The loop and the rates

One pass every 20 ms (**50 Hz**, as `nodo_brazo`):

1. the six encoders' raw angles (the six reads timed: DIAG's `i2c_read_us`,
   decision 12), one encoder's magnet status (round robin: each joint every
   6 passes, 120 ms), the MPU6050 (filter step);
2. the CAN frames received (below);
3. `node_link_step`: going down puts the tool in its CAN-loss state
   (`node_tool_link(false)`); going up `node_tool_link(true)` and EVENT
   `LINK_UP`; then `node_tool_stop(node_link_stop())` (the central's
   heartbeat says a stop holds);
4. the buttons (`node_buttons_step` with `node_link_armed()`,
   `node_link_moving()`, `node_link_up()`);
5. the tool's pins, when `node_tool_changes()` moved; the inputs read into
   `node_tool_set_input`;
6. the frames out; every second, the MCP2515's health;
7. wait for the next pass, draining the MCP2515's RX meanwhile.

The CAN frames are read in step 2, after the sensors, and the buttons in
step 4 after the link so they use this pass's link state.

| Frame (node -> central) | Rate | Pass |
|---|---|---|
| `ANGLES_A` (0x100), `ANGLES_B` (0x101) | 50 Hz, the same `seq` (the pass counter, low byte) | every pass |
| `NODE_STATUS` (0x110), `TILT` (0x300) | 10 Hz | pass % 5 == 0 |
| `TOOL_STATUS` (0x320) parts 0, 1 | 10 Hz | pass % 5 == 1 |
| `TOOL_STATUS` parts 2, 3 | 10 Hz, the same `seq` as parts 0, 1 | pass % 5 == 2 |
| `TOOL_STATUS` parts 4, 5 | 10 Hz, the same `seq` | pass % 5 == 4 |
| `DIAG` (0x330) | 1 Hz | pass % 50 == 3 |
| `EVENT` (0x310) | when it happens | — |

The slow frames are spread so no pass queues more than four frames (the
MCP2515 has three TX buffers). At 250 kbps the node uses about 8 % of the
bus. Whether 50 Hz can go higher is what `i2c_read_us` will tell
(decision 12; PLAN.md, open question 1): the six reads are estimated at
~4 ms of the 20 ms pass, the magnet status and the MPU at ~3 ms more.

### What each frame carries (layouts: `CAN_PROTOCOL.md`)

- **Angles**: each joint's 12-bit raw angle minus its zero, wrapped
  (0..4095); bit 15 when the last status read of that encoder says the
  magnet is out of range (`!MD`, `ML` or `MH`); its valid bit set when the
  encoder was read in this pass. An encoder not read sends 0 with its valid
  bit clear. A joint without a zero in flash sends its raw angle (zero 0).
- **Node status**: protocol version; flags `ACCEPT_CENTRAL`
  (`node_link_accepts_central()`), `LINK_UP`, `MPU_OK` (found and with a
  tilt reference), `ZEROS_SAVED` (all six joints have a zero in flash, read
  back), `TOOL_CONFIG` (a configuration was committed); the firmware version
  from `version.txt` (CMake passes `BARC_NODE_VERSION` and its parts); the
  encoders read in the last pass; the tool's situation.
- **Tilt**: roll and pitch in hundredths of a degree from the reference;
  the chip's temperature (°C, int8); flags b0 MPU ok, b1 temperature high
  (high or critical), b2 critical.
- **Tool status**: six parts with one seq: parts 0..2 the values of ports
  3·part.. (T1..T9), part 3 T10's value and the situation, part 4 the
  outputs' seq applied, part 5 the configuration's seq applied.
- **Refused tool commits**: a configuration or outputs commit naming a
  port whose frames did not all arrive applies nothing, and the node sends
  `EVENT TOOL_REFUSED` (14) with the first missing port; outputs with the
  link down or no configuration applied are refused the same way (arg 3).
  During a stop they are obeyed: the stop stops the tool (`on_estop`: a
  screwdriver turns off) but does not lock it, so BARC may open the gripper
  (the owner, 2026-12-01); without BARC or the bus only E1+E6 is left. The central sends them again (Stage 5).
- **Diag**: `i2c_read_us` = the **longest** pass's six reads since the last
  DIAG (the worst case decides the rate; the console line also shows the
  last one), I²C errors (saturating), the MCP2515's TEC and REC, uptime.

### Frames received (central -> node)

| Frame | What the node does |
|---|---|
| `CENTRAL_HEARTBEAT` (0x010) | `node_link_heartbeat`; a central of another protocol version is not accepted (a console line every 5 s says so) |
| `CMD_ZERO` (0x200) | the zero (below) |
| `CMD_TILT_ZERO` (0x201) | takes the tilt's reference again (1 s, without stopping the loop) |
| `TOOL_PORT_A/B` (0x210, 0x211), `TOOL_CONFIG_COMMIT` (0x212) | `node_tool_port_frame_a/b`, `node_tool_config_commit` |
| `TOOL_OUTPUTS` (0x220), `TOOL_OUTPUTS_COMMIT` (0x221) | `node_tool_outputs_frame`, `node_tool_outputs_commit` (a refusal is a console line; there is no event for it) |

Any other id, extended frames and remote frames are ignored.

## Zeros (decision 7)

Kept in the last 4 kB sector of the flash as `nodo_brazo` kept them (same
place with `PICO_BOARD pico`, same layout and magic `0xA55606C2`), so zeros
calibrated with `nodo_brazo` carry over: `magic`, `zero[6]` raw counts
J1..J6, `has` (bit j: joint j+1 has one). The write is read back; if it does
not match, the zero holds until a reset and the console says so
(`ZEROS_SAVED` stays as the flash has it). Writing takes the interrupts off
for tens of milliseconds; that pass is late and the loop starts again from
there.

By **CAN command**, in this order: a joint outside 1..6 →
`ZERO_REFUSED` / `CAN_ZREF_JOINT`; the link not up → `CAN_ZREF_NO_LINK`;
the central's heartbeat says armed → `CAN_ZREF_ARMED`; that encoder does not
read now → `CAN_ZREF_ENCODER`; else the zero is set at the angle read now,
saved, and `ZERO_DONE` with `CAN_ZERO_BY_COMMAND`. The events carry the
command's seq.

## The buttons (decision 8)

As `node_buttons` decides; the node does:

| `node_buttons` says | The node |
|---|---|
| `ZERO` (one button 2 s, disarmed, link up) | the zero as by command, `CAN_ZERO_BY_BUTTON`, seq 0 (an encoder not reading: `ZERO_REFUSED` / `CAN_ZREF_ENCODER`) |
| `ZERO_REFUSED` | `ZERO_REFUSED` with its reason (`NO_LINK` or `ARMED`), seq 0 |
| `SAFE_MODE` (E1+E6 1 s) | `node_tool_safe_mode()`; `EVENT SAFE_MODE` arg 1 when the tool has one, 0 when it has none |
| `SAFE_REFUSED` (armed with the link up) | `EVENT SAFE_MODE` arg 2 |
| `INVALID_COMBO` | `EVENT INVALID_COMBO` with the buttons held, and a console line "E2+E4 no es valido" |

The buttons are sampled once a pass (20 ms, which also debounces them).

## The tool's ports

`node_tool` decides each port's mode and raw value in every situation
(NORMAL, ESTOP, CAN_LOSS, SAFE_MODE); `node_hw` drives the pins when
`node_tool_changes()` moved:

| Mode | The pin |
|---|---|
| `OFF` | input, no pull (high impedance), as at power-on |
| `DIGITAL_OUT` | 0 low, 1 high (3.3 V) |
| `SERVO` | PWM, a pulse of `value` µs at `frequency_hz` (0 = 50 Hz; 16..400 Hz), 1 µs ticks as `nodo_brazo`; value 0 = no pulse |
| `PWM` | `value` per mille of duty (0..1000) at `frequency_hz` (0 = 1 kHz; 8..65535 Hz), the smallest integer divider that fits |
| `DIGITAL_IN` | input with a pull-up; the level read every pass, 0/1 |
| `PWM_IN`, `FREQUENCY_IN` | **to come**: input, no pull, reads 0 |

Pairs sharing a slice share a frequency: the lower-numbered servo/PWM port
of the pair sets it, the other's `frequency_hz` is ignored (a console line
says so); each port keeps its own level. A slice is re-timed only when its
frequency changes (a counter restart); levels change glitch-free.

## The link and CAN loss (decision 5)

`node_link` accepts the central on its heartbeat with the same protocol
version, and the link is up when the central also accepts the node; 3 s
without a heartbeat is a loss. Down:

- the tool goes to its CAN-loss state (each output's `on_can_loss`; the
  gripper holds) and refuses outputs until the link is back;
- the node **keeps sending** everything, the node status included: the
  central needs it to accept the node again. Sends do not wait for a TX
  buffer (`NODE_CAN_TX_WAIT_DOWN_US` 0): with nobody to acknowledge, the
  buffers stay busy and the loop keeps its rate;
- every second the MCP2515 is re-initialised if it does not answer (its
  bit timing read back, normal mode), is bus-off, or received nothing at
  all in that second (`NODE_CAN_REINIT_WHEN_SILENT`; a reset also drops
  the stale frames waiting in its TX buffers; it pauses the loop ~10 ms);
- the LED blinks fast (5 Hz); healthy, it is off.

Up, the node also re-initialises the MCP2515 after 20 failed sends in a row
or a TX error count above 100 (`nodo_brazo`'s recovery), and on bus-off.
RX overflows are counted (console line `rx perdidos`) and cleared.

The RX side has no interrupt handler: the loop drains the MCP2515's two
buffers into a 32-frame ring whenever its INT pin is low, between the I²C
reads, while a send waits and while the pass waits, so a burst (a tool
configuration is 21 frames, ~10 ms at 250 kbps) is not lost in the two
buffers. The longest gap is the MPU's 14-byte read (~2 ms) and a flash
write (tens of ms, only on a zero).

## Events sent

| Event | When |
|---|---|
| `ZERO_DONE`, `ZERO_REFUSED` | the zero (above) |
| `INVALID_COMBO`, `SAFE_MODE` | the buttons (above) |
| `MAGNET_BAD`, `MAGNET_OK` | 3 bad status reads in a row / then 2 good ones (debounced; the angle's bit 15 is not) |
| `ENCODER_LOST`, `ENCODER_BACK` | an encoder stops / starts reading (pass to pass) |
| `MPU_LOST`, `MPU_BACK` | the MPU stops answering / is found again (also found late after boot) |
| `TEMP` | the temperature's level changes: arg 0 normal, 1 high (70 °C), 2 critical (85 °C); 5 °C hysteresis down |
| `LINK_UP` | the link goes up |
| `I2C_BUS_FAULT` | SDA or SCL held low at idle (checked every 2 s; the bus is then recovered with nine clocks) |

## Every option, with its default

In `node_config.h` unless said otherwise.

| Option | Default | What |
|---|---|---|
| `NODE_LOOP_HZ` | 50 | passes a second; ANGLES at this rate |
| `NODE_SLOW_DIV` | 5 | NODE_STATUS, TILT, TOOL_STATUS every 5 passes (10 Hz) |
| `NODE_DIAG_DIV` | 50 | DIAG and the console's status line every 50 passes (1 Hz) |
| `NODE_SLOT_*` | 0, 1, 2, 3 (DIAG), 2 (console) | which pass of the cycle sends what |
| `NODE_BOOT_USB_WAIT_MS` | 1500 | wait for the USB console at boot (tool pins already high-Z) |
| `NODE_PIN_*`, `NODE_BUTTON_PINS`, `NODE_TOOL_PIN0` | the table above | pins |
| `NODE_I2C_HALF_US` | 4 | half a bit: ~100 kHz |
| `NODE_I2C_STRETCH_US` | 1000 | longest clock stretch waited for |
| `NODE_I2C_CHECK_MS` | 2000 | lines checked; TCA and MPU looked for again when missing |
| `NODE_TCA_ADDR_FIRST/LAST` | 0x70 / 0x77 | where the TCA is looked for |
| `NODE_ENC_CHANNELS` | {5, 6, 7, 2, 3, 4} | TCA channel of J1..J6 |
| `NODE_MPU_CHANNEL` | 0 | TCA channel of the MPU |
| `NODE_TCA_SKIP_MASK` | 0x00 | channels never selected (a shorted channel hangs the TCA) |
| `NODE_AS5600_*` | 0x36, 0x0C, 0x0B, 0x1A | address and registers |
| `NODE_MAGNET_BAD_READS` / `GOOD_READS` | 3 / 2 | the magnet events' debounce |
| `NODE_MPU_ADDR_FIRST/LAST` | 0x68 / 0x69 | where the MPU is looked for |
| `NODE_TILT_ALPHA` | 0.98 | complementary filter, weight of the gyro |
| `NODE_TILT_ZERO_PASSES` | 50 (1 s) | passes averaged for the tilt's reference and the gyro's bias (at boot, when found again, on `CMD_TILT_ZERO`); until the first one is taken `MPU_OK` is clear and the tilt is 0 |
| `NODE_TEMP_HIGH_C` / `CRITICAL_C` / `HYST_C` | 70 / 85 / 5 | temperature levels (MPU6050 datasheet: -40..+85 °C) |
| `NODE_FLASH_MAGIC` | 0xA55606C2 | the zeros' sector (nodo_brazo's) |
| `NODE_CAN_SPI_HZ` | 1 MHz | SPI to the MCP2515 (nodo_brazo's; the chip takes 10 MHz) |
| `NODE_CAN_CRYSTAL_MHZ` | 8 | the PCB's crystal (only 8 is mapped) |
| `CAN_BITRATE_KBPS` (can_protocol.h) | 250 | 125, 250, 500 and 1000 are mapped to the MCP2515 |
| `NODE_CAN_TX_WAIT_US` | 2000 | TX-busy wait while the link is up |
| `NODE_CAN_TX_WAIT_DOWN_US` | 0 | ... and while it is down |
| `NODE_CAN_RX_RING` | 32 | frames kept between passes |
| `NODE_CAN_CHECK_MS` | 1000 | MCP2515 health and re-init |
| `NODE_CAN_REINIT_WHEN_SILENT` | 1 | link down: re-init also when nothing arrived in the last second (0: only when it does not answer or is bus-off) |
| `NODE_CAN_FAILS_REINIT` / `TEC_REINIT` | 20 / 100 | re-init while up |
| `NODE_SERVO_DEFAULT_HZ` / `MIN_HZ` / `MAX_HZ` | 50 / 16 / 400 | servo frequency (0 = default) |
| `NODE_PWM_DEFAULT_HZ` / `MIN_HZ` / `MAX_HZ` | 1000 / 8 / 65535 | PWM frequency (0 = default) |
| `NODE_TOOL_INPUT_PULL` | 1 (up) | a digital input's pull: 1 up, 0 down, -1 none |
| `NODE_LED_*` (`node_led.h`) | | LED: off when healthy (the board has its own power LED); 5 Hz link down, 2 Hz an encoder or the MPU not answering, 10 Hz for 1 s after a button action, 1 Hz while a button is held (the owner, 2026-12-09) |
| `PICO_STDIO_USB_STDOUT_TIMEOUT_US` (CMakeLists.txt) | 20000 | the console never holds the loop more than one pass when the host stops reading (SDK default 500 ms) |
| `PICO_BOARD` (CMakeLists.txt) | `pico` | as nodo_brazo: 2 MB flash, the zeros' sector at its end; `waveshare_rp2040_plus_4mb/_16mb` size the flash exactly but move that sector |
| hold times (node_buttons.h) | 2 s zero, 1 s E1+E6 | the buttons |
| link timeout (can_protocol.h) | 3 s | `CAN_LINK_TIMEOUT_MS` |

## To come

- **The central's side** of all this: Stage 5 (`central/`, the `hw`
  variant) reads these frames, sends the heartbeat and the commands.
- **`PWM_IN` and `FREQUENCY_IN`**: the RP2040 measures them only on a
  slice's B pin (T2, T4, ... T10), taking the whole slice; left out until a
  tool needs it. Such a port is an input reading 0.
- From `nodo_brazo`, left out on purpose: the USB commands (`z n`, `t`,
  `o`, `s`), the CSV lines for `monitor_nodo.py`, the I²C scan, the line
  diagnostics (bridge search, swapped SDA/SCL), the yaw. The console is
  output only; the configuration console is Stage 6.
- Flashing and measuring on the board (`i2c_read_us`, the bus speed): a
  later step on arthos-IX.
