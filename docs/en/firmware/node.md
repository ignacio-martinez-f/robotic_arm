> Spanish version: [../../es/firmware/node.md](../../es/firmware/node.md)
> Both files have the same structure; change them together.

# PCB-Nodo firmware (RP2040-Plus)

## What the board is

The node is the sensor-and-tool board of the arm. It reads the six joint
encoders (AS5600), the tilt and temperature of an MPU6050 and six buttons,
drives the tool's ten ports, and talks to the PCB-Central over CAN with the
protocol of
[`can_protocol.h`](../../../projects/barc/firmware/common/can_protocol.h)
(`CAN_PROTOCOL_VERSION` 1). The frame layouts are in
[`CAN_PROTOCOL.md`](../../../projects/barc/firmware/common/CAN_PROTOCOL.md);
this page does not repeat them.

What it does not do:

- It never talks to BARC (the PC side). The link between the two boards is
  their own contract; the central side is
  [`projects/barc/firmware/central/`](../../../projects/barc/firmware/central/).
- It holds no arm-wide rule. Whether a zero may be set while the arm moves, and
  the armed rule for it, belong to the central and to BARC. The node applies
  only the local rules of its own buttons.
- It reads no console input. The console (USB CDC through the Pico SDK's stdio)
  is output only, in English, for debugging. Nothing the protocol needs goes
  through it.

The code is in
[`projects/barc/firmware/node/`](../../../projects/barc/firmware/node/). The
pure modules (`node_buttons`, `node_link`, `node_tool`, `node_led`) hold the
rules and are compiled by the host tests (`bash test/run.sh` from
`projects/barc/firmware/`); the hardware layer does not change their behaviour.

## Files

| File | What |
|---|---|
| `node_main.cpp` | the pass: wires the pure modules to the hardware, receives and sends every frame |
| `node_config.h` | every pin, rate and threshold, each with its default |
| `node_hw.{h,cpp}` | LED, the six buttons, the tool's ports (GPIO and PWM) |
| `node_led.{h,c}` | what the LED shows (pure) |
| `node_i2c.{h,cpp}` | software I2C with bus recovery, TCA9548A, AS5600, MPU6050 (tilt filter, temperature levels) |
| `node_flash.{h,cpp}` | the encoders' zeros in the last flash sector |
| `node_can.{h,cpp}` | the MCP2515: init, RX ring, TX with the busy wait, health and re-init |
| `node_buttons.{h,c}` | the buttons' rules (pure) |
| `node_link.{h,c}` | the node's side of the link with the central (pure) |
| `node_tool.{h,c}` | the tool's ports, outputs and situations (pure) |
| `mcp2515/` | the vendored MCP2515 driver (MIT, `mcp2515/LICENSE`; the repository's `NOTICE`) |
| `CMakeLists.txt`, `build.sh`, `flash.sh`, `version.txt` | the build, the flashing script, and the node's version (sent in NODE_STATUS) |

## Pins

| What | Pins |
|---|---|
| Software I2C | SDA GP26, SCL GP22, internal pull-ups, open drain by switching the pin's direction |
| TCA9548A | 0x70..0x77 (the first that answers); encoders E1..E6 = J1..J6 on channels 5, 6, 7, 2, 3, 4; MPU6050 on channel 0 |
| AS5600 | 0x36 on each channel: raw angle 0x0C, status 0x0B, AGC and magnitude 0x1A |
| MPU6050 | 0x68 or 0x69, channel 0 |
| MCP2515 | SPI0: SCK GP2, MOSI GP3, MISO GP4, CS GP5, INT GP1 (active low); 8 MHz crystal |
| Buttons E1..E6 = J1..J6 | GP18, GP21, GP17, GP20, GP16, GP19, to GND, internal pull-up |
| Tool T1..T10 | GP6..GP15 (PWM slices 3..7: T1/T2, T3/T4, T5/T6, T7/T8, T9/T10 share one slice each) |
| LED | GP25 |
| Console | USB CDC (stdio), output only |

The PCB's silkscreen names the encoders AS5600_n with the numbering reversed
against E1..E6 (E1 is AS5600_6, on channel 5).

## The pass and the rates

The node runs one pass every 20 ms (`NODE_LOOP_HZ` 50, **50 Hz**). The steps
are numbered in the header of `node_main.cpp`:

1. Sensors: the six encoders' raw angles (the six reads timed, for DIAG's
   `i2c_read_us`), one encoder's magnet status (round robin: each joint's
   status every 6 passes, 120 ms), the MPU6050 (one filter step). Every
   `NODE_I2C_CHECK_MS` the bus lines are checked and a missing TCA9548A or
   MPU6050 is looked for again.
2. The CAN frames received (`receive_frames`).
3. `node_link_step`: going down puts the tool in its CAN-loss state
   (`node_tool_link(false)`); going up calls `node_tool_link(true)` and sends
   EVENT `LINK_UP`. Then `node_tool_stop(node_link_stop())`: the central's
   heartbeat says whether a stop holds.
4. The buttons (`handle_buttons`): `node_buttons_step` with the link's armed,
   moving and up state of this pass.
5. The tool's pins, when `node_tool_changes()` moved; the inputs are read into
   `node_tool_set_input`.
6. The frames out; every `NODE_CAN_CHECK_MS` (1 s) the MCP2515's health
   (`check_can_health`).
7. Wait for the next pass, draining the MCP2515's RX meanwhile. A pass that
   runs more than one period late (a flash write) starts the schedule again
   from now.

Frames sent (node to central):

| Frame | Rate | Pass |
|---|---|---|
| `ANGLES_A` (0x100), `ANGLES_B` (0x101) | 50 Hz, both with the same `seq` (the pass counter, low byte) | every pass |
| `NODE_STATUS` (0x110), `TILT` (0x300) | 10 Hz | pass % 5 == 0 |
| `TOOL_STATUS` (0x320) parts 0, 1 | 10 Hz | pass % 5 == 1 |
| `TOOL_STATUS` parts 2, 3 | 10 Hz, the same `seq` as parts 0, 1 | pass % 5 == 2 |
| `TOOL_STATUS` parts 4, 5 | 10 Hz, the same `seq` | pass % 5 == 4 |
| `DIAG` (0x330) | 1 Hz | pass % 50 == 3 |
| `EVENT` (0x310) | when it happens | none |

The slow frames are spread over the `NODE_SLOT_*` passes so that no pass queues
more than four frames (the MCP2515 has three TX buffers). The table gives
2 x 50 + 2 x 10 + 6 x 10 + 1 = 181 frames a second, plus the events.

What each frame carries (layouts in `CAN_PROTOCOL.md`):

- **Angles.** Each joint's 12-bit raw angle minus its zero, wrapped to
  0..4095; bit 15 (`CAN_ANGLE_MAGNET_BAD`) when the last status read of that
  encoder says the magnet is out of range (magnet not detected, too weak or too
  strong); the joint's valid bit set when the encoder was read in this pass.
  An encoder not read sends 0 with its valid bit clear. A joint with no zero in
  flash sends its raw angle (zero 0).
- **Node status.** The protocol version; the flags `ACCEPT_CENTRAL`,
  `LINK_UP`, `MPU_OK` (the MPU6050 is found and has a tilt reference),
  `ZEROS_SAVED` (all six joints have a zero in flash, read back), `TOOL_CONFIG`
  (a tool configuration was committed); the firmware version from
  `version.txt` (CMake passes `BARC_NODE_VERSION` and its three parts); the
  encoders read in the last pass; the tool's situation.
- **Tilt.** Roll and pitch in hundredths of a degree from the reference; the
  chip's temperature in degrees Celsius (int8, saturated); flags b0 MPU ok, b1
  temperature high (high or critical), b2 critical.
- **Tool status.** Six parts with one `seq`: parts 0..2 carry the values of
  ports 3*part..3*part+2 (T1..T9), part 3 carries T10's value and the
  situation, part 4 the outputs' seq applied, part 5 the configuration's seq
  applied.
- **Diag.** `i2c_read_us` is the longest pass's six reads since the last DIAG
  (the worst case decides how fast the loop can go; the console status line
  also shows the last one), the I2C error count (saturated to 16 bits), the
  MCP2515's TEC and REC, the uptime in seconds.

## Frames received

| Frame | What the node does |
|---|---|
| `CENTRAL_HEARTBEAT` (0x010) | `node_link_heartbeat`; a central of another protocol version is not accepted, and a console line says so at most every 5 s |
| `CMD_ZERO` (0x200) | the zero by command (below) |
| `CMD_TILT_ZERO` (0x201) | takes the tilt's reference again (`NODE_TILT_ZERO_PASSES` passes, without stopping the loop); a console line says so, or that there is no MPU6050 |
| `TOOL_PORT_A/B` (0x210, 0x211), `TOOL_CONFIG_COMMIT` (0x212) | `node_tool_port_frame_a/b`, `node_tool_config_commit` |
| `TOOL_OUTPUTS` (0x220), `TOOL_OUTPUTS_COMMIT` (0x221) | `node_tool_outputs_frame`, `node_tool_outputs_commit` |

Any other id, extended frames and remote frames are ignored.

A configuration or outputs commit that names a port whose frames did not all
arrive applies nothing, and the node sends EVENT `TOOL_REFUSED` (14) with the
first missing port (1-based) in the event's joint field, the reason
(`CAN_TREF_*`) in `arg` and the low byte of the commit's seq. An outputs commit
with no configuration applied, or with the link down, is refused the same way
(`CAN_TREF_OUTPUTS_REFUSED`, port 0). A stop does not refuse outputs: it stops
the tool (each output's `on_estop`: a screwdriver turns off, a gripper holds)
but does not lock it, so BARC may still open a gripper. The central sends a
refused commit again.

## Zeros

The zeros live in the last 4 kB sector of the flash (`PICO_FLASH_SIZE_BYTES -
FLASH_SECTOR_SIZE`): `magic` (`NODE_FLASH_MAGIC`, 0xA55606C2), `zero[6]` (raw
counts J1..J6), `has` (bit j: joint j+1 has a zero). The place, the layout and
the magic are those of the earlier test firmware `nodo_brazo` (with
`PICO_BOARD pico`), so zeros saved by it are still read. A sector without the
magic means no zero at all. A write erases the sector with the interrupts
disabled, then reads it back; if it does not match, the zero holds until a
reset and the console says so (`ZEROS_SAVED` stays as the flash has it). The
pass that writes is late and the schedule restarts from there.

**By CAN command**, checked in this order: a joint outside 1..6 is refused
(`ZERO_REFUSED`, `CAN_ZREF_JOINT`); the link not up (`CAN_ZREF_NO_LINK`); the
encoder not reading now (`CAN_ZREF_ENCODER`). Otherwise the zero is set at the
angle read now, saved, and `ZERO_DONE` is sent with `CAN_ZERO_BY_COMMAND`. The
events carry the command's seq. There is no armed or moving check on a command:
the central refuses a zero while the arm moves, and the armed rule is BARC's.

## The buttons

`node_buttons_step` decides from the held set, the time and the link's state
(armed, moving, up); `handle_buttons` does the action:

| `node_buttons` says | The node does |
|---|---|
| `ZERO` (one button held 2 s, link up, arm not moving) | the zero as by command, with `CAN_ZERO_BY_BUTTON` and seq 0 (an encoder not reading: `ZERO_REFUSED` with `CAN_ZREF_ENCODER`) |
| `ZERO_REFUSED` | `ZERO_REFUSED` with its reason, seq 0: `CAN_ZREF_NO_LINK` (link down) or `CAN_ZREF_MOVING` (the central's heartbeat says the arm moves). An armed arm that stands still may be zeroed |
| `SAFE_MODE` (E1+E6 held 1 s, and only those two) | `node_tool_safe_mode()`; EVENT `SAFE_MODE` with arg `CAN_SAFE_DONE` when the tool has a safe mode, `CAN_SAFE_NONE` when it has none. Allowed disarmed, or with the link down |
| `SAFE_REFUSED` (E1+E6 with the arm armed and the link up) | EVENT `SAFE_MODE` with arg `CAN_SAFE_REFUSED` |
| `INVALID_COMBO` (two or more other buttons held 1 s) | EVENT `INVALID_COMBO` with the held buttons as a mask, and a console line such as `E2+E4 is not valid` |

The hold times are `NODE_HOLD_ZERO_MS` (2000) and `NODE_HOLD_SAFE_MS` (1000) in
`node_buttons.h`. A press episode lasts until every button is up: once two were
held together, no zero fires in that episode even if one is left. The buttons
are sampled once a pass (20 ms), which also debounces them. Any action also
starts the LED's action blink.

## The LED

The LED is off when everything is healthy (the board has its own power LED). It
blinks, the first rule that applies winning (`node_led.h`):

| Condition | Blink |
|---|---|
| link to the central down | 5 Hz (`NODE_LED_LINK_HALF_MS` 100) |
| an encoder or the MPU6050 not answering | 2 Hz (`NODE_LED_SENSOR_HALF_MS` 250) |
| a button action just taken | 10 Hz for 1 s (`NODE_LED_ACTION_HALF_MS` 50, `NODE_LED_ACTION_MS` 1000) |
| a button held | 1 Hz (`NODE_LED_HELD_HALF_MS` 500) |

## The tool's ports

`node_tool` decides each port's mode and raw value in every situation
(`NORMAL`, `ESTOP`, `CAN_LOSS`, `SAFE_MODE`; the `CAN_TOOL_*` values); `node_hw`
drives the pins when `node_tool_changes()` moved:

| Mode | The pin |
|---|---|
| `OFF` | input, no pull (high impedance), as at power-on |
| `DIGITAL_OUT` | 0 low, 1 high (3.3 V) |
| `SERVO` | PWM, a pulse of `value` microseconds at `frequency_hz` (0 = 50 Hz; clamped to 16..400 Hz), 1 microsecond ticks; value 0 = no pulse |
| `PWM` | `value` per mille of duty (0..1000) at `frequency_hz` (0 = 1 kHz; clamped to 8..65535 Hz), the smallest integer clock divider that fits the period |
| `DIGITAL_IN` | input with the pull of `NODE_TOOL_INPUT_PULL` (default up); the level is read every pass, 0 or 1 |
| `PWM_IN`, `FREQUENCY_IN` | not implemented: the port is an input with no pull and reads 0 |

The two ports of a PWM slice share a frequency: the lower-numbered servo or PWM
port of the pair sets it, and the other's `frequency_hz` is ignored (a console
line says so when they differ). Each port keeps its own level. A slice is
re-timed only when its frequency changes; levels change without a glitch.

The actions of a situation (`CAN_ACTION_*`): `HOLD` stays, `VALUE` goes to the
paired value clamped to the port's limits, `OFF` goes to 0. A configuration
arrives port by port and applies only on its commit, all ports at once; a port
not in the commit becomes `OFF`.

## The link and CAN loss

`node_link` accepts the central on its heartbeat when it has the same protocol
version. The link is up while the node accepts the central, the last heartbeat
is less than 3 s old (`CAN_LINK_TIMEOUT_MS`) and it says the central accepts the
node. When it goes down:

- the tool goes to its CAN-loss state (each output's `on_can_loss`) and refuses
  outputs until the link is back;
- the node keeps sending everything, node status included, because the central
  needs it to accept the node again. Sends do not wait for a TX buffer
  (`NODE_CAN_TX_WAIT_DOWN_US` 0): with nobody to acknowledge, the buffers stay
  busy and the loop keeps its rate;
- every `NODE_CAN_CHECK_MS` the MCP2515 is re-initialised if it does not answer
  (its bit timing read back, normal mode), is bus-off, or, with
  `NODE_CAN_REINIT_WHEN_SILENT` set, received no frame at all since the last
  check (a reset also drops the stale frames waiting in its TX buffers);
- the LED blinks at 5 Hz.

With the link up, the node also re-initialises the MCP2515 after
`NODE_CAN_FAILS_REINIT` (20) failed sends in a row or a TX error count above
`NODE_CAN_TEC_REINIT` (100), and on bus-off. RX overflows are counted (the
console's `rx lost`) and cleared.

The RX side has no interrupt handler. The loop drains the MCP2515's two buffers
into a ring of `NODE_CAN_RX_RING` (32) frames whenever its INT pin is low:
between the I2C reads, while a send waits for a TX buffer, and while the pass
waits. A burst, such as a tool configuration (21 frames), is thus not lost in
the two hardware buffers. The longest gaps without draining are one MPU6050
burst read and a flash write (only on a zero).

## Events sent

| Event | When |
|---|---|
| `ZERO_DONE`, `ZERO_REFUSED` | the zero (above) |
| `INVALID_COMBO`, `SAFE_MODE` | the buttons (above) |
| `MAGNET_BAD`, `MAGNET_OK` | `NODE_MAGNET_BAD_READS` (3) bad status reads in a row, then `NODE_MAGNET_GOOD_READS` (2) good ones; the angle's bit 15 is not debounced |
| `ENCODER_LOST`, `ENCODER_BACK` | an encoder stops or starts reading (from pass to pass) |
| `MPU_LOST`, `MPU_BACK` | the MPU6050 stops answering, or is found again (also when found after a boot without it) |
| `TEMP` | the temperature's level changes: arg 0 normal, 1 high (70 C), 2 critical (85 C); it goes down only 5 C under the level |
| `LINK_UP` | the link goes up |
| `I2C_BUS_FAULT` | SDA or SCL held low at idle (checked every `NODE_I2C_CHECK_MS`); the bus is then recovered with nine clocks |
| `TOOL_REFUSED` | a tool configuration or outputs commit was refused (above) |

## The console

Output only, English. It prints a header at boot (version, protocol, bit rate,
loop rate), what it found (MCP2515, zeros in flash, TCA9548A, MPU6050, each
encoder with its zero and magnet state, the time of the six reads), then one
line per event or refusal, and a status line every second (pass % 50 == 2).
Examples:

```
# barc_node 0.1.0, CAN protocol 1, 250 kbps, loop 50 Hz
zero J2 refused: the arm is moving
zero J3 = 2048 (button)
J4: magnet too weak
tool: outputs 12 refused (a value is missing)
E1+E6 refused: the arm is armed
E2+E4 is not valid
status: link UP (central accepted, 40 ms unheard), enc 0x3F, i2c 3900 us (max 4100), mpu ok, tool 0, can ok tec 0 rec 0 reinits 1 rx lost 0, 120 s
```

The numbers in the examples are illustrative. A different firmware on the
board is not expected to print these lines: translation of what the firmware
reports happens on the PC side, never in the firmware.

## Every option, with its default

In `node_config.h` unless said otherwise.

| Option | Default | What |
|---|---|---|
| `NODE_LOOP_HZ` | 50 | passes a second; ANGLES at this rate |
| `NODE_SLOW_DIV` | 5 | NODE_STATUS, TILT, TOOL_STATUS every 5 passes (10 Hz) |
| `NODE_DIAG_DIV` | 50 | DIAG and the console's status line every 50 passes (1 Hz) |
| `NODE_SLOT_STATUS` / `TOOL_A` / `TOOL_B` / `DIAG` / `TOOL_C` / `CONSOLE` | 0 / 1 / 2 / 3 / 4 / 2 | which pass of the cycle sends what; DIAG and CONSOLE are slots of the 50-pass cycle, the others of the 5-pass cycle |
| `NODE_BOOT_USB_WAIT_MS` | 1500 | wait for the USB console at boot (the tool pins are already high impedance) |
| `NODE_PIN_*`, `NODE_BUTTON_PINS`, `NODE_TOOL_PIN0` | the pins table | pins |
| `NODE_I2C_HALF_US` | 4 | half a bit time of the software I2C |
| `NODE_I2C_STRETCH_US` | 1000 | longest clock stretch waited for |
| `NODE_I2C_CHECK_MS` | 2000 | period of the bus-line check; the TCA9548A and MPU6050 are looked for again when missing |
| `NODE_TCA_ADDR_FIRST` / `LAST` | 0x70 / 0x77 | where the TCA9548A is looked for |
| `NODE_ENC_CHANNELS` | {5, 6, 7, 2, 3, 4} | TCA channel of J1..J6 |
| `NODE_MPU_CHANNEL` | 0 | TCA channel of the MPU6050 |
| `NODE_TCA_SKIP_MASK` | 0x00 | channels never selected (bit n = channel n) |
| `NODE_AS5600_ADDR`, `_RAW_ANGLE`, `_STATUS`, `_AGC` | 0x36, 0x0C, 0x0B, 0x1A | address and registers |
| `NODE_MAGNET_BAD_READS` / `GOOD_READS` | 3 / 2 | the magnet events' debounce |
| `NODE_MPU_ADDR_FIRST` / `LAST` | 0x68 / 0x69 | where the MPU6050 is looked for |
| `NODE_TILT_ALPHA` | 0.98 | complementary filter: weight of the gyro |
| `NODE_TILT_ZERO_PASSES` | `NODE_LOOP_HZ` (50, 1 s) | passes averaged for the tilt's reference and the gyro's bias (at boot, when the MPU6050 is found again, and on `CMD_TILT_ZERO`); until the first is taken `MPU_OK` is clear and the tilt is 0 |
| `NODE_TEMP_HIGH_C` / `CRITICAL_C` / `HYST_C` | 70 / 85 / 5 | temperature levels and the hysteresis going down |
| `NODE_FLASH_MAGIC` | 0xA55606C2 | magic of the zeros' sector |
| `NODE_CAN_SPI_HZ` | 1000000 | SPI clock to the MCP2515 |
| `NODE_CAN_CRYSTAL_MHZ` | 8 | the PCB's crystal (only 8 is mapped) |
| `CAN_BITRATE_KBPS` (`can_protocol.h`) | 250 | 125, 250, 500 and 1000 are mapped to the MCP2515 |
| `NODE_CAN_TX_WAIT_US` | 2000 | TX-busy wait while the link is up |
| `NODE_CAN_TX_WAIT_DOWN_US` | 0 | the same while it is down |
| `NODE_CAN_RX_RING` | 32 | frames kept between passes |
| `NODE_CAN_CHECK_MS` | 1000 | MCP2515 health check and re-init |
| `NODE_CAN_REINIT_WHEN_SILENT` | 1 | link down: re-init also when no frame arrived since the last check (0: only when it does not answer or is bus-off) |
| `NODE_CAN_FAILS_REINIT` / `TEC_REINIT` | 20 / 100 | re-init while the link is up |
| `NODE_SERVO_DEFAULT_HZ` / `MIN_HZ` / `MAX_HZ` | 50 / 16 / 400 | servo frequency (0 = default) |
| `NODE_PWM_DEFAULT_HZ` / `MIN_HZ` / `MAX_HZ` | 1000 / 8 / 65535 | PWM frequency (0 = default) |
| `NODE_TOOL_INPUT_PULL` | 1 | a digital input's pull: 1 up, 0 down, -1 none |
| `NODE_LED_*` (`node_led.h`) | see the LED table | LED blink half-periods and the action time |
| `NODE_HOLD_ZERO_MS` / `NODE_HOLD_SAFE_MS` (`node_buttons.h`) | 2000 / 1000 | the buttons' hold times |
| `CAN_LINK_TIMEOUT_MS` (`can_protocol.h`) | 3000 | silence after which the link is lost |
| `PICO_STDIO_USB_STDOUT_TIMEOUT_US` (`CMakeLists.txt`) | 20000 | the console never holds the loop more than one pass when the host stops reading (the SDK's default is 500 ms) |
| `PICO_BOARD` (`CMakeLists.txt`) | `pico` | 2 MB flash, the zeros' sector at its end; the SDK's `waveshare_rp2040_plus_4mb` / `_16mb` size the flash exactly but move that sector |

## Build and flash

From `projects/barc/firmware/`:

```bash
bash node/build.sh      # node/build/barc_node.uf2
bash node/flash.sh      # loads it onto the board
bash test/run.sh        # the host tests of the pure modules
```

`build.sh` takes the Pico SDK from `PICO_SDK_PATH` or `~/pico/pico-sdk`. The
build checks the SDK and compiler versions against `../toolchains.env`
(`-DBARC_ALLOW_OTHER_TOOLCHAIN=ON` builds with others and only warns).

`flash.sh` does not rebuild. It loads `node/build/barc_node.uf2` with `picotool`
when one that reaches the board is found. Otherwise, a node running this
firmware is rebooted into BOOTSEL by opening its USB serial port at 1200 baud,
and the UF2 is copied onto the `RPI-RP2` drive the board shows. A node that does
not answer is put in BOOTSEL by holding its BOOTSEL button while plugging the
USB in. Disarm the arm first: while the node reboots the central hears no
encoders.

## Not implemented

- `PWM_IN` and `FREQUENCY_IN` tool modes: the RP2040 measures them only on a
  slice's B pin (T2, T4, ... T10), taking the whole slice. Such a port is an
  input that reads 0 (`node_hw_tool_read_inputs` in `node_hw.cpp`).
- Console input: no commands are read, so zeros, tilt reference and tool
  configuration come only over CAN and from the buttons.
