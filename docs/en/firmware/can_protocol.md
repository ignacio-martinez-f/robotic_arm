> Spanish version: [../../es/firmware/can_protocol.md](../../es/firmware/can_protocol.md)
> Both files have the same structure; change them together.

# The CAN protocol between the central and the node

[`can_protocol.h`](../../../projects/barc/firmware/common/can_protocol.h) is
the contract: it owns every id, every layout and every constant. This page
explains it and says what each board does with it. Both boards and the host
tests compile the same header, so the two ends cannot disagree on an id or a
layout; `test/test_can_protocol.c` packs and unpacks every frame.

The protocol is version 1 (`CAN_PROTOCOL_VERSION`). The boards are described in
[overview.md](overview.md), [node.md](node.md) and [central.md](central.md).

## The bus

| | Value | Why |
|---|---|---|
| Speed | 250 kbps (`CAN_BITRATE_KBPS`) | Both boards map it: the central to the TWAI timing of that speed, the node to the MCP2515's bit timing (8 MHz crystal). The SN65HVD230 and the MCP2515 take 1 Mbps; 125, 250, 500 and 1000 are the speeds the code maps |
| Ids | standard 11-bit | A lower id wins arbitration: the central's heartbeat, then the angles |
| Payload | up to 8 bytes, little endian | |
| Direction by id | central to node: `0x0xx` and `0x2xx`; node to central: `0x1xx` and `0x3xx` | |

**Load.** In the steady state the boards send these frames each second:

| Frames | Per second |
|---|---|
| central heartbeat | 10 |
| angles A and B | 2 x 50 = 100 |
| node status | 10 |
| tilt | 10 |
| tool status (six parts) | 6 x 10 = 60 |
| diagnostics | 1 |
| Total | 191 |

A standard frame with 8 data bytes has 108 bits, plus 3 bits of interframe
space: 111 bits. With the worst case of bit stuffing (24 more bits in the
98 bits from the start of frame to the end of the CRC) it has 135. So 191
frames a second are at most 191 x 111 = 21 201 bit/s (8.5 % of 250 kbps), or
191 x 135 = 25 785 bit/s (10.3 %) with the worst stuffing in every frame. The
count takes every frame as 8 bytes, which is an upper bound (the tilt has 6).
Events, the tool's configuration (two frames per port and a commit) and its
outputs (four frames and a commit) come on top, only when they happen.

## The link is the boards' own contract

BARC never sees the CAN link. It hears only the central, which answers for the
whole arm (`ExecStatus` checks `CHECK_CAN` and `CHECK_NODE`, and the stop
`STOP_CAN_SILENT`).

1. The central sends its **heartbeat** (`0x010`) at 10 Hz: its protocol
   version, the arm's state (armed, a stop holds, the arm moves) and whether it
   accepts the node.
2. The node sends its **status** (`0x110`) at 10 Hz: its protocol version, its
   firmware version, whether it accepts the central, the encoders that read and
   the tool's situation.
3. Each board **accepts** the other while the other's frames arrive with the
   same `CAN_PROTOCOL_VERSION` and the last one is less than 3 s old
   (`CAN_LINK_TIMEOUT_MS`). A board of another version is never accepted.
4. The link is **up** when both accept each other (each says so in its own
   frame). The central's arming checklist refuses to arm until it is up.
5. 3 s of silence takes the link down on both sides:
   - the central makes a **silent stop** (`STOP_CAN_SILENT`) when the link is
     down while a driver is on: the joints brake and no driver is cut. BARC
     latches it, and rearming needs the link up again;
   - the node puts the tool in its **CAN-loss state** (each output's
     `on_can_loss`), keeps sending, and re-initialises its MCP2515 while nothing
     arrives. When the link is back it sends EVENT `LINK_UP`, and the central
     sends the tool's configuration again.

The central code is `central_link.c` and `arm_hw.c`; the node's is
`node_link.c` and `node_main.cpp`.

## Frames

| Id | From | Rate | Payload |
|---|---|---|---|
| `0x010` heartbeat | central | 10 Hz | `[0..1]` protocol version, `[2]` flags: b0 armed (every driver ordered on), b1 a stop holds, b2 accepts the node, b3 the arm moves; `[3]` seq |
| `0x100` angles A | node | every pass (50 Hz) | `[0]` seq, `[1]` valid b0..b2 = J1..J3, `[2..7]` three `uint16` |
| `0x101` angles B | node | every pass | the same for J4..J6, with the same seq as A |
| `0x110` node status | node | 10 Hz | `[0..1]` protocol version, `[2]` flags: b0 accepts the central, b1 link up, b2 MPU ok, b3 every zero saved, b4 a tool configuration applied; `[3..5]` firmware version X.Y.Z, `[6]` encoders reading b0..b5, `[7]` the tool's situation |
| `0x200` zero | central | on order | `[0]` joint 1..6, `[1]` seq |
| `0x201` tilt zero | central | on order | no payload. The node takes the tilt's reference again; the central does not send it |
| `0x210` tool port A | central | on configuration | `[0]` port 0..9, `[1]` mode, `[2..3]` frequency Hz, `[4..5]` raw min, `[6..7]` raw max |
| `0x211` tool port B | central | on configuration | `[0]` port, `[1]` actions: on_estop b0..1, on_can_loss b2..3, safe_mode b4..5; `[2..3]` estop value, `[4..5]` CAN-loss value, `[6..7]` safe value |
| `0x212` tool config commit | central | after the ports | `[0..3]` config seq, `[4..5]` ports present b0..b9 |
| `0x220` tool outputs | central | on a `set` | `[0]` seq (low byte), `[1]` first port (0, 3, 6, 9), `[2..7]` three `uint16` raw |
| `0x221` tool outputs commit | central | after the values | `[0..3]` outputs seq, `[4..5]` mask of the ports that take their value |
| `0x300` tilt | node | 10 Hz | `[0..1]` roll, `[2..3]` pitch (`int16`, hundredths of a degree), `[4]` temperature in degrees Celsius (`int8`), `[5]` flags: b0 MPU ok, b1 high, b2 critical |
| `0x310` event | node | when it happens | `[0]` code, `[1]` joint or port (1-based, 0 none), `[2]` arg, `[3]` seq |
| `0x320` tool status | node | 10 Hz, six frames | `[0]` part 0..5, `[1]` seq of the set; parts 0..2: `[2..7]` three `uint16` raw (ports 3 x part ..); part 3: `[2..3]` T10 raw, `[4]` situation; part 4: `[2..5]` outputs seq applied; part 5: `[2..5]` configuration seq applied |
| `0x330` diagnostics | node | 1 Hz | `[0..1]` time of the six encoder reads, in microseconds, `[2..3]` I2C errors, `[4]` CAN TX error count, `[5]` CAN RX error count, `[6..7]` uptime in seconds |

The central reads the node status, the angles, the tilt, the events and the tool
status. It does not decode the diagnostics frame.

### The angles

Each encoder's own angle **minus its zero**, in 4096 counts a turn, wrapped to
0..4095 (bits 0..11). Bit 15 (`CAN_ANGLE_MAGNET_BAD`) says the magnet is out of
range (not detected, too weak or too strong). The two frames with the same seq
were read in the same pass. The encoders of J1, J2, J3 and J5 sit on the
joint's output; those of J4 and J6 sit on the motor. The node sends no
multi-turn value: **the central unwraps J4 and J6** and keeps their turn counts
in its flash (`arm_hw.c`, the joints with `encoder_on_motor` set).

### The tool

The ports T1..T10 are GP6..GP15 of the node. Modes, actions and raw units are
those of `arm_interfaces/ToolConfig` (the same numbers). A configuration
travels port by port and applies on its **commit**, all at once; outputs work
the same way. A commit that names a port whose frames did not all arrive
applies nothing: the node answers EVENT `TOOL_REFUSED` and the central sends the
set again. The node clamps every output to its limits. It applies on its own
the situation it is in:

| Situation | When | Each output |
|---|---|---|
| `ESTOP` | the central's heartbeat says a stop holds | its `on_estop` |
| `CAN_LOSS` | the link is down | its `on_can_loss` |
| `SAFE_MODE` | E1+E6 held 1 s | its `safe_mode` |

The arm's stop **stops the tool but does not lock it**: each output does its
`on_estop` once (a screwdriver or any moving tool must stop), and after that the
central's outputs are still obeyed, so BARC may open a gripper. With the link
down they are refused: only E1+E6, the safe mode, commands the tool then. Back
to `NORMAL`, nothing moves until the central orders it.

### Events

The central turns each event into a line of BARC's log, with the words of
`node_words.c`.

| Code | Name | Joint | Arg | The central's words |
|---|---|---|---|---|
| 1 | `ZERO_DONE` | joint | 1 button, 2 command | `node: J<n> zero set (button)` or `(command)` |
| 2 | `ZERO_REFUSED` | joint | reason, below | `node: J<n> zero refused: <reason>` |
| 3 | `INVALID_COMBO` | none | the buttons held (b0 E1 .. b5 E6) | `node: E2+E4 is not a valid combination` |
| 4 | `SAFE_MODE` | none | 1 done, 0 the tool has none, 2 refused (armed) | `node: tool safe mode applied`, `not defined for this tool`, or `refused: the arm is armed` |
| 5 | `MAGNET_BAD` | joint | | `node: J<n> encoder magnet out of range` |
| 6 | `MAGNET_OK` | joint | | `node: J<n> encoder magnet back in range` |
| 7 | `ENCODER_LOST` | joint | | `node: J<n> encoder lost` |
| 8 | `ENCODER_BACK` | joint | | `node: J<n> encoder back` |
| 9 | `MPU_LOST` | none | | `node: tilt sensor lost` |
| 10 | `MPU_BACK` | none | | `node: tilt sensor back` |
| 11 | `TEMP` | none | 0 normal, 1 high (70 C), 2 critical (85 C) | `node: temperature normal`, `high` or `critical` |
| 12 | `LINK_UP` | none | | `node: CAN link up` |
| 13 | `I2C_BUS_FAULT` | none | | `node: I2C bus fault` |
| 14 | `TOOL_REFUSED` | the first port missing (1-based, 0 none) | reason, below | `node: tool T<n> <reason>` |

`ZERO_REFUSED` reasons (`CAN_ZREF_*`):

| Arg | Name | Meaning | Produced by |
|---|---|---|---|
| 1 | `ARMED` | the arm is armed | neither board. It is defined, and the central decodes it (`node_words.c`, `arm_hw.c`), but the node never sends it |
| 2 | `ENCODER` | that encoder does not read | the node, for a command and for a button |
| 3 | `JOINT` | no such joint | the node, for a command |
| 4 | `NO_LINK` | the link is down | the node, for a command and for a button |
| 5 | `MOVING` | the arm moves | the node's buttons only |

`TOOL_REFUSED` reasons (`CAN_TREF_*`): 1 a configuration with a frame lost
(nothing applied; the central sends it again), 2 outputs with a value frame
lost (the central sends them again), 3 outputs with the link down or with no
configuration applied.

Events that answer a command carry its seq (a zero by command; a tool commit,
in its low byte). A zero by button and every event of the node's own carry 0.

### Zero

The central orders a zero with `CMD_ZERO` after its own checks (`arm_hw_zero`):
no such joint, the arm moving, the link down, or that encoder not reading
refuses it before anything is sent. It waits 1 s for the node's answer; none
counts as a refusal for the CAN bus. On the node, a zero **by command** is
refused only for: no such joint, the link not up, the encoder not reading now.
The node has no armed or moving check for a command: the central refuses a zero
while the arm moves, and whether an armed arm may be zeroed is BARC's rule. On
`ZERO_DONE` the central restarts that joint's count, its turns too.

### The node's buttons

E1..E6 are the joints' order.

| Held | What |
|---|---|
| one button, 2 s | that joint's zero, with the link up and the arm not moving (the heartbeat's `CAN_HB_MOVING`); otherwise `ZERO_REFUSED` with `NO_LINK` or `MOVING`. An armed arm that stands still may be zeroed |
| E1+E6, 1 s | the tool's safe mode, allowed disarmed or with the link down; refused when the arm is armed and the link up |
| any other combination | nothing; `INVALID_COMBO` |

Once two buttons were held together, no zero fires until every button is up.
The hold times are `NODE_HOLD_ZERO_MS` and `NODE_HOLD_SAFE_MS` in
`node_buttons.h`.

## Versions

`CAN_PROTOCOL_VERSION` versions the bus only: its ids and each frame's format
and meaning. It is independent of each board's own version (`central/version.txt`,
`node/version.txt`). The node's firmware version travels in its status only to
be shown; it plays no part in accepting it. The central refuses a node of
another protocol version (`CHECK_NODE`), and the node does not accept a central
of another one. A change of any layout here is a new version, with both boards
updated together and `test/test_can_protocol.c` changed on purpose.
