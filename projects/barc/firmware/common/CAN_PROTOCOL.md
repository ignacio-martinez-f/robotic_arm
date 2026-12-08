# The CAN protocol between the central and the node

`can_protocol.h` is the contract; this page explains it. Both boards and the
host tests compile the same header (`test/test_can_protocol.c` packs and
unpacks every frame).

**Version 1** (`CAN_PROTOCOL_VERSION`, PLAN.md Stage 4). It replaces the two
incompatible schemes used so far: `nodo_brazo`'s single node with
`(NODE<<7)|MSG` ids, and `test_bench`'s node per joint, where `0x10` meant
different things.

## The bus

| | Value | Why / alternatives |
|---|---|---|
| Speed | **250 kbps** (`CAN_BITRATE_KBPS`) | what the proven tests run; the SN65HVD230 and the MCP2515 (8 MHz crystal) take 1 Mbps. Chosen from a measurement later (PLAN.md, open question 1): the node reports how long its I²C reads take (diagnostics) |
| Ids | standard 11-bit | lower id wins arbitration: the central's heartbeat, then the angles |
| Payload | up to 8 bytes, little endian | |
| Load at 50 Hz angles | about 120 frames/s ≈ 6–7 % of 250 kbps | room for the tool and the events |

## The link is the boards' own contract

The owner (2026-11-30): **the link between the boards is a contract between
them, not with BARC.** BARC hears only the central, which answers for the
whole arm (`ExecStatus`' `CHECK_CAN`, `CHECK_NODE`, `STOP_CAN_SILENT`).

1. The central sends its **heartbeat** (`0x010`) at 10 Hz: its protocol
   version, the arm's state (armed, a stop holding) and whether it accepts
   the node.
2. The node sends its **status** (`0x110`) at 10 Hz: its protocol version,
   its firmware version, whether it accepts the central, the encoders that
   read, the tool's situation.
3. Each board **accepts** the other while the other's frames arrive with the
   same `CAN_PROTOCOL_VERSION`, the last one less than **3 s** ago
   (`CAN_LINK_TIMEOUT_MS`). A board of another version is not accepted at
   all.
4. The link is **up** when both accept each other (each says so in its own
   frame). Arming is refused until it is (the central's checklist).
5. **3 s of silence** is a loss on both sides:
   - the central makes a **silent stop** (`STOP_CAN_SILENT`: every joint
     braked, no driver cut) and BARC latches it; the rearm's check needs the
     link up again;
   - the node puts the tool in its **CAN-loss state** (each output's
     `on_can_loss`: the AR4 gripper holds its part), keeps listening and
     re-initialises its MCP2515 while nothing arrives. Back, it says so
     (`EVENT LINK_UP`) and takes the central's orders again.

## Frames

| Id | From | Rate | Payload |
|---|---|---|---|
| `0x010` heartbeat | central | 10 Hz | `[0..1]` protocol version · `[2]` flags: b0 armed (every driver ordered on), b1 a stop holds, b2 accepts the node, b3 the arm moves (2026-12-08) · `[3]` seq |
| `0x100` angles A | node | every pass (50 Hz) | `[0]` seq · `[1]` valid b0..b2 = J1..J3 · `[2..7]` three `uint16` |
| `0x101` angles B | node | every pass | the same for J4..J6, same seq as A |
| `0x110` node status | node | 10 Hz | `[0..1]` protocol version · `[2]` flags: b0 accepts the central, b1 link up, b2 MPU ok, b3 every zero saved, b4 a tool configuration applied · `[3..5]` firmware version X.Y.Z · `[6]` encoders reading b0..b5 · `[7]` the tool's situation |
| `0x200` zero | central | on order | `[0]` joint 1..6 · `[1]` seq |
| `0x201` tilt zero | central | on order | — |
| `0x210` tool port A | central | on configuration | `[0]` port 0..9 · `[1]` mode · `[2..3]` frequency Hz · `[4..5]` raw min · `[6..7]` raw max |
| `0x211` tool port B | central | on configuration | `[0]` port · `[1]` actions: on_estop b0..1, on_can_loss b2..3, safe_mode b4..5 · `[2..3]` estop value · `[4..5]` CAN-loss value · `[6..7]` safe value |
| `0x212` tool config commit | central | after the ports | `[0..3]` config seq · `[4..5]` ports present b0..b9 |
| `0x220` tool outputs | central | on a `set` | `[0]` seq (low byte) · `[1]` first port (0, 3, 6, 9) · `[2..7]` three `uint16` raw |
| `0x221` tool outputs commit | central | after the values | `[0..3]` outputs seq · `[4..5]` mask of the ports that take their value |
| `0x300` tilt | node | 10 Hz | `[0..1]` roll · `[2..3]` pitch (`int16`, hundredths of a degree) · `[4]` temperature °C (`int8`) · `[5]` flags: b0 MPU ok, b1 high, b2 critical |
| `0x310` event | node | on change | `[0]` code · `[1]` joint or port (1-based, 0 none) · `[2]` arg · `[3]` seq |
| `0x320` tool status | node | 10 Hz, 6 frames | `[0]` part 0..5 · `[1]` seq of the set · parts 0..2: `[2..7]` three `uint16` raw (ports 3·part ..) · part 3: `[2..3]` T10 raw, `[4]` situation · part 4: `[2..5]` outputs seq applied · part 5: `[2..5]` configuration seq applied |
| `0x330` diagnostics | node | 1 Hz | `[0..1]` I²C time of the six encoder reads, µs · `[2..3]` I²C errors · `[4]` CAN TX errors · `[5]` RX errors · `[6..7]` uptime s |

### The angles

Each encoder's own angle **minus its zero**, in 4096 counts a turn, wrapped
to 0..4095 (bits 0..11); bit 15 says the magnet is out of range (not
detected, too weak or too strong). The two frames with the same seq were read
in the same pass. The encoders sit on the joint's output for J1, J2, J3 and
J5, and on the motor for J4 and J6: **the central unwraps J4 and J6** and
keeps J4's turn count in its flash (PLAN.md, decision 7), so the node sends
no multi-turn value.

### The tool

The ports T1..T10 are GP6..GP15 of the node: T1..T5 are BARC's `output1`..
`output5` (pairs T1/T2 and T3/T4 share a PWM frequency), T6..T10 its
`input1`..`input5`. Modes, actions and raw units are those of
`arm_interfaces/ToolConfig` (the same numbers). A configuration travels port
by port and applies on its **commit**, all at once; outputs likewise. A commit
naming a port whose frames did not all arrive applies nothing: the node
answers `TOOL_REFUSED` (event 14) and the central sends it again. The
node clamps every output to its limits, and applies on its own:

| Situation | When | Each output |
|---|---|---|
| ESTOP | the central's heartbeat says a stop holds | its `on_estop` (the AR4 gripper: hold) |
| CAN_LOSS | the link is down | its `on_can_loss` (the AR4 gripper: hold) |
| SAFE_MODE | E1+E6 held 1 s | its `safe_mode` (the AR4 gripper: open, 27.7 mm) |

The arm's stop **stops the tool but does not lock it** (the owner,
2026-12-01): each output does its `on_estop` once -- a screwdriver or any
moving tool must stop, it is dangerous that it keeps working -- and then
**the central's outputs are still obeyed**: BARC may open the gripper. With the link down they are
refused: nobody but E1+E6 (the safe mode) commands the tool then. Back to
NORMAL nothing moves until the central orders.

### Events

| Code | Name | Joint | Arg | BARC's log (through the central) |
|---|---|---|---|---|
| 1 | `ZERO_DONE` | joint | 1 button, 2 command | "J*n* zero set" |
| 2 | `ZERO_REFUSED` | joint | 1 armed (no longer sent since 2026-12-08), 2 encoder not reading, 3 no such joint, 4 link down, 5 the arm moves (the node's buttons only; a zero ordered by the central is obeyed: master-slave) | "J*n* zero refused: …" |
| 3 | `INVALID_COMBO` | — | the buttons held (b0 E1 … b5 E6) | "the buttons E2+E4 are not a valid combination" |
| 4 | `SAFE_MODE` | — | 1 done, 0 the tool has none, 2 refused (armed) | "the tool's safe mode ran" |
| 14 | `TOOL_REFUSED` | the first port missing (1-based) | 1 a configuration with a frame lost (nothing applied: the central sends it again), 2 outputs with a value frame lost, 3 outputs with the link down or no configuration applied | "the node refused the tool's …" |
| 5 / 6 | `MAGNET_BAD` / `MAGNET_OK` | joint | | |
| 7 / 8 | `ENCODER_LOST` / `ENCODER_BACK` | joint | | |
| 9 / 10 | `MPU_LOST` / `MPU_BACK` | | | |
| 11 | `TEMP` | | 0 normal, 1 high (70 °C), 2 critical (85 °C) | |
| 12 | `LINK_UP` | | | |
| 13 | `I2C_BUS_FAULT` | | | |

The words are the central's (Stage 5), into BARC's event log.

## The node's buttons

E1..E6 are the joints' order (PLAN.md, decision 8; the owner, 2026-11-30):

| Held | What |
|---|---|
| one button, 2 s | that joint's zero — with the arm still (armed or not, the owner, 2026-12-08) and the link up; otherwise `ZERO_REFUSED` with the reason |
| E1+E6, 1 s | the tool's safe mode — disarmed, or with the link down (the arm is then in a silent stop) |
| any other combination | nothing; `INVALID_COMBO` |

Once two buttons were held together, no zero fires until every button is
up.

## Versions

`CAN_PROTOCOL_VERSION` versions **the bus only** -- its ids, each frame's
format and meaning -- and nothing else (the owner, 2026-11-30). It is
independent of each board's own version (`central-vX.Y.Z`,
`node-vX.Y.Z`): the central may move on for years without the node being
touched, as long as the bus does not change; the node's firmware version
travels in its status only to be shown, and plays no part in accepting
it. That leaves the bus's format free to change when it has to: a new
version, both boards updated together.

The node reports its `CAN_PROTOCOL_VERSION` in every status; the central
refuses a node of another one (`CHECK_NODE`), and the node does not accept a
central of another one. A change of any layout here is a new version, with
`test/test_can_protocol.c` updated on purpose.
