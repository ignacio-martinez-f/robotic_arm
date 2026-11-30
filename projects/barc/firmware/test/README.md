# test — host unit tests of the firmware

The pure logic of both boards, compiled with the host's gcc and run without
a board: `bash test/run.sh` (CMake + CTest, in `test/build`). The CI runs it
on every push (`host-tests`).

The rule that makes it possible: logic worth testing (the CAN packing, the
player's ring and braking, the emergency braking, the arming checklist) is
written in files with no board headers, and the same file is compiled here
and on the MCU. Warnings are errors.

| Test | What it checks | Since |
|---|---|---|
| `can_protocol`, `can_protocol_cxx` | `common/can_protocol.h` builds alone as C and as C++; its version is 0 until Stage 4 | Stage 1 |
| `drives` | the drivers' masks and rules of contract 2 (`central/main/drives.c`): boot and arming, one by hand, a stop holding J2 and J3, the host's silence | Stage 3 |
| `player` | the central's ring and braking (`central/main/player.c`, with `player_port_host.c` for its clock): plays to the end and on the path, STOP along the path within 90 % of each joint's limit lasting max(abs(v)/a), the ring run dry, chunk rules, overflow, the emergency stop and its two sources | Stage 2 |

**To come**, with their stages (PLAN.md):
CAN pack/unpack (Stage 4), the emergency braking and the arming
checklist (Stage 5).
