# test — host unit tests of the firmware

The pure logic of both boards, compiled with the host's gcc and run without
a board: `bash test/run.sh` (CMake + CTest, in `test/build`). The CI runs it
on every push (`host-tests`).

The rule that makes it possible: logic worth testing (the CAN packing, the
player's ring and braking, the emergency braking, the arming checklist) is
written in files with no board headers, and the same file is compiled here
and on the MCU. Warnings are errors.

| Test | What it checks |
|---|---|
| `can_protocol`, `can_protocol_cxx` | `common/can_protocol.h`, version 1: every frame packed and unpacked again, the byte order, the ids' ranks; it builds as C and as C++ |
| `node_buttons` | the node's buttons: one held 2 s sets its zero (refused only with no link or while the arm moves, not when merely armed), E1+E6 the safe mode, other combinations an event, no zero once two were held |
| `node_led` | the node's LED (`node/node_led.c`): off when healthy, 5 Hz with the link down, 2 Hz with a sensor lost, 1 Hz while a button is held, a 10 Hz flash for one second after an action |
| `node_link` | the node's side of the link: up only when both boards accept each other, another protocol not heard, 3 s of silence a loss |
| `node_tool` | the tool's ports on the node: configuration and outputs on commit (refused with a frame lost), clamping, the stop (hold), the CAN loss (the gripper holds), the safe mode (it opens), the status in six frames |
| `step_follow` | the step follower and the emergency brake (`central/main/step_follow.c`) against a driver that emits the rate it is given: J4's exact steps per radian, a ramp followed within two steps, a jump within the limits and without overshoot, the brake at each joint's own deceleration, never reversing, both ways |
| `joint_unwrap` | the encoders' words to joint angles: one turn on the output, turns counted on the motor, J4's count restored to the nearest, bad magnets and invalid bits, a new zero |
| `central_checks` | the following monitor (5° for 200 ms in a row, watched joints only, latched), the arming checklist (each check alone), the central's side of the link (both accept, 3 s, another protocol), the node's events in words |
| `arm_config` | the configuration: the defaults are `arm_default.h`, the CRC-32, the block (round trip, none, damaged, another layout or magic, short, a value out of range), `get` and `set` (one joint, all six, single, every refusal changing nothing), the validation (a connector twice, critical below warn) and the boot keys |
| `console` | the console's commands on a recorded board: help, version, set/get/show/save, refusals (armed, invalid), discard, the boot keys waiting for a boot, defaults |
| `closed_loop` | the PID (each term, the clamp, an anti-windup that does not stick at the clamp), the backlash offset with its hysteresis, and a joint losing 10 % of its steps: open loop falls behind, closed loop lands within 0.1° |
| `cal_profile` | the calibration motions (reduction within 25 % of the limits, backlash approached from each side, the step's jumps, the sweep's amplitude and its refusals) and the `cal` command's parsing |
| `cal_analyze` | `tools/test_cal_analyze.py`: the host analysis on synthetic recordings (reduction, backlash, a second-order step, a first-order sweep, dropped samples) |
| `drives` | the drivers' masks and rules of contract 2 (`central/main/drives.c`): boot and arming, one by hand, a stop holding J2, J3 and J5, the host's silence |
| `player` | the central's ring and braking (`central/main/player.c`, with `player_port_host.c` for its clock): plays to the end and on the path, STOP along the path within 90 % of each joint's limit lasting max(abs(v)/a), the ring run dry, chunk rules, overflow, the emergency stop and its two sources |
