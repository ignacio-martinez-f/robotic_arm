# PCB-Central (ESP32-P4)

The arm's controller board: the link to BARC over micro-ROS (USB **or**
WiFi), the six drivers and the STOP button (Stage 5), the CAN bus to the
node (Stages 4–5). One code base, two variants (`hw`, `mock`); how to build
them is in [`../README.md`](../README.md).

**State: Stage 3.** The `mock` variant is `barc_link_mock` brought into the
repo, with both transports in one build, and it speaks the contract's
version 2 (it is the contract's reference). The `hw` variant is still an
empty `app_main`: **do not flash it on a board wired to the drivers** until
Stage 5, which first loads the 74HC595 with "all disabled".

## The mock variant

The arm with the motors taken out, for trying BARC's side without the arm
(PLAN.md, decision 10). The link mock's behaviour, node name and topics,
plus what contract version 2 adds:

| Topic | Type | Direction | Rate | QoS |
|---|---|---|---|---|
| `/joint_states` | `sensor_msgs/JointState`, `joint_1`..`joint_6` | up | 25 Hz | reliable |
| `/estop_button` | `std_msgs/Bool` | up | 2 Hz and on a change | reliable, transient local, depth 1 |
| `~/exec_status` | `arm_interfaces/ExecStatus` | up | 20 Hz and on a change | reliable |
| `~/firmware_info` | `arm_interfaces/FirmwareInfo` | up | at session start | reliable, transient local, depth 1 |
| `/arm_fault` | `arm_interfaces/ArmFault` | up | `FAULT_NONE` at session start | reliable |
| `~/encoders` | `arm_interfaces/EncoderState` | up | 5 Hz and on a zero | reliable |
| `~/tool_status` | `arm_interfaces/ToolStatus` | up | 10 Hz | reliable |
| `~/console_out` | `arm_interfaces/ConsoleLine` | up | per command | reliable |
| `~/estop` | `arm_interfaces/Estop` | down | the host repeats it at 2 Hz while it holds | reliable, depth 10 |
| `~/trajectory_chunk` | `arm_interfaces/TrajectoryChunk` | down | | reliable, depth 16 |
| `~/exec_command` | `arm_interfaces/ExecCommand` | down | | reliable |
| `~/drives` | `arm_interfaces/Drives` | down | the host repeats it at 2 Hz while any is on | reliable |
| `~/zero_joint` | `arm_interfaces/ZeroJoint` | down | | reliable |
| `~/tool_config`, `~/tool_outputs` | `arm_interfaces/ToolConfig`, `ToolOutputs` | down | | reliable |
| `~/console_in` | `arm_interfaces/ConsoleLine` | down | | reliable |
| `~/test_knob` | `std_msgs/UInt8` | down | | reliable |

`~` is `/barc_link_mock`, the default of `arm_control`'s `firmware_node`
(it stays so until BARC changes it on purpose). The test scenarios on
`~/test_knob`: 1 drop the next chunk, 2 run the ring dry now, 3 press or
release the physical stop, 4 publish no status for 3 s.

What the mock does with version 2, where it has nothing behind:

| | In the mock |
|---|---|
| Drivers (`Drives`, `ExecStatus.drives`) | the rules of `main/drives.c`, the same the hw variant will use: boot all off; obeyed only at rest; on only with the checklist passing and no stop; the same `seq` again only confirms; a stop cuts all but J2 and J3, and while it holds no order cuts those two; released, they stay until a new order (the rearm). Nothing is switched: the masks are only reported |
| The host's silence | 3 s without `Drives` or `Estop` with a driver on: `STOP_HOST_SILENT`, released when the host is heard again |
| CAN silence | never: the mock has no CAN |
| Arming checklist | fails only on a latched stop (`CHECK_STOP`) |
| Encoders | the played position as each encoder's angle, minus the zeros set since boot (no flash yet) |
| Zero (`ZeroJoint`) | refused while armed, every driver ordered on (`ZERO_REFUSED_ARMED`), else `ZERO_DONE` |
| Tool | the configuration kept, outputs applied and clamped where the mode is an output, `on_estop` applied on a stop; inputs read 0 |
| Console | `help`, `version`, `show`; `get`, `set`, `save`, `defaults` answer that they arrive in Stage 6 |

| File | What it is |
|---|---|
| `main/main.c` | starts the player and the session task (mock); empty for hw |
| `main/player.c` | the ring and its playback: pure logic, also compiled by the host tests |
| `main/player_port_esp.c` | the player's clock, lock and 2 ms tick on the board |
| `main/drives.c` | the drivers' masks and their rules: pure logic, host-tested |
| `main/uros.c` | the micro-ROS session: entities, publishing, reconnection, the clock, the client key |
| `main/uros_v2.c` | the entities of contract version 2, hooked into the session |
| `main/link.c` | the choice of transport at boot (below) |
| `main/link_uart.c`, `main/link_udp.c` | the two custom transports |
| `main/link_softap.c`, `main/reset_listener.c` | the access point, and the UDP reset |
| `main/contract.h`, `main/contract_check.c` | the contract's constants as plain C, checked against the generated headers |
| `config/arm_default.h` | compiled-in defaults: the STOP's braking (90 % of `joint_limits.yaml`) |
| `config/network.defaults` | the arm's WiFi network, generic (below) |

**micro-ROS's entity limits** (`micro_ros/colcon.meta`): 10 publishers and
10 subscriptions per node, for the 8 and 9 the session uses with
version 2 (the link mock had 4 and 5).

## The connection protocol

One firmware, both ports, chosen at boot (PLAN.md, decision 6). micro-ROS
is built with a custom transport, so the firmware supplies the bytes' way
itself (`main/link.c`):

1. **At boot, USB for 10 s.** The board pings the agent on UART0 (the
   CH343, at `CONFIG_BARC_USB_BAUD`, 921600) every ~0.6 s for
   `CONFIG_BARC_USB_WINDOW_MS` (10000).
2. **An answer marries the session to USB.** No access point is raised.
3. **No answer: WiFi.** The board raises its access point
   (`config/network.*`: `ArmNet` by default) and the session goes over UDP
   to the agent's address (`192.168.4.2:8888`), the first machine that
   joins. The UDP reset listener starts with it.
4. **The marriage holds until the board resets.** There is no hot switch,
   and BARC does not allow one either. A lost session (the agent killed,
   the cable pulled, the PC off the network) is looked for again **on the
   same port only**, forever.
5. If the access point cannot start (the C6 not answering), the board stays
   on USB, looking for the agent there.

What BARC sees in each case:

| The situation | What happens |
|---|---|
| USB plugged in and BARC's USB port opened before the board boots, or within its first 10 s | married to USB; BARC reaches `CONNECTED` |
| BARC on WiFi, the PC on the arm's network, nobody on USB | after the 10 s window the access point comes up, the PC (re)joins it, and the session opens over UDP |
| The board already married to WiFi, and BARC opens USB | nothing answers on USB: **reset the board** (`scripts/reset_p4.sh usb` pulses DTR/RTS; `reset_p4.sh wifi` sends the UDP reset; or the board's button) with BARC's USB port open, so the next boot finds the agent within its 10 s |
| The board married to USB, and BARC opens WiFi | there is no access point: reset the board with nothing answering on USB, so the next boot goes to WiFi |
| A session lost, same port | the board finds the agent again on that port by itself; BARC's `link_manager` relaunches a dead agent |

So, as the plan says: if the USB cable was plugged in before BARC started,
reset the board before arming over USB. The DTR/RTS lines of the CH343
drive the chip's reset; BARC's `link.env` sets `-hupcl` so that stopping
the agent does not reset the board.

**Not measured yet.** Nothing of this code has run on the board (this plan
writes and compiles; flashing comes later). The link mock's measurements
(`~/pruebas/barc_link_mock/README.md`, "Measured behaviour" and "With
BARC") were taken with one build per transport and the fixed ramp of an
older player; they are not copied here. The table of this firmware's
behaviour goes here when it is measured with this code.

## The arm's network

The WiFi network is the arm's own: the board is the access point, and the
PC joins it from the system's network settings. Its name and password come
from a file, read on every build:

- `config/network.defaults`, in git: **generic values, public**, with a
  warning at the top saying so. The build warns while the password is the
  generic one.
- `config/network.local`, **not in git**: your own. Copy the defaults and
  change them; if it exists, the build uses it instead:

  ```bash
  cp config/network.defaults config/network.local    # then edit it
  ```

| Key | Default | Rule | BARC's side (`config/link.env`) |
|---|---|---|---|
| `ARM_NETWORK` | `ArmNet` | 1 to 32 characters | `ARM_NETWORK` must match |
| `ARM_NETWORK_PASSWORD` | generic | 8 to 63 characters, or empty for an open network | none: only the PC's network settings |
| `ARM_NETWORK_CHANNEL` | `11` | 1 to 13 | none |
| `AGENT_ADDRESS` | `192.168.4.2` | IPv4 | `AGENT_ADDRESS` must match |
| `AGENT_UDP_PORT` | `8888` | number | `AGENT_UDP_PORT` must match |

A bad value fails the build with the key named. The values reach the code
as `barc_network.h`, generated in the build directory; an edit takes
effect on the next build, without touching the `sdkconfig`. After a change:
rebuild, flash, and join the new network from the PC.

## WiFi components

The P4 reaches its radio, the ESP32-C6, through `esp_hosted` (SDIO) and
`esp_wifi_remote`, at the exact versions the link mock was proven with
(`main/idf_component.yml`), and the resolved tree is pinned in
`dependencies.lock.esp32p4` (kept in git). Both variants carry them.

`build.sh` exports `IDF_COMPONENT_CHECK_NEW_VERSION=0`: with the lock in
place the component manager would still ask the registry whether newer
versions exist. The versions are pinned on purpose, and asking also fails
today: the registry's current metadata for `esp_hosted` names optional USB
host dependencies that the component manager of ESP-IDF 5.3.5 cannot
validate. Without the lock (deleted, or a manifest changed) the manager
solves again against the registry and meets the same metadata: keep the
lock, and change `main/idf_component.yml` only on purpose.

## Options and alternatives

| What | Choice | Where | Alternatives |
|---|---|---|---|
| USB window | 10 s | `CONFIG_BARC_USB_WINDOW_MS` | 1–60 s |
| USB rate | 921600 | `CONFIG_BARC_USB_BAUD` | must match BARC's `link.env`; 115200 does not carry a trajectory |
| The network | generic defaults | `config/network.defaults` | your own in `config/network.local` |
| Open network | no | empty `ARM_NETWORK_PASSWORD` | not advised |
| Console | USB-Serial-JTAG (the chip's own USB) in both modes | `sdkconfig.defaults` | UART0 in WiFi mode, as plain serial: Stage 6 |
| Reset over WiFi | UDP `RESET_NEMA_P4` to port 9999 | `main/reset_listener.c` | the board's button, DTR/RTS over USB |
| Ring | 400 samples (4 s), start at 50 | `main/player.h` | |
| STOP's braking | 90 % of `joint_limits.yaml` per joint | `config/arm_default.h` | the console (Stage 6) |
