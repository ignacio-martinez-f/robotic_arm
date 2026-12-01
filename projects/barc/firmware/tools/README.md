# tools — host-side scripts of the firmware

Bash, run on the build machine (arthos-IX or the CI), never on a board;
and the console client, run by the operator.

| Script | Run by | What it does |
|---|---|---|
| `fetch_micro_ros.sh <component dir>` | `central/CMakeLists.txt`, every configure | clones `micro_ros_espidf_component` at the commit in `central/micro_ros/sources.lock`, puts in BARC's `colcon.meta`, removes its `idf_component.yml`, widens the rcutils atomic workaround to IDF 5.3, and rewrites every `git clone -b` of its `libmicroros.mk` to `uros_pinned_clone.sh`. Does nothing when a stamp shows the same lock, meta and scripts |
| `uros_pinned_clone.sh <url> <dir>` | the component's `libmicroros.mk` (copied in as `barc_pinned_clone.sh`) | clones one repository at the commit the lock pins; a repository not in the lock is an error |
| `sync_arm_interfaces.sh <component dir> <project dir>` | `central/CMakeLists.txt`, every configure | copies `arm_interfaces` into the build; when the workspace's copy differs, replaces it and removes what was built from it, so the library is rebuilt |
| `check_arm_interfaces.sh [<component dir>]` | `central/build.sh`, the CI | fails if the build's copy differs from the package, a message has no header, the library is older than the copy, or a type support is missing from `libmicroros.a` |
| `arm_interfaces_path.sh` | sourced by the two above | where the package is in the repo |

What the micro-ROS patches are, and why each, is written at the top of
`fetch_micro_ros.sh`. The idea behind all of them: the firmware is built
from the same micro-ROS every time, and from the contract as it is in the
repo, or the build fails.

| `arm_console.py [--node N] [--serial PORT] [command]` | the operator, on the host | the central's console: over micro-ROS (the agent running, `arm_interfaces` sourced), or plain serial on the USB in WiFi mode; one command or interactive |

**To come** (PLAN.md): the calibration analysis scripts (Stage 7). Python scripts here use `#!/usr/bin/python3`: the Python that
ESP-IDF puts on the PATH has no numpy.
