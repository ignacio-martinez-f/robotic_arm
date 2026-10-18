# test_bench — external dependencies

Third-party code and toolchains are NOT vendored here — only how to obtain them.
Install them once (system-wide is fine; they are shared with other subprojects)
and point the repo at them via `config/`.

After cloning, create this subproject's out-of-git tree (runtime dir + the
ESP-IDF component symlink) with:

    ./projects/test_bench/scripts/bootstrap.sh

## micro-ROS agent

The ROS2 <-> microcontroller bridge. Third-party (micro-ROS / eProsima).

### Option A — Docker (no build)
    docker run -it --rm --net=host microros/micro-ros-agent:jazzy \
        udp4 --port 8888

### Option B — Build with micro_ros_setup
    mkdir -p ~/microros_ws/src && cd ~/microros_ws
    git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
    rosdep update && rosdep install --from-paths src --ignore-src -y
    colcon build

Point `MICROROS_WS` in `projects/test_bench/config/paths.env` at the workspace you built.

## ESP-IDF (ESP32-P4 firmware)

Install ESP-IDF for the esp32p4 target. The firmware build sources
`~/esp/esp-idf/export.sh`; `bootstrap.sh` reports whether it is present.

## Pico SDK (RP2040 firmware)

Install the Raspberry Pi Pico SDK and export `PICO_SDK_PATH`.

## micro-ROS component for ESP-IDF

The P4 firmware uses `micro_ros_espidf_component`, third-party and NOT vendored.
It lives in the external tree (a sibling of the repo, created by bootstrap):

    <umbrella>/robotic_arm_external/test_bench/esp_components/

The firmware reaches it through a gitignored symlink at
`firmware/motor_controller_esp32p4/components/micro_ros_espidf_component`, which
`projects/test_bench/scripts/bootstrap.sh` creates.

Setup:

    cd <umbrella>/robotic_arm_external/test_bench/esp_components
    git clone -b jazzy https://github.com/micro-ROS/micro_ros_espidf_component.git
    cd <repo-root> && ./projects/test_bench/scripts/bootstrap.sh

To expose the repo's custom interfaces (`nema_bench_interfaces`) to micro-ROS,
add the package to the component's libmicroros build (`extra_packages`) and let
`idf.py build` regenerate libmicroros. ESP-IDF downloads the firmware's other
dependencies automatically into `managed_components/` (gitignored).
