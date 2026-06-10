# External dependencies

Third-party code and out-of-git runtime state are NOT stored here — only how to
obtain or create them.

## Project layout & bootstrap

The repo lives under a project umbrella, next to its out-of-git "external" tree:

    <umbrella>/robotic_arm/            # this repo
    <umbrella>/robotic_arm_external/   # runtime state + the ESP-IDF component

After cloning, create that tree and wire the firmware symlink with one command:

    ./scripts/bootstrap.sh

The shared third-party infra below (agent, ESP-IDF, Pico SDK) stays system-wide
and is only referenced via `config/*/paths.env` — bootstrap reports it but does
not install it.

## micro-ROS agent

The agent is the bridge between ROS2 control and the microcontroller.
It is third-party code (micro-ROS / eProsima) and is not vendored in this repo.

### Option A — Docker (no build required)
    docker run -it --rm --net=host microros/micro-ros-agent:jazzy \
        serial --dev /dev/ttyUSB0 -b 921600

### Option B — Build with micro_ros_setup
    mkdir -p ~/microros_ws/src && cd ~/microros_ws
    git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
    rosdep update && rosdep install --from-paths src --ignore-src -y
    colcon build
    source install/local_setup.bash
    ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600

Point `MICROROS_WS` in `config/common/paths.env` at the workspace you built.

## micro-ROS component for ESP-IDF

The ESP32-P4 firmware uses `micro_ros_espidf_component`. It is third-party code,
NOT vendored, and lives OUTSIDE the repo in the external tree:

    <umbrella>/robotic_arm_external/test_bench/esp_components/

The firmware reaches it through a gitignored symlink at
`projects/test_bench/firmware/motor_controller_esp32p4/components/micro_ros_espidf_component`,
which `scripts/bootstrap.sh` creates.

Setup:

    # clone the component into the external tree
    cd <umbrella>/robotic_arm_external/test_bench/esp_components
    git clone -b jazzy https://github.com/micro-ROS/micro_ros_espidf_component.git

    # wire the symlink (and create the external tree if needed)
    cd <umbrella>/robotic_arm && ./scripts/bootstrap.sh

To expose the repo's custom interfaces (`nema_bench_interfaces`) to micro-ROS,
add the package to the component's libmicroros build (`extra_packages`) and let
`idf.py build` regenerate libmicroros. ESP-IDF downloads the firmware's other
dependencies automatically into `managed_components/` (gitignored).
