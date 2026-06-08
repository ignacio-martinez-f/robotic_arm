# External dependencies

Third-party code is NOT stored here — only how to obtain it.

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

## micro-ROS component for ESP-IDF

The ESP32 firmware uses `micro_ros_espidf_component` inside `firmware/motor_controller_esp32p4/components/`.
It is third-party code and is NOT vendored (in the original repo it was a symlink to a
local machine path).

To build, clone the component into `components/`:

    cd projects/test_bench/firmware/motor_controller_esp32p4/components
    git clone -b jazzy https://github.com/micro-ROS/micro_ros_espidf_component.git

(The firmware's other dependencies are handled by ESP-IDF via `idf_component.yml`
 and downloaded automatically into `managed_components/`, which is also gitignored.)
