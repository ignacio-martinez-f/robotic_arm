# Dependencias externas

Aqui NO se guarda codigo de terceros, solo como obtenerlo.

## Agente micro-ROS

El agente es el puente entre el control ROS2 y el microcontrolador.
Es codigo de terceros (micro-ROS / eProsima), no se versiona en este repo.

### Opcion A — Docker (sin compilar nada)
    docker run -it --rm --net=host microros/micro-ros-agent:jazzy \
        serial --dev /dev/ttyUSB0 -b 921600

### Opcion B — Compilar con micro_ros_setup
    mkdir -p ~/microros_ws/src && cd ~/microros_ws
    git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
    rosdep update && rosdep install --from-paths src --ignore-src -y
    colcon build
    source install/local_setup.bash
    ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600

## Componente micro-ROS para ESP-IDF

El firmware ESP32 usa `micro_ros_espidf_component` dentro de `firmware/esp32/components/`.
Es codigo de terceros y NO se versiona (en el repo original era un symlink a una ruta local).

Para compilar, clonar el componente dentro de `components/`:

    cd proyectos/banco_pruebas/firmware/esp32/components
    git clone -b jazzy https://github.com/micro-ROS/micro_ros_espidf_component.git

(Las demas dependencias del firmware las maneja ESP-IDF via `idf_component.yml`
 y se descargan solas a `managed_components/`, que tambien esta en .gitignore.)
