# Manual

El manual en inglés está en [`../en/`](../en/), archivo por archivo.

## BARC

- [getting_started.md](barc/getting_started.md): ¿qué es BARC, y cómo lo instalo y lo ejecuto por primera vez?
- [dependencies.md](barc/dependencies.md): ¿cómo lo instalo a mano, y de qué depende?
- [architecture.md](barc/architecture.md): ¿cómo se organizan las capas y los nodos, y cómo se comunican?
- [routines_guide.md](barc/routines_guide.md): ¿cómo escribo una rutina, y qué permite el lenguaje?
- [terminal.md](barc/terminal.md): ¿cómo ejecuto BARC sin pantalla, y qué comandos acepta?
- [scripts.md](barc/scripts.md): ¿qué hace cada script, y cómo se comporta el lanzador?
- [tools.md](barc/tools.md): ¿cómo describo una herramienta, y qué puede manejar BARC?
- [base_correction.md](barc/base_correction.md): ¿cómo le digo a BARC dónde está realmente la base de este brazo?
- [not_done.md](barc/not_done.md): ¿qué no hace BARC hoy?

## Paquetes

- [arm_interfaces.md](packages/arm_interfaces.md): ¿qué se dicen el host y el firmware del brazo?
- [barc_arm_control.md](packages/barc_arm_control.md): ¿cómo llega una trayectoria al brazo real?
- [barc_description.md](packages/barc_description.md): ¿cuál es el modelo del brazo, compartido por el simulador y el brazo real?
- [barc_gamepad_driver.md](packages/barc_gamepad_driver.md): ¿qué hace cada control del mando?
- [barc_gazebo.md](packages/barc_gazebo.md): ¿cómo funciona el simulador?
- [barc_gui.md](packages/barc_gui.md): ¿qué muestra y qué envía la ventana del operador?
- [barc_input_router.md](packages/barc_input_router.md): ¿cómo se convierte una orden del operador en una acción del sistema?
- [barc_interfaces.md](packages/barc_interfaces.md): ¿qué mensajes, servicios y acciones hablan los nodos?
- [barc_link_manager.md](packages/barc_link_manager.md): ¿por qué puerto se llega al brazo, y en qué fase está?
- [barc_mode_manager.md](packages/barc_mode_manager.md): ¿qué está haciendo el sistema, y qué aceptará?
- [barc_motion_controller.md](packages/barc_motion_controller.md): ¿quién mueve el brazo, y cómo se reproducen las rutinas?
- [barc_moveit_config.md](packages/barc_moveit_config.md): ¿cómo está configurado MoveIt para el brazo?
- [barc_routine_logic.md](packages/barc_routine_logic.md): ¿cómo se analizan y se compilan las expresiones y los pasos de lógica?
- [barc_routine_manager.md](packages/barc_routine_manager.md): ¿cómo se guardan, se sirven y se editan las rutinas?
- [barc_signal_examples.md](packages/barc_signal_examples.md): ¿qué productores de señales de ejemplo existen para las rutinas?
- [barc_system_watchdog.md](packages/barc_system_watchdog.md): ¿quién vigila los nodos y hace de puente del paro de emergencia del brazo?
- [barc_tool_examples.md](packages/barc_tool_examples.md): ¿de qué herramientas externas puedo copiar?
- [barc_tool_manager.md](packages/barc_tool_manager.md): ¿quién es dueño de la biblioteca de herramientas y de la herramienta montada?
- [barc_tool_sdk.md](packages/barc_tool_sdk.md): ¿cómo escribo el nodo de una herramienta externa?
- [barc_translator.md](packages/barc_translator.md): ¿cómo se traducen los mensajes del sistema?
- [barc_utils.md](packages/barc_utils.md): ¿qué comparten todos los nodos?

## Firmware

- [overview.md](firmware/overview.md): ¿qué corre en las dos placas del brazo, y cómo se compila y se prueba?
- [central.md](firmware/central.md): ¿qué hace el firmware de PCB-Central?
- [node.md](firmware/node.md): ¿qué hace el firmware de PCB-Nodo?
- [can_protocol.md](firmware/can_protocol.md): ¿qué tramas pasan entre las dos placas?
- [first_flash.md](firmware/first_flash.md): ¿cómo grabo las placas y calibro el brazo?

## Banco de pruebas

- [index.md](test_bench/index.md): ¿qué es el banco de pruebas?
- [firmware.md](test_bench/firmware.md): ¿qué corren las dos placas del banco de pruebas?
- [ros.md](test_bench/ros.md): ¿qué hay en el espacio de trabajo de ROS 2 del banco de pruebas?

## Torre palpadora

- [probe_tower.md](probe_tower.md): ¿cómo calibra físicamente la torre palpadora al brazo?

## Estudio en MATLAB

- [matlab_sizing.md](matlab_sizing.md): ¿cómo se dimensionaron los motores, los reductores y las correas?

## Convenciones y repositorio

- [convenciones.md](convenciones.md): ¿qué reglas siguen el código, los comentarios y las carpetas?
- [repository.md](repository.md): ¿cómo clono el repositorio, o tomo un proyecto solo?
