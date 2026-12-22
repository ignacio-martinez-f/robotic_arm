> English version: [../../en/barc/not_done.md](../../en/barc/not_done.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# Lo que BARC no hace

Esta página enumera lo que el programa no hace hoy y le importa a un lector.
Cada punto es un hecho sobre el programa actual, no una promesa. La página del
área dice lo que el programa sí hace.

## Operación

- La pestaña Movimiento no tiene meta de arco. PTP y LIN funcionan; la opción
  CIRC y sus campos están deshabilitados. Véase [barc_gui](../packages/barc_gui.md).
- El mando Xbox por USB (driver `xpad`) no tiene distribución propia. Lo atiende
  la distribución `glap` por defecto. El mando Xbox por Bluetooth tiene la suya.
  Véase [barc_gamepad_driver](../packages/barc_gamepad_driver.md).
- BARC no puede saber qué herramienta hay en el brazo. Toma la palabra del
  operador en la confirmación del montaje. Véase [tools.md](tools.md).

## Rutinas

- La pantalla no edita una rutina que tiene pasos de lógica. Enseñar dentro de
  ella, editar sus puntos por índice y declarar su herramienta se rechazan; una
  rutina así se escribe en su archivo. Véase
  [routines_guide.md](routines_guide.md).
- El lenguaje no tiene listas, ni `elif`, ni subrutinas guardadas en otro
  archivo, ni un paso que ejecute otra rutina completa
  (`call: {routine: name}`).
- No hay manera de adaptar una rutina a otra herramienta. Una copia con un
  `tool:` distinto no se vuelve a verificar contra la punta de la nueva
  herramienta.

## Herramientas

- Una acción no puede cerrar un lazo entre un sensor y el movimiento del brazo
  (control de fuerza, seguir lo que ve una cámara). Las acciones son pasos
  discretos.
- Nada procesa un flujo continuo. La pestaña Herramienta muestra que está ahí.
- Los sensores en un bus (I2C, SPI, UART) no tienen driver en el firmware.
- Las herramientas no se cambian automáticamente. Se monta una herramienta a la
  vez.

Véase [tools.md](tools.md).

## Brazo real y firmware

- El brazo real no se maneja mediante ros2_control. `barc_arm_control` es un
  servidor `FollowJointTrajectory` propio que transmite bloques de trayectoria
  al firmware; el simulador usa `gz_ros2_control`, así que los dos lados toman
  caminos distintos. Véanse [architecture.md](architecture.md) y
  [barc_arm_control](../packages/barc_arm_control.md).
- Los toques de la torre palpadora se registran y se resumen, pero nada los
  convierte en correcciones del brazo. La única rutina de toque es
  `probe_tower_z`. El estudio para el que se construyó la torre está en pausa,
  sin terminar. Véase [torre palpadora](../probe_tower.md).
- El límite guardado en la placa para la aceleración de J2 es 0.25 rad/s^2,
  dejado por la calibración del 2026-12-09
  ([el registro](../../../projects/barc/firmware/calibration/2026-12-08.md)).
  El brazo trabaja con 0.35 rad/s^2, la cifra del planificador: falta fijar la
  de la placa en ese valor, desde su consola.
- Cuando `arm_control` se arranca de nuevo mientras la placa sigue corriendo
  con los drivers encendidos, un primer "drives off" (DISABLE) lo ignora el
  firmware: sale con el `seq` 0 con que arranca el nodo, menor que el último que
  tomó la placa. Los drivers siguen encendidos, y `/arm_readiness` los muestra
  encendidos mientras BARC dice DISABLED. ENABLE y luego DISABLE lo despejan.
  Véase [barc_arm_control](../packages/barc_arm_control.md), *Límites
  conocidos*.

## Simulador

- Un cambio de herramienta en Gazebo quita el brazo y lo vuelve a generar con la
  nueva herramienta incorporada. Las herramientas no son modelos separados
  sujetos por una junta desmontable, así que no hay un soporte donde dejar una
  herramienta. Véase [barc_gazebo](../packages/barc_gazebo.md).
- `reset_world` no sigue una pose relativa a un marco dentro de un modelo
  (`table::top`), `<placement_frame>`, ni anulaciones dentro de un `<include>`
  distintas de nombre, pose y static. Ese objeto se reporta o se crea tal como
  lo tiene su propio archivo.
- En reposo el simulador cuesta cerca del 80 % de un núcleo para `gz sim` y entre
  87 y 95 % para cada nodo con tiempo simulado, porque `/clock` corre a la
  frecuencia de la física (500 Hz con el paso de 2 ms). `/clock` no se publica
  a una frecuencia menor que la de la física.
- Cuando el planificador se relanza para tomar la herramienta montada,
  `move_group` a veces muere al arrancar (código de salida -11). El planificador
  no responde entonces dentro de 60 s y la capa pasa a ALARM diciendo que el
  planificador no tomó la herramienta montada. Detener el stack y volver a
  iniciarlo lo resuelve. Se vio en un arranque de cada tres sobre una carpeta de
  datos nueva con una herramienta ya montada.

## Instalación

- No hay una imagen de contenedor (Docker o devcontainer).
- El sistema se inicia con los scripts de `scripts/`. No existe un paquete
  `barc_bringup` con archivos de lanzamiento de `ros2 launch`. Véanse
  [getting_started.md](getting_started.md) y [scripts.md](scripts.md).
