# tests

Scripts que se corren contra el simulador vivo. No son tests unitarios: levantan
nada, no simulan nada y no valen sin Gazebo y la capa de aplicacion en marcha.

Estan aqui, y no en `/tmp`, porque ya se perdieron una vez cuando arthos-ix se
reinicio a mitad de sesion.

```bash
bash ~/.arm_helpers/sim.sh &     # Gazebo + move_group
bash ~/.arm_helpers/app.sh &     # los cuatro nodos de aplicacion

source /opt/ros/jazzy/setup.bash
source ~/tesis_robotic_arm/robotic_arm/projects/simulator/ros2_ws/install/setup.bash
python3 tests/test_states.py
python3 tests/test_pause.py
```

## `test_states.py`

El modelo de estados invertido: se pide el trabajo, el estado sigue.

Comprueba que IDLE es el estado base con todo permitido, que `set_mode(MOVE)` se
rechaza explicando como entrar de verdad, que TEACH si se pide y prohibe rutas,
que un jog entra en JOG y vuelve solo, y que una meta pasa por MOVE y termina en
IDLE.

Lo que de verdad mide el caso del jog **no es que entre en JOG**, sino que una
rafaga de doce incrementos produzca `IDLE -> JOG -> IDLE` y no veinticuatro
transiciones. Ese es el sintoma que delataria un `jog_idle_timeout` mal puesto.

## `test_pause.py`

Pausa y parada, y sobre todo **como frena**.

Muestrea `/joint_states` de forma continua e imprime el perfil de velocidad
posterior a la pulsacion. Una rampa buena decae de forma monotona hasta cero;
un corte seco cae a cero de golpe, y una rampa mal anclada cae a cero **y vuelve
a subir**, que es exactamente el fallo que tuvo esto antes de `brake_lead`.

Pausa a 0.25 rad/s a proposito: con el brazo arrancando a 0.05 rad/s el tiempo
de frenado cae al minimo y el perfil no distingue una implementacion correcta de
una rota.

## `test_estop.py`

El paro de emergencia, que sigue **ISO 13850**: dos fuentes, un enclave, y el
enclave sobrevive a su fuente.

Comprueba que un ESTOP por software detiene el brazo a media trayectoria (el
hueco que existia: antes no surtia efecto hasta que la meta terminaba sola), que
`rearm` se NIEGA mientras el boton fisico esta pulsado, y que soltar el boton
**no** rearranca la maquina: hace falta rearmar aparte.

El boton fisico se simula publicando en `/estop_button`, que es exactamente lo
que hara `system_watchdog` cuando exista. Lo unico que no se prueba de verdad es
la desenergizacion de los drivers, que vive en el firmware.

## `test_input.py`

El mando: armado, perfiles contextuales, jog y arbitraje.

**No hace falta un mando fisico**: se publica `/joy` directamente, que es lo
mismo que hace `joy_node`. Lo unico que no se puede probar asi es la ergonomia,
que se decide con el mando en la mano.

Lanza `input_router` con `disarm_timeout:=6.0` para poder ver el desarme
automatico sin esperar treinta segundos:

```bash
ros2 run input_router input_router --ros-args -p disarm_timeout:=6.0 &
python3 tests/test_input.py
```

Comprueba que desarmado no mueve nada, que armar **no** cambia el estado del
brazo, que el eje X invertido de este mando sale corregido, que un gatillo sin
tocar no genera Z, que el perfil sigue al estado, y que el paro funciona con el
mando **desarmado**.

Fijate en la comprobacion del punto guardado: pregunta a `route_manager` si el
punto existe, en vez de fiarse de la respuesta de `ui_action`. Esa respuesta
solo dice que la peticion salio, y la primera version del test daba OK con la
ruta sin crear siquiera.

## Problemas conocidos

**`route_manager` se traba con el tiempo.** Tras un rato de uso deja de atender
servicios: el proceso sigue vivo y consumiendo CPU, pero `list_routes` y
`save_waypoint` no responden nunca. Recien arrancado funciona.

No esta diagnosticado. Descartado: no es el `MultiThreadedExecutor` ni el
`ReentrantCallbackGroup` (un nodo vacio con ambos se queda a 0 %), y un nodo
minimo con `use_sim_time` mas suscripcion a `/joint_states` aguanto 90 s sin
sintomas. `motion_controller` se colgo del mismo modo antes, por una causa
distinta y ya arreglada (`spin_until_future_complete` en un hilo trabajador),
asi que el patron puede repetirse por mas de un motivo.

Mientras tanto: si una prueba falla de forma rara, **reinicia la capa de
aplicacion antes de buscar el fallo en otro sitio**.

```bash
bash ~/.arm_helpers/stopapp.sh && bash ~/.arm_helpers/app.sh &
```

## `cpu_now.sh`

Consumo **instantaneo** de los nodos de aplicacion, por delta de `/proc` sobre
cinco segundos.

Existe porque `ps -o %cpu` da el promedio de toda la vida del proceso, no el
instantaneo, y con esa metrica un nodo que gira al 100 % desde hace un minuto se
lee igual que uno que solo trabajo al arrancar. Toda la investigacion de por que
arthos-ix se caia dependio de medirlo bien.

Referencia con `/clock` a 250 Hz y `/joint_states` a 200 Hz, en reposo:

```
mode_manager       0 %      (no usa tiempo simulado)
tool_manager      40 %
route_manager     50 %
motion_controller 40 %
```

Si estas cifras se disparan, mira primero `ros2 topic hz /clock`.
