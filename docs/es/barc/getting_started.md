> English version: [../../en/barc/getting_started.md](../../en/barc/getting_started.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# Primeros pasos

## Qué es BARC

BARC es el programa que maneja un brazo robótico de 6 grados de libertad, y su
gemelo digital. Una capa de aplicación (modos, movimiento, rutinas,
herramientas, entrada del operador, supervisión y el puerto) se asienta arriba,
y debajo de ella uno de tres puertos llega al brazo: el simulador (Gazebo
Harmonic para la física, MoveIt 2 para la planificación), USB o WiFi. El puerto
se elige en tiempo de ejecución, desde el selector de puerto de la interfaz o a
través de la puerta, y la misma capa de aplicación atiende a los tres. El
sistema son 21 paquetes de ROS 2 sobre ROS 2 Jazzy, más el firmware de las dos
placas del brazo. Cómo se comunican las capas está en
[architecture.md](architecture.md); cada paquete tiene una página en
[../packages/](../packages/barc_utils.md); todo el manual está listado en
[../index.md](../index.md).

## Instalación

En Ubuntu 24.04, o una distribución basada en ella, desde un clon nuevo:

```bash
./projects/barc/scripts/install.sh
```

Revisa la máquina, imprime lo que falta (marcando los pasos que necesitan
`sudo`), pregunta una vez, instala ROS 2 Jazzy y el resto, compila el espacio de
trabajo con `colcon build --symlink-install`, crea la carpeta de datos y pone un
ícono en el escritorio. La primera compilación tarda unos minutos; si se vuelve
a ejecutar, encuentra todo hecho y solo recompila. Sus opciones:

| Opción | Efecto |
|---|---|
| `--check` | Solo revisa e informa; no cambia nada. Termina con código 1 si falta algo. |
| `--yes`, `-y` | No pregunta; el plan se imprime de todos modos. |
| `--arm` | También compila el agente micro-ROS y te agrega al grupo `dialout`, para los puertos USB y WiFi. |
| `--test` | También ejecuta `colcon test` después de compilar. |
| `--no-launcher` | Sin ícono de escritorio. |
| `--help`, `-h` | Imprime el modo de uso. |

En una distribución que no está basada en Ubuntu 24.04 el script ofrece un
distrobox en su lugar. Qué máquinas funcionan, qué hace cada paso y cómo hacerlo
a mano cuando el script se detiene está en [dependencies.md](dependencies.md).

## Primera ejecución: el simulador

```bash
./projects/barc/scripts/launch_barc.sh --port sim
```

![Ventana de BARC con el simulador conectado y el brazo en HOME](../../media/barc_status_es.png)

O haz doble clic en el ícono de BARC, que inicia la interfaz sola, y elige el
simulador en el selector de puerto. El lanzador levanta la capa de aplicación
sin puerto, y luego le pide a `link_manager` que abra el simulador: suben
Gazebo, MoveIt y el controlador del brazo, y el enlace llega a CONNECTED. La
interfaz abre en español salvo que se defina `BARC_LANG=en` en la shell (también
se puede cambiar desde su menú). La terminal del lanzador es la consola del
programa: Ctrl+C en ella, o cerrarla, cierra todo. Desde otra terminal,
`./projects/barc/scripts/stop.sh` lo detiene todo y
`./projects/barc/scripts/launch_barc.sh --status` dice qué está arriba.

El lanzador nunca mata nada: deja corriendo lo que ya está arriba y lo dice
([scripts.md](scripts.md)). El mando se enciende y se apaga mientras el resto
corre, desde el menú Utilidades de la interfaz o con `barc_cmd.sh pad on` y
`barc_cmd.sh pad off` ([terminal.md](terminal.md)). Gazebo corre solo como
servidor; su ventana se abre desde el mismo menú.

Sin pantalla, por ssh:

```bash
./projects/barc/scripts/barc_headless.sh sim
```

inicia el sistema sin interfaz y sin mando, y espera a CONNECTED.
[terminal.md](terminal.md) enumera todos los comandos que se pueden dar después.

Para enseñar y reproducir una rutina véase [routines_guide.md](routines_guide.md);
para montar una herramienta, [tools.md](tools.md).

## Primera ejecución: el brazo real

Los puertos USB y WiFi necesitan el agente micro-ROS y el firmware del brazo.

1. Instala con `./projects/barc/scripts/install.sh --arm`. Compila el agente en
   `~/microros_ws` y te agrega al grupo `dialout`; cierra sesión y vuelve a
   entrar antes de usar USB ([dependencies.md](dependencies.md), sección 7).
2. Graba las dos placas del brazo y calibra el brazo:
   [../firmware/first_flash.md](../firmware/first_flash.md). Las placas se
   describen en [../firmware/overview.md](../firmware/overview.md). El firmware
   habla la versión de contrato 3 de `arm_interfaces`
   ([../packages/arm_interfaces.md](../packages/arm_interfaces.md)); BARC se
   niega a armar un firmware compilado con otra.
3. Inicia BARC con el puerto:

```bash
./projects/barc/scripts/launch_barc.sh --port usb    # the first serial device of a known chip
./projects/barc/scripts/launch_barc.sh --port wifi   # the arm's network, which this machine has to be on
```

Para USB, los chips que BARC conoce y su velocidad en baudios están en
`projects/barc/config/link.env`. Para WiFi, esta máquina tiene que estar en la
red que nombra `ARM_NETWORK` en ese archivo (`ArmNet`, el punto de acceso del
brazo) y tener allí `AGENT_ADDRESS` (`192.168.4.2`); nada busca el brazo. Un
puerto que esta máquina no puede ofrecer es rechazado por `link_manager` con su
razón, y la capa se queda sin puerto. Solo un proceso puede tener el
dispositivo serial o el puerto UDP, así que una herramienta de grabado y BARC
nunca están abiertos sobre el mismo dispositivo al mismo tiempo. La pila del
brazo real y sus registros están en [scripts.md](scripts.md); el armado y lo que
la interfaz le pide al operador están en [architecture.md](architecture.md).

## Dónde viven los datos del operador

Las rutinas enseñadas, la biblioteca de herramientas, los perfiles del mando y
los mundos adicionales son datos del operador, no código, así que viven fuera
del repositorio, en `~/.local/share/barc/` (`$XDG_DATA_HOME/barc` cuando la
sesión lo define; `BARC_DATA_DIR` reemplaza a ambos):

| En la carpeta de datos | La mantiene |
|---|---|
| `routines/` (un YAML por rutina) | `routine_manager` |
| `tools/` (una ficha YAML por herramienta) y `fitted_tool.yaml` (la herramienta montada en la última detención) | `tool_manager` |
| `controller_profiles.yaml`, `NEW_PAD.md` y `NEW_PAD.es.md` | `gamepad_driver` |
| `worlds/` y `models/` | `link_manager` |

`install.sh` ejecuta `projects/barc/scripts/bootstrap.sh`, que crea la carpeta.
Una carpeta creada por primera vez recibe además las rutinas de ejemplo de
`projects/barc/config/examples/routines/`: `ejemplo_rutinas.yaml`,
`stack_cubes.yaml` y `unstack_cubes.yaml`. Se copian solo a una carpeta
`routines/` que todavía no existe, así que nada del operador se sobrescribe
jamás. Ejecutar `bootstrap.sh` es opcional: cada nodo crea lo que necesita la
primera vez que escribe. Todos encuentran la carpeta mediante
`barc_utils.paths.data_path()`, que respeta `BARC_DATA_DIR`
([../packages/barc_utils.md](../packages/barc_utils.md)).
`projects/barc/config/paths.env` es donde una máquina anota esa variable y
`BARC_LANG`; hay que cargarlo con source en la shell que ejecuta el lanzador.
En una máquina que nunca ejecutó BARC, el lanzador monta la herramienta
`ar4_gripper` en el primer inicio; después, se vuelve a montar la herramienta
que estaba montada en la última detención.

La corrección de la base del brazo en X, Y y Z es cero en el repositorio: una
instalación guarda sus valores medidos en esta carpeta, fuera de él.

## Lo que cuesta ejecutarlo

El costo es sobre todo poner marcas de tiempo, no trabajo. Un nodo que se
suscribe al `/clock` del simulador despierta a su frecuencia, y dos frecuencias
fijan la cuenta:

| Fijado en | Valor | Qué alimenta |
|---|---|---|
| `barc_gazebo/worlds/arm_world.sdf`, `max_step_size` | 4 ms | `/clock`, al que se suscribe todo nodo con tiempo simulado |
| `barc_gazebo/config/controllers.yaml`, `update_rate` | 200 Hz | el bucle del `controller_manager`, y con él `/joint_states` |

Subir cualquiera de las dos multiplica la carga de todo nodo con tiempo
simulado. De ahí la regla de este espacio de trabajo: un nodo que no trata
directamente con el simulador no usa su reloj. `barc_motion_controller` y
`barc_tool_manager` son los únicos nodos de aplicación que corren con tiempo
simulado, y solo mientras el puerto del simulador está abierto; el lanzador los
inicia con el reloj de pared y `link_manager` los reinicia con el reloj del
puerto cuando abre o cierra el puerto (`restart_clock_nodes.sh`). Gazebo siempre
inicia sin su ventana, porque la vista 3D ya está dentro de la interfaz. El
brazo real no necesita simulador, así que USB y WiFi corren solo con el reloj de
pared. Para la interfaz se necesita una sesión gráfica con OpenGL funcional; con
un renderizador por software dibuja lento. La cantidad de núcleos que gasta una
máquina dada depende de la máquina; mídela con `top` con el simulador conectado.
