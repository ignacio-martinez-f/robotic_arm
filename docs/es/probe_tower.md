> English version: [../en/probe_tower.md](../en/probe_tower.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# Torre palpadora

La torre palpadora es una ayuda física de calibración para el brazo: tres
interruptores de final de carrera en una cabeza sobre una columna, cada uno tras
un émbolo cuyo disco presiona la punta impresa del brazo. El disco de Z se
presiona desde arriba (hacia -z), el de X desde el costado del brazo (hacia +x) y
el de Y desde la izquierda (hacia -y). La torre se coloca en una de las tres
posiciones de una plantilla, llamadas C, I y D. Su CAD y su generador
(`generar_palpador.py`) están fuera de este repositorio.

Esta página es el manual del proyecto en `projects/probe_tower/`. Los números
medidos de la torre real y los procedimientos que los produjeron están en
[REAL_MEASUREMENTS.md](../../projects/probe_tower/REAL_MEASUREMENTS.md); esta
página no los repite.

Contenido: [Cómo encuentra a BARC](#how-it-meets-barc) ·
[Hardware](#hardware) · [Protocolo serie](#serial-protocol) ·
[El nodo](#the-node) · [Parámetros](#parameters) · [Toques](#touches) ·
[La herramienta de punta](#the-tip-tool) · [Simulación](#simulation) ·
[La rutina](#the-routine-probe_tower_z) ·
[Instalación en BARC](#installing-into-barc) ·
[Pruebas y CI](#tests-and-ci) · [Scripts de consola](#console-scripts) ·
[Límites](#limits)

<a id="how-it-meets-barc"></a>
## Cómo encuentra a BARC

La torre palpadora es un proyecto propio. Los flujos de trabajo de BARC no la
compilan (`.github/workflows/probe_tower.yml` sí). Se encuentra con BARC solo en
dos lugares:

- **Tópicos.** Una rutina de BARC lee los interruptores mediante el encabezado
  `signals:` (`stop_when`, `capture`, `watch`). El nodo palpador escucha las
  capturas que una rutina publica en `/routine_capture` (mensaje
  `barc_interfaces/RoutineCapture`) y anota cada una como un toque.
- **La carpeta de datos de BARC** (`$BARC_DATA_DIR`, si no `$XDG_DATA_HOME/barc`,
  si no `~/.local/share/barc`). El mundo y el modelo de Gazebo, la rutina y la
  herramienta se copian ahí, como los archivos propios de cualquier operador
  (`scripts/install_into_barc.sh`, `make_tip_tool`).

El nodo es un productor de señales. Publica solo tópicos bajo `topic_prefix`
(`/probe` por defecto) y se suscribe a dos entradas: el tópico de etiqueta y el
tópico de captura. No tiene cliente de servicio, cliente de acción ni servidor de
servicio (`probe_node.py`, `touches.py`), así que nada de lo que hace puede armar
el brazo, liberar un paro o cambiar un modo. Un paro por señal perdida es el
`watch` de la rutina (véase [La rutina](#the-routine-probe_tower_z)), no el del
nodo.

Estructura de `projects/probe_tower/`:

| Ruta | Qué |
|---|---|
| `firmware/probe_tower/probe_tower.ino` | el sketch de la placa (Arduino Uno, ESP32-S3, ESP32 clásico) |
| `ros2_ws/src/probe_tower/` | el paquete ROS 2 `probe_tower` (ament_python) |
| `barc_data/` | lo que va a la carpeta de datos de BARC, dispuesto como está allí: `worlds/probe_calibration.sdf`, `models/probe_tower/`, `routines/probe_tower_z.yaml` |
| `scripts/install_into_barc.sh` | copia `barc_data/` a la carpeta de datos de BARC |
| `REAL_MEASUREMENTS.md` | grabar la placa y medir la torre real, con el registro de mediciones |

Módulos del paquete (`ros2_ws/src/probe_tower/probe_tower/`):

| Archivo | Responsabilidad |
|---|---|
| `probe_node.py` | el nodo: parámetros, publicadores, estado compartido, latido, bucle del palpador simulado, `main` |
| `serial_link.py` | `SerialLinkMixin`: abrir y reabrir el puerto, hello, análisis de líneas, conteo de flancos perdidos, de máscara a estado de interruptor |
| `touches.py` | `TouchesMixin`: suscripciones, comparar cada captura con el disco presionado, escribir la fila, publicar el resultado |
| `protocol.py` | el protocolo serie: tramado, suma de verificación, `parse`, `lost_between` |
| `tower.py` | la geometría de la torre (`faces`, `press`) y los interruptores simulados (`SimProbe`) |
| `touch_log.py` | el CSV de toques, la comparación (`compare`), el resumen y `probe_touch_report` |
| `tip_tool.py` | `make_tip_tool`: la herramienta `ar4_gripper_tip` |
| `fake_device.py` | `fake_probe`: una placa de reemplazo en una pseudoterminal |

<a id="hardware"></a>
## Hardware

Un solo sketch sirve para toda placa, elegida al compilar
(`firmware/probe_tower/probe_tower.ino`). Define `BOARD` como `uno`, `esp32s3` o
`esp32`, y detiene la compilación con `#error` en cualquier otra placa.

| | Arduino Uno | ESP32-S3 | ESP32 (clásico) |
|---|---|---|---|
| Pin X / Y / Z | D2 / D3 / D4 | GPIO4 / GPIO5 / GPIO6 | GPIO18 / GPIO19 / GPIO21 |
| VCC de los módulos de interruptor | 5 V | 3V3 (sus pines no toleran 5 V) | 3V3, o 5 V solo en una placa portadora cuya línea SIG mida 3.3 V o menos en reposo (sus pines tampoco toleran 5 V) |
| USB | el USB-serie de la placa, 115200 baudios | USB nativo: fija Tools > USB CDC On Boot: Enabled | su chip USB-serie, 115200 baudios |

Los comandos de compilación y el procedimiento de grabado están en
[REAL_MEASUREMENTS.md](../../projects/probe_tower/REAL_MEASUREMENTS.md)
(sección 1). El sketch no se compila en CI.

Cableado y comportamiento, según el sketch:

- Cada módulo de interruptor tiene un conector XH con VCC, GND y SIG. SIG va al
  pin.
- Todo pin es `INPUT_PULLUP`, así que un interruptor desconectado lee alto.
- El sketch informa niveles, nunca "presionado". Qué nivel significa presionado
  depende del módulo (interruptor cableado NO o NC) y es el parámetro
  `active_level` del nodo, así que un cableado distinto no necesita un sketch
  nuevo.
- El antirrebote es en el flanco de entrada: el primer cambio de una entrada se
  informa de inmediato (el instante que usa la captura de una rutina), y luego esa
  entrada se ignora durante `DEBOUNCE_US` (5000 us, 5 ms).
- La velocidad es 115200 baudios (`BAUD`). El USB nativo del ESP32-S3 la ignora.

La placa propia de la torre es un ESP32 clásico en una placa portadora que
alimenta los módulos con 5 V y señales de 3.3 V; presionado lee bajo en los tres
interruptores (medido el 2026-12-11, `REAL_MEASUREMENTS.md`). Por eso
`config/probe.yaml` y el archivo de lanzamiento usan `active_level: low`.

Para verificar una torre nueva: ejecuta `ros2 topic echo /probe/x`, presiona X a
mano, y fija `active_level` en lo que haga que lea verdadero.

<a id="serial-protocol"></a>
## Protocolo serie

El protocolo es la versión 1 (`VERSION` en `protocol.py` y en el sketch;
`test_protocol.py` lee las cadenas de formato del sketch y la versión). Está
definido en `protocol.py` e implementado por el sketch. Las líneas son ASCII,
terminan en `\n`, y cada una lleva el XOR de los bytes de su cuerpo como dos
dígitos hexadecimales en mayúscula: `<body>*<HH>`.

| Línea, de la placa al anfitrión | Cuándo |
|---|---|
| `BARC-PROBE <version> <board> <inputs>` | al arrancar, y cada vez que la placa recibe `?` |
| `E <seq> <mask> <t_us>` | una entrada cambió (tras el antirrebote) |
| `S <seq> <mask> <t_us>` | el estado, cada `HEARTBEAT_MS` (50 ms) |

- `mask`: el bit i es el nivel crudo de la entrada i (X = 0, Y = 1, Z = 2; 1 =
  alto).
- `seq`: cuenta las líneas `E`, de 0 a 65535 y vuelve a empezar. Un salto entre
  dos líneas `E` significa que se perdieron líneas; el nodo registra cuántas
  (`lost_between`).
- `t_us`: el `micros()` de la placa, pensado solo para intervalos.
- Del anfitrión a la placa: el byte `?` pide de nuevo la línea hello.
- `protocol.parse` lanza `ValueError` ante una línea vacía, una suma de
  verificación ausente o incorrecta, un tipo desconocido, una cantidad de campos
  incorrecta o un campo fuera de rango (`seq` 0..65535, `mask` 0..255, `t_us` >=
  0). El nodo descarta esa línea y registra una advertencia.

<a id="the-node"></a>
## El nodo

El nodo es `probe_node` (nombre de nodo ROS `probe`). Tiene dos modos.

**`mode: serial`.** Lee la placa en `port` con `pyserial`.

- `port` debe darse, y debe empezar con `/dev/serial/by-id/` salvo que
  `allow_any_port` sea verdadero; de lo contrario el nodo sale al iniciar
  (`ProbeNode.__init__`, `BY_ID`). Un nombre `ttyACMn` depende del orden en que se
  conectaron las cosas, y uno de ellos puede ser la propia placa del brazo.
  `allow_any_port` existe para una pseudoterminal (`fake_probe`, pruebas).
- El hilo serie (`SerialLinkMixin._serial_loop`) abre el puerto, y si falla
  publica un estado "waiting for ..." y reintenta cada segundo. Al conectar envía
  `?`, y lo repite cada segundo hasta que llega un hello.
- No se confía en nada antes de un hello de la versión de protocolo del nodo. Un
  hello de otra versión se informa en `/probe/status` y se ignora. Si la cantidad
  `<inputs>` de la placa es menor que la cantidad de nombres de `inputs`, el nodo
  registra un error.
- Toda línea `E` o `S` buena fija los estados de los interruptores (bit de la
  máscara == `active_level` significa presionado) y renueva la edad de los datos.
- Si no llega ninguna línea válida durante tres veces `link_timeout`, la conexión
  se cierra, el estado pasa a desconocido, y el nodo se reconecta por sí solo.

**`mode: simulated`.** Los interruptores se calculan a partir de la pose de la
punta en TF contra los discos de la torre (véase [Simulación](#simulation)). Sin
placa.

### Tópicos

Todos los nombres usan `topic_prefix` (por defecto `/probe`) y los nombres de
`inputs` (por defecto `x`, `y`, `z`).

| Tópico | Tipo | QoS | Dirección |
|---|---|---|---|
| `/probe/<name>` (uno por entrada) | `std_msgs/Bool` | profundidad 10, confiable | publicado; true = presionado |
| `/probe/contact` | `std_msgs/Bool` | profundidad 10, confiable | publicado; cualquier entrada presionada |
| `/probe/ok` | `std_msgs/Bool` | profundidad 10, confiable | publicado; el enlace está vivo y sus datos frescos |
| `/probe/status` | `std_msgs/String` | enclavado (transient local, profundidad 1) | publicado; a qué está conectado, o por qué no |
| `/probe/label` | `std_msgs/String` | profundidad 10 | suscrito; lo que la rutina está tocando |
| `capture_topic` (`/routine_capture`) | `barc_interfaces/RoutineCapture` | profundidad 10 | suscrito; la captura de un movimiento protegido |
| `/probe/touch` | `std_msgs/String` | enclavado (transient local, profundidad 1) | publicado; el último toque, en palabras |
| `/probe/touch_error` | `std_msgs/Float32` | profundidad 10, confiable | publicado; el error del último toque en mm |

Los últimos cuatro existen solo cuando el registro está activo y funcionando
(véase [Toques](#touches)).

### Frecuencias, `ok` e interruptores obsoletos

- En cada cambio de estado el nodo publica los interruptores, `contact` y
  `ok = true` de inmediato.
- Un temporizador de latido a `publish_rate` (20 Hz) los repite mientras los datos
  están frescos, de modo que el timeout `stale` de una rutina vea un nodo muerto.
- Los datos están frescos cuando la última línea de estado buena (o, en modo
  simulado, la última búsqueda TF exitosa) no es más antigua que `link_timeout`
  (0.5 s).
- De lo contrario el latido publica solo `ok = false`. Los interruptores y
  `contact` dejan de publicarse, así que quedan obsoletos. En una rutina una señal
  obsoleta es desconocida, y una comparación con un desconocido es falsa.
- `ok` es por tanto verdadero solo mientras haya un estado conocido y fresco. Es
  falso antes de los primeros datos buenos, tras un enlace perdido, y mientras no
  se haya aceptado un hello.

Un acercamiento protegido debe por tanto vigilar también `ok`: `stop_when` sobre
un interruptor solo nunca dispara si la placa se desconecta a medio camino,
porque el interruptor simplemente deja de llegar. La rutina `probe_tower_z`
declara `ok` con un `stale` de 0.3 s y un `watch` que se detiene con él.

<a id="parameters"></a>
## Parámetros

Todos los parámetros se declaran en `ProbeNode.__init__` y se fijan en
`ros2_ws/src/probe_tower/config/probe.yaml`. El archivo de lanzamiento
`launch/probe.launch.py` carga ese archivo, luego anula cuatro de ellos con
argumentos de lanzamiento (`mode`, `port`, `position`, `active_level`), cuyos
valores por defecto son `serial`, vacío, `C` y `low`.

| Parámetro | `probe.yaml` | Valor de respaldo del código | Significado |
|---|---|---|---|
| `mode` | `serial` | `serial` | `serial` o `simulated`; cualquier otro sale |
| `topic_prefix` | `/probe` | `/probe` | prefijo de todo tópico; se quita una `/` final |
| `inputs` | `["x", "y", "z"]` | igual | nombres de los bits de la máscara 0, 1, 2 ...; de 1 a 8 nombres (entre comillas: rcl lee una `y` sola como booleano) |
| `publish_rate` | 20.0 | igual | latido [Hz] |
| `link_timeout` | 0.5 | igual | [s] sin datos buenos: `ok` falso, interruptores obsoletos |
| `port` | `""` | `""` | la ruta de la placa; vacía en modo serial sale |
| `allow_any_port` | false | false | acepta un puerto fuera de `/dev/serial/by-id/` (solo pty) |
| `baud` | 115200 | igual | velocidad serie |
| `active_level` | `low` | `low` | el nivel que significa presionado: `high` o `low` (medido en la torre: `low`). El código, la configuración y el archivo de lanzamiento dicen todos `low`. Cualquier cosa distinta de `high` cuenta como `low`. |
| `base_frame` | `base_link` | igual | simulado: marco de referencia; la mesa está en z = `table_z_mm` en él |
| `tip_frame` | `tcp` | igual | simulado: el marco del extremo de la punta |
| `sim_rate` | 200.0 | igual | simulado: muestreo de TF [Hz] |
| `position` | `C` | `C` | la posición de la plantilla: `C`, `I` o `D` |
| `tower_xy_mm` | `[0.0]` | `[0.0]` | exactamente dos números `[x, y]` fijan el centro de la torre y anulan `position`; cualquier otra longitud significa sin fijar |
| `table_z_mm` | 0.0 | igual | altura de la mesa en `base_frame` [mm] |
| `disc_radius_mm` | 9.0 | igual | radio de cada disco [mm] |
| `trip_mm`, `release_mm`, `overtravel_mm` | 0.5, 0.3, 1.8 | igual | disparo, liberación y sobrecarrera comunes [mm], usados por todo interruptor que no tenga `switch_<name>` |
| `switch_x`, `switch_y`, `switch_z` | `[0.95, 0.55, 1.18]`, `[1.02, 0.52, 1.15]`, `[0.69, 0.68, 1.41]` | `[0.0]` (sin fijar) | `[trip, release, overtravel]` [mm] de un interruptor; una lista de algo que no sean tres números significa los valores comunes. Un parámetro por cada nombre en `inputs`. |
| `position_C`, `position_I`, `position_D` | `[260.0, 0.0]`, `[220.0, 120.0]`, `[220.0, -120.0]` | los mismos (`tower.POSITIONS`) | el centro de la torre en cada posición, [mm] en el marco del brazo |
| `face_x`, `face_y`, `face_z` | véase abajo | los mismos (`tower.FACES`) | la cara de cada disco liberado |
| `record` | true | true | escribe cada captura como un toque (ambos modos) |
| `record_dir` | `~/.local/share/barc/probe` | igual | carpeta de los archivos de toques; no sigue a `BARC_DATA_DIR` |
| `capture_topic` | `/routine_capture` | igual | tópico de las capturas |

`face_<name>` es `[x, y, z, dx, dy, dz]`: el centro de la cara de contacto del
disco liberado en mm desde el centro de la torre (z desde la mesa), luego la
dirección en que se presiona el disco (normalizada por el código). Los valores
entregados son `face_x: [-39.66, -21.0, 100.0, 1, 0, 0]`,
`face_y: [-5.0, 39.46, 100.0, 0, -1, 0]` y
`face_z: [-21.0, -5.0, 125.2, 0, 0, -1]`. Los ejes son los del brazo: x
alejándose del brazo, y a su izquierda, z hacia arriba. `tower.py` repite las
caras y posiciones entregadas como valores por defecto del código, y
`test_tower.py` mantiene ambos iguales. Una torre distinta es un conjunto
distinto de `face_*` y de posiciones, sin cambios de código.

`SimProbe` exige `0 <= release < trip < overtravel` para cada interruptor y lanza
`ValueError` en caso contrario (por eso la liberación de Z es 0.68 contra un
disparo de 0.69). Los valores medidos detrás de `switch_*` y `face_*` están en
`REAL_MEASUREMENTS.md`.

<a id="touches"></a>
## Toques

Un toque es una captura del movimiento protegido de una rutina (`stop_when` sobre
un tópico del palpador con `capture`), comparada con el punto donde dispara el
disco. La rutina publica en `/routine_capture` la pose del TCP y las juntas en el
instante en que disparó el interruptor. Con `record: true` el nodo maneja cada
captura en `TouchesMixin._on_capture`:

1. **Qué disco.** `touch_log.pressed_face`: si exactamente un interruptor está
   presionado ahora, ese. Si ninguno está presionado ahora, el disco que subió en
   el último segundo, siempre que todas las subidas de ese segundo fueran del
   mismo disco. Varios presionados a la vez, o ninguno conocido, no da disco; la
   fila recibe `face` en `?` y ningún error. Una captura con `hit` falso no recibe
   cara.
2. **La comparación.** `touch_log.compare`: el punto de disparo del disco es el
   centro de la cara liberada movido `trip` a lo largo de la dirección de presión
   (el disparo propio del interruptor, de `switch_<name>` o de `trip_mm`).
   `expected_mm` y `measured_mm` son la coordenada del punto de disparo y la del
   TCP a lo largo de la dirección de presión. `error_mm = measured - expected`:
   positivo significa que el brazo dice haber ido más profundo que donde dispara
   el disco. `across_mm` es la distancia del TCP al eje del disco.
3. **Una fila** en `record_dir/touches_<YYYYMMDD>_<HHMMSS>.csv` (con un sufijo
   `_<n>` si el nombre existe). Un archivo por ejecución del nodo. El archivo
   empieza con líneas de comentario `#` que dicen el modo, la posición y el centro
   de la torre, la z de la mesa, el disparo, la liberación y la sobrecarrera de
   cada interruptor, cada cara, y la definición del error. Luego el encabezado y
   una fila por captura.
4. **Se publica el resultado**: `/probe/touch` (una oración) y, para un toque
   sobre un disco, `/probe/touch_error` (mm).

Registrar necesita `barc_interfaces` con `RoutineCapture`. Sin él el nodo corre y
registra "not recording". También registra un error y no graba cuando no se puede
escribir en `record_dir`.

Columnas del CSV (`touch_log.COLUMNS`): `time`, `routine`, `capture`, `label` (el
último texto recibido en `/probe/label` cuando llegó la captura), `hit`, `face`,
`position` (`C`, `I`, `D` o `xy` cuando se usa `tower_xy_mm`), `x_mm`, `y_mm`,
`z_mm`, `qx`, `qy`, `qz`, `qw` (la pose del TCP en `base_frame`), `expected_mm`,
`measured_mm`, `error_mm`, `across_mm`, `joint_names`, `joints_deg`. Los flotantes
se escriben con 4 decimales, los booleanos como `true` o `false`.

En simulación el error es el sesgo propio del proceso, porque el brazo y la torre
comparten un modelo. En el brazo real suma el error del brazo a lo largo de la
dirección y dónde está realmente la torre. Véase `REAL_MEASUREMENTS.md` para los
valores registrados.

### `probe_touch_report`

```bash
ros2 run probe_tower probe_touch_report                     # the newest file in --dir
ros2 run probe_tower probe_touch_report FILE.csv [FILE2.csv ...]
ros2 run probe_tower probe_touch_report --dir ~/.local/share/barc/probe
```

Imprime los nombres de archivo, la cantidad de capturas y cuántas no tuvieron
contacto, luego una tabla de `error_mm` por (posición, disco, lugar, captura) con
`n`, `mean`, `spread` (máximo menos mínimo) y `std` (desviación estándar
muestral). El lugar es la etiqueta sin su `pass N` final (`touch_log.place`), así
que las pasadas sobre un mismo lugar se suman; las capturas rápida y lenta de un
toque doble quedan separadas porque el nombre de la captura está en la clave. Solo
se cuentan las capturas con contacto y con error. Sin archivo imprime
`no touches file` y sale con 1.

<a id="the-tip-tool"></a>
## La herramienta de punta

`make_tip_tool` (`tip_tool.py`) hace la herramienta `ar4_gripper_tip` en la
biblioteca de herramientas de BARC: el `ar4_gripper` de la biblioteca sosteniendo
la punta de la torre palpadora, con el TCP en el extremo de la bola de la punta.

```bash
ros2 run probe_tower make_tip_tool                    # TIP_LEN_MM
ros2 run probe_tower make_tip_tool --tip-mm 31.8      # a measured value
```

Opciones: `--tip-mm` (por defecto `TIP_LEN_MM`), `--library` (por defecto
`$BARC_TOOL_LIBRARY`, si no `~/.local/share/barc/tools`), `--gripper`
(`ar4_gripper`), `--name` (`ar4_gripper_tip`). Imprime las rutas escritas y sale
con 1 y un mensaje ante un problema.

Necesita la ficha de la pinza de la biblioteca `<gripper>.yaml` (con un
`model.urdf`) y ese URDF. Escribe, en la biblioteca:

- `ar4_gripper_tip.yaml`: la ficha de la pinza con sus comentarios, la x del TCP
  desplazada `tip_mm`, la masa de la punta (`TIP_MASS_KG`, 0.004 kg) sumada, la
  ruta del modelo cambiada, la primera `description` reemplazada, el valor por
  defecto de la entrada `arg` de la ficha fijado en 10 (el bloque de la punta es
  de 10 mm) y `initial` comentado (abrir al montar dejaría caer la punta). Rechaza
  una pinza cuyo `mount.rpy_deg` no sea cero.
- `ar4_gripper_tip/ar4_gripper_tip.urdf`: el URDF de la pinza con sus mallas
  relativas apuntando a `../ar4_gripper/`, más la punta fija en el TCP de la
  pinza, a lo largo de +x.
- `ar4_gripper_tip/meshes/probe_tip.stl`: copiado de `meshes/probe_tip.stl` del
  paquete.

Una ficha o URDF que ya esté ahí se copia primero a `<file>.<YYYYMMDD>.bak` (se
agrega `_<n>` si existe); la malla se sobrescribe sin copia de respaldo. La
longitud de la punta debe estar entre 10 y 80 mm.

`TIP_LEN_MM` es 31.8 mm: la cara de la brida hasta el extremo de la bola, 88.0 mm
medidos en el brazo el 2026-12-14, menos el TCP de la pinza, 56.2 mm (`tcp_mm` en
el `ar4_gripper.yaml` de la biblioteca). El método y el registro están en
`REAL_MEASUREMENTS.md`, sección 6. Si se recalibra la pinza, ejecuta la
herramienta de nuevo y móntala como cualquier herramienta.

<a id="simulation"></a>
## Simulación

**Los interruptores.** En `mode: simulated` el nodo lee la transformada de
`base_frame` a `tip_frame` a `sim_rate` y entrega el punto de la punta a
`tower.SimProbe`. Para cada disco:

- Un disco está presionado cuando la punta está dentro de su radio
  (`disc_radius_mm`, medido desde el eje del disco) y lo ha empujado al menos
  `trip` a lo largo de su dirección de presión.
- Se libera cuando la profundidad cae a `release` o menos, o la punta deja el
  disco (histéresis, como la tiene la palanca real).
- Pasado `overtravel` (dentro del radio) el disco real chocaría con la brida de la
  cabeza: el nodo registra un error una vez por entrada. El brazo nunca debe ir
  ahí.

`tip_frame` debe ser el extremo de la punta sostenida por la pinza, que es lo que
provee la herramienta `ar4_gripper_tip`. Si no se puede buscar la transformada, no
se actualiza nada, y `ok` pasa a falso cuando pasa `link_timeout`.

**En Gazebo.**

- El modelo `barc_data/models/probe_tower/` tiene las mallas del CAD (escaladas de
  mm a m). Es estático. El pie, la columna y la cabeza colisionan como cajas; los
  discos son solo visuales, porque un disco con colisión empujaría de vuelta a la
  punta la fracción de milímetro que pasa de la cara para disparar el
  interruptor.
- El mundo `barc_data/worlds/probe_calibration.sdf` es el mundo del brazo con la
  torre incluida en la posición C (pose x 0.26 m, y 0).
- Una vez instalados ambos, inicia BARC con
  `projects/barc/scripts/launch_barc.sh --port sim:probe_calibration.sdf`, con el
  nodo en `mode:=simulated position:=C`.
- Los interruptores son los del nodo, calculados a partir de TF, no los de Gazebo.
  El nodo prueba la punta contra las caras donde se le dice que está la torre, no
  donde la tiene Gazebo. Para I o D, edita la pose del include e inicia el nodo
  con la misma `position`.

<a id="the-routine-probe_tower_z"></a>
## La rutina `probe_tower_z`

`barc_data/routines/probe_tower_z.yaml` es una rutina de BARC (en la biblioteca de
rutinas de BARC una vez instalada). Toca el disco de Z con la torre en C, en cinco
lugares del disco, un toque doble en cada uno, tres pasadas. Necesita la
herramienta `ar4_gripper_tip` montada con la punta en las mordazas, y el nodo
palpador en marcha. Cómo se escribe una rutina de BARC:
[`barc/routines_guide.md`](barc/routines_guide.md).

Señales (cada suscripción con `stale: 0.3` s): `ok` (`/probe/ok`), `contact`
(`/probe/contact`), `disc_z` (`/probe/z`); `label` se publica en `/probe/label`.
La escala de velocidad y aceleración propia de la rutina es 0.2.

**Inicio.** La rutina espera hasta 3 s un `ok` conocido y verdadero, y falla con
"no /probe/ok" en caso contrario. Luego fija `heard` en verdadero y va a la
posición de juntas `ready` `[0.0, 0.3, 0.3, 0.0, -1.3, 0.0]`.

**Por lugar** (la subrutina `touch_z`, llamada para el centro y para +x, -x, +y,
-y a 4 mm, con etiquetas como `C z centre pass 1` y `C z +x4 pass 2`):

1. Un movimiento PTP a `approach` (z 137.2 mm, 12 mm sobre el disco liberado)
   sobre el lugar, con un `dwell_time` de 2 s.
2. Espera hasta 2 s a que `ok` sea verdadero y `contact` conocido y falso; falla
   con "the probe is silent, or a disc is pressed before touching" en caso
   contrario.
3. Publica la etiqueta.
4. El primer toque (rápido): `move_by` hacia abajo hasta `floor_z` con escala de
   velocidad 0.01, `stop_when: disc_z`, `capture: first`. Falla si no hubo
   contacto, y falla si la z de la captura difiere de `trip_z` en más de 2 mm.
5. Retrocede 2 mm hacia arriba con escala 0.05 (velocidad y aceleración).
6. El segundo toque (lento), el que se mide: el mismo descenso con escala de
   velocidad 0.005, `capture: touch`. Falla si no hubo contacto.
7. Retrocede 10 mm hacia arriba a 0.05 y devuelve la z del toque.

Luego va a la misma posición de juntas que `ready`.

**Límites de seguridad, tal como están escritos en la rutina:**

- **Piso.** Ambos toques descienden `floor_z - tcp.z`, así que terminan en
  `floor_z` como más bajo: 124.0 mm, que es 1.2 mm bajo el disco de Z liberado
  (125.2 mm) y antes de la sobrecarrera de Z (sobrecarrera de `switch_z` 1.41 mm).
  El disparo de Z está en `trip_z` 124.51 mm (0.69 mm adentro).
  `test_the_configured_switches_leave_room` verifica que la profundidad del piso,
  1.2 mm, quede entre el disparo y la sobrecarrera de Z.
- **Watch sobre `ok`.** El `watch` de la rutina es `heard and not ok` con `do:
  [stop]`. `heard` es falso hasta que llega el primer `ok`, porque antes de eso
  toda señal es desconocida y `not ok` de un desconocido es verdadero, lo que
  detendría la rutina al inicio.
- **La verificación de 2 mm.** Tras el primer toque, si la z capturada está a más
  de 2 mm de `trip_z`, la rutina falla ("Z tripped more than 2 mm from where it
  should"): la torre no está donde la rutina cree.
- **Los fallos de contacto fallan.** Un primer o segundo toque que no hace
  contacto hace fallar la rutina.

Con la torre en I o D, o medida en otro lugar, cambia `cx` y `cy` (y la `C` de las
etiquetas).

Los resultados registrados de esta rutina en el brazo real y en Gazebo están en
`REAL_MEASUREMENTS.md`.

<a id="installing-into-barc"></a>
## Instalación en BARC

Compila el paquete encima del espacio de trabajo de BARC, porque el nodo necesita
`barc_interfaces/RoutineCapture`:

```bash
source projects/barc/ros2_ws/install/setup.bash
cd projects/probe_tower/ros2_ws && colcon build && source install/setup.bash
../scripts/install_into_barc.sh           # world, model and routine
ros2 run probe_tower make_tip_tool        # the tool ar4_gripper_tip
```

`scripts/install_into_barc.sh [--dry-run]` copia todo archivo bajo
`barc_data/worlds`, `barc_data/models` y `barc_data/routines` a la misma ruta
relativa en la carpeta de datos (`$BARC_DATA_DIR`, si no
`${XDG_DATA_HOME:-$HOME/.local/share}/barc`). Un archivo idéntico se informa como
`same` y se deja; un archivo que difiere se conserva primero como
`<file>.<YYYYMMDD>.bak`. `--dry-run` solo imprime lo que copiaría. Ejecútalo de
nuevo tras cambiar cualquier cosa en `barc_data/`.

Ejecuta el nodo (el archivo de configuración lo carga el archivo de lanzamiento,
no `ros2 run`):

```bash
ls /dev/serial/by-id/                      # the board's stable name
ros2 launch probe_tower probe.launch.py port:=/dev/serial/by-id/usb-...
ros2 launch probe_tower probe.launch.py mode:=simulated position:=I
```

Sin hardware:

```bash
ros2 run probe_tower fake_probe            # prints a pty's path
ros2 run probe_tower probe_node --ros-args -p port:=<that path> -p allow_any_port:=true
```

La placa falsa recibe en su entrada `x 1`, `z 0`, `garbage` (una línea con mala
suma de verificación, que el nodo debe descartar) y `quit`. Sus entradas empiezan
altas. Iniciado así, el nodo usa sus valores por defecto del código
(`active_level` `low`), así que `x 0` presiona X, igual que con el archivo de
lanzamiento.

<a id="tests-and-ci"></a>
## Pruebas y CI

`colcon test` en `ros2_ws` ejecuta `test/`:

| Archivo | Qué |
|---|---|
| `test_protocol.py` | tramado y suma de verificación, líneas malas, el giro de `seq`, y que las cadenas de formato y la versión del sketch coincidan con `protocol.py` |
| `test_tower.py` | las caras coinciden con la plantilla, profundidad de presión, histéresis de disparo/liberación, ajustes malos, `probe.yaml` repite los valores por defecto del código, rcl lee el yaml, números por interruptor, la profundidad de piso configurada queda entre el disparo y la sobrecarrera de Z |
| `test_touch_log.py` | la comparación a lo largo de la dirección de presión, `pressed_face`, `place`, el archivo y su resumen |
| `test_tip_tool.py` | la ficha y el modelo hechos, una copia de respaldo en la segunda ejecución, rechazos |
| `test_node.py` | el nodo de punta a punta: se rechaza un puerto `ttyACM` o vacío; modo serial contra la placa falsa en una pty (conexión, flancos, basura descartada, una placa callada hace `ok` falso); activo en bajo; modo simulado contra un TF; una captura registrada en un archivo; los hilos terminan |
| `test_flake8.py` | flake8 con `--select F,E9` sobre el paquete |

Las pruebas del nodo usan una pseudoterminal y nunca abren un puerto serie real.

El CI es `.github/workflows/probe_tower.yml`: en push y pull request que toquen
`projects/probe_tower/**`, `barc_interfaces` o el flujo de trabajo, y en
ejecución manual. Corre en `ros:jazzy-ros-base` sobre Ubuntu 24.04, instala las
dependencias con `rosdep`, compila `barc_interfaces` y `probe_tower` con
`colcon build`, y ejecuta `colcon test` para `probe_tower`. El sketch no se
compila en CI.

<a id="console-scripts"></a>
## Scripts de consola

Cuatro puntos de entrada en `setup.py`, instalados para que `ros2 run probe_tower <name>`
los encuentre:

| Nombre | Función | Qué |
|---|---|---|
| `probe_node` | `probe_node:main` | el nodo |
| `fake_probe` | `fake_device:main` | una placa de reemplazo en una pty |
| `make_tip_tool` | `tip_tool:main` | la herramienta `ar4_gripper_tip` |
| `probe_touch_report` | `touch_log:report_main` | el resumen de los toques |

<a id="limits"></a>
## Límites

- La única rutina de toque es `probe_tower_z` (disco de Z, torre en C).
- Este paquete registra y resume toques. No los convierte en correcciones del
  brazo. El estudio para el que se construyó la torre está en pausa, sin
  terminar: los toques tomados en el brazo real están en
  `projects/probe_tower/REAL_MEASUREMENTS.md` tal como se registraron.
- Los interruptores simulados usan la geometría de la torre de `config/probe.yaml`;
  son tan buenos como esos números.
