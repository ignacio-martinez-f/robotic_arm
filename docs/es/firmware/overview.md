> English version: [../../en/firmware/overview.md](../../en/firmware/overview.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# El firmware del brazo

El brazo real tiene dos placas, y cada una corre un firmware que se escribe, se
compila y se prueba en este repositorio, en
[`projects/barc/firmware/`](../../../projects/barc/firmware/):

| | PCB-Central | PCB-Nodo |
|---|---|---|
| MCU | ESP32-P4 (WiFi a través del ESP32-C6 de la placa); el puente USB-serial CH343 en UART0 | RP2040-Plus |
| Toolchain | ESP-IDF | Pico SDK |
| Habla con | BARC por micro-ROS (USB o WiFi); el nodo por CAN | la central por CAN (MCP2515 en SPI0) |
| Maneja | los seis drivers de motores paso a paso: paso y dirección desde GPIO, los enables a través de un 74HC595 | los diez puertos de la herramienta, T1..T10 |
| Lee | el botón STOP (GPIO27); CAN (el controlador TWAI, GPIO20 y GPIO21, un SN65HVD230) | seis encoders AS5600 a través de un TCA9548A, un MPU6050 (inclinación, temperatura), seis botones |
| Página | [central.md](central.md) | [node.md](node.md) |

La central es el controlador del brazo: reproduce las trayectorias de BARC
hacia los motores paso a paso, mantiene los paros haya o no una sesión
levantada, guarda la configuración del brazo en su flash y responde por el
brazo completo. El nodo es la placa de sensores y herramienta: mide las juntas
y la inclinación, lee los botones y ejecuta la herramienta.

## Arquitectura

```
  BARC (PC)                 PCB-Central (ESP32-P4)              PCB-Nodo (RP2040)
  ---------                 ----------------------              -----------------
  micro-ROS agent  <------> micro-ROS session     <--- CAN ---> encoders, tilt,
  (USB or WiFi)             control task                        buttons, tool
                            6 drivers, STOP button
```

- **BARC y la central** hablan el contrato de
  [`arm_interfaces`](../packages/arm_interfaces.md) por micro-ROS. Al arrancar,
  la central busca el agente por USB; si nadie responde, levanta su punto de
  acceso y la sesión va por WiFi hasta que la placa se reinicia. BARC oye solo a
  la central.
- **La central y el nodo** hablan el protocolo CAN de
  [can_protocol.md](can_protocol.md). El enlace entre ellos es su propio
  contrato: cada placa dice en sus propias tramas si acepta a la otra, y la
  central informa a BARC solo lo que concluye (las verificaciones de armado
  `CHECK_CAN` y `CHECK_NODE`, el paro silencioso `STOP_CAN_SILENT`).
- **El nodo nunca habla con BARC**, y BARC nunca lee el bus CAN.

## El contrato entre las placas

[`common/can_protocol.h`](../../../projects/barc/firmware/common/can_protocol.h)
es el único dueño de cada id, disposición y constante de CAN. Un solo archivo,
compilado por ambas placas y por las pruebas en el host, de modo que los dos
extremos no pueden discrepar. [can_protocol.md](can_protocol.md) lo explica. En
resumen:

- ids estándar de 11 bits a 250 kbps (los transceptores admiten 1 Mbps);
- la central envía un latido a 10 Hz y órdenes a demanda (cero, cero de
  inclinación, la configuración y las salidas de la herramienta);
- el nodo envía los seis ángulos a 50 Hz, su estado, la inclinación y el estado
  de la herramienta a 10 Hz, diagnósticos a 1 Hz, y eventos cuando algo ocurre;
- 3 s sin tramas de la otra placa pierden el enlace en ambos lados.

## Las variantes de la central

Una sola base de código compila dos firmwares, elegidos por el archivo de
valores por defecto que se le da a `idf.py` (lo hace `central/build.sh`). Cada
uno se compila en su propio directorio con su propio `sdkconfig`, y el código
prueba `CONFIG_BARC_VARIANT_HW` o `CONFIG_BARC_VARIANT_MOCK`
(`central/main/Kconfig.projbuild`).

| Variante | Valores por defecto | Directorio de compilación | Qué es |
|---|---|---|---|
| `hw` | `sdkconfig.defaults;sdkconfig.hw` | `central/build_hw` | el brazo: drivers, CAN, botón STOP |
| `mock` | `sdkconfig.defaults;sdkconfig.mock` | `central/build_mock` | sin drivers y sin CAN: reproduce el anillo de trayectoria e informa las muestras como estados de las juntas, para poder probar el lado de BARC sin el brazo |

Ambas comparten la sesión micro-ROS, los transportes y el reproductor, y una
sola `libmicroros.a` (el componente la compila dentro de su propia carpeta, con
el mismo `colcon.meta` para ambas).

## Versiones

| Qué | Valor | Dónde |
|---|---|---|
| Central | 0.1.0 | `central/version.txt` (`PROJECT_VER` de ESP-IDF) |
| Nodo | 0.1.0 | `node/version.txt` (CMake lo pasa como `BARC_NODE_VERSION`; viaja en NODE_STATUS) |
| Contrato con BARC | `CONTRACT_VERSION` 3 | `arm_interfaces/msg/FirmwareInfo.msg`; la central informa aquella con la que se compiló y BARC se niega a armar un firmware de otra versión |
| Protocolo CAN | `CAN_PROTOCOL_VERSION` 1 | `common/can_protocol.h`; cada placa rechaza a la otra de otra versión |

La versión de cada placa es independiente de la de BARC y de la de la otra
placa; los cambios por placa están en
[`CHANGELOG.md`](../../../projects/barc/firmware/CHANGELOG.md).

## Toolchains fijadas

Las versiones se escriben una sola vez, en
[`toolchains.env`](../../../projects/barc/firmware/toolchains.env). El CMake de
cada placa lo lee y se detiene ante otra versión; `-DBARC_ALLOW_OTHER_TOOLCHAIN=ON`
compila de todos modos, con una advertencia. Cambiar una significa cambiarla en
`toolchains.env` y en `.github/workflows/firmware.yml`.

| Qué | Versión | Se verifica en |
|---|---|---|
| ESP-IDF | v5.3.5 | `central/CMakeLists.txt`; la CI corre en `espressif/idf:v5.3.5` |
| Pico SDK | 2.2.0 | `node/CMakeLists.txt`; la CI clona la etiqueta `2.2.0` con `lib/tinyusb` |
| arm-none-eabi-gcc | 13.2.1 (el `gcc-arm-none-eabi` 15:13.2.rel1-2 de Ubuntu 24.04) | `node/CMakeLists.txt`; la CI instala esa versión del paquete |
| micro_ros_espidf_component | rama `jazzy`, commit `576f039` | `central/micro_ros/sources.lock` |
| Fuentes de micro-ROS | 29 repositorios, cada uno en un commit | `central/micro_ros/sources.lock` |

**micro-ROS está fijado.** El `libmicroros.mk` del componente clona las cabezas
de las ramas `jazzy`, así que dos compilaciones con un mes de diferencia
diferirían. `tools/fetch_micro_ros.sh` reescribe cada clon para que quede en el
commit que da el lock, y un repositorio que el lock no nombra hace fallar la
compilación. Para pasar a un micro-ROS más nuevo: compila con los commits
nuevos, pruébalo en la placa, y entonces escríbelos en el lock (la caché de la
CI se indexa por él).

**La placa del nodo.** `PICO_BOARD` es `pico`; la razón está en
[node.md](node.md) (el sector de flash de los ceros).

## `arm_interfaces` en la compilación de micro-ROS

La central compila el contrato de BARC, `ros2_ws/src/arm_interfaces`, dentro de
su biblioteca micro-ROS. En cada compilación (`central/CMakeLists.txt`, en la
configuración; la configuración corre de nuevo cada vez que cambia un archivo
del paquete):

1. `tools/fetch_micro_ros.sh` se asegura de que el componente esté, fijado y
   parcheado;
2. `tools/sync_arm_interfaces.sh` copia el paquete a la compilación; si la copia
   del espacio de trabajo difiere, se reemplaza y se recompila la biblioteca;
3. `central/main/contract_check.c` incluye los encabezados que generó la
   biblioteca y compara los tamaños fijos del fragmento de trayectoria y las
   constantes de `central/main/contract.h` con los generados, de modo que un
   mensaje faltante o una constante que difiere hace fallar la compilación;
4. tras la compilación, `tools/check_arm_interfaces.sh` (que ejecutan `build.sh`
   y la CI) falla si la copia difiere del paquete, un mensaje no tiene
   encabezado, la biblioteca es más antigua que la copia, o el soporte de tipos
   de un mensaje no está en `libmicroros.a`.

La verificación existe porque el agente micro-ROS asocia los tópicos solo por
el nombre del tipo: un firmware compilado desde una copia más antigua igual se
conecta y lee mal la disposición nueva.

## La CI

`.github/workflows/firmware.yml` corre en cada push y pull request que toca
`projects/barc/firmware/`, `projects/barc/ros2_ws/src/arm_interfaces/` o el
flujo de trabajo, y a demanda. No graba nada.

| Trabajo | Corre en | Hace |
|---|---|---|
| `host-tests` | ubuntu-24.04 | `test/run.sh` |
| `central` | `espressif/idf:v5.3.5` en ubuntu-24.04 | instala colcon y las dependencias de Python de rosidl en el Python de ESP-IDF, `central/build.sh all`, `tools/check_arm_interfaces.sh` |
| `node` | ubuntu-24.04 | instala el compilador fijado, clona el SDK fijado, `node/build.sh` |

El componente micro-ROS, con `libmicroros.a`, está en caché. La clave es el
hash de `central/micro_ros/`, `fetch_micro_ros.sh` y `uros_pinned_clone.sh`,
luego el hash de `arm_interfaces`; un contrato cambiado restaura la biblioteca
anterior por la primera parte y la sincronización la recompila, como en la
máquina de un desarrollador. El flujo de trabajo propio de BARC (`barc.yml`)
deja a este los push que tocan solo `projects/barc/firmware/`.

## Compilación

Desde `projects/barc/firmware/`:

```bash
bash test/run.sh                 # host unit tests
bash node/build.sh               # node/build/barc_node.uf2
bash central/build.sh all        # central/build_hw and central/build_mock
bash central/flash.sh hw         # writes build_hw to the board
bash node/flash.sh               # loads the node's UF2
```

- La primera compilación de la central descarga micro-ROS en sus commits fijados
  y compila `libmicroros.a`: varios minutos, y necesita la red. Las siguientes
  son incrementales.
- `central/build.sh` carga ESP-IDF desde `$IDF_PATH` o `~/esp/esp-idf` cuando
  `idf.py` no está en el PATH, y termina con `tools/check_arm_interfaces.sh`.
- `node/build.sh` toma el Pico SDK de `$PICO_SDK_PATH` o `~/pico/pico-sdk`; sus
  argumentos extra van a CMake.
- La primera grabación de ambas placas, con la calibración que sigue, está en
  [first_flash.md](first_flash.md).

## La carpeta

```
projects/barc/firmware/
  README.md               a short map and the build commands
  CHANGELOG.md            one section per board
  toolchains.env          the pinned toolchain versions
  common/
    can_protocol.h        the CAN contract, compiled by both boards
    CAN_PROTOCOL.md       what the folder holds, with a link to can_protocol.md
  central/                ESP-IDF project, PCB-Central
    main/                 app_main, the control task, the session, the link, the console
    config/               arm_default.h (per-arm defaults), network.defaults (the arm's WiFi)
    micro_ros/            sources.lock (the pins) and colcon.meta
    sdkconfig.defaults, sdkconfig.hw, sdkconfig.mock
    build.sh, flash.sh, version.txt
  node/                   Pico SDK project, PCB-Nodo (the files are in node.md)
  tools/                  host-side scripts: the micro-ROS pin and arm_interfaces sync,
                          the console client, the calibration analysis
  test/                   host unit tests, gcc, no board
  calibration/            the record of the arm's calibration (dated logs, recordings)
```

## Las pruebas en el host

`bash test/run.sh` compila la lógica pura de ambas placas con el gcc del host
(CMake y CTest, en `test/build`) y la ejecuta sin placa: 16 pruebas, listadas
en [`test/README.md`](../../../projects/barc/firmware/test/README.md). Los
mismos archivos fuente se compilan para la placa y para la prueba, y por eso la
lógica que vale la pena probar vive en archivos sin encabezados de placa: el
empaquetado CAN, el anillo y el frenado del reproductor, el freno de
emergencia, la lista de verificación de armado, la configuración y su consola,
el lazo cerrado, los movimientos de calibración, los botones, el LED, el
enlace y la herramienta del nodo, y el script de análisis
(`tools/test_cal_analyze.py`). Las advertencias son errores.

## Más

- [node.md](node.md): el nodo, sus pines, frecuencias, reglas y opciones.
- [central.md](central.md): la central, su tarea de control, paros,
  configuración y consola.
- [can_protocol.md](can_protocol.md): las tramas y lo que hace cada placa con
  ellas.
- [first_flash.md](first_flash.md): grabar las placas y calibrar el brazo por
  primera vez.
