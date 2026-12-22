> English version: [../../en/firmware/first_flash.md](../../en/firmware/first_flash.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# Primera grabación y calibración

El procedimiento para grabar las dos placas del brazo y calibrar el brazo: los
ceros, las direcciones y los signos de los encoders, las reducciones, el
backlash y el PID. Las placas se describen en [overview.md](overview.md),
[node.md](node.md) y [central.md](central.md); el protocolo CAN entre ellas en
[can_protocol.md](can_protocol.md). Las rutas de abajo parten de
`projects/barc/firmware/` salvo que empiecen con `projects/`.

**Hay un operador presente en cada paso que energiza un motor, con el botón
STOP a mano.** Empieza todo movimiento pequeño (2 a 5 grados) y en una sola
junta.

## Reglas que valen siempre

- **Un solo BARC a la vez.** En modo USB el agente micro-ROS de BARC retiene
  `/dev/ttyACM0`. `central/flash.sh` se niega cuando otro proceso retiene el
  puerto (`... is in use (BARC's micro-ROS agent?): bring BARC down first`).
  Baja BARC con `projects/barc/scripts/stop.sh` antes de grabar, y tras cada
  cambio bájalo y vuelve a iniciarlo; no reinicies los nodos uno por uno.
- **BARC decide, la placa obedece.** La placa se niega solo por razones físicas,
  y dice por qué: el brazo moviéndose, un paro, el enlace CAN caído, un encoder
  que no lee, la flash. Sin maestro (el host en silencio por 3 s), la central
  decide por su cuenta: un paro silencioso.
- **Energizado no es armado.** Encender los drivers a mano en BARC (pestaña
  Estado, Avanzado, Drivers; incluso `Energise all`) deja el brazo DESARMADO.
  Solo armar (la lista de verificación, luego HOME) lo arma. Para la placa,
  todo driver encendido se ve igual.
- **Anota lo que se midió.** Pon cada valor, cómo se midió y el `show config`
  de la consola al final en `calibration/<date>.md`. La flash de la placa es la
  configuración; el archivo es el registro.

Las afirmaciones de seguridad de esta página, y el código que confirma cada una,
son:

| Afirmación | Se confirma en |
|---|---|
| Los drivers se deshabilitan al arrancar, antes que nada | `central/main/main.c` (`app_main` llama primero a `arm_hw_boot`), `arm_hw.c` (`arm_hw_boot`), `hw_enables.c` (`hw_enables_init` aplica la máscara 0; `EN_LEVEL_DISABLED` es alto) |
| El botón STOP está cableado por su contacto normalmente cerrado: presionado o con un cable roto lee alto en GPIO27 y es un paro | `central/main/hw_stop_button.c` (`STOP_PRESSED_LEVEL` 1, pull-up, `hw_stop_button_pressed`) |
| La consola dice `STOP button pressed` y `STOP button released` | `arm_hw.c` (`control_tick`) |
| Una junta a más de 5 grados de su orden durante 200 ms detiene el brazo en silencio (`STOP_FOLLOWING`), solo para juntas con su driver encendido, su encoder leyendo y todo cero guardado | `central/config/arm_default.h` (`ARM_FOLLOWING_LIMIT_DEG`, `ARM_FOLLOWING_TIME_MS`), `following.c` (`following_tick`), `arm_hw.c` (`control_tick`) |
| Liberar el paro en BARC borra ese paro | `arm_hw.c` (`arm_hw_host_released`) |
| `save` se rechaza solo mientras el brazo se mueve (o cuando la configuración en preparación no es válida) | `arm_hw.c` (`arm_hw_may_write_flash`), `console.c` (`cmd_save`) |
| `cal` se rechaza salvo que todo driver esté encendido, el brazo en reposo, sin paro, y ese encoder leyendo | `arm_hw.c` (`arm_hw_cal`) |
| La central rechaza un cero si no existe la junta, el brazo se mueve, el enlace está caído, o el encoder no lee | `arm_hw.c` (`arm_hw_zero`) |
| El nodo rechaza un cero por comando si no existe la junta, el enlace no está arriba, o el encoder no lee; por botón, si el enlace no está arriba o el brazo se mueve (o el encoder no lee) | `node/node_main.cpp` (`cmd_zero`, `zero_set`), `node/node_buttons.c` |
| El host en silencio por 3 s con un driver encendido, o el enlace CAN caído con un driver encendido, es un paro silencioso que no corta ningún driver | `central/main/drives.c` (`drives_host_silent`, `DRIVES_HOST_SILENCE_US`), `arm_hw.c` (`control_tick`) |
| Encender un driver, armando o a mano, se rechaza mientras la lista de verificación falla | `central/main/arm_checks.c` (`arm_checks`), `drives.c` (`drives_order`) |
| Energizado a mano no es armado | `barc_arm_control/zero_and_mode.py` (`_mode_refused`), el texto de la GUI de `Energise all` (`barc_gui/src/texts.cpp`, `drv_all_help`) |

## 0. Compilación

```bash
bash central/build.sh hw
bash node/build.sh
bash test/run.sh
```

`central/build.sh` carga ESP-IDF por sí mismo cuando `idf.py` no está en el PATH
(`$IDF_PATH` o `~/esp/esp-idf`); la versión es la de `toolchains.env`.
`test/run.sh` ejecuta las 16 pruebas en el host.

## 1. El nodo (RP2040)

1. El brazo desarmado. Un nodo que ya corre este firmware no necesita nada
   especial: `node/flash.sh` lo reinicia en BOOTSEL abriendo su puerto USB
   serial a 1200 baudios. La primera vez, o para un nodo que no responde:
   mantén presionado su botón BOOTSEL, conecta su USB, suelta.
2. `bash node/flash.sh`. Usa `picotool` cuando hay uno instalado que alcanza la
   placa; si no, copia el UF2 a la unidad `RPI-RP2` que muestra la placa. No
   recompila.
3. Su puerto USB serial (`/dev/serial/by-id/usb-Raspberry_Pi_Pico_*`) imprime,
   una vez que el arranque esperó a la consola: `# barc_node ...`, `MCP2515 OK`,
   los ceros leídos de la flash (`zeros in flash: J1..J6 0x..`, o `no zeros in
   flash: the raw angle is sent`), el TCA9548A, el MPU6050, y una línea por
   encoder (`J1: ok, zero saved`, `no zero`, `not answering`, `MAGNET OUT OF
   RANGE`). Sin la central también informa `link with the central DOWN: the
   tool in its CAN-loss state`: es lo esperado.

## 2. La central (ESP32-P4), sin energía de motores

Desconecta la alimentación de los drivers: solo energía de lógica. El 74HC595
arranca con salidas aleatorias, y el firmware carga primero "todo
deshabilitado"; este paso lo verifica.

1. `bash central/flash.sh hw` (puerto `/dev/ttyACM0` por defecto, el puente CH343
   de la placa; un puerto como segundo argumento). No recompila, y se niega
   cuando no existe una compilación.
2. El registro está en el USB propio del chip (USB-Serial-JTAG). Verifica:
   - `configuration: the defaults (nothing saved yet)` en una placa sin
     configuración guardada;
   - `control task every 2000 us; CAN protocol 1; stop button released`. El
     botón se lee como presionado hasta que ha leído liberado por 50 ms, así que
     la línea puede decir `PRESSED` y ser seguida por `STOP button released` un
     momento después;
   - con el botón liberado, ninguna línea `STOP button pressed`. Presiónalo:
     `STOP button pressed`; suéltalo: `STOP button released`. Si lee presionado
     con el botón liberado, el botón no está cableado por su contacto
     normalmente cerrado: detente y corrige el cableado.
3. Los LED ENABLE de los drivers están todos rojos (deshabilitados; EN alto es
   deshabilitado, como dice el comentario de `hw_enables.c`) justo después de
   arrancar.
4. `CAN link with the node up` a uno o dos segundos de estar ambas placas
   encendidas.

## 3. BARC en el brazo real, todavía sin energía de motores

1. `projects/barc/scripts/launch_barc.sh --port usb` (o el selector de puerto de
   la GUI). La placa busca el agente por USB durante su ventana de 10 s
   (`CONFIG_BARC_USB_WINDOW_MS`); si pasó a WiFi, reinicia la placa
   (`projects/barc/scripts/reset_p4.sh usb`).
2. Pestaña Estado: el firmware es `hw` y el contrato es 3. Se listan las
   verificaciones fallidas de la lista de armado; en este punto solo lo que
   realmente falta. `/arm_fault` es NONE, o dice cuál.
3. El ángulo de cada encoder cambia cuando su junta se mueve a mano (sin energía
   de motores). Anota el sentido de cada uno frente al sentido positivo del
   URDF.
4. Fija `tilt_warn` y `tilt_critical` (grados; pasado el primero el brazo se
   detiene y se rechaza armar, pasado el segundo se está volcando) cuando el
   brazo esté donde va a trabajar.
5. La consola: `tools/arm_console.py` (por micro-ROS, con el agente corriendo y
   `arm_interfaces` cargado): `help`, `help keys`, `show config`.

## 4. Ceros

El brazo en la postura conocida del cero del URDF. Desde la pestaña Estado de
BARC, `Set zero` por junta (`Fijar cero`; pregunta "¿está seguro?"), con el
brazo en reposo, armado o no: armado, haz jog de cada junta hasta la postura y
fija su cero mientras el brazo la sostiene. O mantén presionado el botón del
nodo de esa junta por 2 s: el nodo lo rechaza solo con el enlace caído o
mientras el brazo se mueve. La central reinicia la cuenta de vueltas de esa
junta con el cero nuevo (también las vueltas de J4). Anota la postura usada en
el registro.

## 5. Energía de motores encendida: direcciones y signos de los encoders

Con el botón STOP a mano.

1. Drivers a mano, uno a la vez (pestaña Estado, Avanzado, Drivers): cada junta
   sostiene. Cada uno se rechaza mientras falla una verificación de la lista de
   armado. `Energise all` sostiene la pose sin armar.
2. Arma (la lista de verificación, luego HOME). Si HOME va en el sentido
   equivocado en una junta, presiona STOP: el `direction` de esa junta está mal.
3. Por junta, un paso diminuto, grabado:
   `tools/arm_console.py --record dirN.txt "cal step N 2"`.
   - Se mueve contra el sentido positivo del URDF: `set direction.N -1`.
   - Se mueve en el sentido correcto pero `meas` va al otro: `set encoder_sign.N -1`.
   - Una junta que no sigue su orden detiene el brazo en silencio
     (`STOP_FOLLOWING`, 5 grados durante 200 ms): es lo esperado mientras un
     signo está mal. Libera el paro (`Release stop`, `Liberar paro`), corrige el
     signo, arma de nuevo.
   - `save` aplica lo que `set` dejó preparado (se rechaza solo mientras el
     brazo se mueve), luego la siguiente junta.

## 6. Reducciones: J1, J2, J3, J5

`tools/arm_console.py --record redN.txt "cal reduction N 30"` mueve la junta 30
grados hacia afuera y de vuelta. `tools/cal_analyze.py redN.txt` imprime `set reduction.N ...`;
aplícalo y `save`.

J4 y J6 tienen su encoder en el motor (`ARM_ENCODER_ON_MOTOR`): la prueba corre
ahí pero no puede ver la caja reductora, solo si el motor gira lo que dicen los
pasos (pasos perdidos, `steps_per_rev`). Sus reducciones quedan como están
configuradas.

## 7. Backlash

- J1, J2, J3, J5: `cal backlash N 5 3` (5 grados, 3 repeticiones), grabado como
  arriba; luego `cal_analyze.py` da `set backlash_up.N` y `set
  backlash_down.N`; aplícalos y `save`.
- J4, J6: el encoder está en el motor y no puede ver el backlash, así que la
  prueba espera en cada espera una medición del eslabón posterior a la junta,
  tomada con el eje de la junta horizontal y del mismo modo cada vez. Ejecuta
  `cal backlash N 5 3` con `--record`: en cada espera el grabador pide el nivel
  del eslabón con un inclinómetro, en grados, positivo en el sentido positivo de
  la junta, o `mm <offset> <lever>` (el desplazamiento de un punto y su
  distancia al eje, en milímetros). Una prueba que espera más de 5 minutos una
  medición se rinde. `cal_analyze.py file [--expected DEG]`.

## 8. El PID, luego el lazo cerrado

Por junta, primero en lazo abierto: `cal step N 5` y `cal sweep N 2 0.2 3 20` (2
grados, 0.2 a 3 Hz, durante 20 s). `cal_analyze.py` informa el tiempo de subida
del escalón, el sobrepaso, el tiempo de asentamiento y el error en régimen
estable, y la ganancia y el retardo de fase del barrido, con indicaciones para
las ganancias, no ganancias calculadas. Fija `pid_kp`, `pid_ki` y `pid_kd`
(`pid_kp` está en rad/s por rad), luego cierra el lazo en esa junta (pestaña
Estado de BARC, Avanzado, `Control mode`, o `set closed_loop.N 1`) y da el
escalón de nuevo. Una junta cerrada muestra `closed loop` (`lazo cerrado`) junto
a su encoder; `closed (running open)` (`cerrado (en abierto)`) significa que su
encoder no lee o que el nodo no informa todo cero guardado.

## 9. Cierre

Pon `show config` en el registro en `calibration/`, baja BARC
(`projects/barc/scripts/stop.sh`), y anota qué se cambió y por qué.

## Cuando algo no anda

| Se ve | Probable | Dónde |
|---|---|---|
| `show` imprime `checks 0x20` (`CHECK_CONFIG`) | un bloque de flash dañado o más antiguo; el registro de arranque dijo `arming refused until one is saved` | `save` una vez |
| `CHECK_CAN` o `CHECK_NODE` | el nodo apagado, otra versión de protocolo CAN, el bus | la consola del nodo; [can_protocol.md](can_protocol.md) |
| `CHECK_ENCODERS` | un encoder no lee: un imán o el bus I2C | la consola del nodo; `/arm_fault` nombra la junta |
| `CHECK_TILT` | la base no está nivelada, `tilt_warn` demasiado bajo, o el MPU6050 no lee | `tilt_warn` |
| `cal ... refused` | la respuesta dice cuál: `every driver must be on, the arm at rest and no stop`, `J<n>'s encoder does not read`, un parámetro fuera de rango, o la línea de uso | la respuesta |

Todo lo que se le puede pedir a la placa está en [central.md](central.md).
