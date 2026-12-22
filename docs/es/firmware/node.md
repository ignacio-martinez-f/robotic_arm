> English version: [../../en/firmware/node.md](../../en/firmware/node.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# Firmware de la PCB-Nodo (RP2040-Plus)

## Qué es la placa

El nodo es la placa de sensores y herramienta del brazo. Lee los seis encoders
de las juntas (AS5600), la inclinación y la temperatura de un MPU6050 y seis botones,
maneja los diez puertos de la herramienta, y habla con la PCB-Central por CAN con el
protocolo de
[`can_protocol.h`](../../../projects/barc/firmware/common/can_protocol.h)
(`CAN_PROTOCOL_VERSION` 1). Los formatos de las tramas están en
[`can_protocol.md`](can_protocol.md);
esta página no los repite.

Lo que no hace:

- Nunca habla con BARC (el lado del PC). El enlace entre las dos placas es
  un contrato propio de ellas; el lado de la central es
  [`projects/barc/firmware/central/`](../../../projects/barc/firmware/central/).
- No guarda ninguna regla de todo el brazo. Si se puede poner un cero mientras el brazo se mueve, y
  la regla de armado para ello, corresponden a la central y a BARC. El nodo aplica
  solo las reglas locales de sus propios botones.
- No lee entrada por la consola. La consola (USB CDC mediante el stdio del Pico SDK)
  es solo de salida, en inglés, para depurar. Nada de lo que el protocolo necesita
  pasa por ella.

El código está en
[`projects/barc/firmware/node/`](../../../projects/barc/firmware/node/). Los
módulos puros (`node_buttons`, `node_link`, `node_tool`, `node_led`) contienen las
reglas y los compilan las pruebas en el equipo anfitrión (`bash test/run.sh` desde
`projects/barc/firmware/`); la capa de hardware no cambia su comportamiento.

## Archivos

| Archivo | Qué es |
|---|---|
| `node_main.cpp` | la pasada: conecta los módulos puros con el hardware, recibe y envía cada trama |
| `node_config.h` | cada pin, frecuencia y umbral, con su valor por defecto |
| `node_hw.{h,cpp}` | LED, los seis botones, los puertos de la herramienta (GPIO y PWM) |
| `node_led.{h,c}` | lo que muestra el LED (puro) |
| `node_i2c.{h,cpp}` | I2C por software con recuperación del bus, TCA9548A, AS5600, MPU6050 (filtro de inclinación, niveles de temperatura) |
| `node_flash.{h,cpp}` | los ceros de los encoders en el último sector de la flash |
| `node_can.{h,cpp}` | el MCP2515: inicio, anillo de RX, TX con la espera de ocupado, salud y reinicio |
| `node_buttons.{h,c}` | las reglas de los botones (puro) |
| `node_link.{h,c}` | el lado del nodo del enlace con la central (puro) |
| `node_tool.{h,c}` | los puertos de la herramienta, las salidas y las situaciones (puro) |
| `mcp2515/` | el driver del MCP2515 incluido en el repositorio (MIT, `mcp2515/LICENSE`; el `NOTICE` del repositorio) |
| `CMakeLists.txt`, `build.sh`, `flash.sh`, `version.txt` | la compilación, el script de grabación, y la versión del nodo (se envía en NODE_STATUS) |

## Pines

| Qué | Pines |
|---|---|
| I2C por software | SDA GP26, SCL GP22, pull-ups internos, colector abierto conmutando la dirección del pin |
| TCA9548A | 0x70..0x77 (el primero que responda); encoders E1..E6 = J1..J6 en los canales 5, 6, 7, 2, 3, 4; MPU6050 en el canal 0 |
| AS5600 | 0x36 en cada canal: ángulo crudo 0x0C, estado 0x0B, AGC y magnitud 0x1A |
| MPU6050 | 0x68 o 0x69, canal 0 |
| MCP2515 | SPI0: SCK GP2, MOSI GP3, MISO GP4, CS GP5, INT GP1 (activo en bajo); cristal de 8 MHz |
| Botones E1..E6 = J1..J6 | GP18, GP21, GP17, GP20, GP16, GP19, a GND, pull-up interno |
| Herramienta T1..T10 | GP6..GP15 (segmentos PWM 3..7: T1/T2, T3/T4, T5/T6, T7/T8, T9/T10 comparten un segmento cada par) |
| LED | GP25 |
| Consola | USB CDC (stdio), solo salida |

La serigrafía de la PCB nombra los encoders AS5600_n con la numeración invertida
respecto a E1..E6 (E1 es AS5600_6, en el canal 5).

## La pasada y las frecuencias

El nodo ejecuta una pasada cada 20 ms (`NODE_LOOP_HZ` 50, **50 Hz**). Los pasos
están numerados en el encabezado de `node_main.cpp`:

1. Sensores: los ángulos crudos de los seis encoders (las seis lecturas se cronometran, para el
   `i2c_read_us` de DIAG), el estado del imán de un encoder (por turnos: el estado de cada
   junta cada 6 pasadas, 120 ms), el MPU6050 (un paso del filtro). Cada
   `NODE_I2C_CHECK_MS` se revisan las líneas del bus y se vuelve a buscar un TCA9548A o
   MPU6050 que falte.
2. Las tramas CAN recibidas (`receive_frames`).
3. `node_link_step`: al caer el enlace, la herramienta pasa a su estado de pérdida de CAN
   (`node_tool_link(false)`); al subir, llama a `node_tool_link(true)` y envía
   el EVENT `LINK_UP`. Luego `node_tool_stop(node_link_stop())`: el latido de la central
   dice si un paro está vigente.
4. Los botones (`handle_buttons`): `node_buttons_step` con el estado de armado,
   movimiento y enlace arriba del enlace en esta pasada.
5. Los pines de la herramienta, cuando `node_tool_changes()` cambió; las entradas se leen en
   `node_tool_set_input`.
6. Las tramas de salida; cada `NODE_CAN_CHECK_MS` (1 s) la salud del MCP2515
   (`check_can_health`).
7. Espera a la siguiente pasada, vaciando mientras tanto el RX del MCP2515. Una pasada que
   termina más de un período tarde (una escritura en flash) reinicia el calendario
   desde ese momento.

Tramas enviadas (del nodo a la central):

| Trama | Frecuencia | Pasada |
|---|---|---|
| `ANGLES_A` (0x100), `ANGLES_B` (0x101) | 50 Hz, ambas con el mismo `seq` (el contador de pasadas, byte bajo) | cada pasada |
| `NODE_STATUS` (0x110), `TILT` (0x300) | 10 Hz | pasada % 5 == 0 |
| `TOOL_STATUS` (0x320) partes 0, 1 | 10 Hz | pasada % 5 == 1 |
| `TOOL_STATUS` partes 2, 3 | 10 Hz, el mismo `seq` que las partes 0, 1 | pasada % 5 == 2 |
| `TOOL_STATUS` partes 4, 5 | 10 Hz, el mismo `seq` | pasada % 5 == 4 |
| `DIAG` (0x330) | 1 Hz | pasada % 50 == 3 |
| `EVENT` (0x310) | cuando ocurre | ninguna |

Las tramas lentas se reparten entre las pasadas `NODE_SLOT_*` para que ninguna pasada ponga en cola
más de cuatro tramas (el MCP2515 tiene tres búferes de TX). La tabla da
2 x 50 + 2 x 10 + 6 x 10 + 1 = 181 tramas por segundo, más los eventos.

Qué lleva cada trama (formatos en [`can_protocol.md`](can_protocol.md)):

- **Ángulos.** El ángulo crudo de 12 bits de cada junta menos su cero, envuelto a
  0..4095; el bit 15 (`CAN_ANGLE_MAGNET_BAD`) cuando la última lectura de estado de ese
  encoder dice que el imán está fuera de rango (imán no detectado, demasiado débil o demasiado
  fuerte); el bit de válido de la junta activo cuando el encoder se leyó en esta pasada.
  Un encoder no leído envía 0 con su bit de válido en cero. Una junta sin cero en
  flash envía su ángulo crudo (cero 0).
- **Estado del nodo.** La versión del protocolo; los indicadores `ACCEPT_CENTRAL`,
  `LINK_UP`, `MPU_OK` (el MPU6050 está encontrado y tiene una referencia de inclinación),
  `ZEROS_SAVED` (las seis juntas tienen un cero en flash, releído), `TOOL_CONFIG`
  (se confirmó una configuración de herramienta); la versión del firmware de
  `version.txt` (CMake pasa `BARC_NODE_VERSION` y sus tres partes); los
  encoders leídos en la última pasada; la situación de la herramienta.
- **Inclinación.** Alabeo y cabeceo en centésimas de grado desde la referencia; la
  temperatura del chip en grados Celsius (int8, saturado); indicadores b0 MPU ok, b1
  temperatura alta (alta o crítica), b2 crítica.
- **Estado de la herramienta.** Seis partes con un `seq`: las partes 0..2 llevan los valores de
  los puertos 3*parte..3*parte+2 (T1..T9), la parte 3 lleva el valor de T10 y la
  situación, la parte 4 el seq de las salidas aplicado, la parte 5 el seq de la configuración
  aplicado.
- **Diag.** `i2c_read_us` son las seis lecturas de la pasada más larga desde el último DIAG
  (el peor caso decide qué tan rápido puede ir el lazo; la línea de estado de la consola
  también muestra la última), la cuenta de errores I2C (saturada a 16 bits), el
  TEC y REC del MCP2515, el tiempo de actividad en segundos.

## Tramas recibidas

| Trama | Qué hace el nodo |
|---|---|
| `CENTRAL_HEARTBEAT` (0x010) | `node_link_heartbeat`; no se acepta una central de otra versión del protocolo, y una línea de consola lo dice como máximo cada 5 s |
| `CMD_ZERO` (0x200) | el cero por comando (abajo) |
| `CMD_TILT_ZERO` (0x201) | toma de nuevo la referencia de la inclinación (`NODE_TILT_ZERO_PASSES` pasadas, sin detener el lazo); una línea de consola lo dice, o que no hay MPU6050 |
| `TOOL_PORT_A/B` (0x210, 0x211), `TOOL_CONFIG_COMMIT` (0x212) | `node_tool_port_frame_a/b`, `node_tool_config_commit` |
| `TOOL_OUTPUTS` (0x220), `TOOL_OUTPUTS_COMMIT` (0x221) | `node_tool_outputs_frame`, `node_tool_outputs_commit` |

Cualquier otro id, las tramas extendidas y las tramas remotas se ignoran.

Una confirmación de configuración o de salidas que nombra un puerto cuyas tramas no
llegaron todas no aplica nada, y el nodo envía el EVENT `TOOL_REFUSED` (14) con el
primer puerto faltante (desde 1) en el campo de junta del evento, la razón
(`CAN_TREF_*`) en `arg` y el byte bajo del seq de la confirmación. Una confirmación de salidas
sin configuración aplicada, o con el enlace caído, se rechaza igual
(`CAN_TREF_OUTPUTS_REFUSED`, puerto 0). Un paro no rechaza las salidas: detiene
la herramienta (el `on_estop` de cada salida: un atornillador se apaga, una pinza se mantiene)
pero no la bloquea, así que BARC aún puede abrir una pinza. La central vuelve a enviar
una confirmación rechazada.

## Ceros

Los ceros viven en el último sector de 4 kB de la flash (`PICO_FLASH_SIZE_BYTES -
FLASH_SECTOR_SIZE`): `magic` (`NODE_FLASH_MAGIC`, 0xA55606C2), `zero[6]` (cuentas
crudas J1..J6), `has` (bit j: la junta j+1 tiene un cero). El lugar, el formato y
el magic son los del firmware de pruebas anterior `nodo_brazo` (con
`PICO_BOARD pico`), así que los ceros guardados por él se siguen leyendo. Un sector sin el
magic significa que no hay ningún cero. Una escritura borra el sector con las interrupciones
desactivadas, y luego lo relee; si no coincide, el cero se mantiene hasta un
reinicio y la consola lo dice (`ZEROS_SAVED` queda como la flash lo tiene). La
pasada que escribe llega tarde y el calendario se reinicia desde ahí.

**Por comando CAN**, comprobado en este orden: una junta fuera de 1..6 se rechaza
(`ZERO_REFUSED`, `CAN_ZREF_JOINT`); el enlace no está arriba (`CAN_ZREF_NO_LINK`); el
encoder no lee ahora (`CAN_ZREF_ENCODER`). En otro caso el cero se fija en el
ángulo leído ahora, se guarda, y se envía `ZERO_DONE` con `CAN_ZERO_BY_COMMAND`. Los
eventos llevan el seq del comando. No hay comprobación de armado ni de movimiento en un comando:
la central rechaza un cero mientras el brazo se mueve, y la regla de armado es de BARC.

## Los botones

`node_buttons_step` decide a partir del conjunto mantenido, el tiempo y el estado del enlace
(armado, en movimiento, arriba); `handle_buttons` hace la acción:

| `node_buttons` dice | El nodo hace |
|---|---|
| `ZERO` (un botón mantenido 2 s, enlace arriba, brazo sin moverse) | el cero como por comando, con `CAN_ZERO_BY_BUTTON` y seq 0 (un encoder que no lee: `ZERO_REFUSED` con `CAN_ZREF_ENCODER`) |
| `ZERO_REFUSED` | `ZERO_REFUSED` con su razón, seq 0: `CAN_ZREF_NO_LINK` (enlace caído) o `CAN_ZREF_MOVING` (el latido de la central dice que el brazo se mueve). Un brazo armado que está quieto puede ponerse en cero |
| `SAFE_MODE` (E1+E6 mantenidos 1 s, y solo esos dos) | `node_tool_safe_mode()`; EVENT `SAFE_MODE` con arg `CAN_SAFE_DONE` cuando la herramienta tiene un modo seguro, `CAN_SAFE_NONE` cuando no lo tiene. Permitido desarmado, o con el enlace caído |
| `SAFE_REFUSED` (E1+E6 con el brazo armado y el enlace arriba) | EVENT `SAFE_MODE` con arg `CAN_SAFE_REFUSED` |
| `INVALID_COMBO` (dos o más de los otros botones mantenidos 1 s) | EVENT `INVALID_COMBO` con los botones mantenidos como máscara, y una línea de consola como `E2+E4 is not valid` |

Los tiempos de mantenido son `NODE_HOLD_ZERO_MS` (2000) y `NODE_HOLD_SAFE_MS` (1000) en
`node_buttons.h`. Un episodio de pulsación dura hasta que todos los botones están arriba: una vez que dos estuvieron
mantenidos juntos, ningún cero se dispara en ese episodio aunque quede uno. Los botones
se muestrean una vez por pasada (20 ms), lo que también elimina el rebote. Cualquier acción
inicia además el parpadeo de acción del LED.

## El LED

El LED está apagado cuando todo está sano (la placa tiene su propio LED de alimentación).
Parpadea, y gana la primera regla que se aplique (`node_led.h`):

| Condición | Parpadeo |
|---|---|
| enlace con la central caído | 5 Hz (`NODE_LED_LINK_HALF_MS` 100) |
| un encoder o el MPU6050 no responde | 2 Hz (`NODE_LED_SENSOR_HALF_MS` 250) |
| se acaba de ejecutar una acción de botón | 10 Hz durante 1 s (`NODE_LED_ACTION_HALF_MS` 50, `NODE_LED_ACTION_MS` 1000) |
| un botón mantenido | 1 Hz (`NODE_LED_HELD_HALF_MS` 500) |

## Los puertos de la herramienta

`node_tool` decide el modo y el valor crudo de cada puerto en cada situación
(`NORMAL`, `ESTOP`, `CAN_LOSS`, `SAFE_MODE`; los valores `CAN_TOOL_*`); `node_hw`
maneja los pines cuando `node_tool_changes()` cambió:

| Modo | El pin |
|---|---|
| `OFF` | entrada, sin pull (alta impedancia), como al encender |
| `DIGITAL_OUT` | 0 bajo, 1 alto (3.3 V) |
| `SERVO` | PWM, un pulso de `value` microsegundos a `frequency_hz` (0 = 50 Hz; limitado a 16..400 Hz), ticks de 1 microsegundo; valor 0 = sin pulso |
| `PWM` | `value` por mil de ciclo de trabajo (0..1000) a `frequency_hz` (0 = 1 kHz; limitado a 8..65535 Hz), el menor divisor entero de reloj que cabe en el período |
| `DIGITAL_IN` | entrada con el pull de `NODE_TOOL_INPUT_PULL` (por defecto arriba); el nivel se lee en cada pasada, 0 o 1 |
| `PWM_IN`, `FREQUENCY_IN` | no implementados: el puerto es una entrada sin pull y lee 0 |

Los dos puertos de un segmento PWM comparten frecuencia: el puerto servo o PWM de
número menor del par la fija, y el `frequency_hz` del otro se ignora (una línea
de consola lo dice cuando difieren). Cada puerto conserva su propio nivel. Un segmento
solo se reajusta en el tiempo cuando cambia su frecuencia; los niveles cambian sin transitorios.

Las acciones de una situación (`CAN_ACTION_*`): `HOLD` se queda, `VALUE` va al
valor pareado limitado a los límites del puerto, `OFF` va a 0. Una configuración
llega puerto por puerto y se aplica solo en su confirmación, todos los puertos a la vez; un puerto
que no está en la confirmación pasa a `OFF`.

## El enlace y la pérdida de CAN

`node_link` acepta la central por su latido cuando tiene la misma versión del
protocolo. El enlace está arriba mientras el nodo acepta la central, el último latido
tiene menos de 3 s (`CAN_LINK_TIMEOUT_MS`) y dice que la central acepta al
nodo. Cuando cae:

- la herramienta pasa a su estado de pérdida de CAN (el `on_can_loss` de cada salida) y rechaza
  salidas hasta que el enlace vuelve;
- el nodo sigue enviando todo, estado del nodo incluido, porque la central
  lo necesita para aceptar de nuevo al nodo. Los envíos no esperan un búfer de TX
  (`NODE_CAN_TX_WAIT_DOWN_US` 0): sin nadie que confirme, los búferes siguen
  ocupados y el lazo mantiene su frecuencia;
- cada `NODE_CAN_CHECK_MS` el MCP2515 se reinicia si no responde
  (se relee su temporización de bits, modo normal), está en bus-off, o, con
  `NODE_CAN_REINIT_WHEN_SILENT` activo, no recibió ninguna trama desde la última
  comprobación (un reinicio también descarta las tramas obsoletas que esperan en sus búferes de TX);
- el LED parpadea a 5 Hz.

Con el enlace arriba, el nodo también reinicia el MCP2515 tras
`NODE_CAN_FAILS_REINIT` (20) envíos fallidos seguidos o una cuenta de errores de TX superior a
`NODE_CAN_TEC_REINIT` (100), y en bus-off. Los desbordamientos de RX se cuentan (el
`rx lost` de la consola) y se borran.

El lado RX no tiene manejador de interrupción. El lazo vacía los dos búferes del MCP2515
en un anillo de `NODE_CAN_RX_RING` (32) tramas siempre que su pin INT está en bajo:
entre las lecturas I2C, mientras un envío espera un búfer de TX, y mientras la pasada
espera. Una ráfaga, como una configuración de herramienta (21 tramas), no se pierde así en
los dos búferes de hardware. Los intervalos más largos sin vaciar son una lectura en ráfaga
del MPU6050 y una escritura en flash (solo en un cero).

## Eventos enviados

| Evento | Cuándo |
|---|---|
| `ZERO_DONE`, `ZERO_REFUSED` | el cero (arriba) |
| `INVALID_COMBO`, `SAFE_MODE` | los botones (arriba) |
| `MAGNET_BAD`, `MAGNET_OK` | `NODE_MAGNET_BAD_READS` (3) lecturas de estado malas seguidas, luego `NODE_MAGNET_GOOD_READS` (2) buenas; el bit 15 del ángulo no tiene antirrebote |
| `ENCODER_LOST`, `ENCODER_BACK` | un encoder deja de leer o empieza a leer (de una pasada a otra) |
| `MPU_LOST`, `MPU_BACK` | el MPU6050 deja de responder, o se encuentra de nuevo (también cuando se encuentra tras un arranque sin él) |
| `TEMP` | cambia el nivel de la temperatura: arg 0 normal, 1 alta (70 C), 2 crítica (85 C); baja solo cuando está 5 C por debajo del nivel |
| `LINK_UP` | el enlace sube |
| `I2C_BUS_FAULT` | SDA o SCL retenida en bajo en reposo (se comprueba cada `NODE_I2C_CHECK_MS`); el bus se recupera entonces con nueve pulsos de reloj |
| `TOOL_REFUSED` | se rechazó una confirmación de configuración o de salidas de herramienta (arriba) |

## La consola

Solo salida, en inglés. Imprime un encabezado al arrancar (versión, protocolo, velocidad
de bits, frecuencia del lazo), lo que encontró (MCP2515, ceros en flash, TCA9548A, MPU6050, cada
encoder con su cero y el estado del imán, el tiempo de las seis lecturas), luego una
línea por evento o rechazo, y una línea de estado cada segundo (pasada % 50 == 2).
Ejemplos:

```
# barc_node 0.1.0, CAN protocol 1, 250 kbps, loop 50 Hz
zero J2 refused: the arm is moving
zero J3 = 2048 (button)
J4: magnet too weak
tool: outputs 12 refused (a value is missing)
E1+E6 refused: the arm is armed
E2+E4 is not valid
status: link UP (central accepted, 40 ms unheard), enc 0x3F, i2c 3900 us (max 4100), mpu ok, tool 0, can ok tec 0 rec 0 reinits 1 rx lost 0, 120 s
```

Los números de los ejemplos son ilustrativos. No se espera que un firmware distinto en la
placa imprima estas líneas: la traducción de lo que el firmware
informa ocurre en el lado del PC, nunca en el firmware.

## Cada opción, con su valor por defecto

En `node_config.h` salvo que se indique otra cosa.

| Opción | Por defecto | Qué es |
|---|---|---|
| `NODE_LOOP_HZ` | 50 | pasadas por segundo; ANGLES a esta frecuencia |
| `NODE_SLOW_DIV` | 5 | NODE_STATUS, TILT, TOOL_STATUS cada 5 pasadas (10 Hz) |
| `NODE_DIAG_DIV` | 50 | DIAG y la línea de estado de la consola cada 50 pasadas (1 Hz) |
| `NODE_SLOT_STATUS` / `TOOL_A` / `TOOL_B` / `DIAG` / `TOOL_C` / `CONSOLE` | 0 / 1 / 2 / 3 / 4 / 2 | qué pasada del ciclo envía qué; DIAG y CONSOLE son espacios del ciclo de 50 pasadas, los demás del ciclo de 5 pasadas |
| `NODE_BOOT_USB_WAIT_MS` | 1500 | espera la consola USB al arrancar (los pines de la herramienta ya están en alta impedancia) |
| `NODE_PIN_*`, `NODE_BUTTON_PINS`, `NODE_TOOL_PIN0` | la tabla de pines | pines |
| `NODE_I2C_HALF_US` | 4 | medio tiempo de bit del I2C por software |
| `NODE_I2C_STRETCH_US` | 1000 | la mayor extensión de reloj que se espera |
| `NODE_I2C_CHECK_MS` | 2000 | período de la comprobación de las líneas del bus; el TCA9548A y el MPU6050 se vuelven a buscar cuando faltan |
| `NODE_TCA_ADDR_FIRST` / `LAST` | 0x70 / 0x77 | dónde se busca el TCA9548A |
| `NODE_ENC_CHANNELS` | {5, 6, 7, 2, 3, 4} | canal del TCA de J1..J6 |
| `NODE_MPU_CHANNEL` | 0 | canal del TCA del MPU6050 |
| `NODE_TCA_SKIP_MASK` | 0x00 | canales que nunca se seleccionan (bit n = canal n) |
| `NODE_AS5600_ADDR`, `_RAW_ANGLE`, `_STATUS`, `_AGC` | 0x36, 0x0C, 0x0B, 0x1A | dirección y registros |
| `NODE_MAGNET_BAD_READS` / `GOOD_READS` | 3 / 2 | el antirrebote de los eventos del imán |
| `NODE_MPU_ADDR_FIRST` / `LAST` | 0x68 / 0x69 | dónde se busca el MPU6050 |
| `NODE_TILT_ALPHA` | 0.98 | filtro complementario: peso del giroscopio |
| `NODE_TILT_ZERO_PASSES` | `NODE_LOOP_HZ` (50, 1 s) | pasadas promediadas para la referencia de la inclinación y el sesgo del giroscopio (al arrancar, cuando se vuelve a encontrar el MPU6050, y en `CMD_TILT_ZERO`); hasta que se toma la primera `MPU_OK` está en cero y la inclinación es 0 |
| `NODE_TEMP_HIGH_C` / `CRITICAL_C` / `HYST_C` | 70 / 85 / 5 | niveles de temperatura y la histéresis al bajar |
| `NODE_FLASH_MAGIC` | 0xA55606C2 | magic del sector de los ceros |
| `NODE_CAN_SPI_HZ` | 1000000 | reloj SPI hacia el MCP2515 |
| `NODE_CAN_CRYSTAL_MHZ` | 8 | el cristal de la PCB (solo se mapea 8) |
| `CAN_BITRATE_KBPS` (`can_protocol.h`) | 250 | 125, 250, 500 y 1000 se mapean al MCP2515 |
| `NODE_CAN_TX_WAIT_US` | 2000 | espera de TX ocupado mientras el enlace está arriba |
| `NODE_CAN_TX_WAIT_DOWN_US` | 0 | lo mismo mientras está caído |
| `NODE_CAN_RX_RING` | 32 | tramas que se conservan entre pasadas |
| `NODE_CAN_CHECK_MS` | 1000 | comprobación de salud y reinicio del MCP2515 |
| `NODE_CAN_REINIT_WHEN_SILENT` | 1 | enlace caído: reiniciar también cuando no llegó ninguna trama desde la última comprobación (0: solo cuando no responde o está en bus-off) |
| `NODE_CAN_FAILS_REINIT` / `TEC_REINIT` | 20 / 100 | reinicio mientras el enlace está arriba |
| `NODE_SERVO_DEFAULT_HZ` / `MIN_HZ` / `MAX_HZ` | 50 / 16 / 400 | frecuencia del servo (0 = por defecto) |
| `NODE_PWM_DEFAULT_HZ` / `MIN_HZ` / `MAX_HZ` | 1000 / 8 / 65535 | frecuencia del PWM (0 = por defecto) |
| `NODE_TOOL_INPUT_PULL` | 1 | el pull de una entrada digital: 1 arriba, 0 abajo, -1 ninguno |
| `NODE_LED_*` (`node_led.h`) | ver la tabla del LED | semiperíodos de parpadeo del LED y el tiempo de acción |
| `NODE_HOLD_ZERO_MS` / `NODE_HOLD_SAFE_MS` (`node_buttons.h`) | 2000 / 1000 | los tiempos de mantenido de los botones |
| `CAN_LINK_TIMEOUT_MS` (`can_protocol.h`) | 3000 | silencio tras el cual se pierde el enlace |
| `PICO_STDIO_USB_STDOUT_TIMEOUT_US` (`CMakeLists.txt`) | 20000 | la consola nunca retiene el lazo más de una pasada cuando el anfitrión deja de leer (el valor por defecto del SDK es 500 ms) |
| `PICO_BOARD` (`CMakeLists.txt`) | `pico` | 2 MB de flash, el sector de los ceros al final; los `waveshare_rp2040_plus_4mb` / `_16mb` del SDK dimensionan la flash con exactitud pero mueven ese sector |

## Compilar y grabar

Desde `projects/barc/firmware/`:

```bash
bash node/build.sh      # node/build/barc_node.uf2
bash node/flash.sh      # loads it onto the board
bash test/run.sh        # the host tests of the pure modules
```

`build.sh` toma el Pico SDK de `PICO_SDK_PATH` o de `~/pico/pico-sdk`. La
compilación comprueba las versiones del SDK y del compilador contra `../toolchains.env`
(`-DBARC_ALLOW_OTHER_TOOLCHAIN=ON` compila con otras y solo advierte).

`flash.sh` no recompila. Carga `node/build/barc_node.uf2` con `picotool`
cuando encuentra uno que llegue a la placa. En otro caso, un nodo que ejecuta este
firmware se reinicia en BOOTSEL abriendo su puerto serial USB a 1200 baudios,
y el UF2 se copia a la unidad `RPI-RP2` que muestra la placa. Un nodo que no
responde se pone en BOOTSEL manteniendo pulsado su botón BOOTSEL mientras se conecta el
USB. Desarma el brazo antes: mientras el nodo se reinicia la central no oye
ningún encoder.

## No implementado

- Los modos de herramienta `PWM_IN` y `FREQUENCY_IN`: el RP2040 los mide solo en el pin B de
  un segmento (T2, T4, ... T10), ocupando todo el segmento. Un puerto así es una
  entrada que lee 0 (`node_hw_tool_read_inputs` en `node_hw.cpp`).
- Entrada por consola: no se lee ningún comando, así que los ceros, la referencia de inclinación y la configuración
  de la herramienta llegan solo por CAN y desde los botones.
