> English version: [../../en/firmware/can_protocol.md](../../en/firmware/can_protocol.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# El protocolo CAN entre la central y el nodo

[`can_protocol.h`](../../../projects/barc/firmware/common/can_protocol.h) es el
contrato: es dueño de cada id, cada disposición y cada constante. Esta página lo
explica y dice qué hace cada placa con él. Ambas placas y las pruebas en el host
compilan el mismo encabezado, de modo que los dos extremos no pueden discrepar
en un id o una disposición; `test/test_can_protocol.c` empaqueta y desempaqueta
cada trama.

El protocolo es la versión 1 (`CAN_PROTOCOL_VERSION`). Las placas se describen
en [overview.md](overview.md), [node.md](node.md) y [central.md](central.md).

## El bus

| | Valor | Por qué |
|---|---|---|
| Velocidad | 250 kbps (`CAN_BITRATE_KBPS`) | Ambas placas la mapean: la central a la temporización TWAI de esa velocidad, el nodo a la temporización de bits del MCP2515 (cristal de 8 MHz). El SN65HVD230 y el MCP2515 admiten 1 Mbps; 125, 250, 500 y 1000 son las velocidades que mapea el código |
| Ids | estándar de 11 bits | Un id menor gana el arbitraje: el latido de la central, luego los ángulos |
| Carga útil | hasta 8 bytes, little endian | |
| Dirección por id | central a nodo: `0x0xx` y `0x2xx`; nodo a central: `0x1xx` y `0x3xx` | |

**Carga.** En régimen estable las placas envían estas tramas cada segundo:

| Tramas | Por segundo |
|---|---|
| latido de la central | 10 |
| ángulos A y B | 2 x 50 = 100 |
| estado del nodo | 10 |
| inclinación | 10 |
| estado de la herramienta (seis partes) | 6 x 10 = 60 |
| diagnósticos | 1 |
| Total | 191 |

Una trama estándar con 8 bytes de datos tiene 108 bits, más 3 bits de espacio
entre tramas: 111 bits. Con el peor caso de relleno de bits (24 más en los 98
bits desde el inicio de trama hasta el fin del CRC) tiene 135. Así que 191
tramas por segundo son como máximo 191 x 111 = 21 201 bit/s (8.5 % de 250
kbps), o 191 x 135 = 25 785 bit/s (10.3 %) con el peor relleno en cada trama.
La cuenta toma cada trama como de 8 bytes, lo que es una cota superior (la
inclinación tiene 6). Los eventos, la configuración de la herramienta (dos
tramas por puerto y un commit) y sus salidas (cuatro tramas y un commit) se
suman encima, solo cuando ocurren.

## El enlace es contrato propio de las placas

BARC nunca ve el enlace CAN. Oye solo a la central, que responde por el brazo
completo (las verificaciones de `ExecStatus` `CHECK_CAN` y `CHECK_NODE`, y el
paro `STOP_CAN_SILENT`).

1. La central envía su **latido** (`0x010`) a 10 Hz: su versión de protocolo, el
   estado del brazo (armado, un paro lo sostiene, el brazo se mueve) y si acepta
   al nodo.
2. El nodo envía su **estado** (`0x110`) a 10 Hz: su versión de protocolo, su
   versión de firmware, si acepta a la central, los encoders que leen y la
   situación de la herramienta.
3. Cada placa **acepta** a la otra mientras las tramas de la otra llegan con la
   misma `CAN_PROTOCOL_VERSION` y la última tiene menos de 3 s
   (`CAN_LINK_TIMEOUT_MS`). Una placa de otra versión nunca se acepta.
4. El enlace está **arriba** cuando ambas se aceptan mutuamente (cada una lo dice
   en su propia trama). La lista de verificación de armado de la central se
   niega a armar hasta que está arriba.
5. 3 s de silencio bajan el enlace en ambos lados:
   - la central hace un **paro silencioso** (`STOP_CAN_SILENT`) cuando el
     enlace está caído mientras un driver está encendido: las juntas frenan y no
     se corta ningún driver. BARC lo enclava, y rearmar necesita que el enlace
     vuelva a estar arriba;
   - el nodo pone la herramienta en su **estado de pérdida de CAN** (el
     `on_can_loss` de cada salida), sigue enviando, y reinicializa su MCP2515
     mientras no llega nada. Cuando el enlace vuelve envía el EVENT `LINK_UP`,
     y la central envía de nuevo la configuración de la herramienta.

El código de la central es `central_link.c` y `arm_hw.c`; el del nodo es
`node_link.c` y `node_main.cpp`.

## Tramas

| Id | De | Frecuencia | Carga útil |
|---|---|---|---|
| `0x010` latido | central | 10 Hz | `[0..1]` versión de protocolo, `[2]` banderas: b0 armado (todo driver ordenado encendido), b1 un paro sostiene, b2 acepta al nodo, b3 el brazo se mueve; `[3]` seq |
| `0x100` ángulos A | nodo | en cada pasada (50 Hz) | `[0]` seq, `[1]` válidos b0..b2 = J1..J3, `[2..7]` tres `uint16` |
| `0x101` ángulos B | nodo | en cada pasada | lo mismo para J4..J6, con el mismo seq que A |
| `0x110` estado del nodo | nodo | 10 Hz | `[0..1]` versión de protocolo, `[2]` banderas: b0 acepta a la central, b1 enlace arriba, b2 MPU ok, b3 todo cero guardado, b4 una configuración de herramienta aplicada; `[3..5]` versión de firmware X.Y.Z, `[6]` encoders leyendo b0..b5, `[7]` la situación de la herramienta |
| `0x200` cero | central | por orden | `[0]` junta 1..6, `[1]` seq |
| `0x201` cero de inclinación | central | por orden | sin carga útil. El nodo toma de nuevo la referencia de la inclinación; la central no la envía |
| `0x210` puerto de herramienta A | central | al configurar | `[0]` puerto 0..9, `[1]` modo, `[2..3]` frecuencia Hz, `[4..5]` mínimo crudo, `[6..7]` máximo crudo |
| `0x211` puerto de herramienta B | central | al configurar | `[0]` puerto, `[1]` acciones: on_estop b0..1, on_can_loss b2..3, safe_mode b4..5; `[2..3]` valor de paro, `[4..5]` valor de pérdida de CAN, `[6..7]` valor seguro |
| `0x212` commit de configuración de herramienta | central | tras los puertos | `[0..3]` seq de configuración, `[4..5]` puertos presentes b0..b9 |
| `0x220` salidas de herramienta | central | en un `set` | `[0]` seq (byte bajo), `[1]` primer puerto (0, 3, 6, 9), `[2..7]` tres `uint16` crudos |
| `0x221` commit de salidas de herramienta | central | tras los valores | `[0..3]` seq de salidas, `[4..5]` máscara de los puertos que toman su valor |
| `0x300` inclinación | nodo | 10 Hz | `[0..1]` roll, `[2..3]` pitch (`int16`, centésimas de grado), `[4]` temperatura en grados Celsius (`int8`), `[5]` banderas: b0 MPU ok, b1 alta, b2 crítica |
| `0x310` evento | nodo | cuando ocurre | `[0]` código, `[1]` junta o puerto (desde 1, 0 ninguno), `[2]` arg, `[3]` seq |
| `0x320` estado de herramienta | nodo | 10 Hz, seis tramas | `[0]` parte 0..5, `[1]` seq del conjunto; partes 0..2: `[2..7]` tres `uint16` crudos (puertos 3 x parte ..); parte 3: `[2..3]` T10 crudo, `[4]` situación; parte 4: `[2..5]` seq de salidas aplicado; parte 5: `[2..5]` seq de configuración aplicado |
| `0x330` diagnósticos | nodo | 1 Hz | `[0..1]` tiempo de las seis lecturas de encoder, en microsegundos, `[2..3]` errores I2C, `[4]` contador de errores CAN TX, `[5]` contador de errores CAN RX, `[6..7]` tiempo encendido en segundos |

La central lee el estado del nodo, los ángulos, la inclinación, los eventos y el
estado de la herramienta. No decodifica la trama de diagnósticos.

### Los ángulos

El ángulo propio de cada encoder **menos su cero**, en 4096 cuentas por vuelta,
envuelto a 0..4095 (bits 0..11). El bit 15 (`CAN_ANGLE_MAGNET_BAD`) dice que el
imán está fuera de rango (no detectado, demasiado débil o demasiado fuerte). Las
dos tramas con el mismo seq se leyeron en la misma pasada. Los encoders de J1,
J2, J3 y J5 están en la salida de la junta; los de J4 y J6 están en el motor. El
nodo no envía ningún valor multivuelta: **la central desenvuelve J4 y J6** y
guarda sus cuentas de vueltas en su flash (`arm_hw.c`, las juntas con
`encoder_on_motor` fijado).

### La herramienta

Los puertos T1..T10 son GP6..GP15 del nodo. Los modos, acciones y unidades
crudas son los de `arm_interfaces/ToolConfig` (los mismos números). Una
configuración viaja puerto por puerto y se aplica en su **commit**, toda a la
vez; las salidas funcionan igual. Un commit que nombra un puerto cuyas tramas
no llegaron todas no aplica nada: el nodo responde con el EVENT `TOOL_REFUSED` y
la central envía el conjunto de nuevo. El nodo acota cada salida a sus límites.
Aplica por su cuenta la situación en que está:

| Situación | Cuándo | Cada salida |
|---|---|---|
| `ESTOP` | el latido de la central dice que un paro sostiene | su `on_estop` |
| `CAN_LOSS` | el enlace está caído | su `on_can_loss` |
| `SAFE_MODE` | E1+E6 sostenidos 1 s | su `safe_mode` |

El paro del brazo **detiene la herramienta pero no la bloquea**: cada salida
hace su `on_estop` una vez (un destornillador o cualquier herramienta en
movimiento debe detenerse), y después de eso las salidas de la central siguen
obedeciéndose, así que BARC puede abrir una pinza. Con el enlace caído se
rechazan: solo E1+E6, el modo seguro, manda la herramienta entonces. De vuelta
a `NORMAL`, nada se mueve hasta que la central lo ordene.

### Eventos

La central convierte cada evento en una línea del registro de BARC, con las
palabras de `node_words.c`.

| Código | Nombre | Junta | Arg | Las palabras de la central |
|---|---|---|---|---|
| 1 | `ZERO_DONE` | junta | 1 botón, 2 comando | `node: J<n> zero set (button)` o `(command)` |
| 2 | `ZERO_REFUSED` | junta | motivo, abajo | `node: J<n> zero refused: <reason>` |
| 3 | `INVALID_COMBO` | ninguna | los botones sostenidos (b0 E1 .. b5 E6) | `node: E2+E4 is not a valid combination` |
| 4 | `SAFE_MODE` | ninguna | 1 hecho, 0 la herramienta no tiene, 2 rechazado (armado) | `node: tool safe mode applied`, `not defined for this tool`, o `refused: the arm is armed` |
| 5 | `MAGNET_BAD` | junta | | `node: J<n> encoder magnet out of range` |
| 6 | `MAGNET_OK` | junta | | `node: J<n> encoder magnet back in range` |
| 7 | `ENCODER_LOST` | junta | | `node: J<n> encoder lost` |
| 8 | `ENCODER_BACK` | junta | | `node: J<n> encoder back` |
| 9 | `MPU_LOST` | ninguna | | `node: tilt sensor lost` |
| 10 | `MPU_BACK` | ninguna | | `node: tilt sensor back` |
| 11 | `TEMP` | ninguna | 0 normal, 1 alta (70 C), 2 crítica (85 C) | `node: temperature normal`, `high` o `critical` |
| 12 | `LINK_UP` | ninguna | | `node: CAN link up` |
| 13 | `I2C_BUS_FAULT` | ninguna | | `node: I2C bus fault` |
| 14 | `TOOL_REFUSED` | el primer puerto que falta (desde 1, 0 ninguno) | motivo, abajo | `node: tool T<n> <reason>` |

Motivos de `ZERO_REFUSED` (`CAN_ZREF_*`):

| Arg | Nombre | Significado | Lo produce |
|---|---|---|---|
| 1 | `ARMED` | el brazo está armado | ninguna placa. Está definido, y la central lo decodifica (`node_words.c`, `arm_hw.c`), pero el nodo nunca lo envía |
| 2 | `ENCODER` | ese encoder no lee | el nodo, para un comando y para un botón |
| 3 | `JOINT` | no existe esa junta | el nodo, para un comando |
| 4 | `NO_LINK` | el enlace está caído | el nodo, para un comando y para un botón |
| 5 | `MOVING` | el brazo se mueve | solo los botones del nodo |

Motivos de `TOOL_REFUSED` (`CAN_TREF_*`): 1 una configuración con una trama
perdida (no se aplicó nada; la central la envía de nuevo), 2 salidas con una
trama de valor perdida (la central las envía de nuevo), 3 salidas con el enlace
caído o sin ninguna configuración aplicada.

Los eventos que responden a un comando llevan su seq (un cero por comando; un
commit de herramienta, en su byte bajo). Un cero por botón y todo evento propio
del nodo llevan 0.

### Cero

La central ordena un cero con `CMD_ZERO` tras sus propias verificaciones
(`arm_hw_zero`): que no exista la junta, que el brazo se mueva, que el enlace
esté caído, o que ese encoder no lea, lo rechazan antes de enviar nada. Espera 1
s la respuesta del nodo; ninguna cuenta como rechazo por el bus CAN. En el nodo,
un cero **por comando** se rechaza solo por: no existe la junta, el enlace no
está arriba, el encoder no lee ahora. El nodo no tiene verificación de armado ni
de movimiento para un comando: la central rechaza un cero mientras el brazo se
mueve, y si un brazo armado puede ponerse en cero es regla de BARC. En
`ZERO_DONE` la central reinicia la cuenta de esa junta, también sus vueltas.

### Los botones del nodo

E1..E6 siguen el orden de las juntas.

| Sostenido | Qué |
|---|---|
| un botón, 2 s | el cero de esa junta, con el enlace arriba y el brazo sin moverse (el `CAN_HB_MOVING` del latido); de lo contrario `ZERO_REFUSED` con `NO_LINK` o `MOVING`. Un brazo armado que está quieto puede ponerse en cero |
| E1+E6, 1 s | el modo seguro de la herramienta, permitido desarmado o con el enlace caído; rechazado cuando el brazo está armado y el enlace arriba |
| cualquier otra combinación | nada; `INVALID_COMBO` |

Una vez que dos botones se sostuvieron juntos, no se dispara ningún cero hasta
que todos los botones estén arriba. Los tiempos de sostén son `NODE_HOLD_ZERO_MS`
y `NODE_HOLD_SAFE_MS` en `node_buttons.h`.

## Versiones

`CAN_PROTOCOL_VERSION` versiona solo el bus: sus ids y el formato y significado
de cada trama. Es independiente de la versión propia de cada placa
(`central/version.txt`, `node/version.txt`). La versión de firmware del nodo
viaja en su estado solo para mostrarse; no interviene en aceptarlo. La central
rechaza a un nodo de otra versión de protocolo (`CHECK_NODE`), y el nodo no
acepta a una central de otra. Un cambio de cualquier disposición de aquí es una
versión nueva, con ambas placas actualizadas juntas y `test/test_can_protocol.c`
cambiado a propósito.
