> English version: [../../en/packages/barc_signal_examples.md](../../en/packages/barc_signal_examples.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_signal_examples

**Productores de señales para rutinas, como ejemplos funcionales.**

La carpeta del paquete es
[`projects/barc/ros2_ws/src/barc_signal_examples/`](../../../projects/barc/ros2_ws/src/barc_signal_examples/).
Una rutina lee y escribe señales declaradas en su sección `signals:` (ver
[`routines_guide.md`](../barc/routines_guide.md)). Este paquete contiene
ejemplos de los nodos que las alimentan. No forma parte de BARC: BARC conoce
estos nodos solo como tópicos, y nada de aquí se ejecuta a menos que se inicie
a mano.

| Qué | Dónde |
|------|-------|
| Un puente serie genérico: los pines de una placa como tópicos `std_msgs`, y de vuelta | El nodo `serial_bridge` |
| Una placa simulada que habla el mismo protocolo, para probar una rutina sin cable | `mode: simulated` |
| El lado de la placa, para Arduino Uno y ESP32-S3 | `sketch/serial_bridge/serial_bridge.ino` |
| Un archivo de pines para partir | `config/example_pins.yaml` |
| Una rutina que se mueve solo mientras se sostiene un hombre muerto | `routines/deadman_example.yaml` |
| Un doble toque con una sonda de contacto | `routines/probe_example.yaml` |

Otros productores viven en otra parte. Un botón del mando como señal es el
parámetro `signal_buttons` de `barc_gamepad_driver`. La sonda de contacto es la
torre palpadora, un proyecto fuera de BARC
([`projects/probe_tower`](../../../projects/probe_tower/README.md)), que
publica `/probe/x`, `/probe/y`, `/probe/z` y `/probe/contact` como
`std_msgs/Bool` a 20 Hz.

**Nada de esto es una función de seguridad.** Ninguna señal arma el brazo,
libera un paro ni cambia un modo, y el puente se niega a publicar en los
tópicos propios de BARC (los que comienzan con `/arm_`, `/ui/` o `/barc/`, y
`/estop_button`, `/jog_step` y `/joint_states`). Un hombre muerto leído a través
de un puente es una condición de la rutina; el paro de emergencia y los paros
de BARC son lo que hace segura la celda.

## Archivos del paquete

| Ruta | Qué contiene |
|------|---------------|
| `barc_signal_examples/serial_bridge.py` | El nodo `serial_bridge`, y los dos enlaces por los que habla: `SerialLink` (pyserial) y `SimLink` (la placa simulada). |
| `barc_signal_examples/config.py` | El archivo de pines: su lectura, y las reglas que deben cumplir un pin, un tópico y un puerto. |
| `barc_signal_examples/boards.py` | Qué puede hacer cada pin de cada placa. |
| `barc_signal_examples/protocol.py` | El protocolo de líneas: suma de verificación, codificar, decodificar. |
| `barc_signal_examples/fake_board.py` | El comportamiento del sketch en Python: la placa simulada. |
| `sketch/serial_bridge/serial_bridge.ino` | El lado de la placa. |
| `config/example_pins.yaml` | Un archivo de pines para un Arduino Uno. |
| `routines/deadman_example.yaml`, `routines/probe_example.yaml` | Las dos rutinas de ejemplo. |
| `setup.py`, `setup.cfg`, `package.xml`, `resource/` | Compilación; `setup.py` instala el README, `config/`, `routines/` y el sketch en la carpeta share del paquete, y el punto de entrada `serial_bridge`. |
| `test/test_protocol_and_config.py` | El protocolo, el archivo de pines y la placa falsa, sin ROS. |
| `test/test_bridge.py` | El puente en modo simulado, con rclpy. |
| `test/test_examples.py` | Las dos rutinas, compiladas por el compilador real. |
| `test/test_flake8.py` | La verificación de flake8 del paquete, solo para defectos. |

## El puente serie

```bash
# no board: a simulated one, its inputs set by hand
ros2 run barc_signal_examples serial_bridge --ros-args \
  -p pins_file:=$(ros2 pkg prefix barc_signal_examples)/share/barc_signal_examples/config/example_pins.yaml
ros2 topic pub --once /serial_bridge/simulate std_msgs/msg/String "{data: 'deadman=0'}"

# a board running the sketch
ros2 run barc_signal_examples serial_bridge --ros-args -p mode:=serial \
  -p port:=/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_XXXX-if00 \
  -p pins_file:=/path/to/pins.yaml
```

El nodo es `serial_bridge`. Cada pin de entrada del archivo de pines se
convierte en un publicador en su tópico, y cada pin de salida en una
suscripción a su tópico.

### Parámetros

| Parámetro | Valor por defecto | Qué |
|-----------|---------|------|
| `pins_file` | `""` (ninguno) | El archivo de pines (más abajo). Un archivo con cualquier problema no inicia nada, y dice por qué en el registro. |
| `mode` | `simulated` | `simulated` (una `FakeBoard` dentro del nodo) o `serial`. Cualquier otro valor se registra como error. |
| `port` | `""` (ninguno) | Modo serie: debe comenzar con `/dev/serial/by-id/`; cualquier otro nombre se rechaza. `/dev/ttyACM*` se rechaza porque, tras una reconexión, ese nombre puede ser la placa propia del brazo. Cuando no se puede abrir, el puente reintenta cada 2 s. |
| `baud` | `115200` | El del sketch. |
| `refresh` | `0.2` s | Cada salida se reenvía con esta frecuencia. La placa las baja todas a 0 tras 1 s sin una línea. |
| `silence` | `0.5` s | Una placa en silencio este tiempo: sus tópicos se detienen (y quedan obsoletos para la rutina), y el puente dice HELLO cada segundo hasta que responda. |

En modo simulado, `~/simulate` (`/serial_bridge/simulate`, `std_msgs/String`,
`"name=value"`) fija el nivel de un pin de entrada tal como lo leería la placa,
antes de `invert`: para un interruptor a tierra en `in_pullup`, `0` es
presionado. Para un pin `analog` el valor es la lectura cruda, hasta 1023 en el
Uno y 4095 en el ESP32-S3. Un nombre que no es un pin de entrada, o un valor
que no es un número, se registra como advertencia.

Cuando el nodo se cierra envía todas las salidas a 0 antes de irse.

### El archivo de pines

```yaml
board: uno            # uno | esp32s3
pins:
  - {name: deadman, pin: 7,  mode: in_pullup, topic: /cell/deadman, invert: true}
  - {name: lamp,    pin: 13, mode: out,       topic: /cell/lamp}
```

| Clave | Qué |
|-----|------|
| `name` | Letras minúsculas, dígitos y `_`, sin comenzar con un dígito: como llama `~/simulate` al pin. |
| `pin` | El número de la placa. **Uno:** 2 a 19 como pines digitales (A0 a A5 son 14 a 19); PWM en 3, 5, 6, 9, 10 y 11; analógico en 14 a 19. **ESP32-S3:** GPIO 1 a 18 (no 3), 21, 33 a 42, 47 y 48, para digital y PWM; analógico en 1 a 10 salvo 3 (ADC1). Los pines de strapping, USB, flash y UART del ESP32-S3 se rechazan. |
| `mode` | `in` e `in_pullup` publican `std_msgs/Bool`; `analog` publica `std_msgs/Float32`, 0 a 1 de la escala completa de la placa; `out` se suscribe a `std_msgs/Bool`; `pwm` se suscribe a `std_msgs/Float32`, 0 a 1 (enviado a la placa como 0 a 255). |
| `topic` | Absoluto (letras, dígitos, `_` y `/`), y no uno de los de BARC. Un pin por tópico. |
| `invert` | Opcional, para pines digitales (`in`, `in_pullup`, `out`): el tópico dice lo contrario del pin. |

Cualquier otra clave se rechaza, igual que un nombre, pin o tópico usado dos
veces. Un archivo de pines con cualquier problema no inicia nada: no se sirve
ningún pin, de modo que no se publica ni se suscribe ningún tópico y no se envía
nada a la placa.

Las entradas se publican como las informa la placa, que es cada 50 ms cambien o
no (y de inmediato ante un cambio), de modo que una rutina puede darles
`stale: 0.2` a `0.5` y ver un cable desconectado como desconocido. Un valor
desconocido se lee como falso donde se usa en una decisión.

### El protocolo (versión 1)

Líneas ASCII al estilo NMEA: `$`, los campos unidos por `,`, `*`, y el XOR de
los bytes entre `$` y `*` como dos dígitos hexadecimales. Una línea cuya suma de
verificación falla se descarta (el puente las cuenta en `dropped`), nunca se lee
como un valor erróneo.

| Dirección | Línea | Qué |
|-----------|------|------|
| host a placa | `$HELLO` | La placa reinicia cada pin y responde READY. |
| host a placa | `$CFG,<pin>,<IN\|IN_PULLUP\|OUT\|PWM\|ANALOG>` | Se envía por cada pin tras READY. |
| host a placa | `$SET,<pin>,<value>` | OUT 0/1, PWM 0 a 255. Se envía cuando cambia el tópico y se refresca cada `refresh`. |
| placa a host | `$READY,<board>,<protocol>,<analog max>` | El puente verifica el nombre de la placa y el protocolo contra el archivo de pines. Una discrepancia se registra como error y la placa no se usa. |
| placa a host | `$IN,<pin>,<value>` | Ante un cambio (antirrebote de 5 ms; para un pin analógico, un cambio de más del 1 % de la escala completa) y cada 50 ms. |
| placa a host | `$ERR,<text>` | Se registra como advertencia. |

La placa baja cada salida a 0 tras 1 s sin una línea del host. El sketch es la
referencia para el lado de la placa; `fake_board.py` sigue las mismas reglas en
Python, y las pruebas someten al puente y a la placa falsa a ellas (ninguna
prueba ejecuta el sketch).

## Las rutinas de ejemplo

- `deadman_example.yaml` va entre dos posiciones de junta tres veces (un
  `while`). Una `watch` sobre `not deadman` la pausa cada vez que se suelta el
  hombre muerto, o queda obsoleto (el `stale` de la señal es 0.3 s), y reanuda
  el movimiento interrumpido cuando se vuelve a sostener. También publica una
  lámpara en `/cell/lamp`: verdadero al inicio y falso al final. Para usar en
  su lugar un botón del mando, inicia el driver del mando con
  `signal_buttons: ["L1=/pad/deadman"]` y cambia el `sub:` de la señal.
- `probe_example.yaml` verifica que la sonda responde y no está tocando, baja
  hasta 5 cm (escalado de velocidad 0.05) con `stop_when: probe_z`, retrocede
  3 mm, baja de nuevo hasta 5 mm (escalado de velocidad 0.005), y publica la z
  del segundo toque (`/cell/surface_z`) y un texto de estado (`/cell/status`).
  No tocar es un fallo con su motivo, nunca un empuje más allá de la superficie.

Una rutina dice su herramienta, y BARC la ejecuta solo con esa herramienta
montada. `deadman_example.yaml` dice `tool: ar4_gripper`, una ficha de
`projects/barc/config/tools/`: cámbiala por la que esté en el brazo.
`probe_example.yaml` dice `tool: none`, una rutina hecha sin herramienta en el
brazo. Para trabajar desde la punta de la sonda, nombra en `tool:` una ficha
que la tenga: `make_tip_tool` de la torre palpadora escribe una
(`ar4_gripper_tip`) en la biblioteca de herramientas de BARC. La ficha
`example_probe.yaml` en `projects/barc/config/tools/` es otro ejemplo (un sensor
de distancia, una luz y una cámara), no la sonda de contacto.

Ambas rutinas se compilan con el compilador real en las pruebas.

## Pruebas

```
colcon test --packages-select barc_signal_examples
```

- `test_protocol_and_config.py` (sin ROS): las líneas y la suma de
  verificación, el archivo de pines con sus reglas, los nombres de puerto
  estables, y la placa falsa hablando el protocolo.
- `test_bridge.py` (rclpy, dominio 110, placa simulada): entradas, salidas,
  refresco, un cable desconectado y la reconexión, un archivo de pines
  defectuoso, y un puerto serie llamado `/dev/ttyACM0` que se rechaza.
- `test_examples.py`: las dos rutinas compilan sin problemas; la del hombre
  muerto tiene una vigilancia, y la de la sonda tiene dos movimientos con guarda
  sobre `probe_z`.
- `test_flake8.py`: la verificación de flake8 para defectos.

Ninguna prueba abre un puerto serie.
