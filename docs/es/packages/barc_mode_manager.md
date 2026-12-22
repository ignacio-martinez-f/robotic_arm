> English version: [../../en/packages/barc_mode_manager.md](../../en/packages/barc_mode_manager.md)
> Ambos archivos tienen la misma estructura; se cambian juntos.

# barc_mode_manager

**Informa qué está haciendo el sistema y decide qué aceptará.** Es el único
lugar donde vive esa política, de modo que ningún otro nodo tiene que deducirla:
leen las banderas de `/system_state` y obedecen.

**Autoriza, nunca ordena movimiento.** Nada aquí publica una trayectoria, un jog
ni una meta, y el nodo no tiene clientes de ningún tipo. `motion_controller` es
el único nodo que convierte una solicitud autorizada en movimiento, y mantener
separados esos dos trabajos es lo que permite responder "quién movió el brazo"
con un solo nombre. Para el sistema completo, véase
[`architecture.md`](../barc/architecture.md).

## Archivos del paquete

La carpeta del paquete es `projects/barc/ros2_ws/src/barc_mode_manager/`, y el
módulo de Python es `barc_mode_manager/` dentro de ella. La clase del nodo
`ModeManager` se arma a partir de clases parciales (mixins), una por
responsabilidad. Comparten el estado de un solo objeto, y cada una enumera en la
docstring de su módulo los atributos del nodo que lee y escribe. Las pruebas
acceden a ese estado (`node._enabled`, `node._base`), y por eso es un solo objeto
y no varios.

| Archivo | Responsabilidad |
|------|----------------|
| `mode_manager_node.py` | El mapa del nodo: encabezado, imports, la clase que reúne los mixins, su cableado (`__init__`: cada parámetro, publicador, suscripción, servicio y temporizador) y `main`. |
| `names.py` | Cómo se nombran los modos y las causas de alarma en los registros y en los textos de estado: `MODE_NAMES`, `ALARM_NAMES`. Lo comparten varios mixins. |
| `mode.py` (`ModeMixin`) | El modo informado y su precedencia, la espera tras una meta, qué se puede iniciar (`_permissions`), `~/set_mode` y las tablas `REQUESTABLE` / `HOW_TO_ENTER`. |
| `system_state.py` (`SystemStateMixin`) | Construir y publicar `/system_state` (`SOURCE_FOR_MODE`), y registrar los cambios de modo que nadie anunció. |
| `link.py` (`LinkMixin`) | El puerto y el enlace: NO_PORT y DISCONNECTED, `/link_ok` y su expiración, `/link_state` y las sesiones, el texto del banner. |
| `tool_change.py` (`ToolChangeMixin`) | TOOL_CHANGE: entrar desde `/tool_state` o desde el planificador, salir, su alarma por tiempo agotado. |
| `alarms.py` (`AlarmsMixin`) | La alarma vigente: `~/raise_alarm`, `~/clear_alarm`, retirar un aviso, descartar las alarmas del puerto al hacer Close. Contiene las tablas de severidad y de acciones. |
| `estop.py` (`EstopMixin`) | El enclavamiento del paro y sus dos fuentes: el botón, `~/estop`, los paros silenciosos, `~/rearm`. |
| `drives.py` (`DrivesMixin`) | Los drivers: `~/enable`, `~/disable`, `~/homed`, `~/set_driver`, y la disposición del brazo real. |
| `work_spaces.py` (`WorkSpacesMixin`) | El marco de referencia, los espacios de trabajo y sus ceros, y sus marcos en `/tf_static`. |
| `position.py` (`PositionMixin`) | `/arm_position`: BPos, MPos y WPos. |
| `launch/mode_manager.launch.py` | Levanta el nodo por sí solo (argumento `require_link`). |
| `test/` | Las pruebas (sección "Pruebas"). |

## El estado se informa, no se concede

Modelado según un controlador CNC, que muestra Idle / Run / Jog en lugar de pedir
a un operador que declare un modo antes de enviar un `G1`. **IDLE es el estado
base**; pedir el trabajo es lo que selecciona los demás, y terminan por sí solos.

```
IDLE  --a jog step-->  JOG    --increment done------>  IDLE
IDLE  --a goal------>  MOVE   --it got there-------->  ARRIVED ------> IDLE
                              --out of reach------->  UNREACHABLE --> IDLE
IDLE  --a routine----->  AUTO   --routine finished------>  IDLE
IDLE  <--set_mode-->   TEACH   the one state you ask for
IDLE  --another tool-->  TOOL_CHANGE  --planner has it-->  IDLE
```

El nodo no concede MOVE para luego esperar que alguien lo use. Se suscribe a
`/execution_state`, que `motion_controller` publica porque es el único nodo que
puede saberlo, e informa el estado que sigue.

Lo que sí decide es si el trabajo puede **iniciarse siquiera**: un paro, una
alarma bloqueante, un enlace caído, un cambio de herramienta o los drivers
apagados rechazan toda solicitud, y ese rechazo es la autoridad.

Todos los modos de `SystemState`:

| Modo | Valor | Se entra por |
|------|-------|-----------|
| `MODE_IDLE` | 0 | Estado base. |
| `MODE_JOG` | 1 | `ACTIVITY_JOG` en `/execution_state`. |
| `MODE_MOVE` | 2 | `ACTIVITY_GOAL`. |
| `MODE_AUTO` | 3 | `ACTIVITY_ROUTINE`. |
| `MODE_ESTOP` | 4 | El enclavamiento del paro (sección "El paro de emergencia"). |
| `MODE_ALARM` | 5 | Una alarma vigente que no es un `NOTICE`. |
| `MODE_TEACH` | 6 | `~/set_mode`. |
| `MODE_ARRIVED` | 7 | Una meta que terminó bien, sostenida durante `arrival_hold`. |
| `MODE_UNREACHABLE` | 8 | Una meta que no pudo alcanzarse, sostenida durante `unreachable_hold`. |
| `MODE_NO_PORT` | 9 | Ningún puerto elegido. |
| `MODE_DISCONNECTED` | 10 | Un puerto elegido que no responde. |
| `MODE_TOOL_CHANGE` | 11 | El planificador no tiene la herramienta montada. |
| `MODE_DISABLED` | 12 | Los drivers están apagados. |

**`~/set_mode` acepta IDLE y TEACH** (`REQUESTABLE`), además de `MODE_ESTOP`, que
se atiende antes de cualquier verificación como cortesía hacia los llamadores que
solo conocen `set_mode`; un botón de paro debería usar `~/estop`. Pedir cualquier
otro estado se rechaza indicando la forma real de entrar en él, por ejemplo
`"MOVE is not requested, it is
reported: send a goal to move_to_position"`, de modo que quien pide un estado
sabe qué trabajo lo produce en lugar de recibir un rechazo seco. Un modo sin
entrada en `HOW_TO_ENTER` se rechaza con `"<name> cannot be requested"`.

Una solicitud de IDLE o TEACH se verifica en este orden, y el primer fallo es la
respuesta:

1. TEACH sin puerto abierto: `no port open` (IDLE se sigue aceptando).
2. Una alarma bloqueante: `alarm active (<cause>); clear it first`.
3. Un paro enclavado: `estop is latched; call rearm first`.
4. TEACH con los drivers apagados, o antes del primer HOME: `the arm is disabled:
   enable it first` o `the first HOME is not done yet`.
5. TEACH con un enlace que prohíbe el movimiento: la razón del enlace.
6. Una solicitud distinta de IDLE mientras el brazo se mueve, sin `force`: `motion in
   progress; stop it first or use force`. `force` omite solo esta última verificación.

### `mode` y `base_mode` son preguntas distintas

`mode` es lo que el brazo hace **ahora**. `base_mode` es a lo que vuelve cuando
eso termina: IDLE o TEACH.

**Una interfaz debe basarse en `base_mode`, no en `mode`.** Hacer jog dentro de
una sesión de enseñanza informa honestamente `mode` JOG mientras el brazo se
mueve, y una interfaz basada en `mode` desmontaría y reconstruiría su panel de
enseñanza con cada empujón del stick. `mode` va en el encabezado; `base_mode`
decide qué hay en pantalla.

`base_mode` baja a IDLE con un paro (y con su liberación), al perder el brazo
(CONNECTED a cualquier otro estado), con `~/disable` y con `~/clear_alarm`: una
sesión de enseñanza no sobrevive a ninguno de ellos, y entrar en TEACH vuelve a
ser una decisión.

### Precedencia

El modo que se informa es el primero que aplique en

```
NO_PORT or DISCONNECTED > ALARM > ESTOP > TOOL_CHANGE > DISABLED > activity > arrival hold > base
```

Una falla tiene prioridad sobre la actividad: el brazo puede seguir
desacelerando una rutina cuando llega el paro, e informar AUTO porque la
actividad aún no se ha despejado diría lo contrario de la verdad. DISABLED viene
después de ALARM, ESTOP y TOOL_CHANGE, que dicen más sobre qué hacer.

### Las banderas de permiso dicen qué está autorizado, no qué puede iniciarse

`allow_jog` / `allow_goal` / `allow_routine` responden "¿está autorizado este
**tipo** de movimiento?", no "¿puede iniciarse uno en este instante?". Todas son
falsas sin puerto, con un enlace que prohíbe el movimiento, con un paro
enclavado, con una alarma bloqueante, durante un cambio de herramienta, con los
drivers apagados, con un driver fijado a mano y durante la espera posterior a una
meta. En los demás casos:

| Situación | jog | meta | rutina |
|-----------|-----|------|---------|
| Drivers encendidos, primer HOME sin hacer | no | sí | no |
| Un jog en curso | sí | no | no |
| Una meta en curso | no | sí | no |
| Una rutina en curso | no | no | sí |
| Base TEACH, en reposo | sí | sí | no |
| Base IDLE, en reposo | sí | sí | sí |

`motion_controller` vuelve a leer su propia bandera **mientras se ejecuta** (entre
los segmentos de una rutina, antes de cada incremento de jog), de modo que la
bandera que corresponde a lo que tiene el brazo se mantiene verdadera. Ponerla en
falso porque el brazo está ocupado haría que una rutina en curso retirara su
propia autoridad en el primer límite de segmento y se abortara a sí misma.

Las otras dos pasan a falso, de modo que las banderas siguen diciendo qué se
ofrece. **Si puede iniciarse una segunda solicitud del mismo tipo se resuelve
dentro de `motion_controller`**, que reclama el brazo bajo un cerrojo: la
exclusión mutua necesita un instante, y un tópico siempre va al menos un mensaje
atrasado. Para atenuar un control, lee `motion_active`.

**`authorised_source` se deriva del modo, no de quién tiene el brazo.** Es una
consulta en `SOURCE_FOR_MODE`: JOG, MOVE y TEACH publican `SOURCE_GUI`, AUTO
publica `SOURCE_ROUTINE`, y todos los demás modos (IDLE, ESTOP, ALARM, ARRIVED,
UNREACHABLE, TOOL_CHANGE, DISABLED, NO_PORT, DISCONNECTED) caen en
`SOURCE_NONE`. `SOURCE_JOY` no la emite nadie. El arbitraje entre la botonera y la pantalla vive en `input_router._claim`, el único nodo que puede ver
cuál de los dos se está tocando. Trata el campo como reservado: nada más en el
espacio de trabajo lo lee.

## El fin de una meta es un estado, y se retira solo

Una meta que termina y una meta que nunca fue alcanzable dejan ambas al brazo
quieto, y durante un cuadro se verían exactamente como IDLE. Por eso el fin de una
meta se **sostiene** un momento y se informa: `ARRIVED` cuando `ExecutionState`
vuelve con `ENDED_OK` o `ENDED_NONE`, `UNREACHABLE` cuando vuelve con
`ENDED_UNREACHABLE`. Las metas canceladas y fallidas no dan señal: el registro ya
las explicó.

**No se autoriza nada mientras dura la espera.** Eso es lo que hace verdadera la
señal: tres clics sobre un destino fuera de alcance no apilan tres metas antes de
que alguien haya visto que la primera no funcionó. `UNREACHABLE` es una
advertencia, no una alarma: `alarm_cause` se mantiene en `ALARM_NONE`, `base_mode`
no se toca, y los permisos vuelven de inmediato cuando expira la espera.

Solo una **meta** la provoca, no un jog ni una rutina. La prueba en `_on_execution`
es que la actividad que acaba de terminar sea `ACTIVITY_GOAL`, y un jog es la
razón por la que debe ser así: un jog es una actividad que empieza y termina en
cada incremento, de modo que una señal en cada uno parpadearía al ritmo del stick
y bloquearía el paso siguiente.

**La espera termina sin que nadie llame a nada**, y por eso el cambio de modo se
detecta en `_publish_state()` comparando con `_last_mode` y no en los callbacks.
`_holding()` simplemente pasa a falso en algún ciclo y ningún callback se ejecuta
para notarlo. Si se detectara en `_on_execution`, el estado publicado volvería a
IDLE con los permisos abiertos mientras `status_message` aún dijera UNREACHABLE y
el registro nunca anotara el regreso; la GUI imprime ese texto en su línea de
detalle.

Quien cambia el modo a propósito llama primero a `_transition_explained()`, que
se atribuye la transición que está a punto de causar. Sin eso el mismo cambio
aparece dos veces en `/ui/event_log`: la línea que escribió el llamador, y la
genérica `IDLE -> ESTOP` que viene detrás.

Las dos esperas son `arrival_hold` y `unreachable_hold`, ambas de 1.5 s por
defecto. Son parámetros separados a propósito: uno cubre un brazo que acaba de
detenerse y el otro una meta que nunca lo movió, de modo que uno puede durar más
sin que el otro cambie.

La espera usa `time.monotonic()` (`_now()`) y no el reloj de ROS, porque mide
cuánto tiempo lleva una señal en pantalla, no cuánto tiempo simulado ha pasado.
Bajo `use_sim_time` son dos magnitudes distintas, y un simulador en pausa
congelaría la señal.

## Sin puerto y desconectado: los dos modos del enlace

El programa trabaja con un **puerto** a la vez (el simulador, USB o WiFi), y
`link_manager` es el nodo que lo abre, lo cierra y lo reintenta. Este nodo no
decide nada de eso. Lee `/link_state` (retenido) y deriva de él dos modos:

| Modo | Cuándo | Qué significa | Salida |
|------|------|---------------|---------|
| `MODE_NO_PORT` (9) | aún no se recibió `/link_state`, o `port` es `PORT_NONE` | nadie ha elegido un puerto. No falta nada y nada falló | elegir uno: `connect` por la puerta |
| `MODE_DISCONNECTED` (10) | hay un puerto fijado y `phase` no es `PHASE_CONNECTED` | se pidió y el brazo no responde por él: aún está llegando (`CONNECTING`), se perdió (`LINK_LOST`) o se desistió (`FAILED`) | esperar la reconexión, arreglar el cable, o cerrar el puerto e intentar con otro |

**Por qué dos y no uno.** Por la misma razón por la que ESTOP y ALARM son dos con
los mismos permisos: lo que los distingue es quién lo causó y cuál es la salida.
Un modo con dos textos pintaría "no has elegido" y "lo que elegiste no responde"
del mismo color, y el color del banner es lo primero que cualquiera lee.
`DISCONNECTING` cuenta como sin puerto: `link_manager` lo publica con `port` ya en
`PORT_NONE`, porque la decisión de dejar el puerto se toma al presionar Close.

**Están por encima de todo.** Sin enlace no se sabe nada del brazo, e informar
ESTOP o ALARM afirmaría algo que no se puede ver. El enclavamiento y la alarma se
**conservan por debajo** y vuelven a mostrarse en cuanto regresa el enlace: un
paro presionado en NO_PORT se reconecta como ESTOP. Mientras tanto
`status_message` lo dice, y el cuadro de alarma de la GUI lee `alarm_cause` aparte
del modo. Un Close pedido por el operador es la única excepción, y solo para las
alarmas cuya fuente era el puerto (sección siguiente).

**Los permisos son todos falsos**, y `_permissions()` lo dice por sí mismo en lugar
de dejarlo a `/link_ok`: sin watchdog en ejecución, o con
`require_link_for_motion` apagado, `link_ok` lee verdadero, y un jog pedido en
NO_PORT pasaría de otro modo como autorizado.

**Qué se rechaza.** `~/set_mode` TEACH responde `no port open` (IDLE se sigue
aceptando). `~/rearm` responde `no link to the arm: cannot rearm`, incluso sin
nada enclavado: rearmar afirma que el brazo está en condiciones de moverse, y no
se puede ver. `~/enable` responde `no arm connected: open a port first`. `~/estop`
**nunca** se rechaza: detener no necesita enlace.

**`status_message` sigue la fase**, reconstruido desde `/link_state` en cada
publicación, porque la fase avanza sin llamar a nada aquí:

| Fase | `status_message` |
|-------|------------------|
| ninguna recibida, `PHASE_NO_PORT` | `no port: choose one and press Open` |
| `DISCONNECTING` | el `detail` tal como llega, o `closing the port` cuando está vacío |
| `CONNECTING` | `connecting over X: <detail>`, o `connecting over X` sin detalle |
| `LINK_LOST` | `link lost over X; retrying` |
| `FAILED` | `no answer over X: <detail>`, la razón que dio `link_manager`; con `detail` vacío, o igual al texto genérico, `no answer over X; close the port and try another` |

con `X` el puerto (`SIM`, `USB`, `WIFI`) y, cuando el paro está enclavado por
debajo, el sufijo `; stop latched, rearm on reconnecting`.

### Qué sobrevive al cierre del puerto

**Una alarma vive tanto como su fuente; el paro vive tanto como el operador
decida.** Cerrar el puerto no es un veredicto sobre el brazo, así que cuando
`/link_state` llega a `PHASE_NO_PORT` **desde `DISCONNECTING` o `FAILED`** (un
Close que pidió el operador) el nodo clasifica la alarma vigente según su origen:

| Vigente | En un Close pedido | Por qué |
|----------|----------------------|-----|
| `estop_sw`, `estop_latched`, `estop_hw` | **se conserva** | Un paro es una decisión, no un informe; lo baja `~/rearm`, con el brazo a la vista. El botón físico se vuelve a leer del brazo al reconectar. |
| Las causas del brazo: `ALARM_ENCODER_MISMATCH`, `ALARM_ENCODER_LOST`, `ALARM_ENCODER_BUS`, `ALARM_JOINT_LIMIT`, `ALARM_HOMING_FAILED`, `ALARM_TILT`, `ALARM_DRIVER_FAULT`, con cualquier severidad, `DEENERGISE` incluida | se descartan | Su fuente está desconectada. Si la falla sigue ahí, el brazo la vuelve a informar en el puerto siguiente y el watchdog la refleja. En el simulador no vuelve: el brazo virtual se reinicia por completo. |
| Las de la pila del puerto: un `ALARM_OTHER` cuyo detalle se compone solo de partes que empiezan con `link_manager: ` | se descartan | Se va con la pila. |
| Las del sistema: `ALARM_ROUTINE_INVALID`, y cualquier otro `ALARM_OTHER` (un nodo que no está en ejecución, un nodo que dejó de responder, ningún `/system_state`, una falla del brazo sin nombre, que no se distingue por su número) | **se conservan** | Su causa no depende del puerto. También se conservan cuando una alarma más leve ha sobrescrito después la causa y el detalle sobre una enclavada (más abajo). |

Cualquier causa que estas tablas no conozcan se conserva: quedarse es el lado
prudente. `ALARM_ROUTINE_FAILED` está en ese caso.

**La marca del sistema.** Una ranura de alarma guarda lo último que llegó, y una
alarma más leve sobrescribe causa y detalle incluso cuando no baja la severidad:
un "no está en ejecución" cubierto por un aviso del brazo se leería como un `TILT`,
y el Close se lo llevaría. Por eso `~/raise_alarm` recuerda, hasta el siguiente
`~/clear_alarm`, si se ha levantado una alarma de sistema con enclavamiento (no
`NOTICE`). Mientras está activa, un Close no descarta nada y un aviso que se va no
la retira. Un `NOTICE` del sistema (un nodo opcional que se quedó callado) no se
enclava: se conserva en un Close, y se retira como cualquier aviso.

Un `LINK_LOST` no es un Close: el puerto sigue fijado, no se descarta nada, y
todo vuelve a mostrarse cuando regresa el enlace. Una alarma del brazo conservada
tras un Close se reconectaría como `DISCONNECTED -> ALARM` con `/active_alarms`
vacío, y por eso un Close pedido se lleva consigo las alarmas del brazo. El
watchdog hace su parte olvidando la última falla del brazo y sus juntas cuando la
fase sale de CONNECTED, de modo que `/active_alarms` tampoco las lleva.

**Perder el brazo baja la base a IDLE.** Cuando `/link_state` pasa de CONNECTED a
cualquier otra cosa, `base_mode` pasa a IDLE y los drivers se desarman (sección
siguiente).

**Una sesión nueva vacía el búfer de tf, y nada más que sea una decisión.** Una
conexión es una sesión. `link_manager` cambia `session` en `/link_state` cada vez
que llega a CONNECTED; cuando este nodo ve que cambia (comparado por cambio, no
por incremento, porque un `link_manager` reiniciado cuenta desde 0 otra vez) llama
a `clear()` sobre el búfer de tf en el que `~/set_zero` busca la punta, y desarma
los drivers. Ese búfer es el único estado de aquí derivado del tiempo, y sobrevive
al puerto: sin vaciarlo, una consulta justo después de reconectar respondería con
la última transformada de la sesión anterior, y el cero quedaría marcado donde el
brazo no está. Las transformadas estáticas sobreviven al `clear()` (tf2 las guarda
en una caché que `clear()` no vacía), lo cual importa porque `/tf_static` es
retenido y no se republica con un temporizador. El enclavamiento del paro, el modo
base y los ceros de trabajo son decisiones y nunca se vacían: viven aquí, en un
nodo que no se reinicia con el puerto, precisamente para que lo sobrevivan.

## Un cambio de herramienta también es un estado

`move_group` planifica para el TCP de la herramienta montada cuando arrancó, de
modo que tras un cambio de herramienta planifica, durante unos segundos, para una
herramienta que ya no está en el brazo. `MODE_TOOL_CHANGE` (11) cubre ese
intervalo:

| Modo | Cuándo | Qué significa | Salida |
|------|------|---------------|---------|
| `MODE_TOOL_CHANGE` | `/tool_state` trae otro TCP (u otro nombre) que el último con el que respondió el planificador (`ExecutionState.model_tcp`), o `model` es `MODEL_STALE` | el planificador aún no tiene la herramienta montada; `link_manager` está relanzando `move_group` con ella | esperar: sale por sí solo cuando llega un `MODEL_OK` cuyo `model_tcp` es el TCP de la herramienta montada |

Se entra **de inmediato**, desde `/tool_state`, en lugar de en la siguiente
revisión que `motion_controller` hace del planificador, porque una meta enviada en
ese segundo ya se planificaría para la herramienta anterior. Los TCP se comparan
con una tolerancia (`TCP_POS_TOL` 0.5 mm, `TCP_ANGLE_TOL` 0.002 rad). Mientras
dura, todo `allow_*` es falso y solo se acepta el paro; ESTOP y ALARM tienen
prioridad sobre él, y sin puerto no se informa en absoluto (un cambio en curso se
descarta cuando el puerto se va). No se sale mientras `link_manager` siga
informando `reloading` en `/link_state`: en el simulador el brazo se genera de
nuevo y sus controladores regresan después del planificador.

Uno que dura `tool_change_timeout` levanta `ALARM_OTHER` con `SEVERITY_BLOCK`,
porque un planificador que no regresa con la herramienta nueva no lo hará por
esperar más.

## Los drivers son un estado: DISABLED, y el primer HOME

| Modo / bandera | Cuándo | Qué está autorizado | Salida |
|------|------|---------------|---------|
| `MODE_DISABLED`, `drives_enabled` falso | cada sesión nueva, un paro (liberado, sigue en DISABLED: `rearm_due` si estaba armado), una alarma `SEVERITY_DEENERGISE`, un puerto perdido o cerrado, `~/disable` | ningún movimiento (lo que no lo necesita sigue permitido: un cero, `~/set_driver`) | `~/enable`: el armado, también llamado el rearmado |
| habilitado, `homed` falso | desde `~/enable` hasta `~/homed` | solo una meta: el primer HOME, que `input_router` envía sin planificar | termina el HOME: `input_router` llama a `~/homed` |
| habilitado, `homed` verdadero | tras el primer HOME | todo lo que permitan las demás reglas | `~/disable`, o cualquiera de las causas anteriores |
| `MODE_DISABLED`, `drivers_by_hand` verdadero | `~/set_driver`: drivers cambiados a mano, armado o desarmado; también un puerto perdido o cerrado en un brazo real que tenía J2, J3 o J5 encendidos | ningún movimiento | `~/enable`, que vuelve a encender todos los drivers con `homed` falso; o `~/disable`, o cualquiera de las causas anteriores |

DISABLED tiene por encima a ALARM, ESTOP y TOOL_CHANGE, y en él se puede cambiar
de herramienta. TEACH no puede iniciarse con los drivers apagados ni antes del
primer HOME. Este nodo solo conserva el estado: la orden al brazo es de
`system_watchdog`, a partir de `SystemState.drives`, igual que el paro. El
protocolo completo, y por qué el primer HOME va sin los límites de software, está
en [`architecture.md`](../barc/architecture.md), "Habilitar el brazo: el
protocolo de encendido". Pruebas: `test/test_drives.py`,
`test/test_drivers_by_hand.py`.

**`SystemState.drives`** es la máscara de los drivers ordenados encendidos, un bit
por junta (el bit j es `joint_(j+1)`): 63 cuando está armado, 0 cuando está
desarmado (DISABLED, un paro incluido), y la máscara manual tras `~/set_driver`.
`drives_enabled` sigue siendo el booleano "el brazo está armado". Lo que el
firmware hizo con la orden no está aquí: está en `/arm_readiness`
(`ArmReadiness.drives`), por ejemplo J2, J3 y J5 aún sosteniendo tras un paro.

**Liberar un paro deja el brazo en DISABLED.** `~/rearm` baja el enclavamiento y
no energiza nada; el brazo real mantiene a J2, J3 y J5 sosteniéndolo. Si estaba
armado cuando llegó el paro, se activa **`rearm_due`**, y la interfaz llama a su
siguiente armado *Rearm*. Ese armado es `~/enable`, exactamente igual que el
primero: la verificación de disposición de más abajo, todos los drivers
encendidos, el primer HOME; limpia `rearm_due`. El estado dice `stop released,
DISABLED: rearm to work`, o `stop released, DISABLED` para un brazo que estaba
desarmado.

**Un enlace perdido en un brazo real conserva lo que lo sostiene.** Cuando se
pierde el enlace con un brazo real (USB o WiFi), o empieza una sesión nueva, se
pierde el armado (DISABLED, el siguiente HOME es el primero), pero los drivers de
J2, J3 y J5 que estaban encendidos siguen encendidos, y se activa `drivers_by_hand`
con esa máscara. El paro silencioso del firmware no corta nada y termina cuando
vuelve a oír al host, de modo que ordenar entonces apagar los drivers dejaría caer
el brazo por un enlace que regresa en menos de un segundo. En el simulador los
drivers simplemente se apagan.

**El brazo real se arma solo cuando está listo.** En USB y WiFi, `~/enable` se
rechaza mientras `/arm_readiness` (el de `arm_control`, retenido) no esté `ready`,
con su razón: `the arm cannot be armed: <reason>`. La razón es la propia del
firmware (un firmware que no ha dicho quién es, uno de otra versión de contrato,
sin estado, o una verificación fallida de su lista de armado). Antes de que
`arm_control` haya dicho algo, la razón es `arm_control has not said whether the arm is
ready`. Con el simulador nadie lo publica y nada lo espera. El firmware rechaza la
orden por sí solo por las mismas razones; la verificación de aquí es para que el
rechazo venga con palabras.

**Un paro silencioso es un paro.** `/arm_readiness` también trae los bits de paro
del firmware. Cuando uno de `STOP_HOST_SILENT` (el firmware perdió al host durante
3 s), `STOP_CAN_SILENT` (perdió el bus CAN hacia el nodo de los encoders durante
3 s) o `STOP_FOLLOWING` (una junta no sigue su orden) aparece de nuevo en un brazo
real, el paro se enclava aquí con la razón correspondiente, y se libera como
cualquier paro; la verificación del rearmado es lo que asegura que todos los
subsistemas hayan vuelto.

**Drivers a mano** (`~/set_driver`, el `set_driver jN:on|off` o `all:on|off` de la
puerta, la sección Avanzado de la pestaña Estado tras una advertencia) encienden o
apagan un driver, o todos (`joint` 0), **armado o desarmado**. Se rechaza, cada
vez con su razón, salvo que: la junta sea de 0 a 6 (`no joint N: 1 to 6`); el
puerto sea USB o WiFi y esté conectado (`only on the real arm, over USB or WiFi`);
no haya un paro enclavado (`the stop is latched: release it first`); nada se
mueva (`the arm is moving:
stop it first`). Parte de los drivers tal como están (todos cuando está armado, la
máscara fijada a mano, o lo que informa el firmware en `ArmReadiness.drives`) y
deja el brazo en **DISABLED** con la máscara nueva: `drivers_by_hand` es verdadero,
`drives` la lleva, el estado dice por ejemplo `J5 de-energised by hand,
DISABLED: arm to work`, y **todo movimiento se rechaza** hasta el siguiente
`~/enable`, que vuelve a encender todos los drivers y vuelve a pedir el primer
HOME. Un desarmado, un paro, un corte de energía o un puerto perdido lo limpian
junto con el resto del estado de los drivers. Con todos los drivers apagados,
J2, J3 y J5 también se van, así que el brazo puede caer por su propio peso (la
GUI advierte antes de pedirlo).

**Energizado no es armado.** Armado es un estado de este nodo: `~/enable` hecho
(la verificación, todos los drivers encendidos, HOME primero) y nada desde
entonces que lo haya desarmado. Los drivers a mano, con los seis encendidos
incluidos, dejan el brazo en DISABLED: mantiene su postura y no acepta
movimiento; `drives_enabled` sigue falso y `drives` es 63. Solo BARC hace la
distinción (la placa obedece e informa, central y nodo): un cambio de modo de
control se permite entonces y se rechaza estando armado (`arm_control`,
informado por `SetDrives.armed`). Un cero se permite con el brazo en reposo,
armado o no.

## Interfaces

### Publica

| Tópico | Tipo | Notas |
|-------|------|-------|
| `/system_state` | `barc_interfaces/SystemState` | **Retenido** y republicado a `publish_rate`. |
| `/arm_position` | `barc_interfaces/ArmPosition` | A `position_rate`. BPos, MPos, WPos0 y WPos (sección "Tres sistemas"). |
| `/tf_static` | `tf2_msgs/TFMessage` | El cero de máquina y los espacios de trabajo como marcos. Retenido (`TRANSIENT_LOCAL`, profundidad 1). |
| `/ui/event_log` | `barc_interfaces/EventLog` | Cambios de estado, paros, alarmas, en inglés; `barc_translator` da el español. |
| `/node_heartbeat` | `barc_interfaces/Heartbeat` | A través de `barc_utils.heartbeat`. |

`/system_state` es retenido para que un nodo o una GUI que arranque más tarde
reciba el estado actual de inmediato en lugar de quedarse a ciegas hasta el
siguiente ciclo. *También* se republica con un temporizador: un tópico retenido
por sí solo seguiría sirviendo un estado obsoleto para siempre si este nodo
muriera, y un watchdog necesita notarlo.

### Se suscribe a

| Tópico | Tipo | QoS | Significado si falta |
|-------|------|-----|-------------------|
| `/execution_state` | `barc_interfaces/ExecutionState` | por defecto (profundidad 10) | Se supone en reposo: el sistema informa su estado base. Su `model` y `model_tcp` dicen si el planificador tiene la herramienta montada. |
| `/tool_state` | `barc_interfaces/ToolState` | **retenido** | No se entra en nada desde aquí; un `MODEL_STALE` aún entra en TOOL_CHANGE. Su TCP es con lo que se compara el del planificador. |
| `/link_ok` | `std_msgs/Bool` | por defecto (**volátil**) | Véase `require_link_for_motion`. |
| `/estop_button` | `std_msgs/Bool` | **retenido** | Si el botón **físico** está presionado. Se refleja, nunca se escribe. |
| `/link_state` | `barc_interfaces/LinkState` | **retenido** | NO_PORT: nadie eligió un puerto. Lo publica `link_manager` solo cuando cambia, de modo que es retenido por la misma razón que `/estop_button`. |
| `/active_alarms` | `barc_interfaces/ActiveAlarms` | **retenido** | Un `NOTICE` vigente permanece hasta que la lista diga otra cosa. Se lee solo para retirar un `NOTICE` cuya causa la lista no lleva; nunca levanta nada. |
| `/arm_readiness` | `barc_interfaces/ArmReadiness` | **retenido** | En USB y WiFi, `~/enable` se rechaza (`arm_control has not said whether the arm is ready`). Con el simulador no se lee. |
| `/tf`, `/tf_static` | tf2 | el propio de tf2 | A través del búfer de tf; `~/set_zero` y `/arm_position` informan que no se puede leer la punta. |

### Las suscripciones tienen QoS opuestos, y ambos son correctos

La asimetría no se ve en ninguna de las dos líneas por separado, y "corregirla" en
cualquier sentido rompe algo. `test/test_estop_qos.py` la fija inspeccionando la
suscripción que construye este nodo; no hace falta que otro nodo esté en ejecución
para comprobarlo.

| | quién lo publica | con qué frecuencia | por lo que el lector debe ser |
|---|---|---|---|
| `/estop_button` | `system_watchdog` con SIM o sin puerto; el firmware del brazo por USB y WiFi; retenido | **solo al cambiar** | `TRANSIENT_LOCAL` |
| `/link_ok` | `system_watchdog`, volátil | en cada ciclo de revisión | `VOLATILE` |
| `/link_state` | `link_manager`, retenido | **solo al cambiar** | `TRANSIENT_LOCAL` |

`/estop_button` habla solo cuando el botón se mueve, así que la única noticia de
que el hongo está presionado es una **muestra retenida**, y un lector `VOLATILE`
nunca la recibe. Reiniciar esta capa con el botón presionado haría que
`mode_manager` volviera creyendo que `estop_hw` es falso, informando IDLE con
`allow_jog`, `allow_goal` y `allow_routine` verdaderos: movimiento autorizado con
el paro de emergencia accionado.

`/link_ok` es el caso opuesto. El watchdog lo republica en **cada** ciclo y su
publicador es `VOLATILE`, de modo que pedir `TRANSIENT_LOCAL` aquí haría
incompatibles los dos perfiles: el enlace nunca se conectaría, y el nodo
terminaría sin noticias del brazo en absoluto.

Obsérvese lo que esto restaura y lo que no. Un paro **físico** sobrevive a un
reinicio de este nodo, porque la muestra retenida lo vuelve a enclavar. Uno
puramente virtual no: `estop_sw` es un estado que se guarda aquí, y un
`mode_manager` que regresa con él en falso lleva a `system_watchdog` a ordenar la
liberación.

**`/link_ok` expira.** Sin eso, un `system_watchdog` que muriera con el enlace en
verde dejaría a este nodo autorizando movimiento para siempre con base en un solo
mensaje viejo, y el nodo que habría notado la ausencia del watchdog es el propio
watchdog. El silencio tiene que significar no. Pasado `link_timeout` sin un
informe, el enlace se considera caído (`no news from the link`) y se retira la
autorización de movimiento. Eso es también lo que hace seguro perder el watchdog:
el sistema deja de autorizar trabajo en lugar de colapsar, y el brazo ya se ha
detenido por sí solo, porque el firmware se detiene cuando *él* deja de oír a ROS.
Cada lado falla de forma segura sin depender del otro.

Con `require_link_for_motion` activo, un enlace que nunca se ha informado rechaza
con `no link report yet: system_watchdog is not publishing /link_ok. Start it,
or set require_link_for_motion:=false`, que es un nodo ausente y no una falla de
hardware, y el mensaje lo dice. Un enlace informado como caído rechaza con
`link to the arm is down`. Si llega un informe de no ok mientras el enlace
estaba ok y el brazo está haciendo algo, se enclava el paro (`link to the arm
lost`); a un brazo en reposo solo se le republica el estado. Un informe que
expira no enclava nada: solo retira la autorización.

### Servicios

| Servicio | Tipo | Propósito |
|---------|------|---------|
| `~/set_mode` | `barc_interfaces/SetMode` | Solicitar IDLE o TEACH. `force` omite solo la verificación "motion in progress", para la puesta en marcha, no para una GUI. |
| `~/set_reference_frame` | `barc_interfaces/SetReferenceFrame` | Marco para el jog y las metas cartesianas. Se rechaza un nombre que no esté en `available_frames`, y mientras el brazo se mueve. |
| `~/estop` | `std_srvs/Trigger` | Accionar el paro. Nunca se rechaza. |
| `~/rearm` | `std_srvs/Trigger` | Liberar el paro: limpiar el enclavamiento. El brazo queda en DISABLED: aquí no se energiza nada. Activa `rearm_due` si estaba armado cuando llegó el paro; armarlo de nuevo es `~/enable`. |
| `~/enable` | `std_srvs/Trigger` | Drivers encendidos: de DISABLED a IDLE, `homed` falso. Se rechaza sin brazo, con el paro, con una alarma bloqueante o con un cambio de herramienta, y en USB y WiFi mientras `/arm_readiness` no esté ready. Ya encendido es un éxito. También el rearmado (tras un paro, o tras un driver cambiado a mano): todos los drivers encendidos, `homed` falso, `rearm_due` y `drivers_by_hand` limpiados. |
| `~/set_driver` | `barc_interfaces/SetDriver` | Un driver encendido o apagado a mano (`joint` 1..6, `on`), o todos los drivers (`joint` 0). |
| `~/disable` | `std_srvs/Trigger` | Drivers apagados: a DISABLED. Se rechaza mientras el brazo se mueve (`the arm is moving: stop it first`). |
| `~/homed` | `std_srvs/Trigger` | Se hizo el primer HOME desde que se habilitó: rigen los límites de software. Se rechaza con los drivers apagados. |
| `~/raise_alarm` | `barc_interfaces/RaiseAlarm` | Informar una falla detectada. |
| `~/clear_alarm` | `std_srvs/Trigger` | Salir del estado de alarma; `base_mode` baja a IDLE. |
| `~/set_work_space` | `barc_interfaces/SetWorkSpace` | Elegir qué espacio de trabajo rige. Elegir no es marcar. |
| `~/set_zero` | `barc_interfaces/SetZero` | Marcar el cero de un espacio **donde está el TCP ahora**, completo o por eje, con los ejes de `base_link` o los del TCP; o desde una pose en `base_link` (`from_pose`). |
| `~/clear_zero` | `std_srvs/Trigger` | Desmarcar el cero del espacio activo. |

## Parámetros

Se declaran en `__init__` de `mode_manager_node.py`. El archivo de lanzamiento pasa
`require_link_for_motion` (desde su argumento `require_link`, por defecto `false`),
`default_frame` y `available_frames`; todo lo demás conserva su valor por defecto.

| Nombre | Por defecto | Unidad | Para qué sirve |
|------|---------|------|----------------|
| `publish_rate` | 5.0 | Hz | Con qué frecuencia se republica `/system_state` cuando nada cambia. El ciclo constante permite al watchdog ver vivo a este nodo y hace que una espera que se agota llegue a la pantalla. |
| `require_link_for_motion` | true | bool | Rechazar el movimiento hasta que `/link_ok` sea verdadero. El archivo de lanzamiento lo cambia a false (argumento `require_link`) para que el nodo funcione solo; `launch_barc.sh` ejecuta el nodo sin sobrescribirlo, así que en el sistema real es true. |
| `link_timeout` | 3.0 | s | Cuánto tiempo sigue siendo creíble un informe de `/link_ok`. Más largo que el periodo de publicación del watchdog lo suficiente para sobrevivir a un tropiezo, y lo bastante corto para que un watchdog muerto deje de autorizar movimiento con prontitud. |
| `default_frame` | `base_link` | marco | El marco en el que empiezan el jog y las metas cartesianas, y desde el cual se mide lo "absoluto" (`_base_frame()` lo lee en lugar de fijar un nombre en el código). |
| `available_frames` | `[base_link, tcp]` | marcos | Lo que acepta `~/set_reference_frame`; todo lo demás se rechaza en lugar de adivinarse. |
| `tcp_frame` | `tcp` | marco | La punta hasta la que se mide un cero de trabajo: el punto de trabajo de la herramienta montada, que `tool_manager` cuelga de la brida. |
| `flange_frame` | `end_efector` | marco | La brida (FCP), donde se atornilla la herramienta; lo que mide MPos. |
| `machine_frame` | `machine_zero` | marco | Nombre en TF del cero de máquina. |
| `work_frame_prefix` | `work_` | texto | Nombres en TF de los espacios: `work_0` (WPos0) a `work_3`. |
| `position_rate` | 10.0 | Hz | Con qué frecuencia sale `/arm_position`. Diez por segundo es fluido a la vista y cuesta dos consultas de TF cada uno. |
| `arrival_hold` | 1.5 | s | Cuánto tiempo sostiene ARRIVED antes de IDLE. Por debajo de un segundo no se alcanza a leer; mucho más y estorba a un operador que ya vio llegar el brazo. |
| `unreachable_hold` | 1.5 | s | Cuánto tiempo sostiene UNREACHABLE. Separado de `arrival_hold` (arriba). |
| `tool_change_timeout` | 60.0 | s | Un TOOL_CHANGE que dure más levanta `ALARM_OTHER` con `SEVERITY_BLOCK`: `move_group` regresa en menos de diez segundos, así que un minuto es un relanzamiento que no va a ocurrir por sí solo. |
| `machine_origin` | `[0.3441, 0.0, 0.426156]` | m | Dónde está la brida (`end_efector`), en `base_link`, con las seis juntas en cero. Véase "Espacios de trabajo". **Vuelve a medirlo si cambia el URDF.** |

## Espacios de trabajo

Como una fresadora, el nodo mantiene varios espacios en los que trabajar. Una
pieza se sujeta donde cabe, no donde la máquina guarda su cero, así que el
operador marca un cero sobre la pieza y trabaja con números que puede medir en el
plano. Con uno solo, cambiar de pieza o de cara obligaría a marcar de nuevo, y
quien tiene que marcar de nuevo termina por no marcar.

`active_work_space` y `~/set_work_space` toman estos valores:

| Valor | Espacio | Qué es | Se puede marcar |
|-------|-------|------------|------------------|
| 0 (`WORK_SPACE_ABSOLUTE`) | WPos0, el origen del TCP | El TCP de la herramienta montada con todas las juntas en cero, con los ejes de `base_link`; TF `work_0`. Sigue a la herramienta: montar otra lo mueve según el cambio de TCP. Sin herramienta es el cero de máquina. | no |
| 1 a 3 (`WORK_SPACES` es 3) | WPos1 a WPos3 | Se marcan con `~/set_zero`; TF `work_1` a `work_3`. Mientras no estén marcados (y otra vez una vez borrados) siguen a WPos0. | sí, y volver a marcar lo redefine |
| 4 (`WORK_SPACE_MACHINE`) | MPos | La brida desde el cero de máquina. Las metas escritas en él ubican la brida, no el TCP. | no |
| 5 (`WORK_SPACE_BASE`) | BPos | El TCP desde `base_link`. | no |

`WORK_SPACES` (3) y el `bool[3] work_space_set` al final de `SystemState.msg` son
el mismo número escrito dos veces: el tamaño de un arreglo de `.msg` no admite una
constante. Se mueven juntos o no se mueven. `work_space_set` dice qué espacios
tienen un cero propio, de modo que una pantalla pueda mostrarlo sin seleccionar
cada uno para averiguarlo.

El **cero de máquina** (`machine_origin`, TF `machine_zero`) es donde está la
brida con todas las juntas en cero: el origen de MPos. Es la brida y no el TCP,
así que es el mismo lugar con cualquier herramienta montada o ninguna, y MPos lee
0 0 0 con las juntas en cero sea lo que sea que lleve el brazo. **No es la postura
HOME**: HOME dobla la muñeca unos grados para mantenerse lejos de la singularidad
de la muñeca, de modo que en HOME MPos lee unos milímetros. Tampoco es el origen
de `base_link`: `base_link` está sobre el eje de la cintura, dentro de la máquina,
y no es un lugar al que el brazo pueda ir. Es un parámetro y no algo calculado en
ejecución, y es una salida de la cinemática directa con las seis juntas en cero,
así que **cambiar el URDF lo invalida**. Se puede leer con `ros2 run tf2_ros
tf2_echo base_link end_efector`. Montar una herramienta no lo invalida: el TCP lee
el desfase de la herramienta desde él, igual que el cero de máquina de una
fresadora no se mueve cuando cambia la fresa.

### Marcar un cero

**Elegir un espacio no es marcarlo**, y por eso son dos servicios: elegir es
barato y ocurre a menudo, mientras que marcar mueve el origen de todo lo que se
lee después. Una sola llamada que hiciera ambas cosas fijaría el cero cada vez que
alguien cambiara de espacio solo para *mirar*. Seleccionar un espacio que aún no
tiene cero está bien, así es como se llega a marcarlo. `~/set_work_space` rechaza
un valor mayor que 5.

`~/set_zero` lee la punta **desde TF**: eso pone el cero sobre la misma cadena de
transformadas que usa el planificador. `space` 0 significa el espacio activo; 1 a 3
nombra uno.

- **Donde está el TCP** (la forma habitual). Completo o por eje; con `orientation`
  el cero toma la orientación del TCP, de modo que WPos, las metas y el jog siguen
  entonces los ejes de la pieza; sin ella los ejes son los de `base_link`. El
  cero por eje se mide a lo largo de los ejes elegidos en la misma llamada.
- **Desde números** (`from_pose`): una pose en el marco de la base (BPos), para un
  cero que viene de un plano y para el cual no hace falta llevar antes el brazo
  (el `set_zero at:` del terminal y el `work_zeros:` de una rutina).
- **En un espacio fijo.** Con `space` 0 y sin `from_pose` mientras WPos0, MPos o
  BPos está activo, el cero va a WPos1, que pasa a ser el espacio activo; el
  registro lo dice y también si reemplazó un cero. Nombrar un espacio fijo, o usar
  `from_pose` mientras uno está activo, se rechaza con `only WPos1 to WPos3 take a zero; the TCP
  origin, MPos and BPos are fixed`. Un espacio mayor que 5 se rechaza con `there is no
  space N`.

**Por eje, porque así se sujeta una pieza.** Toca una cara, pon en cero esa
coordenada; otra cara, otro eje. Los tres a la vez es el caso normal y lo que hace
el botón grande: con `x`, `y` y `z` todos en falso el servicio lo lee como los
tres, de modo que una llamada que no pide nada no pueda no hacer nada en
silencio. Marcar un solo eje en un espacio sin cero parte del origen de WPos0, así
que poner en cero solo Z mueve Z hasta el TCP y deja X e Y donde los tiene WPos0.

**El cero se queda en la pieza cuando cambia la herramienta**: es un lugar en
`base_link`, y el TCP de la herramienta nueva va al mismo lugar. Con lo que se
marcó (el MPos de la brida y el TCP de la herramienta) se escribe una línea del
registro, para comprobarlo o recalcularlo si la herramienta se recalibra.

`~/clear_zero` desmarca el cero del espacio activo (solo WPos1 a WPos3 pueden
borrarse) y su marco vuelve a seguir a WPos0.

**Se publica porque debe compartirse.** Un cero que solo conociera una interfaz
haría que la botonera y la pantalla midieran desde lugares distintos.
`work_origin` lleva el origen del espacio **ya seleccionado**, de modo que nada
aguas abajo tiene que indexar nada; `work_orientation` sus ejes, `work_frame` su
nombre en TF, y `work_origin_set` es verdadero para todos los espacios, ya que los
no marcados siguen a WPos0. Con el espacio absoluto activo `work_origin` es el
origen del TCP; `machine_origin` se publica por separado.

### Cada espacio es un marco de TF

`machine_zero` y `work_0` a `work_3` se publican en `/tf_static` desde el marco de
la base, todos en un solo mensaje porque el retenido guarda solo el último. Las
metas, el jog en el espacio de trabajo y los puntos de rutina escritos con
`work_frame: work_N` los resuelve `motion_controller` mediante TF; `input_router`
envía una meta escrita en el espacio activo con ese marco en su encabezado, de
modo que no hay un segundo camino donde pudiera olvidarse un desfase.

El nodo publica `/tf_static` con un publicador propio: el
`StaticTransformBroadcaster` de rclpy (Jazzy) añade un marco hijo la primera vez y
lo ignora después, de modo que un cero vuelto a marcar se quedaría donde se marcó
por primera vez.

El cero de un espacio relativo es **traslación más los ejes con los que se marcó**,
y la aritmética de cada movimiento la hace TF, no sumas repetidas en cada nodo.

## Tres sistemas, calculados aquí (`/arm_position`)

| | punto medido | desde | lee 0, 0, 0 |
|---|---|---|---|
| **BPos** | el TCP | `base_link` | sin cero propio |
| **MPos** | la brida (FCP, `end_efector`) | el cero de máquina | con todas las juntas en cero, con cualquier herramienta |
| **WPos0** | el TCP | el origen del TCP | con todas las juntas en cero, con cualquier herramienta |
| **WPos** | el TCP (la brida en MPos) | el cero del espacio activo, a lo largo de sus ejes | en el cero del espacio activo |

El TCP es el punto de trabajo de la herramienta montada; sin herramienta es la
brida. Se calculan **aquí**, una sola vez, y se publican a `position_rate`, de modo
que la GUI, una botonera o el terminal muestren los mismos números sin
sumas propias. Si la punta no se puede leer desde TF el mensaje trae `valid` en
falso. `wpos` es lo que se lee en el espacio activo y es exactamente lo que se
puede volver a escribir como meta.

<a id="the-estop-follows-iso-13850"></a>
## El paro de emergencia sigue la ISO 13850

Dos fuentes, un enclavamiento, y la norma decide cómo se combinan.

```
estop_latched   the stop itself. The button's release clears a stop the button
                holds; ~/rearm clears a virtual one.
estop_hw        the physical button, mirrored from the arm. ROS never writes it.
estop_sw        asked for by a peripheral: a screen, a pad, anything.
```

**El paro es la única transición que nunca se rechaza**, desde cualquier estado,
sin condiciones. Corta los drivers (DISABLED; cuáles, es política del firmware),
baja `base_mode` a IDLE, y una sesión no lo sobrevive, por la misma razón por la
que rearmar no reanuda una. Un paro presionado mientras el botón está abajo no
añade nada: el paro del botón es del botón, y uno virtual no debe sobrevivir a su
liberación.

**El enclavamiento está separado de sus fuentes, y soltar el actuador no reinicia
la máquina** (ISO 13850, 4.1.4). Cada paro se libera por su propio medio: el
botón soltándolo, el paro virtual con `~/rearm` (el control *Release stop* de la
interfaz). El paro virtual sigue al botón: si se presiona mientras un paro virtual
está activo, el botón toma el mando (`estop_sw` cae), y un paro virtual pedido
mientras el botón está abajo se ignora. Liberado, el brazo queda en DISABLED (J2,
J3 y J5 sosteniéndolo en el brazo real): nada se reinicia, y armarlo de nuevo (el
rearmado: la verificación, todos los drivers encendidos, el primer HOME) es un
acto deliberado del operador, que es lo que la ISO 13850 pide del restablecimiento.
La liberación baja `base_mode` a IDLE y nunca retoma lo que estaba en ejecución.

**`~/rearm` baja el enclavamiento de un paro virtual**, y hay exactamente un
enclavamiento, no uno por fuente. Responde, en este orden:

1. Una alarma bloqueante: `alarm active (<cause>); use clear_alarm`. Un `NOTICE` no
   cuenta, porque una severidad que no restringe nada no debe restringir esto
   tampoco. La única excepción es `ALARM_ENCODER_MISMATCH`: esa alarma viene del
   propio paro (el paro silencioso del firmware por una junta que no siguió,
   `STOP_FOLLOWING`), el firmware olvida la junta cuando se libera el paro, y por
   eso la liberación la limpia (con una línea de registro). Negar la liberación
   hasta que se limpie la alarma sería un círculo: el firmware la vuelve a levantar
   cada pocos segundos mientras el paro sigue enclavado.
2. Sin puerto, o con el enlace caído: `no link to the arm: cannot rearm`.
3. Nada enclavado: éxito, `nothing to rearm`.
4. El botón sigue abajo: limpia `estop_sw` al salir, de modo que la mitad de
   software no se quede en pie cuando no es lo que sostiene el brazo, y rechaza con `the
   physical stop is still engaged: release the emergency button on the arm`. Una
   pantalla que pudiera limpiar un enclavamiento físico informaría una máquina
   lista con el hongo presionado, que es la única falla que este arreglo existe
   para evitar.
5. Un enlace que prohíbe el movimiento: `cannot rearm: <reason>`. Con
   `require_link_for_motion` activo y sin `system_watchdog` publicando, la razón
   es `no link report yet...`.
6. En otro caso se libera el paro: `stop released; DISABLED`.

**La tarea en el brazo es idéntica en ambos casos**, desenergizar y detener, y solo
la propagación difiere:

```
physical  button --> firmware                   (no ROS)
                     firmware --> /estop_button --> mode_manager: latches
                     (with SIM or no port the watchdog simulates it)

virtual   intent --> mode_manager: latches
                     --> watchdog --> firmware
                     firmware --> watchdog --> mode_manager: confirms
```

Así que **el camino rápido nunca pasa por ROS, y el camino de ROS nunca tiene que
ser rápido**: el botón se resuelve en hardware, y un paro virtual lo presiona un
humano cuyo tiempo de reacción supera con mucho un salto de tópico. Cuando
`/estop_button` llega aquí el brazo ya se ha detenido; este nodo está llevando la
contabilidad. Esa contabilidad aún tiene que sobrevivir a un reinicio de este
nodo, y por eso `/estop_button` se suscribe con un perfil retenido. El
enclavamiento en sí no se persiste en ningún lado; un paro físico se reconstruye
desde la muestra retenida cuando se conecta la suscripción.

**No se distingue a los periféricos, deliberadamente.** A nada aguas abajo le
importa de qué pantalla o de qué pulgar vino un paro. La única distinción que
importa es si limpiarlo requiere que alguien camine hasta la máquina.

**Un botón de paro debe funcionar esté o no armado su periférico**, y debe ser dos
servicios en lugar de un interruptor: un servicio de alternancia liberaría el paro
en una llamada repetida o reintentada, lo cual es normal en una red. El *botón*
alterna, en `input_router` y en la GUI; el servicio no.

### Para quien escriba `system_watchdog`

Un paro virtual se ordena **observando `estop_sw`** en `/system_state`, no con una
llamada de servicio, de modo que el hardware y el estado informado no puedan
discrepar. Lo que informa el brazo es la verdad sobre los drivers: no supongas que
la orden llegó; si la confirmación no vuelve, eso es una alarma. Qué juntas se
desenergizan es política del firmware, y el cable lleva *stop*, no una lista de
juntas: J2, J3 y J5 sostienen el brazo contra la gravedad, y una configuración
obsoleta que las omitiera convertiría un paro de seguridad en una caída.

**Los permisos salen ya combinados con la salud del enlace.** Un nodo lee
`allow_jog` y obedece; nunca tiene que cruzar "autorizado" con "¿se llega al
brazo?". La política vive en un solo lugar.

<a id="alarms-say-what-they-do"></a>
## Las alarmas dicen qué hacen

Una alarma lleva una **severidad** además de una causa, y es la severidad la que
decide qué ocurre. Las categorías son las de la IEC 60204-1.

| Severidad | Valor | Efecto |
|----------|-------|--------|
| `SEVERITY_NOTICE` | 1 | Se muestra y se registra; no se bloquea nada, y el modo **no** es ALARM. |
| `SEVERITY_BLOCK` | 2 | No iniciar nada nuevo; lo que está en curso puede terminar. |
| `SEVERITY_HALT` | 0 | Paro controlado ahora, energía mantenida (categoría 2). |
| `SEVERITY_DEENERGISE` | 3 | Energía retirada, se requiere rearmar (categoría 0). Los drivers se apagan aquí y el siguiente HOME vuelve a ser el primero. |

**`SEVERITY_HALT` está numerada cero**, lo cual parece un error y no lo es: un
`uint8` toma 0 por defecto, y un llamador que olvide el campo debe terminar
deteniendo el brazo en lugar de silenciar una falla. Una severidad que no sea una
de las cuatro se trata como HALT. Compara a través de `SEVERITY_RANK` (NOTICE 0,
BLOCK 1, HALT 2, DEENERGISE 3), nunca con `<` y `>`.

**La que falta es la que más importa.** Desenergizar una junta cargada por la
gravedad para proteger a alguien puede crear el peligro que quería evitar: el
brazo cae. Un encoder perdido es grave para la máquina y peligroso para nadie, así
que detiene el brazo y lo deja sosteniéndose. Solo la base que pasa su punto de
vuelco corta la energía, y solo porque sostener la posición ahí es una ficción: el
conjunto se está volcando por gravedad y los motores están siendo arrastrados.

Las causas, con la etiqueta usada en el registro y el remedio que se completa
cuando el detector no da uno (`ALARM_ACTIONS`):

| Causa | Valor | Etiqueta | Acción por defecto |
|-------|-------|-------|----------------|
| `ALARM_NONE` | 0 | none | |
| `ALARM_TILT` | 1 | base tilt | right the base and check its footing, then clear the alarm |
| `ALARM_JOINT_LIMIT` | 2 | joint outside its travel | move the joint back inside its travel and clear the alarm |
| `ALARM_ENCODER_MISMATCH` | 3 | encoder mismatch | check the motor coupling and redo the homing |
| `ALARM_HOMING_FAILED` | 4 | homing failed | check the reference sensor and repeat the homing |
| `ALARM_ROUTINE_INVALID` | 5 | routine holds unreachable points | fix the points outside the limits or teach the routine again |
| `ALARM_OTHER` | 6 | fault | check the detail and clear the alarm |
| `ALARM_ENCODER_LOST` | 7 | encoder not reading | check that joint's encoder connector |
| `ALARM_ENCODER_BUS` | 8 | encoder bus down | check the encoder bus and the node that reads it |
| `ALARM_DRIVER_FAULT` | 9 | driver de-energised for no reason | check that driver's power supply and enable line |
| `ALARM_ROUTINE_FAILED` | 10 | routine failed | read why in the detail, fix the routine or what it waits for, and clear the alarm |

Toda alarma lleva la salida: `RaiseAlarm` puede fijar `action`, y cuando no lo
hace se usa el valor por defecto de esa causa. Una causa que no está en la tabla
se levanta como `ALARM_OTHER`. Una alarma que llega al operador sin un remedio es
una máquina que se ha detenido por razones propias.

**Gana la peor alarma vigente.** Mientras hay más de una activa, una alarma nueva
toma la severidad solo si es al menos tan severa como la vigente (una repetición
de la misma causa toma su severidad nueva), de modo que un encoder perdido que
llega después de un aviso de rutina inválida no queda suavizado por él. Causa,
detalle y acción son los de la última.

**Un `NOTICE` no pone al sistema en `MODE_ALARM`.** Informar un estado de alarma
por algo que no bloquea nada haría que el encabezado mintiera, y enseñaría a un
operador que el estado de alarma no significa nada en particular.

**Un `NOTICE` tampoco se enclava.** Se muestra mientras `/active_alarms` lleve su
causa, y se retira por sí solo cuando el watchdog deja de listarlo, con una línea
`notice withdrawn, its cause is gone (...)` en el registro y `base_mode` intacto.
No hay nada que reconocer en algo que no bloqueó nada, y uno enclavado dejaría
`alarm_cause` vigente con severidad `NOTICE` hasta que alguien llamara a
`~/clear_alarm`, por ejemplo después de cada relanzamiento del planificador. No
se decide nada mientras el watchdog está en silencio: sin lista, sin retiro.
`HALT`, `BLOCK` y `DEENERGISE` siguen enclavados hasta `~/clear_alarm`: que la
condición desaparezca no equivale a que el operador la haya visto. Un tilt
levantado como `NOTICE` se retira como cualquier otro aviso. Lo que un aviso no
puede retirar es una alarma de sistema enclavada que ha cubierto: cuando repite la
causa (el `ALARM_OTHER` de `link_manager` sobre un nodo que dejó de responder) la
severidad lee `NOTICE`, y la marca del sistema mantiene vigente la alarma del nodo
muerto.

**Una alarma tiene prioridad sobre un paro.** Mientras una bloquea, se rechazan
las solicitudes y `~/rearm` redirige a `~/clear_alarm`. Un paro es algo que alguien
pidió; una alarma es algo que el sistema detectó, y limpiarla sin arreglar la
causa taparía la falla.

**`~/clear_alarm` no verifica que la causa haya desaparecido.** Este nodo no es
quien la vigila y no puede saberlo. Deja salir al brazo (`base_mode` baja a IDLE),
y lo que levantó la alarma la vuelve a levantar en su siguiente verificación si la
condición persiste. Un operador no puede convencer a la máquina de pasar sobre una
falla real, y este nodo nunca tiene que aprender a medir una.

**No** llames a `~/raise_alarm` desde un nodo que solo sospecha algo. El flujo
previsto es que los nodos informen síntomas a `system_watchdog`, que los valida,
los filtra por rebote y los correlaciona, y solo entonces levanta la alarma aquí.

## En qué reloj corre este nodo

El nodo corre con el **reloj de pared**, y necesita menos del tiempo del
simulador que cualquier otra cosa de la capa: además de no tomar `/clock`, nunca
se suscribe a `/joint_states`. Dónde está la punta se obtiene de la cadena de TF
(`~/set_zero`, con `lookup_transform`), a propósito: es la misma cadena que usa el
planificador, de modo que los dos no pueden discrepar, y sus consultas piden
`Time()`, el último disponible, que no necesita un reloj compartido para
responder. No suscribirse a ninguno de los dos tópicos es la razón por la que
queda al fondo de la tabla de costos de [`architecture.md`](../barc/architecture.md),
"Los dos relojes".

## Pruebas

Todas las pruebas se ejecutan con `colcon test --packages-select barc_mode_manager`.
Las pruebas que construyen un `ModeManager` lo hacen sin ponerlo a girar, y en un
dominio de ROS propio: `rclpy` se inicializa en el proceso de prueba con
`domain_id` 101, de modo que una prueba ejecutada con el simulador levantado no
pone un segundo `/mode_manager` en el grafo vivo, que publicaría un segundo
`/system_state` retenido y serviría los mismos servicios.

`setup.py` lleva `extras_require={"test": ["pytest"]}`, y **esa línea es
imprescindible**: sin ella colcon recurre al ejecutor `setup.py test`, que nunca
mira en `test/` y reporta cero pruebas sin fallar, de modo que una prueba puede
quedar sin ejecutarse sin que nada lo diga.

| Archivo | Qué fija |
|------|--------------|
| `test_estop_qos.py` | El QoS de las suscripciones tal como se construyen: `/estop_button` y `/link_state` retenidos (`TRANSIENT_LOCAL`, confiable, profundidad 1), `/link_ok` volátil; y que el nodo esté en el dominio aislado. No hace falta que corra ningún otro nodo. |
| `test_session_alarms.py` | Qué hace un Close con la alarma y que un `NOTICE` no se enclava, llamando a mano a los callbacks con los mensajes de `/link_state` y `/active_alarms` que envía una sesión real. Un Close descarta toda alarma del brazo (`ENCODER_*`, `HOMING_FAILED`, un `TILT`, un `DRIVER_FAULT`, un `DEENERGISE`) y conserva un paro, que se reconecta como ESTOP; un Close conserva las del sistema (`not running`, `stopped responding`, `ROUTINE_INVALID`), también cuando un aviso del brazo ha cubierto una, y `clear_alarm` baja esa marca; un `LINK_LOST` no descarta nada; un `NOTICE` se va cuando la lista deja de llevarlo (también un tilt levantado como aviso) y un `HALT` no, ni tampoco un aviso que cubre una alarma de sistema enclavada. |
| `test_tool_change.py` | TOOL_CHANGE: se entra de inmediato desde un `/tool_state` cuyo TCP no es el del planificador, o desde un `MODEL_STALE`; la misma herramienta otra vez no es un cambio; el mismo TCP con otro nombre espera al planificador; se mantiene mientras `move_group` está caído y mientras un OK aún lleva el TCP anterior; se sale solo con un OK con el TCP de la herramienta montada, una vez terminado `reloading`; el paro tiene prioridad sobre él; sin puerto se descarta; uno que dura `tool_change_timeout` es una alarma. |
| `test_drives.py` | DISABLED en cada conexión, `~/enable` y el primer HOME, `~/disable`: una conexión empieza en DISABLED y habilitar pide primero el HOME; habilitar se rechaza sin brazo, con el paro y con una alarma; un paro, una sesión nueva y un puerto perdido desarman; `~/disable` espera a que el brazo se detenga; TEACH pide los drivers encendidos y el primer HOME; un paro liberado deja el brazo desarmado y nombra el rearmado; una junta que no siguió no bloquea la liberación. |
| `test_drivers_by_hand.py` | La secuencia del paro, la compuerta del armado en el brazo real y los drivers uno por uno: el brazo real se arma solo cuando está listo y el simulador no espera la disposición; liberar el paro y el rearmado; uno o todos los drivers encendidos o apagados a mano, armado o desarmado, que exigen un brazo real quieto, y que energizado no es armado; el botón detiene y su liberación libera, toma el mando de un paro virtual, y un paro virtual se ignora mientras el botón lo sostiene; un paro silencioso se enclava como cualquier paro (y no significa nada en el simulador); un enlace perdido mantiene sosteniendo a J2, J3 y J5, solo los que estaban encendidos, y en el simulador los apaga. |
| `test_flake8.py` | Un lint de todo el paquete que pide solo defectos (códigos de flake8 `F` y `E9`: nombre indefinido, import o variable sin usar, f-string rota, error de sintaxis), no estilo. La suite que trae la plantilla de paquetes de ROS 2 levanta cientos de advertencias de estilo sobre este código y se acabaría apagando, llevándose la parte útil. La selección crece con códigos específicos que atraparon algo real, nunca con familias enteras. |

## Extender el nodo

**Para añadir un estado de sesión** (algo como TEACH, al que se entra
deliberadamente): añade la constante a `SystemState.msg`, una rama en
`_permissions` (`mode.py`), una entrada en `MODE_NAMES` (`names.py`) y
`SOURCE_FOR_MODE` (`system_state.py`), y añádelo a `REQUESTABLE` (`mode.py`).

**Para añadir un estado de ejecución** (algo que el brazo *hace*): añade la
constante y un `ACTIVITY_*` a `ExecutionState.msg`, una fila en `ACTIVITY_MODE`
(`mode.py`), y publícalo desde `motion_controller`. **No** lo añadas a
`REQUESTABLE`: esa es la distinción sobre la que se construye este nodo.

**Para añadir un estado que termina por sí solo** (algo como ARRIVED): añade la
constante y una entrada en `MODE_NAMES`, decide su lugar en la cadena de
precedencia de `_mode()`, y dale una rama en `_permissions()`. No añadas registro
para él en ningún lugar salvo `_publish_state()`: un estado cuyo fin nadie llama
solo es visible comparando con `_last_mode` en el ciclo, y poner la detección en
un callback pierde el momento en que se agota la espera.

**Para añadir una causa de alarma**: añade la constante a `SystemState.msg`, una
etiqueta a `ALARM_NAMES` (`names.py`) y un remedio a `ALARM_ACTIONS` (`alarms.py`).
Decide si pertenece al brazo (`ARM_CAUSES`) o al sistema (`SYSTEM_CAUSES`) para el
Close. La detección corresponde a `system_watchdog`, no a este nodo: este nodo
recibe informes, no busca fallas.

**Para cambiar el QoS de una suscripción**: lee primero `test/test_estop_qos.py`.
Los perfiles son opuestos por razones invisibles en la línea que se edita, y la
prueba existe para decirlo antes de hacer el cambio y no después de que el brazo
se mueva con el paro accionado.

**Para leer el estado desde un nodo nuevo**: suscríbete a `/system_state` con
durabilidad `TRANSIENT_LOCAL`, o perderás el mensaje retenido y esperarás al
siguiente ciclo. Revisa `allow_*` en lugar de inferir algo a partir de `mode`.

Véase también la página del nodo que ejecuta el paro,
[`barc_system_watchdog`](barc_system_watchdog.md).
