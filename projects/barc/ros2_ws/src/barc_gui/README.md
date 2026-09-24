# barc_gui

**BARC** — Bench Arm Remote Control. La interfaz del operador, en C++.

Contra el simulador el programa se llama **BARC Sim**. No está escrito en el
código ni en un parámetro: lo dice el puerto que `link_manager` publica en
`/link_state` (BARC Sim con el simulador, BARC con USB o WiFi), porque este mismo
programa es el que se lleva al banco y el puerto se elige en marcha, desde el
panel de enlace.

## Qué es, y qué no es

Es **un periférico más**. Pide por `input_router` como el mando, y lee el estado
del sistema de los topics. No decide nada: no sabe si un modo permite mover, no
juzga si un nodo ausente es un problema, y no calcula dónde está la punta.

De ahí sale la única regla que gobierna toda la ventana:

> **Nada se pinta por haber pulsado un botón.**

Cada widget se llena desde un topic. Pulsar manda una petición y no cambia nada
en pantalla; la pantalla cambia cuando el sistema dice que algo cambió. Se
siente menos reactiva, y es la diferencia entre una pantalla y una en la que se
puede confiar. Una que se pintase sola diría `DETENIDO` por haber mandado un
paro que no llegó.

## Por qué en C++

La versión de Python, ya retirada, no podía empotrar la vista 3D: RViz no tiene
enlaces de Python para `RenderPanel`, así que había que lanzar un RViz aparte y
reparentar su ventana por X. Funcionaba, y costaba un tercio de los fotogramas
—de 30 fps a 19-21— además de dejar una ventana huérfana cuando algo salía mal.

En C++ la API de empotrado es la de casa. Se midió con una sonda antes de
migrar, no después.

## La distribución

La de bCNC, que es la interfaz en la que este proyecto piensa:

```
┌──────────────────────────────────────────────────┐
│ [ic] Archivo Estado Movimiento Rutas Herram… ⋯   │
├────────────────────┬─────────────────────────────┤
│ ╔════════════════╗ │                             │
│ ║ modo           ║ │                             │
│ ║ alarmas        ║ │      vista 3D               │
│ ║ enlace         ║ │                             │
│ ║ posición       ║ │                             │
│ ║ juntas         ║ │                             │
│ ║ [ ] avanzado   ║ │                             │
│ ╚════════════════╝ │                             │
│ ──────────────────  ← la raya                    │
│  HOME  PONER CERO  │                             │
│  ┌──────────────┐  │                             │
│  │     PARO     │  │                             │
│  └──────────────┘  │                             │
│  registro (8 líneas)                             │
│  > _                                             │
├────────────────────┴─────────────────────────────┤
│ estado            X  123.4  Y ... mm     28 fps  │
└──────────────────────────────────────────────────┘
```

Todo lo que hay **bajo la raya** es permanente: no cambia al cambiar de pestaña
y no se desplaza con el scroll. Un paro que hay que ir a buscar en una pestaña
no es un paro, y uno que se puede desplazar fuera de la vista tampoco.

## Los dos hilos

Qt y `rclcpp` tienen cada uno el suyo, y ninguno puede meter la mano en el otro.
Todo lo que cruza esa línea va por una de dos vías y ninguna más:

| Sentido | Cómo |
|---|---|
| ROS → Qt | una señal de Qt, emitida desde el callback de ROS |
| Qt → ROS | una petición en una cola, vaciada por un temporizador |

Las señales son seguras entre hilos por construcción: Qt las encola en el hilo
de la GUI. La cola en el otro sentido existe por lo mismo al revés: **toda**
llamada a `rclcpp` ocurre en el hilo del executor. Llamar a `rclcpp` desde Qt
parece funcionar, y luego atasca el nodo bajo carga.

Lo que cambia respecto a Python: las señales que cruzan hilos necesitan que su
tipo esté registrado con `qRegisterMetaType`, o Qt descarta la llamada con un
aviso y el panel se queda quieto sin que nada explote. Se registran en el
constructor del puente.

## Los dos idiomas

Son dos mecanismos distintos, y la diferencia importa:

| Qué | Quién | Cómo |
|---|---|---|
| El texto de esta ventana | `textos.cpp` | tabla ES/EN compilada |
| Lo que dicen los demás nodos | `barc_translator` | servicio `Translate` |

Un nodo no tiene por qué saber en qué idioma está mirando alguien, así que
redacta en el suyo y la traducción la pide quien va a mostrarlo. Se pide en
lote, en segundo plano y con caché por `(texto, idioma)`; mientras no llega se
enseña el original. Esperar congelaría la ventana cada vez que el sistema
dijese algo nuevo.

Sin `barc_translator` en pie, el texto ajeno sale en su idioma original y no
pasa nada más.

En el registro se guarda **el original**, no lo mostrado: guardar lo mostrado
dejaría medio panel en el idioma anterior al cambiar.

## Lo que lee y lo que pide

| Topic | Para qué |
|---|---|
| `/system_state` (enclavado) | modo, permisos, enlace, alarma levantada |
| `/link_state` (enclavado) | el puerto, su fase, la sesión y lo que ofrece cada uno (panel de enlace, título, rótulo de la vista, vaciado por sesión) |
| `/ui/event_log` | el registro |
| `/active_alarms` (enclavado) | qué condiciones se ven ahora |
| `/arm_fault` | qué dice el brazo del encoder de una junta |
| `/node_heartbeat` | quién está vivo (panel avanzado) |
| `/joint_states` | dónde está cada junta |
| TF | dónde está la punta, de `base_frame` a `tcp_frame` |

| Servicio | Para qué |
|---|---|
| `/input_router/ui_action` | todo lo que se pide: paro, home, cero, borrar alarma, `connect`/`disconnect`/`rescan` del puerto |
| `/barc_translator/translate` | el texto de los demás nodos |

`ui_action` responde «despachado», no «hecho»: las llamadas de detrás no se
esperan. Un éxito significa que la petición salió.

## El panel de enlace

En la pestaña Estado, entre Alarmas y Posición: por dónde se habla con el brazo,
a qué, y si contesta. Es el panel de conexión de bCNC en **dos niveles**:

| Fila | Qué | Se rellena con |
|---|---|---|
| **Conectar por:** | Simulador, USB o WiFi, y el botón Abrir/Cerrar | lo que `link_manager` dice que se puede abrir en esta máquina |
| **A qué** | el mundo (Simulador), el puerto serie (USB) o el brazo en la red (WiFi), con ↻ para volver a buscar | la lista que `link_manager` encontró: mundos, dispositivos, brazos con su señal |

Se elige, no se escribe: ni rutas, ni IPs, ni baudios. Lo no disponible sale en
gris con su motivo al pasar el ratón, en las dos filas, porque ver qué falta
dice qué cable mirar. La primera entrada de cada lista es «-- seleccionar --»:
en la primera fila no deja abrir; en la segunda vale siempre, y la línea de
ayuda dice qué se usa entonces (la opción por defecto la resuelve
`link_manager`, no esta pantalla).

Los dos desplegables son lo **único** que la pantalla compone en local, como
unas coordenadas antes de mover. Con un puerto puesto enseñan el publicado
(`active_option`, que `link_manager` ya manda resuelto: abierto con el de por
defecto dice «arm_world.sdf», no «-- seleccionar --») y se apagan. Abrir manda
`connect <modo> [opción]`, Cerrar `disconnect` y ↻ `rescan <modo>`, los tres
por `ui_action`; el panel no cambia por pulsarlos, sino cuando `/link_state` lo
dice. Lo único que hace el clic en local es **apagar Abrir/Cerrar** hasta que
la fase cambia, o 3 s si no cambia porque la puerta lo rechazó, y nunca menos
que el intervalo de doble clic: un doble clic mandaba dos pedidos y el segundo
volvía como un rechazo rojo, o caía sobre el Cerrar recién encendido y
cancelaba la conexión. El tooltip del
botón va con cada caso —sin sistema, sin modo elegido, pedido enviado,
cerrando, cancelar mientras conecta— y, si Cerrar está apagado por un
movimiento en curso, dice «para el movimiento primero»: `link_manager` rechaza
cerrar con el brazo moviéndose, porque cerrar no es parar. Debajo, la fase en
su color —«Conectando por Simulador...» en ámbar con el paso en curso y una
barra ocupada, «SIN ENLACE CON EL BRAZO (por X)» con «intento N de M» (la M es
`max_attempts` de `LinkState`, el parámetro de `link_manager`), «Sin respuesta
por X»— y lo que ya había: el botón físico, el marco, la edad del estado y cómo
arreglarlo.

Si se corta `/system_state` (se reinicia la capa, un bache de DDS) el panel
dice «SIN SISTEMA» pero **no olvida el puerto**: `/link_state` es de
`link_manager`, sigue valiendo, y no se republica en un CONNECTED estable. Al
volver el estado se repinta con la última, con sus botones y tooltips. Antes se
borraba y el panel se quedaba en «SIN SISTEMA» con el sistema vivo.

**Carpeta...**, solo en el simulador, abre la carpeta de mundos propios
(`robotic_arm_external/barc/worlds/`) en el explorador de archivos, para copiar
un `.sdf` y pulsar ↻. Es lo único del panel que **no pasa por la puerta**: abrir
una carpeta es cosa del escritorio, no del brazo, y la pantalla lo hace sola con
`QDesktopServices`, sobre la ruta que `link_manager` publica en la entrada del
simulador. No deja línea en `/ui/event_log`.

Lo propio de cada puerto en la pantalla —su nombre, su palabra en la puerta, la
etiqueta de la segunda fila, qué busca ↻, qué hacer si el enlace cae, si lleva
Carpeta...— está en **una tabla**, al principio de la sección del panel en
`paneles_estado.cpp`. La aplicación son tres modos de operación en un programa,
uno por puerto; el resto del panel no pregunta por cuál es. Reordenar la
pantalla por modo, si hace falta, empieza por esa tabla.

Fuera de CONNECTED la vista 3D apaga el modelo y lleva encima un rótulo que
dice por qué, uno por fase: «sin modelo: no hay puerto abierto», «conectando:
el modelo llega con el enlace», «sin enlace con el brazo: la vista puede ir
atrasada», «cerrando el puerto» y «sin respuesta por el puerto». Sin él, un
visor con la rejilla y nada más parece roto; con un texto solo y el modelo
debajo, decía algo falso en todas las fases menos una.

## Una conexión es una sesión (D16)

La interfaz no se reinicia con el puerto, y guarda cosas que dependen de su
reloj: el buffer de TF de la Posición, el de RViz, las últimas juntas y el
último fallo del brazo. Un puerto nuevo es un reloj nuevo debajo, y sin
vaciarlas la Posición del TCP y el modelo se quedaban en la pose de la sesión
anterior hasta que el reloj nuevo alcanzaba al viejo. La regla:

**Lo que depende del tiempo se vacía con la sesión; lo que es una decisión la
sobrevive.**

- Cuando `session` de `/link_state` cambia (link_manager la sube cada vez que
  llega a CONNECTED, ya con los nodos del reloj reiniciados), `Puente` vacía su
  buffer de TF (`clear()`), olvida las juntas y el fallo del brazo, y emite
  `sesionNueva`; la vista, por la cola de Qt, hace `resetTime()` de RViz y
  después vuelve a encender el modelo. Las transformadas estáticas sobreviven
  al `clear()`: tf2 las guarda aparte y no las borra.
- Fuera de CONNECTED las cajas Juntas y Posición del TCP enseñan guiones, y al
  salir de CONNECTED se vacía también. Se eligió esto y no caducar las juntas
  tras un segundo sin `/joint_states`: TF no caduca solo (un lookup con tiempo
  0 da lo último que tenga), y al Cerrar Gazebo sigue publicando hasta que la
  pila baja, así que la caducidad daría unos segundos de números que parecen
  vivos de un puerto que se está cerrando.
- Nada de esto toca el paro, el modo, los ceros, la herramienta ni la
  biblioteca: viven en nodos que tampoco se reinician, para sobrevivir (D6).

## Parámetros

| Parámetro | Por defecto | Qué es |
|---|---|---|
| `action_service` | `/input_router/ui_action` | Por dónde se pide. |
| `translate_service` | `/barc_translator/translate` | Quién traduce lo ajeno. |
| `language` | `es` | Con cuál abre. Se cambia en caliente por el menú. |
| `arm_network` | `BrazoNet` | La red del brazo, para decir cómo conectarse. |
| `base_frame` | `base_link` | Desde dónde se mide la punta. |
| `tcp_frame` | `end_efector` | Y hasta dónde. El día que llegue una pinza, la punta se mueve. |
| `state_timeout` | `3.0` | Sin estado durante este tiempo, se deja de afirmar que se sabe algo. |
| `heartbeat_timeout` | `5.0` | Sin latido durante este tiempo, un nodo sale como ausente. |
| `readout_rate` | `10.0` | Hz de lo continuo. Por encima no se aprecia. |
| `stop_command` | *(vacío)* | Cómo se apaga esta instalación. |
| `restart_command` | *(vacío)* | Cómo se reinicia la capa de aplicación. |
| `gazebo_gui_command` | *(vacío)* | Cómo se abre la ventana del simulador (menú Extras). |

Los tres últimos vacíos significan **no se ofrece**: una instalación que no ha
dicho cómo se apaga no debe ser adivinada.

## Decisiones que parecen detalles

**El banner es más pequeño que el paro.** Los dos son franjas de color en la
misma columna; si compiten por la mirada pierde el que importa con prisa.

**En ALARMA el banner dice la causa, no su número.** «ALARMA: encoder sin
lectura», y no «ALARMA:7»: un número obliga a ir a buscar la tabla de
`SystemState.msg` justo cuando hay prisa. El nombre es corto a propósito (una
tabla aparte en `textos.cpp`, claves `causa_*`), porque la franja es estrecha
y en el menú de movimiento va sola; el nombre largo y el detalle siguen en la
burbuja de alarmas, y la junta y el porqué en la línea de debajo del banner.
El número no se pierde: va en el tooltip del banner, para quien lo necesite al
leer un log o hablar con quien tiene la tabla delante. Una causa que la GUI aún
no conoce (un valor nuevo del mensaje) cae al texto con número, que es mejor
que un nombre inventado.

**La burbuja de alarmas no es modal.** Un diálogo modal —o uno con `Qt::Popup`,
que agarra el ratón— se come el primer clic que le llegue: el operador pulsaría
el paro y sólo conseguiría cerrar esa ventana. Un paro a dos clics no es un
paro.

**El recuadro de alarmas ocupa siempre el mismo sitio.** Uno que aparece y
desaparece hace crecer la ventana hasta salirse de la pantalla justo cuando algo
va mal, que es cuando menos falta hace ir persiguiendo bordes.

**Se muestran a la vez las condiciones y la alarma levantada.** Son cosas
distintas: `/active_alarms` dice qué se ve *ahora*, `SystemState` dice cuál está
*levantada*. Cuando la condición se va, la alarma sigue en pie esperando un
`clear_alarm`, porque este sistema no da por visto un fallo sólo porque haya
dejado de ocurrir.

**El registro no tiene filtro.** Ocho líneas caben de sobra en la memoria de
nadie, y un selector que se queda puesto en «sólo errores» esconde justo la
línea que explicaba el error. Se limpia con `/clear`.

**Los desplegables ignoran la rueda del ratón.** Dentro de un área que se
desplaza, la rueda sobre un desplegable cambia *su* valor en vez de mover el
panel. Pasó usándolo: se cambió el marco de referencia sin querer, y con él el
significado de todos los números de al lado.

**«ok» en gris, no en verde.** En el panel de juntas, sin fallo reportado el
encoder sale gris: gris es «sin noticias», y verde afirmaría una comprobación
que no existe.

**Sin enlace se dice cómo arreglarlo, no se bloquea.** De bloquear ya se encarga
`mode_manager`. El texto sigue al puerto puesto: en el simulador mandar al
operador a buscar un WiFi sería mandarle a por algo que no existe.

**PONER CERO no es reversible.** Siempre poner, nunca quitar. Marcarlo otra vez
lo redefine, que es lo que se hace de verdad.

## Cómo se lanza

Por el lanzador del simulador:

```
scripts/barc/launch_barc.sh --gui
```

El lanzador sólo admite una de cada nodo, así que volver a pulsarlo
con todo en pie no levanta un segundo sistema.

A mano:

```
ros2 run barc_gui barc_gui --ros-args -p language:=es
```

**Su log es suyo: `/tmp/barc_gui.log`** (E-12 de la auditoría del selector).
El lanzador la manda ahí y no al log común de los nodos, `/tmp/arm_launch.log`,
y lo vacía al empezar como los otros dos. La interfaz es la única que escribe
cientos de líneas de su toolkit, y en el común tapaban lo que decían los demás.

Lo de RViz sale por el log de ROS. `main.cpp` instala los manejadores de
`rviz_common` (`set_logging_handlers`, y con
`install_rviz_rendering_log_handlers` también los de `rviz_rendering`) hacia
rcutils, con el logger `barc_gui.rviz`. Sin eso `rviz_common` escribía todo
por la salida estándar, debug incluido: 53 líneas `[rviz_common:debug] Load
pixmap ...` en cada arranque. Ahora el debug lo filtra el nivel de ROS, INFO
por defecto, y lo demás sale como una línea más de ROS, con nivel y hora. Para
verlo:

```
ros2 run barc_gui barc_gui --ros-args --log-level barc_gui.rviz:=debug
```

## Cómo se compila y se prueba

```
colcon build --packages-select barc_gui --symlink-install
colcon test --packages-select barc_gui
```

Las pruebas de `test/` cubren dos cosas distintas.

`test_textos` mira que la tabla sea **coherente consigo misma**, y sobre todo lo
que sólo puede fallar al haber cambiado de lenguaje: los huecos de las frases
pasaron de llevar nombre (`{qué}`) a llevar posición (`%1`), y un hueco mal
convertido no revienta al compilar — revienta al sustituir, en un idioma,
delante de quien lo eligió.

`test_claves` **lee las fuentes** y comprueba que la tabla y el código digan lo
mismo, en las dos direcciones: que exista todo lo que se pide, y que no sobre
nada sin declararlo. Existe por un fallo real — la ventana pintó
`<lienzo_aparte?>` durante días, porque una clave que no está no da error al
compilar ni al ejecutar; sólo se ve mirando. Está verificada reintroduciendo ese
mismo fallo y comprobando que salta.

Lo que sobra se puede guardar, pero hay que **decirlo**: `guardadas()` lleva las
claves que se conservan a propósito, con el motivo. Si una deja de usarse y no
está ahí, la prueba falla y hay que decidir. Así es como se quitaron 17 restos
del porte desde Python.

## La vista 3D

Un `rviz_common::RenderPanel` dentro del proceso, no un RViz aparte. Las capas
—rejilla, modelo y árbol de TF— se crean en código; no hay fichero `.rviz` que
leer, porque uno que ya no lee nadie es una invitación a editarlo y no entender
por qué no pasa nada.

**Mira, no toca.** La única herramienta montada es `MoveCamera`: ni `Interact`,
ni metas, ni marcadores interactivos. Una vista desde la que se pudiera
arrastrar el brazo sería una segunda mano sobre la máquina, saltándose el modo,
los permisos y el paro.

Dos interruptores en la tira. **Ejes TCP** dibuja la terna de la herramienta —un
display `Axes` anclado a su marco— y contesta «¿hacia dónde va el brazo si pulso
+X?» sin tener que encender el árbol entero: con seis juntas hay siete ternas y
la que importa es una.

El árbol de TF **arranca apagado** y se enciende con el otro interruptor:
con seis juntas tapa el modelo, y lo que se quiere ver nada más abrir es el
brazo. Sirve para entender por qué está donde está, que es una pregunta que se
hace después. Apagado, además, la vista cuesta menos de la mitad de CPU.

La cámara arranca en **isométrica** —45° de guiñada, 35° de cabeceo, foco a
0,4 m— y no de frente: el brazo visto en horizontal se ve plano, los eslabones
se solapan y no se sabe cuál está delante.

Los fotogramas por segundo salen en la esquina inferior derecha, del contador de
cuadros de RViz y no de una estimación. Sirven para notar cuándo la vista se
atasca, que es justo cuando uno duda de si se ha parado el brazo o sólo el
dibujo.

Tres cosas que hay que respetar y no se ven leyendo el código:

- `arrancarVista()` va **después** del `show()`. El render necesita una ventana
  nativa de verdad, y antes de enseñarla no la hay: llamarlo en el constructor
  deja un panel negro que no se recupera.
- `soltar()` para el bucle de pintado **antes** de destruir el gestor, y cuelga
  de `aboutToQuit`, no del destructor. Al revés, cuando Qt empieza a destruir
  widgets todavía hay un frame a medio dibujar y el proceso muere en el cierre.
- **No se toca `QT_XCB_GL_INTEGRATION`.** Ponerlo en `none` hacía falta mientras
  se probaba a empotrar un servidor X anidado; ahora dejaría la vista pintando
  por software.

El nodo de la vista es propio (`/barc_gui_vista`): RViz lo quiere envuelto en su
`RosNodeAbstraction`, que se construye el suyo y lo gira en su propio hilo. No
manda nada, sólo se suscribe.

## Las pestañas viven en la barra de arriba

No en una fila propia. Son navegación igual que Archivo o Ayuda, y tenerlas en
dos alturas distintas parte la barra en dos cosas que hacen lo mismo. Van en
grupo exclusivo y marcables, así que la barra además dice en cuál estás: un
selector que no enseña lo seleccionado obliga a mirar el contenido para saber
dónde estás.

El que está puesto se dibuja como una **lengüeta de carpeta**. Una raya negra
de un píxel recorre la tira entera —es el borde de la página— y **se rompe bajo
la pestaña activa**, que además lleva raya arriba y a los lados. El resultado es
que la lengüeta y el panel son una superficie continua, y las demás pestañas
quedan detrás de la línea: se ve cuál estás mirando y se ve que las otras están
debajo.

Esa raya se **dibuja a mano**, y no por gusto. Por hoja de estilos no sale:
`border-bottom` en el `QToolBar` más `margin-bottom` negativo en el botón no
funciona —la barra ignora el margen negativo, medido en una captura— y un
`border-bottom` por botón deja la línea a trozos, cortada en los huecos y sin
llegar al borde derecho. Pintarla son cuatro líneas y no depende del tema del
escritorio.

Un
selector que no enseña lo seleccionado obliga a mirar el contenido para saber
dónde estás, y con las pestañas en la misma barra que Archivo o Ayuda no hay ni
siquiera una pestaña levantada que lo insinúe.

La tira entera es un **`QToolBar`**, no la barra de menús, y eso costó tres
intentos. Lo que **no** funciona, por si alguien lo vuelve a intentar:

1. Un `QAction` marcable en `QMenuBar`. La hoja de estilos de Qt no admite
   `:checked` sobre `QMenuBar::item` — sólo `:selected` y `:pressed` — así que
   el marcado se ve mientras el ratón está encima y se apaga al soltar.
2. Un `QToolButton` dentro de un `QWidgetAction` añadido a `QMenuBar`. Ocupa su
   sitio y **no se pinta**: deja un hueco en blanco en la barra.

Un `QToolBar` está hecho para llevar `QToolButton`, respeta `:checked`, y los
desplegables siguen siendo `QMenu` colgados de un botón.

El orden es el del trabajo: cómo está el brazo, moverlo, lo que se le manda
hacer solo, y con qué. Las que aún no existen están puestas y vacías a
propósito — el sitio de cada cosa se decide una vez, y una pestaña que aparece a
mitad de camino mueve todas las demás cuando el operador ya se había aprendido
dónde estaban.

## Movimiento

De arriba abajo: **el modo, dónde está la punta, y con qué se mueve**. Ese orden
contesta las tres preguntas en el orden en que se hacen: ¿puedo mover?, ¿dónde
estoy?, muevo.

Las **dos primeras van ancladas**, fuera del área que se desplaza. Son lo que
hay que poder mirar *mientras* se mueve el brazo, y las dos dejarían de verse
justo al bajar a los botones, que es cuando hacen falta. El modo va en compacto,
sólo la franja de color: la pregunta aquí es «puedo mover», no «qué pasa», y el
detalle está en la pestaña de estado.

**Las coordenadas se dibujan, no se escriben**, y sin título: el bloque se
describe solo y la palabra se solapaba con lo de al lado. Seis números con su eje
delante,
en dos bloques —posición y orientación— y cada letra del color con el que sale
ese eje en la vista 3D. No es adorno: el operador mira el brazo y luego el
número, y si la X es roja en un sitio y negra en el otro tiene que traducir en
la cabeza cada vez. Una línea de texto corrido cabe en menos sitio y se lee
peor: hay que contar comas para saber cuál es la Y.

**Los ángulos de junta van en una línea**, debajo de las coordenadas. Es la
tercera forma de decir dónde está el brazo —posición, orientación y
configuración— y la única que dice *cuál* de las infinitas maneras de llegar al
mismo punto está usando. En una línea porque aquí sólo hace falta el número; el
detalle por junta, con su encoder, está en Estado.

**El espacio de trabajo se elige ahí**, porque es donde se ven sus números.
Elegirlo en otro sitio obligaría a ir y volver para comprobar que el cambio hizo
lo que se esperaba.

**No hay selector de marco.** Estuvo, y sobraba. Pedía elegir entre `base_link`
y `end_efector` como si fueran dos sitios desde los que trabajar, cuando lo único
que se mueve es la punta y la base no se mueve nunca. Al operador le quedaban dos
cosas llamadas «referencia» —el marco y el espacio de trabajo— que significaban
cosas distintas, y un selector modal que cambia lo que hacen *todos* los demás
botones sin decirlo es justo lo que esta ventana lleva evitando. Lo que sí se
elige es el cero desde el que se leen las coordenadas, y eso está en su panel.

El marco activo se sigue **enseñando** en la pestaña de estado: el mando puede
cambiarlo con su botón Y, y algo que puede cambiar solo tiene que poder mirarse.

**El paso es una lista, no una casilla libre.** Como en bCNC, y no por copiarlo:
un paso continuo deja teclear 0,01 mm y **este brazo no puede darlo**. Un
micropaso de J1 —la de menor reducción, 3:1 por correa, y mayor palanca, 344 mm—
mueve la punta 0,45 mm suponiendo 1/8 de microstepping. La cinemática inversa
resolvería ese 0,01 sin quejarse y el brazo no se movería, o se movería otra
cosa. Los valores y su derivación están en el README de `arm_description`.

Los valores son **parámetros**, no constantes: el 1/8 es una suposición que
nadie ha fijado todavía, y el día que se fije la lista cambia sin tocar código.

**Los controles se agrupan por lo que afectan**: primero el paso lineal con sus
multiplicadores, luego el angular con su unidad, y una raya entre medias. Con los
cuatro botones seguidos al final no había forma de saber que el ×10 tocaba los
milímetros y el °/rad los grados. Y el ×10 **sólo** toca el lineal: multiplicar
por diez un ángulo no significa lo mismo —de 5 a 50 grados hay medio giro de
muñeca— y la lista angular acaba en 90, así que se pasaba de largo casi siempre.

**El paso vive dentro del Jog, y debajo de los botones.** Se toca una vez y luego
se pulsa muchas: arriba se llevaba la primera mirada cada vez que se vuelve a la
pestaña, cuando lo que se busca son las flechas.

**Lo que se ofrece es lo que `input_router` sabe hacer, y ni una cosa más.** Su
vocabulario es la especificación de esta ventana: un botón para algo que no esté
ahí tendría que saltarse el nodo, y entonces habría dos puertas por las que
mandar al brazo. De ahí tres ausencias que no son olvidos:

- **Sólo cartesianas.** Cilíndricas y esféricas están **congeladas** — ver más
  abajo.
- **No hay control de velocidad.** No existe `set_speed`.
- **No hay diagonales en la cruceta.** Una diagonal son *dos* peticiones de jog,
  y `motion_controller` descarta la segunda si la primera sigue corriendo: el
  brazo se movería en un solo eje sin que nada lo dijera. Peor que no ofrecerlo.

**El paso va en dos casillas**, mm y grados, porque `input_router` lleva dos.
Una sola obligaría a elegir cuál se está tocando, y equivocarse ahí mueve el
brazo diez veces lo que se quería. Los multiplicadores escalan las dos a la vez.

**Los botones de junta van pegados a su J**, con una raya vertical entre ternas.
El hueco muerto que había entre la etiqueta y sus botones venía de la rejilla:
sus columnas se reparten el ancho sobrante y separaban justo lo que tiene que ir
junto. Ahora el sobrante se lo queda un stretch al final, que es donde no
molesta.

**Cada junta lleva su casilla de ángulo.** Los botones mueven un paso; la
casilla dice *adónde* ir, que es lo que hace falta cuando el número se conoce —
una postura de un plano, un cero de fabricante— y contarlo a incrementos sería
hacer la resta a mano. Va por Enter, sin botón: uno por junta serían seis
botones que no dicen nada que la tecla no diga ya.

**Los límites se comprueban antes de mandar, y se dicen**: `joint_3 llega de
-29.0 a 67.0 grados; 200.0 se sale`. `input_router` los saca del `/robot_description`
que publica el sistema, la misma fuente que usa el planificador — unos límites
copiados a mano en un parámetro se quedan viejos el día que alguien toca el
modelo. Mandarlo y dejar que falle abajo daría un rechazo sin números, cuando lo
que el operador necesita saber es hasta dónde puede pedir.

**El jog por junta no es un lujo.** Contra un tope articular la cinemática
inversa no tiene solución vecina, se rechaza cada incremento cartesiano y el
brazo *parece congelado* sin motivo visible. Salir de ahí exige un movimiento
articular, y ésta es la única forma de pedirlo desde la pantalla.

**Tres lecturas de posición, no un selector.** `MPos` es respecto al cero
máquina, `WPos` respecto al cero de trabajo, y `BPos` las coordenadas crudas
desde el origen de `base_link` — no sirven para operar, pero son las que salen
en TF, en los mensajes y en los logs, así que cuando algo no cuadra son las que
hay que poder comparar. Las tres a la vez. Un selector entre ellas
obligaría a recordar cuál está puesto, y el número se lee igual de bien en los
dos casos — que es exactamente el problema. Enseñar las dos hace además que
**PONER CERO se vea**: la segunda línea se pone a cero delante de quien lo pulsó.
Sin cero puesto, ahí no salen tres ceros sino que se dice que no hay cero: tres
ceros son una posición, y una posición falsa es peor que un hueco.

**El marco no es el cero de trabajo.** El marco decide cómo se interpreta un
*movimiento* — `base_link` absoluto, `end_efector` a lo largo de la herramienta —
y el cero decide cómo se lee una *posición*. Poner el cero no cambia el marco.

**El desplegable de marco enseña lo que el sistema dice que está activo**, no lo
que se pidió. Si `mode_manager` rechaza el cambio, vuelve solo al que había y el
motivo está en el registro — la misma regla que gobierna el resto de la ventana.

Los botones se repiten al mantenerlos pulsados, pero espaciados: repetir más
rápido que un paso sólo tira peticiones al suelo, porque el controlador descarta
las que llegan mientras otra corre.

## Metas: retiradas para rehacerlas

El grupo se quitó y queda el sitio con lo que tiene que ofrecer escrito dentro.
Reservar el hueco evita que al llegar mueva todo lo de arriba, y decirlo en voz
alta evita que alguien lo busque en otra pestaña.

Lo que va ahí: ir a un punto escrito en coordenadas —con o sin orientación, por
camino libre o recto— y ir a un punto enseñado por su nombre. **El vocabulario
ya existe y está probado** (`move` y `goto` en `input_router`); lo que se rehace
es cómo se pide, no lo que se pide.

Un detalle que merece sobrevivir al rediseño: las casillas de orientación seguían
a la punta mientras nadie las estuviera usando, y dejaban de moverse solas en
cuanto se marcaba «orientar». Así la casilla decía cómo está la herramienta
*ahora*, y pedir un giro era corregir un número en vez de averiguarlo.

## Reiniciar la capa no es instantáneo

Tarda entre veinte y treinta segundos. Medido: los cinco nodos caídos a los seis,
todos de vuelta a los treinta y seis. Sin acompañar esa espera la interfaz se
queda muda y no hay forma de saber si va o si se colgó, que es cuando la gente
vuelve a pulsar el botón.

Así que se abre una ventana que va tachando los nodos según vuelven. **A quién
esperar se decide mirando quién está vivo al pulsar**, no con una lista escrita
en el código: el guion del reinicio puede cambiar a quién baja, y una lista
copiada se queda vieja en silencio.

Se cierra sola cuando están todos **y además se ha visto caer a alguno**. Sin esa
segunda condición se cerraría en el primer latido, antes de que la orden de matar
llegue, y el operador vería un parpadeo en vez de una espera. Es el mismo guardia
que lleva `system_watchdog` para no levantar una alarma por el reinicio que él
mismo autorizó.

No es modal, por lo mismo que la burbuja de alarmas: el paro tiene que seguir
siendo un solo clic mientras se espera.

## Cilíndricas y esféricas: congeladas, no borradas

Se implementaron antes de tiempo. El sistema no tiene ni una beta, y sostener
tres sistemas de coordenadas en cada capa —mensaje, router, controlador e
interfaz— multiplica por tres el trabajo de cada cambio en la única que se usa
de verdad. Decisión del usuario el 2026-08-30.

**El código está comentado, no borrado**, con una nota de qué era y para qué
servía, en:

- `motion_controller`: las cuatro conversiones, `_curvilinear_step`,
  `_warn_near_axis` y las tres ramas que las llamaban (jog, meta y punto de
  ruta);
- `input_router`: los ejes `rho/phi/r/theta` de `_act_jog` y los prefijos
  `cyl`/`sph` de `_act_move`;
- aquí: el selector de sistema de esta pestaña.

Las constantes de los mensajes (`JogStep.SPACE_*`, `COORD_*`) siguen **vivas** a
propósito: son vocabulario, no código, y quitarlas obligaría a recompilar media
capa para no ganar nada. Lo que se rechaza es usarlas, y se rechaza diciéndolo —
un delta en `rho` leído como un delta en `x` mandaría el brazo a otro sitio.

Cuando se retome: `base_link` está **sobre** el eje de la cintura, así que el
ángulo cilíndrico φ *es* el giro de ese eje. Jogear en φ mueve el hombro como el
mecanismo se mueve de verdad, ρ extiende y retrae, y z sube. Ahí es donde esto
gana su sitio.

## El cero máquina, y por qué no es `base_link`

`base_link` está en el eje de la cintura, **dentro** de la máquina: no es un
sitio al que el brazo pueda ir, así que medir desde ahí da números que no
corresponden a nada que se pueda alcanzar ni comprobar.

El **cero máquina** sí: es donde cae la punta con las seis juntas en su cero, se
llega pulsando HOME, y por eso es el origen del espacio absoluto — igual que en
una fresadora. En este brazo cae en (344.1, 0.0, 426.2) mm, que sale de la
cinemática directa con las juntas a cero, no de una lectura con ruido. Es un
parámetro de `mode_manager`, como `home_position` lo es de `input_router`: una
propiedad de la máquina. **Si cambia el URDF o el home, hay que volver a
medirlo.**

Consecuencia que hubo que arreglar a la vez: **`move` suma el origen del espacio
activo**. Antes lo ignoraba —el propio mensaje lo decía, «Motion does NOT use
this yet»— y eso significaba leer en un espacio y escribir en otro. Ahora los
números se escriben donde se leen, y si el espacio elegido no tiene cero puesto
se rechaza en vez de caer en absoluto sin decirlo, que es lo que el mensaje
pedía.

## HOME va al origen desde el que estás midiendo

Cuál sea ese origen lo decide el espacio elegido, y las dos formas son distintas
de verdad, no una variante de la otra:

| espacio | destino | cómo |
|---|---|---|
| absoluto | los ceros de junta | es una **postura**, va en espacio articular |
| relativo N | el cero marcado en él | es un **punto**, va como meta cartesiana |

Con un espacio relativo puesto, la postura de reposo de la máquina no es el sitio
del que cuelgan los números que se están leyendo, y volver ahí sería irse de la
pieza.

**Ojo a lo que se pierde.** La versión articular era la única salida de un tope:
contra un tope el jog cartesiano deja de funcionar —la IK no tiene solución
vecina, cada incremento se rechaza y el brazo parece congelado sin motivo
visible— y salir exige un movimiento articular. Con un espacio relativo puesto,
HOME ya no lo es. La salida sigue existiendo: `joint jN:0` mueve una junta a un
ángulo, en espacio articular, y está en la pantalla al lado de cada junta. Antes
de que esa casilla existiera, este cambio habría dejado el terminal como única
vía.

## Varios espacios de trabajo

Como los G54..G59 de una fresadora, más el absoluto. Una pieza se amarra donde
cabe, no donde la máquina tiene su cero, así que el operador marca un cero en la
pieza y trabaja en números que puede medir sobre el plano. Con **uno solo** había
que volver a marcar cada vez que se cambia de pieza o de cara, y quien tiene que
volver a marcar acaba no marcando.

**El cero se puede marcar por ejes**: `X=0`, `Y=0`, `Z=0` debajo del botón de
cero entero. Así se amarra una pieza de verdad —se toca una cara con la punta y
se pone a cero sólo esa coordenada, luego otra cara y otro eje— en vez de obligar
a colocar la punta en una esquina exacta que a menudo no existe ni se alcanza, y
de ahí salen los ceros puestos a ojo.

Hacen exactamente lo mismo que el botón grande, cada uno sobre su eje. Con una
excepción que merece saberse: **la primera marca sobre un espacio virgen rellena
los tres** desde la posición actual. Si sólo se pusiera el eje pedido, los otros
dos valdrían cero, que no es «sin marcar» sino «marcado en la base» — y la base
es un sitio al que el brazo no puede ir. A partir de ahí cada botón toca sólo el
suyo.

**Elegir no es marcar**, y por eso son dos acciones. Elegir es barato y se hace a
menudo; marcar mueve el origen de todo lo que se lea después, así que no puede
caer por accidente al cambiar de espacio sólo para mirar. El cero de un espacio
se pone con PONER CERO, y cae donde esté la punta.

**El absoluto no se marca ni se borra**: es el cero de la máquina y está donde
está. Pedirlo se rechaza diciéndolo, en vez de no hacer nada — no hacer nada en
silencio deja al operador creyendo que marcó algo.

`mode_manager` guarda los tres y publica **el origen ya elegido**, para que quien
haga cuentas no tenga que indexar nada; con el absoluto activo son tres ceros,
que es exactamente lo que hay que restar.

## El modo dura lo que dura el movimiento

`motion_controller` esperaba a que el controlador **admitiera** la trayectoria,
no a que la terminara: `send_goal_async` se completa casi al instante. El estado
JOG duraba entonces sólo el *linger*, y volvía a REPOSO con el brazo todavía en
marcha. Con incrementos de un milímetro no se veía —el movimiento acaba antes que
el linger— y con uno de cien saltaba a la vista. Ahora espera el resultado, con
un límite de la duración calculada más un margen: un jog que se quedara agarrado
bloquearía todos los siguientes, y eso es peor que un cartel que se apague pronto.

Medido: **1.97 s en JOG** para un paso de 100 mm.

El jog no lleva la espera posterior que sí lleva la meta. Es un movimiento corto
y de uno en uno: un cartel de dos segundos detrás de cada incremento chocaría con
los pasos pequeños, que es como se usa el 90 % del tiempo.

## Llegar es un estado, no un cartel

Al terminar una meta el sistema pasa por `MODE_ARRIVED` un segundo y medio antes
de volver a REPOSO, y **durante ese rato no autoriza nada**: ni jog, ni metas, ni
rutas. Por eso es un estado de `mode_manager` y no algo que pinte la ventana — si
la pantalla dijera «llegó» mientras el sistema sigue aceptando órdenes, estaría
mintiendo sobre lo único que hace falta saber antes de tocar un botón.

Existe porque el final de un movimiento y el reposo se confundían: el brazo
pasaba de MOVIENDO a REPOSO en un cuadro y no había forma de ver que la meta se
había alcanzado en vez de cancelado. Y de paso impide encadenar un movimiento
sobre otro sin haber visto terminar el primero.

Sólo al terminar **una meta**. Un jog acaba constantemente —cada incremento es
una actividad que empieza y termina— y ponerlo en cada uno lo dejaría
parpadeando y bloquearía el paso siguiente.

Los colores del banner van con eso: **ocre** mientras se mueve (cuidado) y
**azul** al llegar. Todos oscuros a propósito, para que el texto sea siempre
blanco: uno que obligase a pasar a negro cambiaría el peso del cartel al cambiar
de estado.

## Grados o radianes

Un botón junto a los pasos, y cambia cómo se leen **y** cómo se escriben los
ángulos en toda la ventana. Está ahí porque es donde se teclea un ángulo por
primera vez, que es cuando uno se pregunta en qué unidad está.

Las etiquetas dicen **grad** y **rad**, no «°» y «rad»: dos cosas que hay que
comparar de un vistazo se comparan mejor si son de la misma clase.

**Por debajo siempre hay grados.** `input_router` habla en grados —`jog +rx:5`,
`set_jog_step deg:5`, `joint j3:45`— y la unidad sólo cambia la pantalla.
Convertir en la frontera significa que el registro, los rechazos y lo que se
escribiría a mano en la línea de comando siguen diciendo lo mismo pase lo que
pase. Y el paso angular se guarda en grados, no se reconvierte desde la casilla:
la ida y vuelta iría acumulando redondeo.

## El menú Extras

Lo que no es conducir el brazo pero se pide desde aquí. Hoy sólo la **ventana de
Gazebo**, porque el simulador arranca sin ella: la interfaz va maximizada y no
deja sitio para mirar las dos, y el servidor solo cuesta bastante menos máquina.

Cerrarla **no para la simulación**. Es un cliente; el servidor sigue publicando
`/joint_states`, que es lo único por lo que el vigilante juzga si el brazo
contesta — comprobado abriéndola y cerrándola con el sistema en marcha, sin que
se levantase ninguna alarma. Se puede abrir y cerrar tantas veces como haga
falta, y sólo se abre una: dos ventanas iguales una encima de la otra no dejan
claro cuál se está mirando.

## Lo que falta

Rutas y herramienta, que hoy son marcadores. Y en movimiento, la orientación
libre del jog: hoy se pide una pose completa a `/compute_ik`, y eso rechaza
poses que por posición sí serían alcanzables.
