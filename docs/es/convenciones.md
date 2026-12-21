> English version: [../en/conventions.md](../en/conventions.md)
> Ambos archivos tienen la misma estructura y los mismos números de regla; se cambian juntos.

# Convenciones

Estas son las reglas vigentes del repositorio. Léelas antes de tocar un
archivo. Cubren cómo se escriben el código y los comentarios, cómo se divide un
archivo de nodo grande y dónde vive cada tipo de archivo.

## 1. Reglas de escritura

### R1. Los comentarios describen el código tal como es

Un comentario explica qué hace el código y por qué es así. No cuenta cómo llegó
a ser así. Quedan fuera de los comentarios: "antes", "ahora" (en el sentido de
"desde un cambio"), "ya no", "se cambió", "se corrigió", "nuevo", etiquetas de
etapa o de versión, fechas, y referencias a una persona o a una sesión de
trabajo. Si la razón de una decisión sigue vigente, se conserva la razón y se
borra la anécdota.

La prueba: el comentario debe seguir siendo cierto si el archivo hubiera sido
siempre así.

Mal:

```python
# Fixed in v2: the heartbeat used to be sent every 2 s, now it is 1 s because
# the owner asked for a faster watchdog (2026-12-01).
HEARTBEAT_PERIOD = 1.0
```

Reescrito:

```python
# Period of the node heartbeat [s]. The watchdog declares a node silent after
# a few missed beats, so a short period keeps the detection time low.
HEARTBEAT_PERIOD = 1.0
```

Excepciones. Una fecha o versión que es un dato se queda: una medición, una
dependencia fijada. También se queda una versión que identifica la interfaz que
habla el código (el contrato 3 con el firmware, `test_contract_v3.py`). Una
versión que marca cuándo se agregó algo, no. Una redacción que describe un
estado en tiempo de ejecución ("la central ya no se acepta") no es historia.

### R2. Dónde puede vivir la historia

La historia se permite en `CHANGELOG.md`, en el historial de git, en
`docs/archive/` y en las bitácoras fechadas de `calibration/`. Nada más cuenta
historia.

Los correos de mantenedor en `package.xml` se quedan. Están ahí por
trazabilidad.

### R3. Idioma

Todo va en inglés: código, comentarios, nombres, mensajes de consola, YAML,
scripts y firmware. El español solo aparece en lo que existe para traducir: el
nodo traductor, las tablas de texto de la GUI y de `i18n`, sus tests y los
textos de cara al operador que pasan por esas tablas. Esos archivos llevan
comentarios en inglés y contenido en ambos idiomas. Un texto para el operador
que se imprime en dos idiomas fuera de una tabla (por ejemplo en `barc_cmd.sh`)
conserva ambos.

Las consolas del firmware son un canal de depuración y están en inglés. La
traducción de lo que el firmware reporta ocurre en el lado del PC, nunca en el
firmware, de modo que se pueda usar otro firmware sin enseñarle español.

El estudio de MATLAB existe en dos versiones de idioma. Comparten todos los
números salvo la cantidad de muestras: la versión en inglés corre una muestra
pequeña para una demostración rápida, y la versión en español corre la muestra
completa usada en el dimensionamiento. Cualquier otro cambio en una versión se
hace en la otra en el mismo commit.

### R4. El archivo principal de un nodo es su mapa

El orden es fijo:

1. La línea de intérprete si la hay, luego la licencia, luego la cabecera.
2. La cabecera: el rol del nodo en el sistema, por qué existe, qué lee, qué
   publica, qué servicios ofrece, qué llama y qué no hace.
3. Importaciones y constantes, cada constante con su unidad y su razón.
4. La clase del nodo. Primero el cableado: el único lugar que lista todos los
   parámetros, publicadores, suscripciones, servicios y temporizadores. Luego
   un bloque titulado por cada responsabilidad.
5. `main`.

En el firmware, las secciones de la cabecera nombran tramas en lugar de
tópicos: lo que la placa recibe y envía en cada bus (con una referencia al
archivo del protocolo, sin repetirlo) y los pasos de su bucle en orden. Cuando
el nodo está dividido, la cabecera termina con un mapa de los archivos vecinos,
titulado "WHERE THINGS ARE", una línea por archivo.

Un lector debe poder entender el nodo leyendo solo la cabecera y el cableado.
Esqueleto del archivo principal de un nodo, con las secciones de cabecera que
usan los nodos (los títulos van en inglés, como todo el código):

```python
# SPDX-FileCopyrightText: <year> <authors>
# SPDX-License-Identifier: <license>

"""One line saying what the node is.

WHY IT EXISTS
  The reason this node is separate and not part of another one.

WHAT IT READS
  /topic_in (latched), /other_topic.

WHAT IT PUBLISHES
  /topic_out, and what its absence means.

WHAT IT SERVES
  ~/do_something: who calls it and what happens when it refuses.

WHAT IT DOES NOT DO
  What a reader might expect here that is another node's job.
"""

import rclpy
from rclpy.node import Node

from .alarms import AlarmsMixin    # logic that shares state with the node
from .jog import JogMixin

# Bad checks in a row before a symptom becomes an alarm [count].
ALARM_AFTER = 3


class ExampleNode(AlarmsMixin, JogMixin, Node):
    # ---- Wiring: every parameter, publisher, subscription, service, timer ----
    def __init__(self):
        super().__init__('example')
        self.declare_parameter('period', 0.5)  # [s]
        # ... publishers, subscriptions, services, timers ...

    # Responsibilities live in alarms.py and jog.py, one titled block each.


def main(args=None):
    rclpy.init(args=args)
    # ... build the node, spin, shut down ...
```

### R5. Un archivo, una responsabilidad, y el nombre dice cuál

El comportamiento que no es cableado vive en módulos vecinos con el nombre de lo
que hacen (`alarms.py`, `estop.py`, `jog.py`), nunca en `utils` ni en `helpers`.
La lógica pura, sin ROS, va en módulos que se prueban solos.

Las constantes viven en el módulo que las usa. Las constantes que comparten
varios módulos de un paquete viven en un módulo pequeño con el nombre de lo que
describen (por ejemplo `contract.py`), lo que además evita importaciones
circulares. El archivo del nodo no reexporta nombres para comodidad de los
tests.

El código sin uso no se borra. Una vez confirmado que nada lo llama, se queda en
su lugar con un comentario que dice que no está conectado, para qué estaba
pensado y qué falta para ponerlo en marcha:

```python
# NOT WIRED IN. Nothing calls this. It was meant to smooth the goal before
# it is sent. Missing: a parameter that enables it and a test that feeds it
# a ramp.
def smooth_goal(samples, order):
    ...
```

### R6. Tamaño

Un archivo de más de unas 600 líneas se revisa. O se divide por responsabilidad
(sección 2), o su cabecera justifica por qué es un solo archivo, por ejemplo
porque es una tabla de textos. En el firmware, otra razón válida es que sus
bloques comparten estado estático de archivo que de otro modo pasaría a ser
global.

### R7. Las funciones se agrupan por responsabilidad

Dentro de un archivo, lo que sirve al mismo propósito está junto bajo un título
de bloque. Un manejador de servicio o un callback vive con la responsabilidad a
la que pertenece: el servicio que abre la ventana de reinicio va en el bloque de
reinicio, no en un bloque de "servicios". El cableado de R4 es el índice que los
lista todos.

```python
    # ---- Restart window ----
    def _on_expect_restart(self, request, response): ...
    def _restart_over(self): ...
```

### R8. Qué se explica

Llevan una o dos líneas de qué hacen y cuándo se llaman: toda clase, todo
callback, todo manejador de servicio, toda función de más de unas 10 líneas y
toda declaración en un encabezado de C o C++. Los parámetros llevan su unidad
cuando la tienen.

```c
/** Sends one joint command to the CAN bus. Called by the control tick, once
 *  per joint per cycle. `angle_rad` is in radians. */
int can_send_joint(uint8_t joint, float angle_rad);
```

### R9. La documentación coincide con el código

Un número, un nombre o un conteo que aparece en un documento se comprueba contra
el código al cerrar el lote de trabajo que lo toca. Lo que no se pueda comprobar
no se afirma.

Un documento señala el código por archivo y por nombre (`profiles.py`,
`_resolve`), nunca por número de línea: un número de línea queda mal con la
siguiente edición, y nada lo avisa.

### R10. Reordenar no cambia el comportamiento

Un commit que solo reordena no altera lo que el programa hace. Pasan los mismos
tests antes y después, y el número de tests por paquete no baja. En un commit de
ese tipo, un test solo puede cambiar sus rutas de importación y el módulo al que
apunta un parche (`monkeypatch.setattr(module, ...)`), nada más. Se pueden
agregar tests para la lógica que pasó a ser comprobable.

Un defecto de comportamiento encontrado en el camino se arregla en un commit
aparte, con su test. Antes de arreglarlo se revisa el historial para distinguir
un defecto de larga data de un parche apresurado mal aplicado: `git log -L` o
`git blame` sobre las líneas en cuestión muestran si el código alguna vez estuvo
bien. Los dos casos se arreglan distinto, porque el segundo puede requerir solo
restaurar la intención original.

### R11. No se renombra lo que cruza una frontera

Paquetes, tópicos, servicios, acciones, mensajes, el protocolo CAN y los puntos
de entrada de `setup.py` conservan su nombre. También son frontera las palabras
de consola que una herramienta lee (por ejemplo las que interpreta
`arm_console.py`) y el formato de las grabaciones de calibración. Solo se
traducen si los dos lados cambian en el mismo commit y sus tests pasan. Las
grabaciones no se reescriben.

### R12. Firmware

Rigen las mismas reglas. El "archivo principal" es el que contiene `app_main` o
el bucle de cada tarea. La salida de consola del firmware está en inglés (R3).

### R13. Código de terceros y generado

Este código queda exento y conserva la licencia con la que llegó: el driver
MCP2515, el componente micro-ROS, `sdkconfig` y los YAML que genera el asistente
de MoveIt. Solo se ajusta su cabecera propia, si la tiene.

### R14. Reglas por lenguaje

- C y C++: la interfaz se documenta en el encabezado; una clase de widget por
  encabezado; una clase se define en el `.cpp` del mismo nombre; todo archivo
  que se agrega entra en las listas de compilación. Las funciones libres y las
  tablas pequeñas viven en el encabezado del widget o módulo al que sirven; un
  ayudante que usan varios tiene su propio archivo. Un miembro de datos se
  documenta cuando su nombre y su tipo no lo explican.
- Shell: bloques con título, sin Python incrustado.
- Launch y YAML: cada parámetro con su unidad y su razón.
- Tests: los ayudantes compartidos viven en un módulo de test, no en código de
  producción.

## 2. Cómo se dividen los archivos de nodo grandes

El patrón, en orden:

- La lógica que no toca ROS sale a módulos puros con sus propios tests (por
  ejemplo `logic.py`, `resume.py` y `signals.py` en el controlador).
- Lo que comparte mucho estado con el nodo se agrupa en clases parciales, una
  por responsabilidad, cada una en su archivo, y la clase del nodo las reúne. El
  archivo del nodo queda con la cabecera, el cableado y `main`.
- Cada división es un commit que solo mueve código (R10). Se verifica con los
  tests y con una sesión en el simulador que sigue una lista fija de pasos.
- El único cambio no mecánico permitido en un traslado: la lógica que los tests
  llaman por nombre pasa a ser una función pura en un módulo sin ROS, y el
  método conserva su nombre como un llamador delgado que pasa el estado del nodo
  como argumentos.
- Cómo se verifica un traslado: cada función se compara antes y después como
  árbol sintáctico sin docstrings (Python), o como código fuente sin comentarios
  ni literales de cadena (C y C++). Lo que difiere se lista en el mensaje del
  commit. En el firmware, el tamaño de la imagen compilada antes y después es un
  indicio adicional.
- El patrón de clases parciales es para nodos en Python. En C con estado estático
  de archivo, un archivo se divide solo a lo largo del estado que no comparte.
- En C++ con Qt: todo encabezado con `Q_OBJECT` figura en el archivo de
  compilación, cada archivo incluye lo que usa y no depende de un include que
  llegue a través de otro encabezado, y los tests que leen carpetas de código
  fuente se revisan cuando los archivos se mueven.

Los tests tocan estado privado del nodo (`node._beats`, `node._raise = ...`),
así que una división en objetos separados los rompería. Las clases parciales
mantienen ese estado en un solo objeto. A toda división se aplican cinco
salvaguardas:

1. Antes de mover código se buscan los tests que parchean constantes del módulo
   del nodo. Si el método que lee la constante se muda, el parche deja de tener
   efecto y el test puede seguir pasando sin probar nada.
2. Los tests que importan nombres del módulo del nodo actualizan su importación
   en el mismo commit.
3. Las clases parciales no tienen constructor propio y van antes de `Node` en la
   lista de herencia.
4. Los candados y los grupos de callbacks se crean como atributos en el
   constructor del nodo.
5. Cada clase parcial declara en su cabecera qué atributos del nodo lee y cuáles
   escribe.

## 3. Estructura de carpetas

```
README.md              bienvenida: qué es, imagen, arranque rápido, mapa del repo
CHANGELOG.md           la única historia
docs/
  en/                  el manual completo en inglés
  es/                  el mismo manual en español, archivo por archivo
  media/               imágenes y GIF usados por ambos
  archive/             planes y bitácoras cerrados
projects/
  barc/                el brazo
    ros2_ws/src/       los paquetes de ROS 2, cada uno con un README corto
    firmware/          central, node, common, test, tools, calibration
    config/  scripts/
  test_bench/          banco de pruebas (independiente)
  probe_tower/         palpador (independiente)
  matlab_sizing/       estudio de MATLAB (independiente)
```

- **Manual en `docs/`.** Arquitectura, instalación, operación, la guía de
  rutinas y una página por paquete. `docs/en` y `docs/es` tienen los mismos
  archivos, y este documento es uno de ellos. Las páginas de paquete están en
  `packages/<package>.md` y las de firmware en `firmware/<board>.md`, tanto en
  `docs/en` como en `docs/es`.
- **README de paquete.** Corto y en inglés: qué es el paquete, un mapa de sus
  archivos y un enlace a su página en `docs/en` y `docs/es`.
- **MATLAB** es código, así que vive bajo `projects/`, no bajo `docs/`. El banco
  de pruebas, el palpador y el estudio de MATLAB son cada uno independiente.
- **`calibration/`** conserva las grabaciones como datos. Sus bitácoras fechadas
  son registros de medición y se quedan ahí.
- **Corrección de geometría de la base.** La corrección de la base del brazo en
  X, Y y Z vale cero en el repositorio. Cada instalación guarda sus valores
  medidos fuera del repositorio, en la carpeta de datos de BARC, de modo que una
  instalación nueva parte de cero y corrige sus propias holguras y desfases.
- **Enlaces entre documentos.** Se mantienen válidos. Cuando un documento se
  mueve, toda referencia a él (el menú de ayuda de la GUI, los scripts que
  imprimen una ruta, los mensajes del instalador, el changelog) cambia en el
  mismo commit, y la comprobación de enlaces pasa.
