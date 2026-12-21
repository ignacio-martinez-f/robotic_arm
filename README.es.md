> English version: [README.md](README.md)

# Brazo robótico

Un brazo robótico de 6 grados de libertad de construcción propia, desde el
dimensionamiento de sus motores hasta el programa que lo mueve. El repositorio
contiene cuatro proyectos: **BARC**, el programa en ROS 2 que mueve el brazo y
su gemelo digital, con el firmware de las dos placas del brazo; el **estudio en
MATLAB** que dimensionó motores, reductores y correas; el **banco de pruebas**
donde se probó por primera vez el lazo de control con un solo motor; y la
**torre palpadora**, que mide el brazo construido contra su modelo.

![BARC ejecutando la rutina de ejemplo en el simulador](docs/media/barc_routine_es.gif)

## Probarlo

En Ubuntu 24.04, sin el brazo a mano, basta el simulador:

```bash
git clone https://github.com/ignacio-martinez-f/robotic_arm.git robotic_arm
cd robotic_arm
./projects/barc/scripts/install.sh                   # revisa, instala lo que falta, compila
./projects/barc/scripts/launch_barc.sh --port sim    # la ventana del operador y el simulador
./projects/barc/scripts/stop.sh                      # lo baja todo
```

Qué hace cada paso, la primera puesta en marcha con el brazo real y qué hacer
cuando el instalador se detiene están en
[`docs/es/barc/getting_started.md`](docs/es/barc/getting_started.md).

## El manual

El manual está en [`docs/`](docs/), en español
([`docs/es/index.md`](docs/es/index.md)) y en inglés
([`docs/en/index.md`](docs/en/index.md)), archivo por archivo. Cada página
responde una pregunta; estas son las primeras de siempre:

| Quiero | Página |
|---|---|
| instalar BARC y ejecutarlo por primera vez | [`barc/getting_started.md`](docs/es/barc/getting_started.md) |
| entender cómo se organizan los nodos | [`barc/architecture.md`](docs/es/barc/architecture.md) |
| escribir una rutina | [`barc/routines_guide.md`](docs/es/barc/routines_guide.md) |
| usar BARC desde una terminal, sin pantalla | [`barc/terminal.md`](docs/es/barc/terminal.md) |
| describir una herramienta, o escribir el nodo de una | [`barc/tools.md`](docs/es/barc/tools.md), [`packages/barc_tool_sdk.md`](docs/es/packages/barc_tool_sdk.md) |
| leer qué hace un paquete | [`packages/`](docs/es/packages/), una página por paquete |
| compilar, grabar y entender el firmware | [`firmware/overview.md`](docs/es/firmware/overview.md) |
| ver cómo se dimensionó el brazo | [`matlab_sizing.md`](docs/es/matlab_sizing.md) |
| conocer las reglas que siguen el código y sus comentarios | [`convenciones.md`](docs/es/convenciones.md) |
| clonar el repositorio, o llevarme un solo proyecto | [`repository.md`](docs/es/repository.md) |

## Dónde está cada cosa

```
projects/
  barc/              BARC, el programa que mueve el brazo
    ros2_ws/src/       sus 21 paquetes de ROS 2 (barc_*, más arm_interfaces)
    firmware/          las dos placas del brazo: central (ESP32-P4) y nodo (RP2040)
    scripts/           instalar, lanzar, detener, los comandos de terminal
    config/            ajustes de la máquina y del enlace, herramientas y rutinas de ejemplo
  matlab_sizing/     el estudio en MATLAB que dimensionó motores, reductores y correas
  test_bench/        el banco de un motor: firmware, espacio de trabajo de ROS 2, scripts
  probe_tower/       la torre palpadora: firmware, paquete de ROS 2, datos para BARC
docs/
  en/  es/           el manual, en inglés y en español
  archive/           planes de trabajo terminado, guardados como registro
CHANGELOG.md         qué agrega cada versión
```

Cada carpeta con código tiene un `README.md` corto que dice qué contiene y
apunta a su página del manual. Dentro de un paquete, el archivo principal del
nodo empieza diciendo para qué sirve el nodo, qué lee y qué publica, y dónde
está cada una de sus partes.

El código, sus comentarios y los nombres están en inglés. El programa habla
español e inglés con el operador: de eso se encargan `barc_translator` y los
textos de la interfaz.

Los datos propios de BARC (rutinas enseñadas, herramientas, perfiles de mando,
la corrección de la base de este brazo) no están en el repositorio: viven en
`~/.local/share/barc/` en cada máquina.

## Licencia y versiones

Copyright 2026 Ignacio Martínez y Sebastián Weith. El diseño mecánico del
brazo y los modelos 3D son de Sebastián Weith; el software, el firmware y la
electrónica, de Ignacio Martínez.

Se puede usar, estudiar y modificar con cualquier fin **no comercial**, siempre
dando crédito a los autores. El uso comercial necesita una licencia aparte de
ambos.

- **Software** (código fuente, scripts, configuración, descripciones del robot,
  firmware y el código de MATLAB) bajo la
  [PolyForm Noncommercial License 1.0.0](LICENSE).
- **Documentación y modelos 3D** (los documentos de `docs/` y las mallas
  `*.stl`) bajo [CC BY-NC-SA 4.0](LICENSES/CC-BY-NC-SA-4.0.txt).

Hasta el 2026-12-18 el repositorio estuvo bajo Apache-2.0 y CC BY 4.0.
[`NOTICE`](NOTICE) dice exactamente qué cae bajo cada licencia, qué no cubren,
la excepción para la geometría de los motores comerciales dentro de las mallas
y el código de terceros. Para citar el trabajo, ver
[`CITATION.cff`](CITATION.cff).

Las versiones son etiquetas de git, `vX.Y.Z`; qué agrega cada una, y cómo se
elige el número, está en [`CHANGELOG.md`](CHANGELOG.md).

El código y las herramientas de terceros (el agente de micro-ROS, ESP-IDF, el
Pico SDK) no se incluyen: los de BARC están en
[`docs/es/barc/dependencies.md`](docs/es/barc/dependencies.md) y los del banco
en [`projects/test_bench/dependencies.md`](projects/test_bench/dependencies.md).
