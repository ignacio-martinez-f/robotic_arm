# Mando nuevo y perfiles de botones

> **Este archivo lo escribe BARC.** El driver del mando (`gamepad_driver`) lo pone
> al lado de `controller_profiles.yaml` cada vez que arranca, para que esté al día
> con la versión instalada. No lo edites aquí: los cambios se pierden. La fuente
> está en el repositorio, en
> `projects/barc/ros2_ws/src/barc_gamepad_driver/NEW_PAD.es.md`. Hay una versión en
> inglés, `NEW_PAD.md`.

En esta carpeta hay dos cosas distintas, y conviene no confundirlas:

| Qué | Dónde | Se cambia para |
|-----|-------|----------------|
| **Perfiles**: qué hace cada botón en cada estado | `controller_profiles.yaml`, aquí al lado | reordenar los botones de cualquier mando |
| **Tablas de mando**: en qué índice reporta cada modelo cada botón | `barc_gamepad_driver/layouts.py`, en el repositorio | que BARC lea bien un mando que no conoce |

Los perfiles usan **nombres de control** (`A`, `HOME`, `L3+R3`…), nunca índices.
Por eso un perfil vale para todos los mandos: la tabla del mando conectado
traduce primero sus índices a esos nombres.

---

## 1. ¿Hace falta una tabla nueva?

Conecta el mando y enciende el mando en BARC (Utilidades → Mando, o
`barc_cmd.sh pad on`). El registro dice cuál de estos casos es:

- `mando 'Xbox Wireless Controller', tabla xbox_bt` → **ya lo conoce**. No hay
  nada que hacer.
- `mando desconocido 'Nombre' (0003:1234:abcd); se lee con la tabla glap` →
  **no lo conoce**. Se lee con la tabla del primer mando de BARC (glap.play p/1),
  y puede funcionar entero, a medias o con botones cambiados. Los tres números
  son **bus:vendor:product** (0003 = USB, 0005 = Bluetooth). Anótalos.

Para saber si funciona tal como está, abre **Ayuda → Mapa del mando** en la
interfaz y aprieta cada control. Si cada uno se ilumina en su lugar, no hace
falta tabla. Si alguno se ilumina en otro lugar, o no se ilumina, sigue con el
paso 2.

Tablas que trae BARC hoy:

| tabla | mando | bus:vendor:product |
|-------|-------|--------------------|
| `glap` | glap.play p/1 (y cualquier mando desconocido) | — |
| `xbox_bt` | Xbox Wireless Controller (Series X/S) por Bluetooth | `0005:045e:0b13` |

El **mismo mando por USB y por Bluetooth** puede numerar distinto, porque lo lee
otro driver del kernel. Por eso el bus es parte de la tabla: el Xbox por cable
(`xpad`) todavía no está medido y hoy cae en `glap`.

---

## 2. Medir el mando

Con BARC abajo (`scripts/stop.sh`), o en un dominio ROS aparte para no
molestarlo, lanza `joy_node` y mira `/joy`:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=77          # aparte de BARC
ros2 run joy joy_node &
ros2 topic echo /joy
```

Mueve **un control a la vez** y anota qué índice cambia, en `axes` (ejes) o en
`buttons` (botones). Para cada uno revisa:

| control | qué debe pasar |
|---------|----------------|
| sticks | izquierda y arriba dan **positivo**; en reposo, cerca de 0 |
| gatillos (L2/LT, R2/RT) | en reposo **+1**, apretados a fondo **−1** |
| cruceta | **dos ejes**: izquierda y arriba positivos |
| botones | 0 suelto, 1 apretado |

Termina con `kill %1` (el `joy_node` de fondo).

Si algo no cumple la tabla de arriba (la cruceta llega como cuatro botones, los
gatillos van de 0 a 1, un stick tiene el signo al revés), **una tabla sola no
alcanza**: hay que extender `to_canonical()` en `layouts.py`. Los mandos con
distribución Xbox o PlayStation, leídos con `joy`, normalmente sí cumplen.

---

## 3. Escribir la tabla

En `projects/barc/ros2_ws/src/barc_gamepad_driver/barc_gamepad_driver/layouts.py`,
agrega una entrada en `LAYOUTS`. A la izquierda va el **nombre del control en
BARC** y a la derecha **el índice que mediste**:

```python
"mi_mando_usb": {
    "title": "Nombre del mando",
    "match": [{"bus": "0003", "vendor": "1234", "product": "abcd"}],
    # Lo impreso en las teclas, para los avisos ("arma primero el mando (Start)").
    "names": {"SELECT": "Back", "PLAY": "Start", "HOME": "Guide"},
    "axes": {"LX": 0, "LY": 1, "RX": 3, "RY": 4,
             "L2": 2, "R2": 5, "PADX": 6, "PADY": 7},
    "buttons": {"A": 0, "B": 1, "X": 2, "Y": 3,
                "L1": 4, "R1": 5, "SELECT": 6, "PLAY": 7,
                "HOME": 8, "L3": 9, "R3": 10},
},
```

Los nombres de control que existen:

| ejes | botones |
|------|---------|
| `LX` `LY` stick izquierdo | `A` (abajo) `B` (derecha) `X` (izquierda) `Y` (arriba) |
| `RX` `RY` stick derecho | `L1` `R1` hombros |
| `L2` `R2` gatillos | `L2D` `R2D` clic digital del gatillo, si lo tiene |
| `PADX` `PADY` cruceta | `SELECT` `PLAY` teclas chicas izquierda / derecha del centro |
| | `HOME` tecla redonda del centro, `CAPTURE` la de captura |
| | `L3` `R3` clic de los sticks |

- Un control que el mando **no tiene** se omite: se lee en reposo.
- `A B X Y` van **por posición**, no por letra: en un mando PlayStation,
  `A` = ✕, `B` = ○, `X` = □, `Y` = △.
- Si el mando se usa por USB y por Bluetooth, son **dos entradas**, una por bus.

Para probar una tabla sin que calce sola, fuerza su nombre con el parámetro
`pad_layout` del driver.

---

## 4. Probar y dejarla

1. Agrega un test corto en `barc_gamepad_driver/test/test_layouts.py`, como
   `test_xbox_home_and_share`, que fije dos o tres botones medidos.
   `test_every_layout_is_whole` revisa sola la entrada nueva: índices sin
   repetir y solo nombres válidos.
2. Compila y corre los tests:
   ```bash
   cd projects/barc/ros2_ws
   colcon build --symlink-install --packages-select barc_gamepad_driver
   colcon test --packages-select barc_gamepad_driver && colcon test-result
   ```
3. Baja y sube BARC (`scripts/stop.sh`, luego el lanzador). El registro debe
   decir `mando 'Nombre', tabla mi_mando_usb`.
4. En **Ayuda → Mapa del mando**, cada control debe iluminarse en su lugar.
   Después prueba en simulación: jog con los sticks, home y el paro.

El dibujo del mapa es el mismo para todos los mandos. Las marcas de las teclas
(− + ⌂, o ⧉ ≡ ⊗ y LB/RB en un Xbox) salen de `glyphFor()` en
`barc_gui/src/pad_map.cpp`. Un mando de otra familia se dibuja con las del glap
hasta que se agreguen las suyas ahí.

---

## 5. Los perfiles (`controller_profiles.yaml`)

Un perfil por estado del sistema. El mando cambia de perfil solo:

| perfil | cuándo |
|--------|--------|
| `idle` | en reposo (también durante un jog o un movimiento iniciados desde ahí) |
| `teach` | enseñando una rutina |
| `auto` | corriendo una rutina |
| `estop` | con el paro de emergencia puesto |
| `alarm` | con una alarma activa |

Cada línea es `CONTROL: {action: ..., label: ...}`:

```yaml
profiles:
  idle:
    A:      {action: tool,      label: Herramienta}
    HOME:   {action: home,      label: Ir a home}
    L3+R3:  {action: set_zero,  label: Poner cero}
    SELECT: {action: estop,     label: PARO de emergencia}
```

- **`action`** es una de tres clases:
  - una acción de `input_router`, la misma que usa la interfaz (`home`,
    `set_zero`, `pause`…; con `argument: ...` si lleva argumento);
  - un botón de la interfaz: `point_save`, `point_prev`, `point_next`,
    `point_go` (los puntos de la caja Metas; sin la interfaz abierta, avisan);
  - una propia del mando: `space_next` (cartesiano / juntas), `speed_up` y
    `speed_down`. `PAD_UP`, `PAD_DOWN`, `PAD_LEFT` y `PAD_RIGHT` son las cuatro
  direcciones de la cruceta.
- **`label`** es lo que muestra el mapa si la interfaz no conoce la acción.
- **Dos controles juntos** se escriben con `+` (`L3+R3`). Cada uno de los dos,
  solo, actúa al **soltarlo**, y solo si no se hizo el par.
- El **paro** (`estop`) debe estar en todos los perfiles; en `estop` es el
  rearme.
- Los **sticks, gatillos y hombros** no se configuran aquí: son el jog, fijo.
- **Armar** el mando es `PLAY` (Menu en un Xbox). Desarmado, funciona todo lo
  que no mueve el brazo ni la herramienta: puntos, pasos, juntas/cartesiano,
  velocidad, espacios y cero, pausa, detener, borrar alarma y el paro. Lo que
  mueve (sticks, ir al punto, home, herramienta, continuar) pide armar y lo
  avisa en el registro.

Si este archivo de perfiles no se puede leer, el driver usa los de serie y lo
dice. Si lo borras, el driver escribe uno nuevo de partida al arrancar.
