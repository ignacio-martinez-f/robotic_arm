# Informe — Fase 1: Caracterización Cinemática y Espacio de Trabajo

Brazo robótico de 6 GDL (prototipo Usach). Robotics System Toolbox R2025a.
Datos generados por `matlab_es/fase1_espacio_trabajo.m` (resumen en `matlab_es/resumen_fase1.txt`).

## 1. Configuración del estudio

- **Modelo:** 6 GDL revolutas, sin herramienta (efector = `end_efector`), con el límite de J2 ya extendido a 90° y el resto de límites tentativos.
- **Muestreo:** Monte Carlo, N = 100 000 configuraciones uniformes dentro de los límites de junta (semilla fija, nube reproducible). La variante en inglés de `matlab_en/` corre con N reducido: es una versión de muestra, no la de la memoria.
- **Volumen de trabajo:** ≈ **0.4633 m³**. **Alcance radial máximo:** ≈ **0.728 m**.
- **Destreza:** se evaluó con **6 medidas de manipulabilidad** (sub-estudios), cada una capturando un aspecto distinto. Todas se cortan en el plano radial R = √(X²+Y²) vs Z; como J1 gira el brazo alrededor de Z, ese meridiano revolucionado genera el workspace 3D completo.

## 2. Análisis por sub-estudio

### 2.1 Yoshikawa combinada (Jacobiano 6×6)
*Volumen del elipsoide de velocidad, posición + orientación (unidades mezcladas m/rad).*
- Rango 3.5·10⁻⁸ … 0.0130, media 0.0054, mediana 0.0051.
- **Casi-singular: 10.0 %.** Correlación con el alcance: **−0.501**. Zona más diestra: R≈0.25 m, Z≈0.16 m.
- **Lectura:** es la medida de la Fase 1 original. La destreza general cae al extenderse el brazo (corr negativa) y ~10 % del workspace está mal condicionado. Es el índice más "pesimista" porque acumula tanto las limitaciones de posición como las de orientación.

### 2.2 Yoshikawa lineal (traslacional)
*Solo la parte lineal del Jacobiano — destreza de posicionamiento, unidades consistentes (m³).*
- Rango 0.00016 … 0.0318, media 0.0171, mediana 0.0179.
- **Casi-singular: 0.2 %.** Correlación con el alcance: **−0.223** (débil). Zona más diestra: R≈0.44 m, Z≈0.17 m.
- **Lectura clave:** posicionalmente el brazo está **bien condicionado en casi todo el workspace** (apenas 0.2 % singular) y su destreza traslacional pico está a **radio medio** (~0.44 m), no en el interior. Es decir: para **posicionar**, el robot es robusto en casi toda su envolvente. Las singularidades que castigan a la medida combinada **no son de posición**.

### 2.3 Yoshikawa angular (rotacional)
*Solo la parte angular — capacidad de reorientar el efector.*
- Rango 0.183 … 2.828, media 2.383, mediana 2.452.
- **Casi-singular: 0.0 %.** Correlación con el alcance: **+0.146** (leve positiva). Zona más diestra: R≈0.52 m, Z≈0.24 m.
- **Lectura:** la destreza rotacional es **alta y uniforme** (valores cercanos al máximo de 3 GDL rotacionales) y, curiosamente, mejora levemente hacia el exterior. El mínimo (0.183) corresponde a la **singularidad de muñeca** (J5≈0), donde se pierde un GDL rotacional. Es decir, el "problema" del brazo es puntual (muñeca), no generalizado.

### 2.4 Índice de condición inverso (isotropía)
*σ_min/σ_max ∈ [0,1] — qué tan parejo se mueve en todas direcciones.*
- Rango 3.5·10⁻⁷ … 0.0765, media 0.0361, mediana 0.0347.
- **Casi-singular: 4.0 %.** Correlación con el alcance: **−0.609** (la más fuerte). Zona más diestra: R≈0.15 m, Z≈0.17 m.
- **Lectura:** la isotropía es **baja en términos absolutos** (incluso la mejor pose está lejos de 1). **CAVEAT:** sobre un Jacobiano 6×6 de unidades mezcladas, el número de condición es inherentemente grande por el escalado de unidades, así que el valor absoluto no debe sobre-interpretarse. Lo informativo es la **variación relativa**: la isotropía se degrada claramente con el alcance (corr −0.61) y es mejor en el interior.

### 2.5 Valor singular mínimo
*σ_min — distancia directa a la singularidad.*
- Rango 5.7·10⁻⁷ … 0.1335, media 0.0634, mediana 0.0609.
- **Casi-singular: 4.0 %.** Correlación con el alcance: **−0.605**. Zona más diestra: R≈0.15 m, Z≈0.17 m.
- **Lectura:** patrón casi idéntico al de condición inversa (ambas dominadas por σ_min). Confirma que la cercanía a singularidad crece hacia el borde del workspace. Es la medida más directa de "qué tan cerca estoy de perder un grado de libertad".

### 2.6 Asada (dinámica)
*Capacidad de acelerar el TCP, usando la matriz de masa del modelo.*
- Rango 4.8·10⁻¹⁶ … 4.8·10⁻⁷, media 3.2·10⁻⁷, mediana 3.8·10⁻⁷.
- **Casi-singular: 4.5 %.** Correlación con el alcance: **−0.542**. Zona más diestra: R≈0.17 m, Z≈0.32 m.
- **Lectura:** la capacidad de aceleración **cae con el alcance** (corr −0.54): con el brazo extendido, la inercia reflejada es mayor y cuesta más acelerar el efector. Liga directamente con la Fase 2 (los torques suben al extenderse). El óptimo dinámico está en el interior-medio.

## 3. Volumen operacional

El volumen alcanzable dice hasta dónde llega el brazo, no si ahí sirve. El **volumen operacional** agrega una exigencia de capacidad de velocidad derivada de una especificación, no de un percentil de la propia muestra:

> Para mover el TCP a `v_task` en la dirección **más desfavorable** hace falta una velocidad de junta `v_task/σ_min(J_lineal)`. Exigir que eso quepa en la velocidad disponible da el umbral **σ_min(J_lineal) ≥ v_task / q̇_max**.

Con `v_task = 0.20 m/s` y `q̇_max = 2.094 rad/s`, el umbral es σ_min ≥ 0.0955 m/rad, y lo cumple el **76.0 %** de las poses.

| Criterio | Volumen | % del alcanzable |
|---|---|---|
| Alcanzable | 0.4633 m³ | 100 % |
| **Operacional, ≥1 orientación válida** | **0.375 m³** | **80.9 %** |
| **Operacional, ≥90 % de orientaciones** | **0.300 m³** | **64.8 %** |

Se reporta en dos sabores porque **la restricción es de orientación, no de posición**: en un mismo punto del espacio hay orientaciones que cumplen y otras que no. La diferencia entre ambos (81 % vs 65 %) es en sí misma un resultado: hay un 16 % del volumen al que el brazo llega con la velocidad exigida solo desde algunas orientaciones.

**Sobre el método:** las fracciones por celda se estiman en una rejilla R-Z de 40×40 y el volumen se obtiene por revolución (Pappus). Ese método da 0.5445 m³ para el alcanzable, un 18 % más que el alphaShape, porque cuenta enteras las celdas del borde. Por eso **los porcentajes son el resultado** y las cifras absolutas de la tabla se obtienen aplicándolos sobre el volumen por alphaShape.

**Sobre la interpretación:** `v_task` es un **mínimo garantizado en la peor dirección**, no la velocidad nominal de operación. La trayectoria de prueba de la Fase 2 promedia 0.31 m/s de velocidad de TCP y no contradice el criterio: la anisotropía media del elipsoide de velocidad a lo largo de esa trayectoria es **5.4×** (1.09 m/s en la mejor dirección contra 0.24 m/s en la peor), y el 58 % del recorrido va más rápido de lo que su peor dirección permitiría, simplemente porque el camino no le pide al brazo su dirección más incómoda. Para referencia, la pose mediana del workspace garantiza 0.260 m/s en su peor dirección.

## 4. Hallazgos transversales

**(a) La "mejor zona" depende del criterio.** El óptimo se desplaza según qué se exija al robot:

| Criterio | Zona más diestra (R, Z) | Tendencia con el alcance |
|---|---|---|
| Combinada (6×6) | 0.25, 0.16 m | empeora (−0.50) |
| Lineal (posición) | **0.44, 0.17 m** | casi plana (−0.22) |
| Angular (orientación) | 0.52, 0.24 m | leve mejora (+0.15) |
| Condición inversa | 0.15, 0.17 m | empeora (−0.61) |
| σ_min | 0.15, 0.17 m | empeora (−0.61) |
| Asada (dinámica) | 0.17, 0.32 m | empeora (−0.54) |

**(b) Posicionar es robusto; orientar es el limitante.** La manipulabilidad lineal apenas tiene 0.2 % de zona singular, mientras la combinada tiene 10 %. La diferencia son las **singularidades rotacionales** (muñeca J5≈0): el brazo puede *llegar* a casi cualquier punto con buena destreza traslacional, pero su capacidad de *reorientar* se degrada en zonas puntuales.

**(c) Casi todo empeora hacia el borde.** Cinco de las seis medidas tienen correlación negativa fuerte con el alcance (−0.5 a −0.6): el contorno exterior (brazo extendido) es la región pobre, consistente con la singularidad de brazo extendido.

**(d) Cuidado con los valores absolutos de isotropía.** El número de condición sobre un Jacobiano de unidades mezcladas es escala-dependiente; sirve para comparar *posiciones entre sí*, no como cifra absoluta de "calidad".

**(e) La zona diestra NO relaja el dimensionamiento del tren.** Restringir la operación al 25 % más diestro del workspace aumenta la carga admisible solo un **2.1 %** (verificado en la Fase 3). La razón es que la pose crítica de torque es local de muñeca —el eslabón 5-6 horizontal con la carga colgando— y esa existe en todos los radios, dentro y fuera de la zona diestra. Es un resultado de **robustez**: la selección de actuadores vale en toda la envolvente, no solo donde el brazo es diestro.

## 5. Reflexión final de la Fase 1

La Fase 1 deja caracterizado el brazo en lo cinemático: **un volumen alcanzable de ~0.46 m³ y 0.73 m de alcance, de los cuales ~0.30 m³ (65 %) son operacionales a 0.20 m/s en cualquier dirección**, con la mejora de haber abierto J2 a 90° (el estudio de J2 mostró +52 % de volumen sin comprometer torque). Más allá del alcance bruto, las medidas de manipulabilidad coinciden en una conclusión operativa clara:

- **Para tareas de posicionamiento** (pick-and-place), el brazo es **utilizable en casi toda su envolvente** salvo el borde exterior; conviene colocar la pieza de trabajo en el **radio medio** (~0.3–0.45 m), donde la destreza traslacional es máxima.
- **Para tareas que exigen orientación**, hay que evitar la **singularidad de muñeca (J5≈0)** y el contorno extendido; ahí la destreza combinada y la isotropía caen.
- **Para movimientos rápidos**, la medida de Asada recomienda mantenerse en el **interior** (menor inercia reflejada, mejor aceleración), lo que enlaza con el dimensionamiento dinámico de la Fase 2.

En conjunto, el "punto dulce" que satisface a la mayoría de criterios es la **región interior-media a media altura** (R≈0.15–0.45 m, Z≈0.15–0.30 m): alta en posición, orientación y dinámica, lejos del borde y de la muñeca singular.

**Limitaciones a declarar:** (1) los límites de junta (salvo J2) siguen siendo **tentativos** → el workspace y la destreza son aproximados y deben recalcularse al medir los recorridos mecánicos reales; (2) los índices con unidades mezcladas (combinada, condición) son comparativos, no absolutos; (3) el muestreo es estadístico (Monte Carlo), con ruido que decrece con N; (4) el volumen operacional se estima con fracciones por celda sobre un muestreo uniforme en el **espacio articular**, no en el de orientaciones, así que las fracciones están ponderadas por esa medida.

**Enlace con las fases siguientes:** la nube `qall` alimenta directamente el precálculo dinámico (`dynamics_cache.m`) que usan las Fases 2 y 3 para la envolvente de torque de peor caso. La zona diestra define dónde planificar trayectorias y colocar tareas, y la evasión de la singularidad de muñeca es un criterio concreto a activar en la planificación.
