# Informe — Fase 1: Caracterización Cinemática y Espacio de Trabajo

Brazo robótico de 6 GDL (prototipo Usach). Robotics System Toolbox R2025a.
Datos generados por `es/fase1_espacio_trabajo.m`. El registro de la corrida es [`logs/resumen_fase1.txt`](logs/resumen_fase1.txt) (N = 100 000, semilla 0); las cifras de la Sección 3 (volumen operacional) salen de la salida de consola de esa misma corrida, repetida con la misma semilla y el mismo resumen.

## 1. Configuración del estudio

- **Modelo:** 6 GDL revolutas, sin herramienta (efector = `end_efector`), con el límite superior de J2 en 90° y el resto de límites tentativos.
- **Muestreo:** Monte Carlo, N = 100 000 configuraciones uniformes dentro de los límites de junta (semilla fija, nube reproducible). La variante en inglés (`en/`) corre con N = 3000: es una demostración rápida, no la corrida de la memoria.
- **Volumen de trabajo:** ≈ **0.4608 m³**. **Alcance radial máximo:** ≈ **0.738 m**. Tiempo de muestreo: 194.9 s.
- **Destreza:** se evaluó con **6 medidas de manipulabilidad** (sub-estudios), cada una capturando un aspecto distinto. Todas se cortan en el plano radial R = √(X²+Y²) vs Z; como J1 gira el brazo alrededor de Z, ese meridiano revolucionado genera el workspace 3D completo.

## 2. Análisis por sub-estudio

### 2.1 Yoshikawa combinada (Jacobiano 6×6)
*Volumen del elipsoide de velocidad, posición + orientación (unidades mezcladas m/rad).*
- Rango 9.2·10⁻⁹ … 0.01298, media 0.005521, mediana 0.005308, desviación 0.003651. Percentiles p5/p25/p75/p95: 0.0003075 / 0.002195 / 0.008598 / 0.01156.
- **Casi-singular: 9.4 %.** Correlación con el alcance: **−0.483**. Zona más diestra: R≈0.25 m, Z≈0.17 m.
- **Lectura:** es la medida clásica de Yoshikawa. La destreza general cae al extenderse el brazo (corr negativa) y ~9 % del workspace está mal condicionado. Es el índice más "pesimista" porque acumula tanto las limitaciones de posición como las de orientación.

### 2.2 Yoshikawa lineal (traslacional)
*Solo la parte lineal del Jacobiano — destreza de posicionamiento, unidades consistentes (m³).*
- Rango 0.0002448 … 0.03183, media 0.01718, mediana 0.01799, desviación 0.006984. Percentiles p5/p25/p75/p95: 0.005086 / 0.01178 / 0.02284 / 0.02737.
- **Casi-singular: 0.2 %.** Correlación con el alcance: **−0.209** (débil). Zona más diestra: R≈0.44 m, Z≈0.21 m.
- **Lectura clave:** posicionalmente el brazo está **bien condicionado en casi todo el workspace** (apenas 0.2 % singular) y su destreza traslacional pico está a **radio medio** (~0.44 m), no en el interior. Es decir: para **posicionar**, el robot es robusto en casi toda su envolvente. Las singularidades que castigan a la medida combinada **no son de posición**.

### 2.3 Yoshikawa angular (rotacional)
*Solo la parte angular — capacidad de reorientar el efector.*
- Rango 0.1316 … 2.828, media 2.384, mediana 2.452, desviación 0.2878. Percentiles p5/p25/p75/p95: 1.797 / 2.346 / 2.53 / 2.68.
- **Casi-singular: 0.0 %.** Correlación con el alcance: **+0.169** (leve positiva). Zona más diestra: R≈0.51 m, Z≈0.33 m.
- **Lectura:** la destreza rotacional es **alta y uniforme** (valores cercanos al máximo de 3 GDL rotacionales) y, curiosamente, mejora levemente hacia el exterior. El mínimo (0.1316) corresponde a la **singularidad de muñeca** (J5≈0), donde se pierde un GDL rotacional. Es decir, el "problema" del brazo es puntual (muñeca), no generalizado.

### 2.4 Índice de condición inverso (isotropía)
*σ_min/σ_max ∈ [0,1] — qué tan parejo se mueve en todas direcciones.*
- Rango 1.2·10⁻⁷ … 0.07649, media 0.03688, mediana 0.03574, desviación 0.02046. Percentiles p5/p25/p75/p95: 0.004936 / 0.01971 / 0.05402 / 0.07032.
- **Casi-singular: 3.9 %.** Correlación con el alcance: **−0.592** (la más fuerte). Zona más diestra: R≈0.14 m, Z≈0.23 m.
- **Lectura:** la isotropía es **baja en términos absolutos** (incluso la mejor pose está lejos de 1). **CAVEAT:** sobre un Jacobiano 6×6 de unidades mezcladas, el número de condición es inherentemente grande por el escalado de unidades, así que el valor absoluto no debe sobre-interpretarse. Lo informativo es la **variación relativa**: la isotropía se degrada claramente con el alcance (corr −0.59) y es mejor en el interior.

### 2.5 Valor singular mínimo
*σ_min — distancia directa a la singularidad.*
- Rango 2.2·10⁻⁷ … 0.1335, media 0.06474, mediana 0.06272, desviación 0.03601. Percentiles p5/p25/p75/p95: 0.008523 / 0.03451 / 0.09496 / 0.1236.
- **Casi-singular: 4.0 %.** Correlación con el alcance: **−0.587**. Zona más diestra: R≈0.14 m, Z≈0.23 m.
- **Lectura:** patrón casi idéntico al de condición inversa (ambas dominadas por σ_min). Confirma que la cercanía a singularidad crece hacia el borde del workspace. Es la medida más directa de "qué tan cerca estoy de perder un grado de libertad".

### 2.6 Asada (dinámica)
*Capacidad de acelerar el TCP, usando la matriz de masa del modelo.*
- Rango 9.3·10⁻¹⁹ … 4.464·10⁻⁷, media 2.972·10⁻⁷, mediana 3.506·10⁻⁷, desviación 1.412·10⁻⁷. Percentiles p5/p25/p75/p95: 2.724·10⁻⁸ / 1.78·10⁻⁷ / 4.233·10⁻⁷ / 4.412·10⁻⁷.
- **Casi-singular: 4.6 %.** Correlación con el alcance: **−0.526**. Zona más diestra: R≈0.24 m, Z≈0.23 m.
- **Lectura:** la capacidad de aceleración **cae con el alcance** (corr −0.53): con el brazo extendido, la inercia reflejada es mayor y cuesta más acelerar el efector. Liga directamente con la Fase 2 (los torques suben al extenderse). El óptimo dinámico está en el interior-medio.

## 3. Volumen operacional

El volumen alcanzable dice hasta dónde llega el brazo, no si ahí sirve. El **volumen operacional** agrega una exigencia de capacidad de velocidad derivada de una especificación, no de un percentil de la propia muestra:

> Para mover el TCP a `v_task` en la dirección **más desfavorable** hace falta una velocidad de junta `v_task/σ_min(J_lineal)`. Exigir que eso quepa en la velocidad disponible da el umbral **σ_min(J_lineal) ≥ v_task / q̇_max**.

Con `v_task = 0.20 m/s` y `q̇_max = 2.094 rad/s`, el umbral es σ_min(J_lineal) ≥ 0.0955 m/rad, y lo cumple el **77.1 %** de las poses (σ_min lineal: mínimo 0.0063, mediana 0.1249, máximo 0.1832 m/rad). Estas cifras, y las del volumen operacional, salen de la salida de consola de la Fase 1 (N = 100 000, semilla 0), no del archivo de resumen.

| Criterio | Volumen | % del alcanzable |
|---|---|---|
| Alcanzable | 0.4608 m³ | 100 % |
| **Operacional, ≥1 orientación válida** | **0.376 m³** | **81.6 %** |
| **Operacional, ≥90 % de orientaciones** | **0.302 m³** | **65.5 %** |

Se reporta en dos sabores porque **la restricción es de orientación, no de posición**: en un mismo punto del espacio hay orientaciones que cumplen y otras que no. La diferencia entre ambos (81.6 % vs 65.5 %) es en sí misma un resultado: hay un 16 % del volumen al que el brazo llega con la velocidad exigida solo desde algunas orientaciones.

**Sobre el método:** las fracciones por celda se estiman en una rejilla R-Z de 40×40 y el volumen se obtiene por revolución (Pappus). Ese método da 0.53921 m³ para el alcanzable (0.5392 contra 0.4608 m³ del alphaShape, un 17 % más), porque cuenta enteras las celdas del borde; con él los volúmenes operacionales son 0.44009 m³ (≥1 orientación) y 0.35306 m³ (≥90 %). Por eso **los porcentajes son el resultado** y las cifras absolutas de la tabla se obtienen aplicándolos sobre el volumen por alphaShape.

**Sobre la interpretación:** `v_task` es un **mínimo garantizado en la peor dirección**, no la velocidad nominal de operación. La trayectoria de prueba de la Fase 2 promedia 0.31 m/s de velocidad de TCP y no contradice el criterio: la anisotropía media del elipsoide de velocidad a lo largo de esa trayectoria es **5.4×** (1.09 m/s en la mejor dirección contra 0.24 m/s en la peor), y el 58 % del recorrido va más rápido de lo que su peor dirección permitiría, simplemente porque el camino no le pide al brazo su dirección más incómoda. Para referencia, la pose mediana del workspace garantiza 0.262 m/s en su peor dirección.

## 4. Hallazgos transversales

**(a) La "mejor zona" depende del criterio.** El óptimo se desplaza según qué se exija al robot:

| Criterio | Zona más diestra (R, Z) | Tendencia con el alcance |
|---|---|---|
| Combinada (6×6) | 0.25, 0.17 m | empeora (−0.48) |
| Lineal (posición) | **0.44, 0.21 m** | casi plana (−0.21) |
| Angular (orientación) | 0.51, 0.33 m | leve mejora (+0.17) |
| Condición inversa | 0.14, 0.23 m | empeora (−0.59) |
| σ_min | 0.14, 0.23 m | empeora (−0.59) |
| Asada (dinámica) | 0.24, 0.23 m | empeora (−0.53) |

**(b) Posicionar es robusto; orientar es el limitante.** La manipulabilidad lineal apenas tiene 0.2 % de zona singular, mientras la combinada tiene 9.4 %. La diferencia son las **singularidades rotacionales** (muñeca J5≈0): el brazo puede *llegar* a casi cualquier punto con buena destreza traslacional, pero su capacidad de *reorientar* se degrada en zonas puntuales.

**(c) Casi todo empeora hacia el borde.** Cuatro de las seis medidas tienen correlación negativa fuerte con el alcance (−0.48 a −0.59): el contorno exterior (brazo extendido) es la región pobre, consistente con la singularidad de brazo extendido.

**(d) Cuidado con los valores absolutos de isotropía.** El número de condición sobre un Jacobiano de unidades mezcladas es escala-dependiente; sirve para comparar *posiciones entre sí*, no como cifra absoluta de "calidad".

**(e) La zona diestra NO relaja el dimensionamiento del tren.** Restringir la operación al 25 % más diestro del workspace aumenta la carga admisible solo un **2.1 %** (verificado en la Fase 3). La razón es que la pose crítica de torque es local de muñeca —el eslabón 5-6 horizontal con la carga colgando— y esa existe en todos los radios, dentro y fuera de la zona diestra. Es un resultado de **robustez**: la selección de actuadores vale en toda la envolvente, no solo donde el brazo es diestro.

## 5. Reflexión final de la Fase 1

La Fase 1 deja caracterizado el brazo en lo cinemático: **un volumen alcanzable de ~0.46 m³ y 0.74 m de alcance, de los cuales ~0.30 m³ (65.5 %) son operacionales a 0.20 m/s en cualquier dirección**, con J2 hasta 90°. Más allá del alcance bruto, las medidas de manipulabilidad coinciden en una conclusión operativa clara:

- **Para tareas de posicionamiento** (pick-and-place), el brazo es **utilizable en casi toda su envolvente** salvo el borde exterior; conviene colocar la pieza de trabajo en el **radio medio** (~0.3–0.45 m), donde la destreza traslacional es máxima.
- **Para tareas que exigen orientación**, hay que evitar la **singularidad de muñeca (J5≈0)** y el contorno extendido; ahí la destreza combinada y la isotropía caen.
- **Para movimientos rápidos**, la medida de Asada recomienda mantenerse en el **interior** (menor inercia reflejada, mejor aceleración), lo que enlaza con el dimensionamiento dinámico de la Fase 2.

En conjunto, el "punto dulce" que satisface a la mayoría de criterios es la **región interior-media a media altura** (R≈0.14–0.45 m, Z≈0.17–0.33 m): alta en posición, orientación y dinámica, lejos del borde y de la muñeca singular.

**Limitaciones a declarar:** (1) los límites de junta (salvo J2) siguen siendo **tentativos** → el workspace y la destreza son aproximados y deben recalcularse al medir los recorridos mecánicos reales; (2) los índices con unidades mezcladas (combinada, condición) son comparativos, no absolutos; (3) el muestreo es estadístico (Monte Carlo), con ruido que decrece con N; (4) el volumen operacional se estima con fracciones por celda sobre un muestreo uniforme en el **espacio articular**, no en el de orientaciones, así que las fracciones están ponderadas por esa medida.

**Enlace con las fases siguientes:** la nube `qall` alimenta directamente el precálculo dinámico (`dynamics_cache.m`) que usan las Fases 2 y 3 para la envolvente de torque de peor caso. La zona diestra define dónde planificar trayectorias y colocar tareas, y la evasión de la singularidad de muñeca es un criterio concreto a activar en la planificación.
