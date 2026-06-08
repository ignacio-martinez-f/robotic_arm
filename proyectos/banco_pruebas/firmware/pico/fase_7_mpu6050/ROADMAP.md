# Fase 7 — Integración MPU6050: detección de desbalance + ESTOP bloqueante

> Último agregado del banco de pruebas NEMA digital twin V2.
> Tras completarla: ordenar el paquete y crear el repo formal de documentación.

## 1. Objetivo

Integrar un acelerómetro+giroscopio **MPU6050** al **Raspberry Pi Pico** (junto al
AS5600 y el MCP2515 ya presentes) para **detectar inclinación fuera de un rango**
establecido — indicio de **desbalance estructural del brazo**. Al detectarlo:

- Disparar una **alarma bloqueante** que activa el **E-STOP existente** en la red de nodos ROS2.
- **Informar al operario por la GUI** (banner bloqueante).

**Fuera de alcance (por ahora):** compensación/nivelación automática. Solo se **detecta e informa**.

## 2. Decisiones cerradas

| Tema | Decisión |
|------|----------|
| Sensor | MPU6050 en el **mismo bus I2C0** del AS5600 (sin pines nuevos; dir 0x68 vs 0x36 del AS5600) |
| Montaje | MPU **rígido al marco fijo de la base** (co-ubicado con AS5600 de M1), no sobre la parte rotante de M1 |
| Medición | **Fusión accel+gyro** (filtro complementario) desde el inicio. Accel = referencia absoluta de gravedad; gyro = rechazo de vibración/transitorios del NEMA |
| Referencia de nivel | **Persistida en flash del Pico** (EEPROM emulada — el RP2040 no tiene EEPROM real; se usa el último sector, como `raw_zero`). Espejo opcional en `system_config_node` |
| Calibración (botón) | **Botón físico GP22 = acción combinada**: una pulsación ≥5s captura cero de M1 **+** referencia de nivel en una sola escritura de flash. Solo presionar con **M1 en home** |
| Calibración (software) | Comandos CAN **separados** `MSG_CMD_ZERO` y `MSG_CMD_TILT_REF` → recalibrar uno sin el otro desde la GUI. Diferenciación a costo cero (ya en el protocolo) |
| Umbral | **10°** por defecto (ajustable por CAN: `MSG_CFG_TILT`) |
| Ruta del freno | **Reflejo en firmware ESP32 + latch ROS2**, combinados por **OR lógico** (`g_estop_efectivo = g_net_estop OR g_tilt_estop`). Sin conflicto entre fuentes |
| Semántica | **Bloqueante**: el controller rechaza `ESTOP_RELEASE` mientras `tilt_alarm` siga activo. Al volver a nivel (`EVT_TILT_OK`) se permite liberar |

## 3. Arquitectura — cadena de la alarma

```
[MPU6050] --I2C0--> [Pico: fusión + θ vs ref + debounce]
                        | tilt fuera de rango (N muestras)
                        v
                   EVT_TILT_ALARM --CAN--> [ESP32]
                        |                    +- (reflejo) g_tilt_estop=1 -> freno ~ms
                        |                    +- publica tilt_alarm en topic dedicado
                        v                                   |
                 [motion_controller] <----------------------+
                        +- auto ESTOP_ENGAGE -> latch ST_ESTOP
                        +- /esp32/set_estop(true) (idempotente; OR con g_tilt_estop)
                        +- /ui/event_log "⚠ DESBALANCE — ESTOP automático"
                                             |
                                             v
                                         [GUI: banner bloqueante]
```

### OR de fuentes de E-STOP (clave de no-conflicto)
```
g_estop_efectivo = g_net_estop  OR  g_tilt_estop
                   └ servicio ROS2    └ alarma MPU6050 (reflejo firmware)
motor.c frena si CUALQUIERA es 1
```
- `set_estop(false)` baja `g_net_estop`; si sigue inclinado, `g_tilt_estop=1` mantiene el freno.
- `EVT_TILT_OK` baja `g_tilt_estop`; si había ESTOP manual, `g_net_estop=1` mantiene el freno.
- Ninguna fuente suelta el freno de la otra.

## 4. Detección de inclinación (firmware Pico)

- **Lectura:** ráfaga de 14 bytes desde `ACCEL_XOUT_H` (0x3B) = accel(3) + temp(1) + gyro(3).
- **Init:** `PWR_MGMT_1` (0x6B) = 0x00 (despertar); `WHO_AM_I` (0x75) debe leer 0x68; rangos por defecto (±2g, ±250°/s).
- **Fusión (complementario):** `θ = α·(θ_prev + gyro·dt) + (1-α)·θ_accel`, α≈0.98.
- **Métrica de desbalance:** ángulo entre el vector de gravedad actual y `g_ref` (referencia nivelada):
  `cosθ = (a · g_ref)/(|a|·|g_ref|)`. Direccional-agnóstico (desbalance en cualquier sentido).
- **Debounce:** N muestras consecutivas fuera de rango → `EVT_TILT_ALARM`; M muestras dentro → `EVT_TILT_OK`
  (misma filosofía que el chequeo del imán del AS5600).

### 4.1 Calibración combinada (un botón, dos seteos)
El AS5600 de M1 y el MPU6050 conviven en la base, así que "M1 en home" = "estructura nivelada".
- **Botón GP22 (≥5s):** el handler captura en el mismo evento `raw_zero` (AS5600) **y** `g_ref` (MPU),
  y persiste **ambos en una sola** escritura de flash (`CalibData` v3). Costo ~3 líneas.
  Precondición: presionar con M1 en home (re-zerea M1 también).
- **GUI/controller:** `MSG_CMD_ZERO` y `MSG_CMD_TILT_REF` siguen separados → re-nivelar sin re-zerear
  (p.ej. pata del banco cedida con el brazo fuera de home), o viceversa. Sin costo extra (ya en protocolo).

## 5. Protocolo CAN — adiciones (esquema existente `CAN_ID_FROM(node,msg)`)

| Dir | ID lógico | Msg | Payload |
|-----|-----------|-----|---------|
| Pico→ctrl | `MSG_EVENT` 0x11 | `EVT_TILT_ALARM` 0x05 | [code,0,0,0] |
| Pico→ctrl | `MSG_EVENT` 0x11 | `EVT_TILT_OK` 0x06 | [code,0,0,0] |
| Pico→ctrl | `MSG_TILT` 0x14 | telemetría | pitch, roll int16 centideg (~10Hz, para GUI) |
| ctrl→Pico | `MSG_CFG_TILT` 0x23 | config | umbral(deg), debounce, α |
| ctrl→Pico | `MSG_CMD_TILT_REF` 0x31 | recalibrar nivel | captura g actual como nivel + persiste (solo `g_ref`) |
| ctrl→Pico | `MSG_CMD_ZERO` 0x30 | recalibrar cero | (existente) captura cero AS5600 (solo `raw_zero`) |

> Botón físico GP22 = `CMD_ZERO` + `CMD_TILT_REF` combinados en un evento local (no por CAN).

## 6. Persistencia flash (Pico) — `CalibData` v3

Extender struct existente, subir `MAGIC_WORD` (v3):
- `raw_zero` (existente) — cero del encoder M1.
- `g_ref` (3×int16 ó pitch/roll offset int16) — referencia de nivel.
- `tilt_threshold_deg` — umbral persistido (default 10).
- (opcional) α del filtro.

Recuperado en boot, antes del loop. El botón persiste `raw_zero`+`g_ref` juntos; los comandos CAN
`CMD_ZERO` / `CMD_TILT_REF` reescriben solo su campo conservando el resto.

## 7. Cambios por componente

### Pico — `firmware_pico/fase_7_mpu6050/pico/` (= fase_5_can + MPU)
- Driver MPU6050 (init, read 14B, WHO_AM_I).
- Filtro complementario + cálculo θ vs `g_ref`.
- Debounce + emisión `EVT_TILT_ALARM`/`EVT_TILT_OK` + telemetría `MSG_TILT`.
- Flash v3; handlers `MSG_CFG_TILT`, `MSG_CMD_TILT_REF`; botón GP22 combinado (zero + tilt_ref).

### ESP32 — `firmware_espidf_p4_softap/`
- `pico_encoder.c`: handlers `EVT_TILT_ALARM`→`g_tilt_estop=1`, `EVT_TILT_OK`→`g_tilt_estop=0`; `MSG_TILT`→atomics pitch/roll.
- `motor.c`: freno = `g_estop || g_tilt_estop`; nuevo atómico `g_tilt_estop`.
- `uros.c`: topic dedicado de telemetría/alarma de inclinación (NO sobrecargar `/control_status`, que hoy es `std_msgs/String`); servicios `/esp32/set_tilt_ref` (Trigger) y config de umbral.

### ROS2 — `ros2_ws/src/my_robot_controller_v2/`
- `motion_controller_node`: suscribe topic de tilt; flanco de subida `tilt_alarm` → auto `ESTOP_ENGAGE`; **gating** de `ESTOP_RELEASE` mientras `tilt_alarm`; banner `/ui/event_log`.
- `system_config_node`: claves `tilt_threshold_deg` + referencia de nivel; servicio de recalibración (→ `/esp32/set_tilt_ref`).
- `nema_gui_node`: banner bloqueante en `tilt_alarm`; mostrar pitch/roll; botón recalibrar.
- interfaces: msg dedicado para telemetría de inclinación (p.ej. `TiltStatus.msg`: bool alarm, float pitch/roll/deg).

## 8. Ruta por etapas

- [ ] **Etapa 1 — Definición** ✅ (este documento)
- [ ] **Etapa 2 — Conexiones de cable**: MPU6050 al I2C0 compartido (VCC→3V3, GND, SDA→GP4, SCL→GP5, AD0→GND). Vigilar pull-ups en paralelo @400kHz.
- [ ] **Etapa 3 — Test en Pico**: sketch standalone (tipo fase_2_as5600) — leer MPU, imprimir θ y pitch/roll por USB, validar fusión + umbral 10° + debounce, LED en alarma. Sin CAN ni ESTOP.
- [ ] **Etapa 4 — Integración en nema_digital_twin_v2**: crear `fase_7_mpu6050/pico/` (copia de fase_5_can + tilt), handlers ESP32, topic + auto-ESTOP + gating en motion_controller, GUI.
- [ ] **Cierre**: ordenar el paquete + repo formal de documentación.

## 9. Cableado de referencia (Pico ↔ MPU6050)

| MPU6050 | Pico | Nota |
|---------|------|------|
| VCC | 3V3 OUT (pin 36) | Lógica 3.3V; GY-521 tiene LDO pero alimentar de 3V3 es lo seguro |
| GND | GND | Común con el resto del bus |
| SDA | GP4 (pin 6) | Compartido con AS5600 |
| SCL | GP5 (pin 7) | Compartido con AS5600 |
| AD0 | GND | Dirección 0x68 (con AD0=VCC sería 0x69) |
| INT | — | No usado (polling); reservar GP15 si se quiere IRQ futura |

## 10. Presupuesto micro-ROS (restricción de integración)

Componente: `micro_ros_espidf_component_udp`. Límites fijos en compilación
(`colcon.meta`): `MAX_PUBLISHERS=4`, `MAX_SUBSCRIPTIONS=5`, `MAX_SERVICES=6`, `MAX_CLIENTS=1`.

| Recurso | Usado hoy | Máx | Fase 7 añade | Queda |
|---------|-----------|-----|--------------|-------|
| Servicios | 5 (refresh, zero, estop, set_pos, soft_reset) | 6 | `/esp32/set_tilt_ref` | **6/6 — tope** |
| Publishers | 3 (joint_states, control_status, ping_resp) | 4 | topic telemetría tilt | **4/4 — tope** |
| Subscriptions | 2 (cmd_vel_target, link_ping_req) | 5 | — | holgado |
| Executor handles | `num_handles=7` | — | +1 servicio | subir a **8** |

**Reglas de diseño derivadas:**
1. `set_tilt_ref` = 6.º servicio (clona `zero_encoder` → `pico_encoder_send_zero`). Subir `rclc_executor_init(...,7→8,...)`. Sin recompilar libmicroros.
2. **Umbral NO como servicio** (sería el 7.º > 6 → fallo, silencioso si no se chequea retorno).
   Que `MSG_CFG_TILT` viaje por el **push de connect** (junto a `CFG_MOTOR`/`CFG_GEAR`):
   añadir campo a `node_config_t` + `send_tilt_config()` en el bloque del connect. Costo micro-ROS = 0.
3. **Telemetría tilt** = último publisher (4/4). Opción preferida: cerrar el **pendiente P5**
   (msg custom de `/control_status`, hoy `std_msgs/String`) e incluir `tilt_alarm`+pitch/roll ahí,
   sin gastar el slot de publisher. Encaja con la fase de "ordenar el pkg".
4. Verificar retornos de `rclc_service_init_default` / `rclc_executor_init` (`!=RCL_RET_OK` → log+abort)
   para fallar ruidosamente si se excede el límite.

**Aviso:** tras fase 7, micro-ROS queda en 6/6 servicios y 4/4 publishers. Cualquier expansión
futura (multi-eje, más telemetría) obligará a subir límites en `colcon.meta` + recompilar
`libmicroros` (rebuild lento; gotcha de cache stale: `rm uros.c.obj && touch uros.c`).

## 11. Addendum — alarma de tilt entregada por `/control_status` (supersede topic dedicado)

**Decisión:** la alarma de inclinación NO usa un topic/publisher dedicado. Viaja como **campo de
estado en `/control_status`**. Supersede las menciones a "topic telemetría tilt" en §3, §5 y §10.

**Por qué:**
- `/control_status` se publica **on-change @25Hz** (`if strcmp(buf,prev)!=0`) con QoS **TransientLocal
  depth 1**. El flanco `tilt_alarm` 0→1 cambia el contenido → publicado en **≤40 ms**. El freno físico
  ya ocurrió antes (reflejo `g_tilt_estop` en firmware), así que esa latencia es irrelevante para el latch de red.
- **TransientLocal** → un `motion_controller`/`gui` que reinicie recibe el estado actual al suscribirse
  (un topic de eventos perdería el flanco). La alarma es un **estado latcheado**, no un pulso.
- Ya lo consumen los **3 nodos** relevantes (motion_controller, gui, watchdog) → cero subs nuevas.
- Libera el último publisher → micro-ROS queda en **3/4 publishers** (en vez de 4/4).

**Separación de capas:** Pico envía `EVT_TILT_ALARM/OK` por CAN (eventos edge-triggered) → ESP32 setea
atómico `g_tilt_alarm` → lo refleja como **estado** en `/control_status`. Embebido=eventos, ROS=estado.

**Requisito:** hacerlo como **campo tipado**, no parseando un bool de seguridad de un String. Esto
cierra el pendiente **P5** (msg custom de `/control_status`):
```
# ControlStatus.msg (cierra P5)
bool encoder_connected; uint8 agc; uint16 mag; ...
bool    tilt_alarm   # campo de seguridad tipado → motion_controller
float32 tilt_deg     # ángulo actual → GUI
```
`motion_controller`: `if msg.tilt_alarm: auto ESTOP_ENGAGE + rechazar RELEASE`. GUI: banner + tilt_deg.

**Presupuesto micro-ROS actualizado:** Servicios 6/6 (con set_tilt_ref), Publishers **3/4** (sin topic
de tilt), Subs 2/5. El umbral sigue por push de connect (CFG_TILT), no servicio.
