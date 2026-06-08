# Estado de salud/calibracion del brazo + seguridad de bajo nivel + sensores de base
# + presencia de herramienta. Publicado por el ESP32 (CAN master) on-change @25Hz,
# QoS TransientLocal depth 1.
#
# Esquema CONGELADO para multi-eje (6 juntas). El firmware single-axis llena solo
# el indice 0; el resto del sistema (consumidores) ya no requiere cambios de interfaz.
#   Cinematica (pos/vel)       -> /joint_states (arrays nativos)
#   ESTOP / modo (global)      -> ControllerState (motion_controller)
#   Estado especifico de tool  -> /tool/state (tool_driver)
# Indice fijo: 0=J1 ... 5=J6. encoder_connected[i]=false -> junta i ausente/offline.

uint8 NUM_JOINTS = 6

# --- Per-eje (arrays fijos [6] -> estaticos, sin malloc) ---
bool[6]   encoder_connected   # nodo vivo en el bus (= mascara de activos)
uint8[6]  agc                 # AS5600 automatic gain control
uint16[6] mag                 # AS5600 magnitud de campo
uint8[6]  mag_flags           # AS5600 salud: bit2 md, bit1 mh, bit0 ml
int32[6]  raw_zero            # cero crudo persistido (Fase D)
uint8[6]  calib_source        # 0 btn, 1 ser, 0xFF none
uint8[6]  fault_flags         # fault per-eje: bit0 encoder_lost, bit1 stall,
                              #   bit2 driver_alm (DM542 si se cablea), bits 3-7 reservados

# --- Global: seguridad de bajo nivel + sensores de base ---
bool      alarm               # paro demandado por el control de bajo nivel.
                              #   OR de fuentes: tilt | estop fisico (HW) | futuras.
                              #   Gobierna el ESTOP de red (motion_controller engancha el latch).
uint8     alarm_source        # causa: 0=none, 1=tilt, 2=estop_physical, ...
bool      estop_physical      # estado del boton E-stop fisico (HW)
float32   tilt_deg            # angulo actual vs nivel (telemetria MPU; informativo)

# --- Tool: presencia/identidad generica (informativo; especifico -> /tool/state) ---
bool      tool_present        # hay herramienta conectada en NODE 7
uint8     tool_type           # 0=none, 1=gripper, 2=husillo, ... (la GUI lo rotula)
