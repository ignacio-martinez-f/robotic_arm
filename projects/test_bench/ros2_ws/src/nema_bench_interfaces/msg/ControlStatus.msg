# Arm health/calibration + low-level safety + base sensors + tool presence.
# Published by the ESP32 (CAN master) when a field changes (checked at 25 Hz),
# QoS TransientLocal depth 1.
#
# The schema holds 6 joints (fixed arrays). The single-axis firmware fills only
# index 0; consumers read index 0 and ignore the rest.
#   Kinematics (pos/vel)       -> /joint_states (native arrays)
#   ESTOP / mode (global)      -> ControllerState (motion_controller)
#   Tool-specific state        -> /tool/state (tool_driver)
# Fixed index: 0=J1 ... 5=J6. encoder_connected[i]=false -> joint i absent/offline.

uint8 NUM_JOINTS = 6

# --- Per-axis (fixed [6] arrays -> static, no malloc) ---
bool[6]   encoder_connected   # node alive on the bus (= mask of active nodes)
uint8[6]  agc                 # AS5600 automatic gain control
uint16[6] mag                 # AS5600 field magnitude
uint8[6]  mag_flags           # AS5600 health: bit2 md, bit1 mh, bit0 ml
int32[6]  raw_zero            # persisted raw zero
uint8[6]  calib_source        # 0 btn, 1 ser, 0xFF none
uint8[6]  fault_flags         # per-axis fault: bit0 encoder_lost, bit1 stall,
                              #   bit2 driver_alm (DM542 if wired), bits 3-7 reserved

# --- Global: low-level safety + base sensors ---
bool      alarm               # stop demanded by the low-level control.
                              #   OR of sources: tilt | physical estop (HW). Constant false on the bench: no
#   tilt sensor or E-stop button is fitted.
                              #   Drives the network ESTOP (motion_controller engages the latch).
uint8     alarm_source        # cause: 0=none, 1=tilt, 2=estop_physical, ...
bool      estop_physical      # state of the physical E-stop button (HW)
float32   tilt_deg            # current angle vs level (MPU telemetry; informational)

# --- Tool: generic presence/identity (informational; specifics -> /tool/state) ---
bool      tool_present        # a tool is connected on NODE 7
uint8     tool_type           # 0=none, 1=gripper, 2=spindle, ... (the GUI labels it)
