# motion_controller state published at ~20Hz so the GUI can paint indicators.
# The controller is the single source of truth for this state.
bool estop_active             # ESTOP latch active (1st press). 2nd press releases.
bool paused                   # Motion paused (PLAY to resume).
string mode                   # idle | velocity | position | homing
float32 current_target_rad    # Active target sent to the firmware.
float32 saved_target_rad      # Target saved on pause/estop (0.0 if none).
builtin_interfaces/Time stamp
