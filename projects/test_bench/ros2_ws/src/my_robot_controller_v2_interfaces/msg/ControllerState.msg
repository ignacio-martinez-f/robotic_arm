# Estado del motion_controller publicado a ~20Hz para que la GUI pinte indicadores.
# El controller es la fuente unica de verdad de este estado.
bool estop_active             # Latch ESTOP activo (1.a pulsacion). 2.a libera.
bool paused                   # Recorrido pausado (PLAY para reanudar).
string mode                   # idle | velocity | position | homing
float32 current_target_rad    # Target activo enviado al firmware.
float32 saved_target_rad      # Target guardado al pausar/estopear (0.0 si no hay).
builtin_interfaces/Time stamp
