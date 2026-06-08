# Perfil activo del input_router. Publicado con QoS TRANSIENT_LOCAL + RELIABLE
# para que cualquier nodo (e.g. la GUI) pueda consumirlo aunque arranque
# despues. Republicado cuando cambia el perfil (via reload service futuro).

string  name             # identificador del perfil activo (e.g. xbox_arthos)
string  description      # texto humano-readable
float32 deadzone         # |joy_x| <= esto se considera centro (no vel)
float32[] zone_thresholds  # umbrales superiores |joy_x| de cada zona, ascendentes
float32[] zone_rpms        # RPM correspondiente; parallel array a thresholds
