# Active input_router profile. Published with QoS TRANSIENT_LOCAL + RELIABLE so
# any node (e.g. the GUI) can consume it even if it starts later. Republished
# whenever the profile changes (via a future reload service).

string  name             # identifier of the active profile (e.g. xbox_arthos)
string  description      # human-readable text
float32 deadzone         # |joy_x| <= this is treated as center (no velocity)
float32[] zone_thresholds  # upper |joy_x| thresholds of each zone, ascending
float32[] zone_rpms        # corresponding RPM; parallel array to thresholds
