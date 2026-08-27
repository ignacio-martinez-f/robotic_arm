# Metadata about a stored route, without its points.
#
# Listing routes must stay cheap: the GUI shows a catalogue and only asks for
# the full point list once the operator picks one.

string name
uint32 point_count
float64 velocity_scaling       # route default, used by points that leave it at 0
float64 acceleration_scaling   # route default
builtin_interfaces/Time recorded_at
string description
