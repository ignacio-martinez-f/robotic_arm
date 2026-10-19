# Metadata about a stored routine, without its points.
#
# Listing routines must stay cheap: the GUI shows a catalogue and only asks for
# the full point list once the operator picks one.

string name
uint32 point_count
float64 velocity_scaling       # routine default, used by points that leave it at 0
float64 acceleration_scaling   # routine default
builtin_interfaces/Time recorded_at
string description

# Why the file cannot be read, when it cannot: a YAML error with its line, or
# a file that is not a routine. Empty for a routine that loads. A broken file is
# listed rather than left out, because a routine that vanishes from the list
# reads as a routine lost, and the reason is what points at the fix.
string problem
