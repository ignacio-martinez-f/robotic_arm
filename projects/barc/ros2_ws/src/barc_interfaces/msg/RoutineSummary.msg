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

# THE TOOL IT IS FOR (see barc_routine_manager/tool_ref.py). A routine runs
# only with its own tool fitted: its distances were made for that tool, and
# with another one they put that one somewhere nobody checked. Its tool steps
# are that tool's actions.
string tool                    # the sheet's name; empty for a routine made with no tool
bool tool_declared             # false: made before routines said their tool, and it
                               # does not run until it is declared (OP_DECLARE_TOOL)
string tool_problem            # why it cannot run with what is fitted now, in
                               # English; empty when it can
