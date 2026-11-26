# One sheet of the tool library, as it is on disk. Part of ToolLibrary.

string name               # the file's name without .yaml
string description        # from its info block, when it can be read
string text               # the whole file, comments included: what the editor opens
bool valid                # it can be fitted
string[] errors           # why not, each with where it is, in English
float64 mass              # [kg] 0 when it cannot be read
float64[] tcp_mm           # [mm] its working point, from the flange; empty when it cannot be read
float64[] rpy_deg          # [deg] how its working point is turned; empty when it cannot be read
string[] actions           # what a routine made for it may call; empty when it cannot be read
ToolArg[] action_args      # the argument of each, in the same order
bool external              # driver: external: its own node does the work
string[] start             # what fitting it starts, one line each (shown before fitting)
