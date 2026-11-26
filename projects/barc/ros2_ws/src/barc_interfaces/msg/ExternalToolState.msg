# What an external tool's node says about itself, on <node>/state.
#
# Latched (transient local) and published again at least every 0.5 s while the
# node lives: BARC takes silence for longer than 1 s as the node being gone.
# barc_tool_sdk publishes it; a node written without the SDK must do the same.

std_msgs/Header header
string tool               # the sheet it implements (its file name without .yaml)
string[] actions          # the actions it serves: checked against the sheet when fitting
bool ready                # it can take an action now
bool busy                 # an action is running
bool simulated            # it runs without its hardware (its `simulated` parameter)
string status             # a short line for the operator: "homing", "idle"...
NamedValue[] values       # its live readings, for the Tool tab
string fault              # empty when fine; why it cannot work, in English
