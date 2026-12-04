# The running routine's signals and variables, live (motion_controller):
# five times a second while a routine with logic runs, and once with no
# routine and no values when it ends. Latched, so a late observer (the
# Routines tab, `barc_cmd.sh status`) sees the last one.

string routine            # empty: none running
RoutineValue[] values     # the signals in the order the file declares them, then the variables
