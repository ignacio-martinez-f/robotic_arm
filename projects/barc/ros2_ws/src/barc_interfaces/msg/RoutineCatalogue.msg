# What routines exist, published by routine_manager.
#
# PUBLISHED, not asked for. Commands go through one door because two of them
# could put two hands on the arm; reading cannot, and making input_router proxy
# every read would turn it into a bottleneck coupled to every data shape. So an
# interface subscribes to this the same way it subscribes to the system state,
# and stays current instead of polling.
#
# Latched, so a panel opening later has the list at once rather than a blank
# space until something changes. Republished when the library changes ON DISK
# too, since routines are meant to be written by hand as well as taught.

std_msgs/Header header

string library_path        # where these came from; the GUI shows it and
                           # set_library_path changes it
RoutineSummary[] routines      # names and sizes only. The steps come from
                           # load_routine, which also applies the validation.
