# A work zero a routine declares, like a G10 in a CNC program: the part's zero
# comes with the program, from the drawing, and the points are written against
# it (work_frame: work_N). Applied by motion_controller through mode_manager's
# set_zero when the routine starts, and it stays set afterwards, as if marked
# by hand.

uint8 space                 # 1..WORK_SPACES
geometry_msgs/Pose pose     # in base_link (BPos)
