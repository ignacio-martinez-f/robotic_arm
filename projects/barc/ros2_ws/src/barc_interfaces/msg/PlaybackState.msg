# What the route in progress is doing. Published by motion_controller.
#
# It exists so that an observer can follow a route it did NOT start. Action
# feedback only reaches the client that sent the goal, so if the pendant
# launches a route the GUI would otherwise be blind to it. Anyone can subscribe
# here.
#
# PAUSED still counts as motion in progress in SystemState.motion_active: the
# route is loaded and holding its place, so mode_manager keeps refusing mode
# changes until it is stopped or finished.

std_msgs/Header header

uint8 STATE_IDLE=0      # no route loaded
uint8 STATE_PLAYING=1
uint8 STATE_PAUSED=2
uint8 state

string route_name       # empty when idle
uint32 current_index    # point being travelled to
uint32 total_points
uint32 laps_completed
float64 route_progress  # [0, 1]
