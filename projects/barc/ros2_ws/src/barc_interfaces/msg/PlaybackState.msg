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

# THE ROUTE AS ACTIONS. motion_controller flies a route as a sequence of
# actions: a run of consecutive moves, planned and executed as ONE blended
# trajectory, or a tool action between two runs. That is the unit it can
# vouch for -- inside a run the planner reports nothing per point -- so it is
# what an observer is told: which action, which steps of the route it spans,
# and how far along it is.
uint8 ACTION_MOVE=0
uint8 ACTION_TOOL=1
uint32 action_index       # the action in progress, 0 for the first
uint32 action_count       # actions in the whole route
uint8 action_kind
uint32 action_first_step  # the steps it spans, as indices into LoadRoute's
uint32 action_last_step   # steps[] (the rows an interface shows)
float64 action_progress   # [0, 1] along a run of moves, by the time of its
                          # trajectory; -1 when it cannot be known (a tool
                          # action reports only when it ends)
float64 action_elapsed    # [s] the action has been at work: since it started,
                          # its time on hold left out
