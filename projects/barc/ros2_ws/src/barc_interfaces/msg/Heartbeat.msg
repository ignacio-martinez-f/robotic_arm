# A node saying it is still running, and whether it is happy.
#
# It exists because there is no other way to tell an idle node from a wedged
# one. Both are alive in `ps`, both hold their topics open, and a node that has
# stopped servicing anything looks exactly like a node with nothing to do --
# which is how a jammed route_manager once read as a save_waypoint that
# succeeded. When the executor stops turning, the timer behind this stops too,
# and the silence is the signal.
#
# It is ALSO the channel by which nodes report symptoms. A node that notices
# something wrong says so here rather than raising an alarm itself: it reports,
# system_watchdog judges, mode_manager is told. A node that raised its own
# alarms would be deciding policy from inside the thing being watched.

std_msgs/Header header

string node               # the node's name, as it appears in the ROS graph

uint8 STATUS_OK=0
uint8 STATUS_BUSY=1       # working; may be slow to answer, and that is normal
uint8 STATUS_DEGRADED=2   # running, but something is wrong. See detail.
uint8 status

string detail             # what is wrong, when degraded. Already localised.
                          # Empty otherwise; nothing branches on it.
