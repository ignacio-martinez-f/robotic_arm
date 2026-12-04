# Where the arm was when a guarded move ended (`stop_when` with `capture`):
# published on /routine_capture for whoever logs, besides going into the
# routine's own pose variable.

string routine
string name               # the routine's variable
bool hit                  # true: the condition fired; false: the point was
                          # reached without it, and the pose is where it arrived
geometry_msgs/PoseStamped pose   # the TCP, in the base frame; stamp: the instant
string[] joint_names
float64[] joints          # [rad], at that instant
