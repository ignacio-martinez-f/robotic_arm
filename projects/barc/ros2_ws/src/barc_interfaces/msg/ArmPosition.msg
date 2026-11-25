# Where the arm is, in the three systems the operator reads. Published by
# mode_manager, which owns the zeros, so every interface -- the GUI, a
# pendant, the terminal -- shows the same numbers without doing sums of its
# own.
#
#   bpos   the TCP, from base_link. The raw one: what TF, the messages, the
#          logs and the routines' points are written in.
#   mpos   the FLANGE (FCP, end_efector), from the machine zero, which is the
#          flange at home. Does not depend on the tool: 0 0 0 at home always.
#   wpos0  the TCP, from WPos0's zero: the TCP at HOME with the tool fitted.
#          0 0 0 at HOME, like MPos.
#   wpos   the TCP, from the active space's zero and along its axes. What
#          goals and the jog in the work space are written in. With WPos0
#          active it is wpos0.
#
# The TCP is the fitted tool's working point; with no tool it is the flange.
# Positions in metres, orientations as quaternions; screens convert.

std_msgs/Header header
bool valid                  # false while TF has no reading of the arm
geometry_msgs/Pose bpos
geometry_msgs/Pose mpos
geometry_msgs/Pose wpos0
geometry_msgs/Pose wpos
bool wpos_valid             # false when the active relative space has no zero
uint8 active_work_space     # as in SystemState
string work_frame           # the TF frame wpos is read in
string tool                 # the fitted tool's name; empty with none
