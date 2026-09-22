# One stored position. The unit route_manager keeps and serves.
#
# ONE FORMAT, TWO WAYS OF WRITING IT. A point can be taught by moving the arm
# and saving where it is, or programmed by typing coordinates. Both end up here,
# and target_kind says which field carries the destination. That way the system
# has a single reader, and teaching versus programming is only a difference in
# how the file got written.

string name                       # unique within its route
string description

uint8 TARGET_JOINTS=0             # joint_positions below
uint8 TARGET_POSE=1               # position + orientation below
uint8 target_kind

# --- TARGET_JOINTS: taught ---
# Replays exactly what was recorded. No IK, so no chance of the arm arriving
# with the elbow somewhere else, which is what makes a taught route repeatable.
float64[] joint_positions         # [rad]

# --- TARGET_POSE: programmed ---
# Resolved through IK when the route runs, against the frame below. Move that
# frame and the whole route follows it, which is the point of programming
# against a work frame instead of teaching absolute positions.
string work_frame                 # TF frame the pose is relative to.
                                  # Empty means base_link (absolute).

# FROZEN 2026-08-30, COORD_CYLINDRICAL and COORD_SPHERICAL. motion_controller
# resolves neither, so a route holding a point written that way is rejected
# when it loads -- better not to leave than to leave for somewhere else. The
# numbers stay reserved so nothing recycles them when the conversions come
# back; the long reason is in that node's CONGELADO block.
uint8 COORD_CARTESIAN=0           # position = x, y, z        [m, m, m]
uint8 COORD_CYLINDRICAL=1         # position = rho, phi, z    [m, rad, m]
uint8 COORD_SPHERICAL=2           # position = r, theta, phi  [m, rad, rad]
uint8 coordinates                 # how to read position, so each point can be
                                  # written in whichever system it is thought
                                  # in: a radial approach reads naturally in
                                  # cylindrical, a straight drop in cartesian

geometry_msgs/Vector3 position
geometry_msgs/Vector3 orientation_rpy    # [rad] roll, pitch, yaw

# A 6-DOF arm needs both to be fully determined, but an operator often means
# "go there without turning the tool", or "turn where you are". Either half may
# be left out, and the missing one is INHERITED from the previous point (or from
# where the arm is, for the first one).
#
# Inheriting rather than letting the planner choose keeps a route repeatable:
# a free choice could reach the same point with the tool rolled differently on
# two runs of the same file.
#
# A point with NEITHER set says nothing about where to go and is rejected.
bool has_position
bool has_orientation

# --- Timing. Zero means "use the route default" ---
float64 velocity_scaling          # (0, 1]
float64 acceleration_scaling      # (0, 1]
float64 dwell_time                # [s] pause on arrival
