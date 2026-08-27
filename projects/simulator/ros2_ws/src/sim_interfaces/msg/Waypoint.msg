# One stored arm position, the unit route_manager keeps and serves.
#
# STORED IN JOINT SPACE, ON PURPOSE. A cartesian pose has several joint
# solutions, and IK may return a different one than the arm had when the point
# was taught: same TCP, elbow somewhere else. Joint angles replay exactly what
# was recorded, which is what makes a taught route repeatable.
#
# The pose below is written when the point is recorded and is INFORMATIONAL:
# the GUI shows it, nothing plans from it.

string name                       # unique within its route
float64[] joint_positions         # [rad] one per joint. This is what gets replayed.
geometry_msgs/Pose tcp_pose       # TCP at record time, in base_link. Display only.

# Per-point motion settings. Zero means "use the route default", so a route can
# slow down for one delicate approach without every point carrying the value.
float64 velocity_scaling          # (0, 1]
float64 acceleration_scaling      # (0, 1]
float64 dwell_time                # [s] pause after arriving, 0 for none
