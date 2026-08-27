# What tool is fitted and what it can do. Published by tool_manager.
#
# The tool is not an accessory: it decides where the TCP is, and its mass and
# centre of mass feed the torque budget that sets the payload the arm can carry.
# Changing tools changes both the geometry every route was taught against and
# the load the arm can lift.

std_msgs/Header header

string name                  # id in the tool library; empty when nothing fitted
string description

# --- Geometry ---
# Published as a static transform end_efector -> tcp, which is what makes tool
# frame jogging and tool-relative goals work without touching any code.
geometry_msgs/Vector3 tcp_offset       # [m] from the flange
geometry_msgs/Vector3 tcp_rotation_rpy # [rad]

# --- Mass, for the dynamics ---
float64 mass                 # [kg]
float64 com_offset           # [m] centre of mass from the flange

# --- What it can be asked to do ---
# Names are the tool's own vocabulary. A gripper declares open and close, a
# probe declares nothing at all. Nothing upstream interprets them: they are
# stored in routes and forwarded here.
string[] actions

bool busy                    # an action is still running
string last_action
bool last_action_ok
