# What tool is fitted, what it can do, and how its channels are now.
# Published by tool_manager, latched.
#
# The tool is not an accessory: it decides where the TCP is, and its mass
# counts against what the arm can carry. Changing tools changes both the
# geometry every routine was taught against and the load the arm can lift.

std_msgs/Header header

string name                  # the tool's sheet in the library; empty when nothing fitted
string description
float64 supply_v             # [V] what it is powered with

# --- Geometry ---
# Published as a static transform end_efector -> tcp, which is what makes tool
# frame jogging and tool-relative goals work without touching any code. The
# planner gets the same TCP in its model (move_group is relaunched with it);
# until it has it, mode_manager holds the system in TOOL_CHANGE.
geometry_msgs/Vector3 tcp_offset       # [m] from the flange
geometry_msgs/Vector3 tcp_rotation_rpy # [rad]

# --- Mass ---
float64 mass                 # [kg]
geometry_msgs/Vector3 com    # [m] centre of mass from the flange
float64 com_offset           # [m] its distance from the flange
float64 payload_left         # [kg] what the arm can still carry with it on:
                             # its payload_kg (tool_ports.yaml) minus the tool

# --- What it has and what it can be asked to do ---
ToolChannel[] channels
# Names are the tool's own vocabulary, from its sheet. Nothing upstream
# interprets them: they are stored in routines and forwarded here.
string[] actions
string[] action_descriptions # one per action, empty where the sheet has none
ToolArg[] action_args        # one per action: what value it takes, if any
bool[] action_saved          # one per action: added later with Save as action
                             # (`saved: true`); false = one of the sheet's own
string toggle_next           # what one press of the tool key would do now
string[] toggle_pair         # the sheet's `toggle`: the tool key's two actions,
                             # in its order; empty when it declares none. The
                             # GUI shows them first among the action buttons

# The driver behind the channels. Simulated, the outputs only change on
# screen and the inputs read what is forced by hand.
bool simulated

bool busy                    # an action is still running
string last_action
bool last_action_ok
NamedValue[] last_values  # what the last action returned (external tools)
# An external tool (driver: external): its own node does the work.
bool external
bool node_ready           # its node is up and says ready: actions may go
string node_status        # how its node is, for the operator: starting, ready,
                          # not answering, not ready: why...
NamedValue[] values       # its node's live readings
float32 progress          # the running action's, 0..1; negative: none or unknown
string progress_status    # what the running action is doing now
string last_action_message   # why it failed, for the operator, in English
