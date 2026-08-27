# Published by mode_manager. It is the single source of truth for what the
# system will and will not accept right now.
#
# mode_manager AUTHORISES, it never commands motion: this message says what is
# allowed, and motion_controller is the only node that turns an allowed command
# into movement. Every other node reads this to know whether to offer a control
# or grey it out (the GUI), or whether to forward an input at all (input_router).

std_msgs/Header header

# ---------------- Operating mode ----------------
uint8 MODE_IDLE=0        # nothing authorised; the arm holds position
uint8 MODE_MANUAL=1      # jog steps and single goals, driven by an operator
uint8 MODE_AUTO=2        # a stored route is running
uint8 MODE_ESTOP=3       # latched stop; only a rearm request is accepted
uint8 mode

# ---------------- Authorised input source ----------------
# Only one source may drive motion at a time. This is the arbitration that
# stops the pendant and the GUI from fighting over the arm.
uint8 SOURCE_NONE=0
uint8 SOURCE_GUI=1
uint8 SOURCE_JOY=2
uint8 SOURCE_ROUTE=3     # motion_controller playing back a loaded route
uint8 authorised_source

# ---------------- What is allowed right now ----------------
# Derived from mode and from system health. Kept explicit so a node never has
# to re-derive the policy: it asks, it does not guess.
bool allow_jog
bool allow_goal
bool allow_route

# ---------------- Live status ----------------
bool motion_active        # a goal or route is executing
bool estop_latched        # true until an explicit rearm
bool link_ok              # the bridge to the arm is alive (system_watchdog)
string active_frame       # reference frame for jog and cartesian goals
string status_message     # short human-readable reason, for the GUI header
