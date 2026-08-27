# Published by mode_manager. It is the single source of truth for what the
# system will and will not accept right now.
#
# mode_manager AUTHORISES, it never commands motion: this message says what is
# allowed, and motion_controller is the only node that turns an allowed command
# into movement. Every other node reads this to know whether to offer a control
# or grey it out (the GUI), or whether to forward an input at all (input_router).

std_msgs/Header header

# ---------------- Operating mode ----------------
# JOG and MOVE are separate because their risk is different, not just their
# name. In JOG the arm moves only while the operator holds the gesture, so the
# travel is bounded by their hand. In MOVE the arm is given a destination and
# goes there on its own, possibly across the workspace. Authorising one should
# not authorise the other.
uint8 MODE_IDLE=0        # nothing authorised; the arm holds position
uint8 MODE_JOG=1         # incremental steps, bounded by the operator's gesture
uint8 MODE_MOVE=2        # single destinations: joints, pose or stored waypoint
uint8 MODE_AUTO=3        # a stored route is running
uint8 MODE_ESTOP=4       # stop that somebody ASKED for; rearm and carry on
uint8 MODE_ALARM=5       # fault the system DETECTED; see alarm_cause
uint8 mode

# ESTOP vs ALARM is about who called it. An estop was requested, so rearming is
# an operator decision. An alarm means something is wrong: clearing it without
# fixing the cause would paper over the fault, and whatever detected it will
# simply raise it again on the next check.

# ---------------- Alarm code ----------------
# Meaningful only while mode is MODE_ALARM.
#
# Numbered like a GRBL alarm, and for the same reason: an operator staring at a
# stopped machine needs to know WHICH fault it is and WHAT TO DO about it, not
# just that something went wrong. Every alarm therefore travels as three things:
# a stable number to look up and report, the specific detail of this occurrence,
# and the action that clears it.
#
#   ALARM:1  base tilt
#   ALARM:2  joint outside its travel
#   ALARM:3  encoder mismatch (steps lost)
#   ALARM:4  homing/SYNC failed
#   ALARM:5  route holds unreachable points
#   ALARM:6  other, see the detail
uint8 ALARM_NONE=0
uint8 ALARM_TILT=1              # the base tipped past its threshold (MPU6050)
uint8 ALARM_JOINT_LIMIT=2       # a joint is outside its designated travel.
                                # Detectable even with the driver unpowered:
                                # the encoder sits on the joint axis, not on
                                # the motor, so a joint pushed by hand still
                                # reports its true position.
uint8 ALARM_ENCODER_MISMATCH=3  # commanded and measured have diverged: steps lost
uint8 ALARM_HOMING_FAILED=4     # homing or SYNC did not converge
uint8 ALARM_ROUTE_INVALID=5     # a route point falls outside the current limits,
                                # typically a route taught before the model changed
uint8 ALARM_OTHER=6             # see alarm_detail
uint8 alarm_cause

string alarm_detail             # what happened THIS time: the joint and angle,
                                # the route and point. Already localised.
string alarm_action             # what the operator has to do before it clears.
                                # Carried rather than looked up in the GUI, so
                                # the two can never fall out of step.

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
