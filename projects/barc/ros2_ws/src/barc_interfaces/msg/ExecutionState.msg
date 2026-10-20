# What the arm is doing RIGHT NOW. Published by motion_controller.
#
# This message is what makes the system report a state instead of granting a
# mode. mode_manager does not hand out MOVE and then wait for somebody to use
# it: it watches this and reports the state the arm is actually in, the way a
# CNC controller reports Idle / Run / Jog. Ask for the work and the state
# follows; the work finishes and the state returns to IDLE on its own.
#
# motion_controller is the ONLY node allowed to publish it, because it is the
# only node that moves the arm and therefore the only one that knows. A second
# publisher would make the reported state a guess.

std_msgs/Header header

uint8 ACTIVITY_NONE=0     # holding position: mode_manager reports IDLE or TEACH
uint8 ACTIVITY_JOG=1      # an increment is running   -> MODE_JOG
uint8 ACTIVITY_GOAL=2     # a single destination      -> MODE_MOVE
uint8 ACTIVITY_ROUTINE=3    # a stored routine            -> MODE_AUTO
uint8 activity

# JOG lingers deliberately. The stick emits continuously, so publishing NONE
# after every increment would flicker the state at the rate of the gesture; the
# activity is held for a short grace period and dropped when the stick goes
# quiet. That is what makes "let go and it returns to IDLE" one transition
# rather than twenty-five per second.

string detail             # routine name, or what the goal was, in English. For
                          # the GUI header and the event log; nothing branches
                          # on it.

# HOW THE LAST ACTIVITY ENDED. Meaningful when activity drops back to NONE.
#
# Without this, whoever watches only sees "it was moving, now it is not", and
# that is the same picture for a goal that arrived and one that was refused
# before it started: mode_manager would call both ARRIVED, and a destination
# out of reach would light the same sign as one reached.
uint8 ENDED_NONE=0        # nothing has finished yet
uint8 ENDED_OK=1          # it got there
uint8 ENDED_UNREACHABLE=2 # the destination could not be resolved at all
uint8 ENDED_FAILED=3      # it was resolved, and planning or execution failed
uint8 ENDED_CANCELLED=4   # somebody stopped it
uint8 last_end

# WHETHER THE PLANNER HAS THE TOOL THAT IS FITTED.
#
# move_group plans for the `tcp` link of its own model, and that model is
# built when move_group starts, with the TCP of the tool fitted then. A tool
# changed afterwards is in TF at once (tool_manager publishes flange -> tcp)
# and in the planner only when move_group is relaunched. This node compares
# the two -- /compute_fk of the flange and the tcp against TF -- and says what
# it found: link_manager relaunches move_group on STALE, mode_manager holds
# TOOL_CHANGE until OK.
uint8 MODEL_UNKNOWN=0     # move_group is not answering /compute_fk (yet)
uint8 MODEL_OK=1          # the planner's TCP is the tool's
uint8 MODEL_STALE=2       # the planner answers with another TCP
uint8 model
string model_detail       # the two TCPs when they differ, in English
float64[] model_tcp       # the planner's TCP from the flange, as it last
                          # answered: x y z [m], roll pitch yaw [rad]. Empty
                          # without an answer. mode_manager leaves TOOL_CHANGE
                          # only when this is the fitted tool's (/tool_state),
                          # so an OK judged against a TF that had not yet
                          # heard of the new tool does not end it.
