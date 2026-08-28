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
uint8 ACTIVITY_ROUTE=3    # a stored route            -> MODE_AUTO
uint8 activity

# JOG lingers deliberately. The stick emits continuously, so publishing NONE
# after every increment would flicker the state at the rate of the gesture; the
# activity is held for a short grace period and dropped when the stick goes
# quiet. That is what makes "let go and it returns to IDLE" one transition
# rather than twenty-five per second.

string detail             # route name, or what the goal was. For the GUI header
                          # and the event log; nothing branches on it.
