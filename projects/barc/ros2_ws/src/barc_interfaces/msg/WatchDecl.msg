# A reaction of a routine's `watch:` header: armed for the whole run, checked
# on every message of the signals it names (and between steps), firing on the
# RISING edge of `when` (false at the start, so a condition already true when
# the routine starts fires at once). The format is barc_routine_manager's
# README, "watch:".
#
# A watch does not make anything safe: a signal is a topic, late, lost or
# wrong. It runs inside AUTO, below the stop.

string when               # a boolean expression

uint8 ACTION_PAUSE=0      # do: [pause] -- as the Pause button
uint8 ACTION_STOP=1       # do: [stop]  -- as the Stop button
uint8 ACTION_STEPS=2      # do: [steps] -- the motion stops and the steps from
                          # `entry` run (they end with an OP_RETURN); the
                          # interrupted target is dropped unless `resume`
uint8 action

string resume_when        # ACTION_PAUSE: resumes by itself when it turns true
bool resume               # ACTION_STEPS (then: resume): after its steps, back
                          # to the interrupted target, planned from where the
                          # arm is
int32 entry               # ACTION_STEPS: the index of its first step
