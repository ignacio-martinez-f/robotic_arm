# One line for the operator's log pane.
#
# This is NOT a replacement for rcl logging, which stays as the developer's
# trace. This carries the handful of events an operator needs to see while
# running the arm: mode changes, goals accepted and finished, faults, rearms.
# The GUI subscribes and appends; nothing else has to know the GUI exists.

std_msgs/Header header

uint8 LEVEL_INFO=0
uint8 LEVEL_WARN=1
uint8 LEVEL_ERROR=2
uint8 level

string source     # node that emitted it, so the pane can show or filter by origin
string text       # in English, exactly as the emitting node wrote it. The
                  # other language comes from barc_translator, which matches
                  # this text (see Translate.srv), so a node never needs to
                  # know which language a screen shows
