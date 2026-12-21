# The host's emergency stop, the software twin of the arm's physical button.
# Host -> firmware, topic ~/estop of the firmware's node, RELIABLE.
#
# It is not one more ExecCommand, and that is the point. A STOP is about a
# trajectory: the arm brakes along its path with the ramp, stays powered and
# is ready for the next one. This order is about the arm: the firmware acts
# at once, brakes every joint on its own at its MAXIMUM deceleration (not
# along the path: a joint stopped dead at speed loses steps), empties the
# ring, THEN cuts the drives, and stays stopped, dropping every chunk, until
# the host releases it. Both empty the ring; only this one de-energises the
# motors and has to be rearmed. Released, the drives stay as the stop left
# them (J2, J3 and J5 holding, the rest off) until a new Drives order: the rearm,
# after which the host sends HOME (Drives.msg has the rules).
#
# PRIORITY. It travels on a topic of its own so that it never queues behind
# the trajectory. The firmware sets a flag from it, and its player reads that
# flag on every tick BEFORE it takes the next sample from the ring: the stop
# acts within one period however many chunks are waiting.
#
# WHICH DRIVES are cut is the firmware's policy and never travels here: every
# one but J2, J3 and J5, which stay energised holding their position, because
# J2 and J3 hold the arm against gravity and J5 the wrist, and a message able
# to leave them out would be a way to turn a stop into a fall.
#
# REPEATED. While the stop holds, the host sends it again twice a second. A
# micro-ROS subscription keeps nothing across a session that is rebuilt, and a
# firmware that reconnected or rebooted must learn that it is stopped without
# anybody asking again.
#
# What the arm does about it is reported in ExecStatus.stop and
# ExecStatus.drives. The physical button stops the arm the same way on its
# own, and a release from here never clears it: STOP_BUTTON goes only with the
# button.

bool engage               # true: stop, cut the drives, stay stopped. false:
                          # release the host's stop; a button still pressed
                          # keeps the arm stopped.

uint32 seq                # grows with every new order, also across restarts
                          # of the host's node. The firmware ignores an order
                          # whose seq is lower than the last one it obeyed, so
                          # a release delayed on the way cannot undo a stop
                          # sent after it. The same seq again is the same
                          # order repeated.
