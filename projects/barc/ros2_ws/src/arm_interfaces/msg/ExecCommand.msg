# An order from the host about the trajectory the arm holds. Host ->
# firmware, topic ~/exec_command of the firmware's node, RELIABLE.
#
# There is deliberately no pause, resume or slow-down. Pause, stop, an empty
# ring and a lost session all end the same way in the firmware (the stop ramp,
# then HOLDING, see ExecStatus); what differs is what the host does next, and
# that is not the firmware's business. Resuming is a new trajectory planned
# from where the arm stands.
#
# Nor is there an emergency stop here. That one cuts the drives, skips the
# ramp and has to be rearmed, and it must not queue behind anything about a
# trajectory: it is Estop, on a topic of its own.

uint8 COMMAND_STOP=0      # brake along the path with the ramp, empty the
                          # ring, hold. Ends as HOLDING with ERROR_STOPPED.
                          # It is 0 on purpose: a command whose field was
                          # left unset stops the arm, which is the harmless
                          # mistake.
uint8 COMMAND_CLEAR=1     # forget the trajectory held and its error, back to
                          # IDLE with trajectory_id 0. Only for an arm that is
                          # still: while it moves, the firmware takes it as
                          # STOP, because the ramp is the only way to stop.
uint8 command

uint32 trajectory_id      # the trajectory the order is about. The firmware
                          # obeys only if it is the one it holds: commands
                          # and chunks travel on different topics with no
                          # order between them, so a STOP that arrives late
                          # must not land on the trajectory sent after it.
