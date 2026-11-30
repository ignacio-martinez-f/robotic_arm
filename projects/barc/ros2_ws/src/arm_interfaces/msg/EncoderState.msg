# What each encoder reads, before it becomes a joint angle, and what became
# of the last ZeroJoint. Firmware -> host, topic ~/encoders, RELIABLE, 5 Hz
# and when a zero is set. Contract version 2.
#
# For BARC's Status tab: each encoder's angle beside its joint, and the
# "set zero" button. /joint_states stays the arm's position (corrected,
# with J4 through its turn count); this is the sensor itself. Encoders are
# on the joint's output for J1, J2, J3, J5 and on the motor for J4 and J6.

float32[6] angle          # rad, each encoder's own angle minus its zero,
                          # in [-pi, pi); joint_1..joint_6
uint8 valid               # bit j (0..5): encoder j+1 is reading; an angle
                          # whose bit is clear means nothing

uint32 zero_seq           # the seq of the last ZeroJoint handled (0: none)
uint8 ZERO_NONE=0         # none handled since boot
uint8 ZERO_DONE=1         # set and saved to flash
uint8 ZERO_REFUSED_ARMED=2    # refused: the arm is armed, every driver
                              # ordered on (disarm first)
uint8 ZERO_REFUSED_ENCODER=3  # refused: that encoder is not reading
uint8 ZERO_REFUSED_CAN=4      # refused: the CAN bus to the node is down
uint8 ZERO_REFUSED_JOINT=5    # refused: no such joint
uint8 zero_result
